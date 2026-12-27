"""USB 웹캠 화면에서 물체를 찾아 네모와 확실한 정도를 보여준다.

단독 실행은 화면만 보여주고, 추적 launch에서는 RC카 위치를 ROS 토픽으로 보낸다.
"""

from pathlib import Path  # 파일 위치를 다루는 도구
import math  # 검출 주기와 지도 변환 결과를 확인한다.
import sys  # 실행할 때 뒤에 적은 값을 읽는 도구
import time  # 고정 웹캠 모델의 실행 간격을 잰다.

from ament_index_python.packages import get_package_share_path

import cv2  # 웹캠을 열고, 그림을 그리고, 창을 띄우는 도구
from geometry_msgs.msg import PointStamped  # 지도 좌표와 영상 시각을 함께 보낸다.
import numpy as np  # 픽셀과 지도 좌표를 OpenCV에 넘길 배열로 만든다.
import rclpy
from rclpy.node import Node
import yaml  # 저장한 기준점을 읽는다.
from ultralytics import YOLO  # 물체를 찾는 인공지능

# ---------- 바꿀 수 있는 설정 ----------
DEFAULT_MODEL = get_package_share_path('mini_project') / 'models/webcam_best.pt'  # 기본 모델 파일
MAP_CALIBRATION = get_package_share_path('mini_project') / 'config/webcam_map.yaml'
# USB 웹캠의 장치 이름. 번호(0, 2 등)와 달리 다시 꽂아도 바뀌지 않는다.
CAMERA = '/dev/v4l/by-id/usb-Web_Camera_Web_Camera_202400126002-video-index0'
CONFIDENCE = 0.5  # 50% 이상 확실한 물체만 찾는다.


def find_objects(model, image):
    """영상에서 물체를 모두 찾아 이름, 확실한 정도, 네모를 목록으로 돌려준다."""
    result = model.predict(image, conf=CONFIDENCE, verbose=False)[0]
    objects = []
    for box in result.boxes:
        objects.append({
            'name': result.names[int(box.cls[0])],
            'confidence': float(box.conf[0]),
            # 네모의 왼쪽 위(x1, y1)와 오른쪽 아래(x2, y2)
            'box': tuple(map(int, box.xyxy[0].tolist())),
        })
    # RC카만 신뢰도 75% 이상일 때 표시하고 추적한다.
    return [o for o in objects if o['name'] != 'rc_car' or o['confidence'] >= 0.75]


def draw_objects(image, objects):
    """물체의 네모, 이름, 확실한 정도를 영상에 그린다."""
    green = (0, 255, 0)
    for item in objects:
        x1, y1, x2, y2 = item['box']
        text = f"{item['name']} {item['confidence']:.2f}"
        cv2.rectangle(image, (x1, y1), (x2, y2), green, 2)
        cv2.putText(image, text, (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, green, 2)


def load_map_calibration(path):
    """바닥 기준점으로 픽셀을 지도 좌표로 바꾸는 행렬을 구한다."""
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    pixels = np.float32([point['pixel'] for point in data['points']])
    map_points = np.float32([point['map'] for point in data['points']])
    transform = cv2.getPerspectiveTransform(pixels, map_points)
    if not np.all(np.isfinite(transform)) or np.linalg.matrix_rank(transform) != 3:
        raise ValueError('웹캠 기준점 4개로 유효한 좌표 변환을 계산할 수 없습니다.')
    # 기준점 안쪽 바닥의 분모를 양수로 맞춰 화면 전체에서 같은 바닥 쪽인지 확인한다.
    transform /= transform[2] @ [*pixels.mean(axis=0), 1.0]
    return tuple(data['image_size']), transform


def pixel_to_map(pixel, transform):
    """네 점 바깥의 픽셀도 바닥 평면으로 변환한다."""
    u, v = (float(value) for value in pixel)
    if transform[2] @ [u, v, 1.0] <= 1e-6:
        return None  # 바닥 변환이 무한대로 가거나 카메라 뒤를 가리키는 픽셀이다.
    point = np.float64([[[u, v]]])  # OpenCV는 점을 2채널 배열로 받는다.
    x, y = cv2.perspectiveTransform(point, transform)[0, 0]
    return (float(x), float(y)) if math.isfinite(x) and math.isfinite(y) else None


def main():
    # 단독 실행에서는 기존처럼 모델 경로를 선택하고 웹캠 창을 연다.
    model_path = Path(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MODEL).expanduser()
    return run_camera(model_path)


def publish_car(publisher, objects, stamp, transform):
    """고정 웹캠에서 가장 확실하게 찾은 RC카의 바닥 위치를 발행한다."""
    car = max((item for item in objects if item['name'] == 'rc_car'),
              key=lambda item: item['confidence'], default=None)
    if car is None:
        return  # 새 좌표가 끊기면 추적 노드가 시간 초과로 정차한다.
    x1, _, x2, y2 = car['box']
    mapped = pixel_to_map(((x1 + x2) / 2.0, y2), transform)  # 탐지 상자의 아래 가운데를 쓴다.
    if mapped is None:
        return
    target = PointStamped()
    target.header.frame_id = 'map'
    target.header.stamp = stamp
    target.point.x, target.point.y = mapped
    publisher.publish(target)


def run_camera(model_path, node=None, show_window=True, detection_hz=None):
    """웹캠 영상과 클릭 도구를 재사용하고, 노드가 있을 때만 목표를 발행한다."""
    if not model_path.is_file():
        sys.exit(f'모델 파일이 없습니다: {model_path}')
    model = YOLO(str(model_path), task='detect')
    print(f'모델: {model_path}')
    print(f'찾을 수 있는 물체: {list(model.names.values())}')
    calibration_size, transform = load_map_calibration(MAP_CALIBRATION)
    publisher = node.create_publisher(PointStamped, 'webcam/target_map', 1) if node else None

    # 2. USB 연결이 늦을 때 같은 장치가 다시 나타날 때까지 잠시 기다린다.
    deadline = time.monotonic() + (10.0 if node else 0.0)
    while True:
        camera = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2)
        if camera.isOpened():
            break
        camera.release()
        if node is None:
            sys.exit(f'USB 웹캠을 열지 못했습니다. {CAMERA}')
        if not rclpy.ok():
            return 0
        if time.monotonic() >= deadline:
            node.get_logger().error(f'USB 웹캠을 열지 못했습니다. 연결과 다른 카메라 창을 확인하세요. {CAMERA}')
            return 1
        node.get_logger().warning('USB 웹캠을 열 수 없어 다시 시도합니다.', throttle_duration_sec=3.0)
        time.sleep(0.5)

    # 3. 웹캠 창에서 왼쪽 클릭으로 바닥 기준점의 원본 픽셀을 읽는다.
    window = 'Fixed Webcam - Q: quit' if node else 'Webcam - Q: quit'
    image_size = None  # 첫 영상이 올 때 가로와 세로 픽셀 수를 기억한다.
    selected_pixel = None

    def record_pixel(event, u, v, _flags, _userdata):
        nonlocal selected_pixel
        if event != cv2.EVENT_LBUTTONDOWN or image_size is None:
            return
        width, height = image_size
        if 0 <= u < width and 0 <= v < height:
            selected_pixel = (u, v)  # 화면에서 찍은 지점을 십자 표시로 확인할 수 있게 한다.
            text = f'u={u}, v={v}  ({width}x{height})'
            if image_size != calibration_size:
                print(f'{text}  지도 변환 생략 (보정 해상도 {calibration_size})', flush=True)
                return  # 다른 해상도에서는 기존 픽셀 좌표를 그대로 사용할 수 없다.
            mapped = pixel_to_map(selected_pixel, transform)
            if mapped is None:
                print(f'{text}  바닥 좌표를 계산할 수 없습니다.', flush=True)
                return
            x, y = mapped
            print(f'{text}  map x={x:.3f}, y={y:.3f} m', flush=True)

    # 4. 영상 받기 → 물체 찾기 → 그리기 → 보여주기를 반복한다.
    next_detection = 0.0
    objects = []
    try:
        if show_window:
            cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
            cv2.setMouseCallback(window, record_pixel)
        while node is None or rclpy.ok():
            success, image = camera.read()
            if not success:
                if node:
                    node.get_logger().error('USB 웹캠에서 영상 프레임을 받지 못했습니다.')
                else:
                    print('웹캠 영상을 받지 못했습니다.')
                return 1
            if image_size is None and show_window:
                # 첫 화면은 모델의 첫 탐지를 기다리지 않고 바로 표시한다.
                cv2.imshow(window, image)
                cv2.waitKey(1)
                if node:
                    node.get_logger().info('고정 웹캠 창을 열었습니다.')
            image_size = (image.shape[1], image.shape[0])
            now = time.monotonic()
            if now >= next_detection:
                stamp = node.get_clock().now().to_msg() if node else None  # 추론 전의 영상 시각
                objects = find_objects(model, image)
                if detection_hz:
                    next_detection = now + 1.0 / detection_hz
                if publisher is not None:
                    if image_size == calibration_size:
                        publish_car(publisher, objects, stamp, transform)
                    else:
                        node.get_logger().warning('웹캠 영상이 보정 해상도와 달라 목표를 보내지 않습니다.',
                                                  once=True)
            if not show_window:
                continue
            draw_objects(image, objects)
            if selected_pixel is not None:
                cv2.drawMarker(image, selected_pixel, (0, 255, 255), cv2.MARKER_CROSS, 13, 1)
            cv2.imshow(window, image)
            if cv2.waitKey(1) & 0xff in (ord('q'), 27):
                break  # 창에서 Q나 Esc를 누르면 끝낸다.
    except KeyboardInterrupt:
        pass  # Ctrl+C를 누르면 끝낸다.
    finally:
        camera.release()  # 웹캠 닫기
        if show_window:
            cv2.destroyAllWindows()  # 창 닫기


def target_main(args=None):
    """추적 launch에서 고정 웹캠의 RC카 위치를 발행한다."""
    rclpy.init(args=args)
    node = Node('webcam_target')
    try:
        show_window = node.declare_parameter('show_window', True).value
        return run_camera(DEFAULT_MODEL, node=node, show_window=show_window, detection_hz=5.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
