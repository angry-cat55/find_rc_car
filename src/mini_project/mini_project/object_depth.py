"""카메라 영상에서 물체를 찾고, 물체까지의 거리를 화면에 보여준다.

RC카를 찾으면 RC카의 방향과 거리를 follow_car 노드에 알려준다.
이 노드는 로봇을 움직이지 않는다.
"""

from collections import deque  # 최근 영상을 정해진 개수만큼 담는 통
from pathlib import Path  # 파일 위치를 다루는 도구
import time  # 시간을 재는 도구

from ament_index_python.packages import get_package_share_path

import cv2  # 영상에 그림을 그리고 창을 띄우는 도구
from cv_bridge import CvBridge, CvBridgeError  # ROS 영상을 OpenCV 영상으로 바꾸는 도구
from geometry_msgs.msg import PointStamped  # 숫자 세 개(x, y, z)와 시간을 담는 메시지
import numpy as np  # 숫자를 한꺼번에 계산하는 도구
import rclpy  # ROS 2를 파이썬에서 쓰는 도구
from rclpy.executors import ExternalShutdownException  # 밖에서 ROS를 껐다는 신호
from rclpy.node import Node  # ROS 노드의 기본 틀
from rclpy.qos import qos_profile_sensor_data  # 카메라 영상에 맞는 통신 설정
from sensor_msgs.msg import CameraInfo, CompressedImage  # 카메라 보정값과 압축 영상
from ultralytics import YOLO  # 물체를 찾는 인공지능


class ObjectDepth(Node):
    def __init__(self):
        super().__init__('object_depth')  # 노드 이름

        # ---------- 바꿀 수 있는 설정 ----------
        default_model = str(get_package_share_path('mini_project') / 'models/best.pt')
        model_path = self.declare_parameter('model_path', default_model).value
        # 로봇 카메라의 영상을 바로 받는다.
        rgb_topic = self.declare_parameter(
            'rgb_topic', '/robot6/oakd/rgb/image_raw/compressed').value
        depth_topic = self.declare_parameter(
            'depth_topic', '/robot6/oakd/stereo/image_raw/compressedDepth').value
        info_topic = self.declare_parameter(
            'camera_info_topic', '/robot6/oakd/rgb/camera_info').value
        # 0.5는 50% 이상 확실한 물체만 찾는다는 뜻이다.
        self.confidence = self.declare_parameter('confidence', 0.5).value
        # 컬러 영상과 거리 영상을 찍은 시간이 이만큼(초)까지 달라도 짝으로 본다.
        self.max_delay = self.declare_parameter('max_time_difference', 0.1).value
        self.show_window = self.declare_parameter('show_window', True).value  # 창을 띄울지 여부
        self.target_class = self.declare_parameter('target_class', 'rc_car').value  # 따라갈 물체
        # 거리 영상을 이 시간(초)까지 기다린다. 이보다 오래된 영상으로는 로봇을 움직이지 않는다.
        self.max_target_age = self.declare_parameter('max_target_age', 0.5).value

        # ---------- 설정이 올바른지 확인 ----------
        model_path = Path(model_path).expanduser()
        if not model_path.is_file():
            raise FileNotFoundError(f'모델 파일이 없습니다: {model_path}')
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError('confidence는 0부터 1 사이여야 합니다.')
        if min(self.max_delay, self.max_target_age) <= 0.0:
            raise ValueError('시간 설정은 0보다 커야 합니다.')

        # ---------- 준비 ----------
        self.model = YOLO(str(model_path), task='detect')  # 학습한 모델 불러오기
        if self.target_class not in self.model.names.values():
            raise ValueError(f'모델에 {self.target_class}가 없습니다: {self.model.names}')
        self.bridge = CvBridge()
        self.camera_info = None  # RGB 영상의 픽셀을 실제 거리 좌표로 바꾸는 데 쓴다.
        self.rgb_frames = deque(maxlen=60)  # 컬러 영상을 최대 60장 보관
        self.depth_frames = deque(maxlen=120)  # 거리 영상을 최대 120장 보관

        # ---------- 받을 것 ----------
        self.rgb_sub = self.create_subscription(
            CompressedImage, rgb_topic, self.receive_rgb, qos_profile_sensor_data)
        self.depth_sub = self.create_subscription(
            CompressedImage, depth_topic, self.receive_depth, qos_profile_sensor_data)
        self.info_sub = self.create_subscription(
            CameraInfo, info_topic, self.receive_camera_info, qos_profile_sensor_data)

        # ---------- 보낼 것 ----------
        # 네모와 거리를 그린 영상
        self.result_pub = self.create_publisher(
            CompressedImage, '/object_depth/image/compressed', 10)
        # RC카의 위치. 오래된 값은 필요 없으므로 가장 새로운 1개만 보관한다.
        self.target_pub = self.create_publisher(PointStamped, '/object_depth/target', 1)
        self.target_3d_pub = self.create_publisher(PointStamped, 'object_depth/target_3d', 1)

        self.get_logger().info(f'모델: {model_path}')
        self.get_logger().info(f'컬러 영상: {rgb_topic}')
        self.get_logger().info(f'거리 영상: {depth_topic}')

    def receive_rgb(self, msg):
        """컬러 영상이 오면 받은 시간과 함께 보관한다."""
        self.rgb_frames.append((msg, time.monotonic()))

    def receive_depth(self, msg):
        """거리 영상이 오면 보관한다."""
        self.depth_frames.append(msg)

    def receive_camera_info(self, msg):
        self.camera_info = msg  # 가장 최근의 RGB 카메라 보정값을 기억한다.

    @staticmethod
    def get_time(msg):
        """영상을 찍은 시간을 초 단위로 돌려준다."""
        return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

    def find_depth(self, rgb_msg):
        """컬러 영상과 가장 비슷한 시간에 찍은 거리 영상을 찾는다. 없으면 None을 돌려준다."""
        rgb_time = self.get_time(rgb_msg)
        best_msg = None
        best_gap = self.max_delay  # 시간 차이가 이보다 크면 짝이 아니다.
        for depth_msg in self.depth_frames:
            gap = abs(self.get_time(depth_msg) - rgb_time)
            if gap <= best_gap:
                best_msg = depth_msg
                best_gap = gap
        return best_msg

    def choose_frames(self):
        """처리할 (컬러 영상, 거리 영상, 컬러 영상을 받은 시간)을 고른다."""
        # 로봇이 옛날 위치로 가지 않도록 가장 새로운 영상부터 살펴본다.
        for rgb_msg, received_at in reversed(self.rgb_frames):
            depth_msg = self.find_depth(rgb_msg)
            if depth_msg is not None:
                # 고른 영상과 그보다 오래된 영상은 통에서 뺀다.
                while self.rgb_frames and self.rgb_frames[0][1] <= received_at:
                    self.rgb_frames.popleft()
                return rgb_msg, depth_msg, received_at

        # 오래 기다려도 짝이 없으면 가장 새로운 컬러 영상만 보여주고 통을 비운다.
        if self.rgb_frames:
            oldest_time = self.rgb_frames[0][1]
            if time.monotonic() - oldest_time >= self.max_target_age:
                rgb_msg, received_at = self.rgb_frames[-1]
                self.rgb_frames.clear()
                return rgb_msg, None, received_at
        return None  # 아직 기다리는 중

    def read_depth(self, depth_msg):
        """압축된 거리 영상을 풀어서 (거리 영상, 화면에 쓸 상태)를 돌려준다."""
        if depth_msg is None:
            return None, 'Depth: waiting'
        if depth_msg.format != '16UC1; compressedDepth png':
            self.get_logger().warning(f'쓸 수 없는 거리 영상 형식: {depth_msg.format}')
            return None, 'Depth: unsupported format'

        # 앞의 12바이트는 설명 정보이고, 그 뒤가 진짜 영상이다.
        png_data = np.frombuffer(bytes(depth_msg.data)[12:], dtype=np.uint8)
        try:
            depth = cv2.imdecode(png_data, cv2.IMREAD_UNCHANGED)
        except cv2.error:
            depth = None
        if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
            self.get_logger().error('거리 영상을 읽지 못했습니다.')
            return None, 'Depth: conversion failed'
        return depth, 'Depth: OK'

    def process_latest(self):
        """영상 고르기 → 물체 찾기 → 위치 보내기 → 화면에 보여주기 순서로 처리한다."""
        frames = self.choose_frames()
        if frames is None:
            return
        rgb_msg, depth_msg, received_at = frames

        # 1. 컬러 영상과 거리 영상의 압축을 푼다.
        try:
            image = self.bridge.compressed_imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        except (CvBridgeError, ValueError, cv2.error) as exc:
            self.get_logger().error(f'컬러 영상을 읽지 못했습니다: {exc}')
            return
        depth, status = self.read_depth(depth_msg)
        # 두 영상의 크기가 다르면 같은 위치를 비교할 수 없다.
        if depth is not None and image.shape[:2] != depth.shape:
            depth = None
            status = 'Depth: image size mismatch'

        # 2. 물체를 찾는다.
        objects = self.find_objects(image, depth)

        # 3. 오래된 영상이 아니면 RC카의 위치를 보낸다.
        if time.monotonic() - received_at <= self.max_target_age:
            point = self.send_target(objects, image.shape[:2], rgb_msg.header)
            if point is None:
                point = PointStamped(header=rgb_msg.header)  # 깊이 0은 이 영상에서 차 위치를 잃었다는 뜻이다.
            self.target_3d_pub.publish(point)  # 차를 놓친 경우에도 바로 추적 노드에 알린다.

        # 4. 결과를 그려서 보여준다.
        self.draw_objects(image, objects, status)
        self.show_result(image, rgb_msg.header)

    def find_objects(self, image, depth):
        """영상에서 물체를 모두 찾아 이름, 확실한 정도, 네모, 거리를 목록으로 돌려준다."""
        result = self.model.predict(image, conf=self.confidence, verbose=False)[0]
        self.get_logger().info(f'YOLO 실행 장치: {self.model.predictor.device}', once=True)
        objects = []
        for box in result.boxes:
            # 네모의 왼쪽 위(x1, y1)와 오른쪽 아래(x2, y2)
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
            distance = None  # None은 거리를 모른다는 뜻이다.
            if depth is not None:
                distance = self.measure_depth(depth, x1, y1, x2, y2)
            objects.append({
                'name': result.names[int(box.cls[0])],
                'confidence': float(box.conf[0]),
                'box': (x1, y1, x2, y2),
                'distance': distance,
            })
        return objects

    def send_target(self, objects, image_shape, header):
        """기존 추적용 방향·거리와 Nav2용 카메라 3D 좌표를 각각 보낸다."""
        cars = [item for item in objects if item['name'] == self.target_class]
        if not cars:
            return
        # RC카가 여러 대면 가장 확실한 한 대를 고른다.
        car = max(cars, key=lambda item: item['confidence'])
        # 거리를 모르면 보내지 않는다. 그러면 로봇이 멈춘다.
        if car['distance'] is None:
            return

        x1, y1, x2, y2 = car['box']
        car_center = (x1 + x2) / 2
        half_width = image_shape[1] / 2
        msg = PointStamped()
        msg.header = header
        # 방향: -1은 화면 왼쪽 끝, 0은 가운데, 1은 오른쪽 끝
        msg.point.x = (car_center - half_width) / half_width
        msg.point.z = car['distance']  # 카메라에서 RC카까지의 거리(m)
        self.target_pub.publish(msg)

        # RGB와 정렬된 깊이 영상으로 구한 거리를 RGB 카메라 보정값과 함께 쓴다.
        info = self.camera_info
        if (info is None or not header.frame_id or info.header.frame_id != header.frame_id
                or (info.height, info.width) != image_shape):
            self.get_logger().warning('RGB 영상과 맞는 CameraInfo를 기다리는 중입니다.',
                                      throttle_duration_sec=5.0)
            return
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if not all(np.isfinite((fx, fy, cx, cy))) or min(fx, fy) <= 0:
            self.get_logger().warning('카메라 보정값이 유효하지 않습니다.', throttle_duration_sec=5.0)
            return
        point = PointStamped()
        point.header = header  # 영상을 찍은 시각과 카메라 좌표계 이름을 함께 보낸다.
        point.point.z = car['distance']  # 카메라 앞 방향 거리(m)
        point.point.x = (car_center - cx) * point.point.z / fx  # 카메라 오른쪽 방향
        point.point.y = ((y1 + y2) / 2 - cy) * point.point.z / fy  # 카메라 아래 방향
        return point  # 이번 영상의 RC카 위치를 돌려준다.

    @staticmethod
    def draw_objects(image, objects, status):
        """물체의 네모, 이름, 확실한 정도, 거리를 영상에 그린다."""
        # OpenCV 글자는 한글을 쓸 수 없어서 화면 글자만 영어로 쓴다.
        font = cv2.FONT_HERSHEY_SIMPLEX
        green = (0, 255, 0)
        yellow = (0, 255, 255)

        for item in objects:
            x1, y1, x2, y2 = item['box']
            distance = item['distance']
            distance_text = 'no depth' if distance is None else f'{distance:.2f}m'
            text = f"{item['name']} {item['confidence']:.2f} {distance_text}"
            cv2.rectangle(image, (x1, y1), (x2 - 1, y2 - 1), green, 2)
            cv2.putText(image, text, (x1, max(20, y1 - 8)), font, 0.55, green, 2)
        cv2.putText(image, status, (10, 25), font, 0.6, yellow, 2)

    def show_result(self, image, header):
        """결과 영상을 압축해서 보내고, 창에도 보여준다."""
        if self.show_window:
            cv2.imshow('Object depth - Q: quit', image)
        if self.result_pub.get_subscription_count() == 0:
            return  # 영상을 받아보는 노드가 없으면 JPEG 압축 시간을 아낀다.
        msg = self.bridge.cv2_to_compressed_imgmsg(image, dst_format='jpg')
        msg.format = 'bgr8; jpeg compressed bgr8'
        msg.header = header  # 원래 영상을 찍은 시간을 그대로 쓴다.
        self.result_pub.publish(msg)

    @staticmethod
    def measure_depth(depth, x1, y1, x2, y2):
        """물체 가운데 부분의 거리를 m로 돌려준다. 거리를 모르면 None을 돌려준다."""
        center_x = (x1 + x2) // 2
        center_y = (y1 + y2) // 2
        radius = max(1, min(x2 - x1, y2 - y1) // 10)  # 가운데에서 살펴볼 크기
        region = depth[max(y1, center_y - radius):min(y2, center_y + radius + 1),
                       max(x1, center_x - radius):min(x2, center_x + radius + 1)]

        valid_depths = region[region > 0]  # 0은 거리를 재지 못했다는 뜻이다.
        if valid_depths.size == 0:
            return None
        # 튀는 값의 영향을 줄이려고 크기순으로 가운데 값을 쓴다. mm를 m로 바꾼다.
        return float(np.median(valid_depths)) * 0.001


def main(args=None):
    rclpy.init(args=args)  # ROS 시작
    node = None
    try:
        node = ObjectDepth()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)  # 새 영상 받기
            # 물체를 찾는 동안 밀린 영상도 모두 받아서 가장 새로운 영상을 쓴다.
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.0)
            node.process_latest()  # 물체를 찾고 결과 보여주기
            if node.show_window and cv2.waitKey(1) & 0xff in (ord('q'), 27):
                break  # 창에서 Q나 Esc를 누르면 끝낸다.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C를 누르면 끝낸다.
    finally:
        cv2.destroyAllWindows()  # 창 닫기
        if node is not None:
            node.destroy_node()  # 노드 정리
        rclpy.try_shutdown()  # ROS 끝내기
