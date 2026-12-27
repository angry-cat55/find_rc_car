"""Gazebo RGB-D 영상에서 가상 RC카와 검은 dummy 블록을 찾고 지도 좌표로 변환한다."""
import math  # 렌즈 각도와 지도 좌표를 계산한다.

import numpy as np  # RGB와 깊이 영상을 배열로 읽는다.
import cv2  # 시뮬레이션 차량의 파란색과 dummy의 검은색 영역을 찾는다.
from PIL import Image, ImageDraw, ImageFont  # 탐지 결과를 카메라 화면에 표시한다.

from maze import CAM, RC  # 고정 카메라의 설치 위치와 방향을 계산한다.

FIXED_X, FIXED_Y = CAM[0] + .04, CAM[1] + .09  # Gazebo 월드의 렌즈 위치다.
FIXED_YAW = math.atan2(RC[1] - CAM[1], RC[0] - CAM[0])  # 고정 카메라가 바라보는 수평 각도
FIXED_PITCH = math.atan2(.865, math.hypot(RC[0] - CAM[0] - .04, RC[1] - CAM[1] - .09))  # 아래로 숙인 각도
FONT = ImageFont.truetype('DejaVuSans.ttf', 12)  # 작게 보이지 않도록 글자 크기를 정한다.


def label_box(draw, text, x, y, width, color):
    """영상 밖으로 나가지 않는 검은 배경의 글자를 그린다."""
    left, top, right, bottom = draw.textbbox((0, 0), text, font=FONT)  # 글자가 차지할 크기 측정
    text_width, text_height = right-left, bottom-top  # 가로·세로 픽셀 길이 계산
    x = max(0, min(int(x), width-text_width-4))  # 화면 좌우 밖으로 잘리지 않게 보정
    y = max(0, int(y))  # 화면 위쪽 밖으로 나가지 않게 보정
    draw.rectangle((x, y, x+text_width+4, y+text_height+4), fill='black')  # 글자 뒤 검은 배경 상자
    draw.text((x+2, y-top+2), text, fill=color, font=FONT)  # 지정한 색으로 글자 출력


def project(u, v, depth, width, height, fov, pose, pitch):
    """픽셀과 깊이를 촬영 당시 카메라 자세로 지도 좌표에 옮긴다."""
    focal = width / (2 * math.tan(fov / 2))  # Gazebo 핀홀 카메라의 초점 거리다.
    left = -(u - width / 2) * depth / focal  # 이미지 오른쪽은 카메라 왼쪽의 반대다.
    up = -(v - height / 2) * depth / focal  # 이미지 아래쪽은 카메라 위쪽의 반대다.
    forward = math.cos(pitch) * depth + math.sin(pitch) * up  # 렌즈의 아래쪽 기울기를 적용한다.
    x, y, yaw = pose  # 렌즈의 지도 위치와 방향이다.
    return (float(x + math.cos(yaw) * forward - math.sin(yaw) * left),
            float(y + math.sin(yaw) * forward + math.cos(yaw) * left))


def depth_median(depth, box):
    """탐지 상자 가운데에서 유효한 깊이의 중앙값을 구한다."""
    x1, y1, x2, y2 = box  # RGB와 깊이는 같은 크기로 생성된다.
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2  # 상자 정중앙 픽셀
    radius = max(1, min(x2 - x1, y2 - y1) // 10)  # 중심 주변에서 샘플을 뽑을 반경
    region = depth[max(0, cy-radius):min(depth.shape[0], cy+radius+1),
                   max(0, cx-radius):min(depth.shape[1], cx+radius+1)]  # 중심 작은 영역 추출
    values = region[np.isfinite(region) & (region > .03)]  # 무한대와 잘못된 거리값은 버린다.
    return float(np.median(values)) if values.size else None  # 튀는 값을 줄이려고 중앙값을 쓴다.


def boxes_overlap(box_a, box_b, pad=8):
    """두 사각형이 여백(pad 픽셀) 안에서 서로 겹치는지 확인한다."""
    ax1, ay1, ax2, ay2 = box_a  # 첫 번째 상자 좌표
    bx1, by1, bx2, by2 = box_b  # 두 번째 상자 좌표
    return not (ax2 + pad < bx1 or bx2 + pad < ax1 or ay2 + pad < by1 or by2 + pad < ay1)


def camera_geometry(key, bot):
    """카메라 종류('front' 또는 'fixed')에 맞는 렌즈 자세, 기울기, 화각을 돌려준다."""
    if key == 'front':  # 터틀봇 전방 RGB-D 카메라인 경우
        bx, by, yaw = bot  # 촬영 시각의 터틀봇 지도 자세다.
        pose = (bx + .165 * math.cos(yaw), by + .165 * math.sin(yaw), yaw)  # 차체 앞 렌즈 위치
        return pose, .22, 1.40  # 전방 카메라 자세, 설치 각도, 수평 화각
    return (FIXED_X, FIXED_Y, FIXED_YAW), FIXED_PITCH, .85  # 고정 웹캠의 자세, 설치 각도, 수평 화각


def detect_dummies(rgb, depth, w, h, pose, pitch, fov, draw, car_box=None, car_distance=None):
    """검은색 dummy 블록들을 찾아 주황색 상자를 그리고 추정 지도 좌표 목록을 돌려준다."""
    # 조명 아래 검은 블록(.04 .04 .05)만 잡히고 회색 바닥·타이어·벽은 걸러지는 밝기 조건이다.
    dark_mask = ((rgb[:, :, 0] < 38) & (rgb[:, :, 1] < 38) & (rgb[:, :, 2] < 44)).astype(np.uint8)
    count, _, stats, _ = cv2.connectedComponentsWithStats(dark_mask, 8)  # 이어진 검은 영역들을 찾는다.
    dummies = []  # 카메라로 추정한 더미 지도 좌표 (x, y) 목록
    for idx in range(1, count):  # 배경(0번)을 제외한 모든 검은 덩어리를 검사한다.
        x, y, bw, bh, area = stats[idx]  # 영역의 위치, 가로·세로 폭, 픽셀 면적
        if area < 30 or bh > bw * 2.2:  # 너무 작은 점이나 세로로 긴 기둥 형태는 제외한다.
            continue
        box = (int(x), int(y), int(x + bw), int(y + bh))  # 더미 탐지 사각형
        distance = depth_median(depth, box)  # 더미 중심의 깊이(m) 측정
        # RC카 앞을 가로막은 더미는 깊이가 다르므로 살리고, 같은 깊이로 붙은 차체 그림자만 제외한다.
        if (car_box is not None and car_distance is not None and distance is not None
                and boxes_overlap(box, car_box, pad=4) and abs(distance - car_distance) < 0.18):
            continue
        draw.rectangle(box, outline='#ff8c00', width=2)  # 회피 대상인 더미는 주황색 상자로 표시한다.
        text = 'dummy conf N/A ' + (f'{distance:.2f}m' if distance else 'no depth')
        label_box(draw, text, x, y - 18, w, '#ffb347')  # 이름과 측정 거리(m)를 상자 위에 적는다.
        if distance is not None:  # 깊이가 유효할 때만 지도 좌표로 투영한다.
            dummies.append(project(x + bw / 2, y + bh / 2, distance, w, h, fov, pose, pitch))
    return dummies  # 이번 프레임에 보인 더미 좌표 목록 반환


class Vision:
    def __init__(self):
        self.last_dummies = {'front': [], 'fixed': []}  # 카메라별 최근 프레임의 더미 추정 좌표 목록

    def observe(self, key, rgb_msg, depth_msg, bot):
        """가상 RC카와 검은 dummy를 함께 탐지해 화면에 그리고 RC카 추정 위치를 돌려준다."""
        w, h = rgb_msg.width, rgb_msg.height  # 영상의 가로와 세로 크기다.
        rgb = np.frombuffer(rgb_msg.data, dtype=np.uint8).reshape(h, w, 3)  # RGB 픽셀 배열 변환
        depth = np.frombuffer(depth_msg.data, dtype=np.float32).reshape(h, w)  # 깊이(m) 배열 변환
        image = Image.fromarray(rgb.copy())  # 원본 영상에 영향을 주지 않는다.
        draw = ImageDraw.Draw(image)  # 화면에 탐지 결과를 그린다.
        pose, pitch, fov = camera_geometry(key, bot)  # 촬영 당시 카메라 자세와 화각 조회

        car_box = None  # 파란 RC카 상자(같은 깊이 그림자 제외용)
        car_distance = None  # 파란 RC카까지의 깊이(m)
        car_target = None  # 최종 반환할 RC카 관측 정보
        mask = ((rgb[:, :, 2] > 170) & (rgb[:, :, 0] < 100) & (rgb[:, :, 1] < 150)).astype(np.uint8)
        count, _, stats, _ = cv2.connectedComponentsWithStats(mask, 8)  # 이어진 파란 부분을 찾는다.
        if count > 1:  # 파란 물체 후보가 하나 이상 있을 때
            index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))  # 가장 큰 영역을 고른다.
            x, y, bw, bh, area = stats[index]  # 탐지 상자와 파란 픽셀 수다.
            if area >= 15:  # 너무 작은 노이즈는 무시한다.
                car_box = (int(x), int(y), int(x + bw), int(y + bh))  # 파란 차체의 사각형이다.
                car_distance = depth_median(depth, car_box)  # 차체 가운데 거리의 중앙값을 사용한다.
                draw.rectangle(car_box, outline='lime', width=2)  # 탐지된 RC카 위치를 보여준다.
                text = 'rc_car conf N/A ' + (f'{car_distance:.2f}m' if car_distance else 'no depth')
                label_box(draw, text, x, y - 18, w, 'lime')  # 색상 탐지는 모델 confidence가 없다.
                if car_distance is not None:  # 거리가 유효하면 지도 좌표를 계산한다.
                    xy = project(x + bw / 2, y + bh / 2, car_distance, w, h, fov, pose, pitch)
                    car_target = (None, xy, car_distance)  # 추정 좌표를 주고 신뢰도는 비워 둔다.

        # 같은 영상에서 검은색 dummy 블록도 함께 탐지해 화면에 그리고 카메라별로 기록한다.
        self.last_dummies[key] = detect_dummies(rgb, depth, w, h, pose, pitch, fov, draw, car_box, car_distance)
        return image, car_target  # 기존 호출부와 호환되도록 (그려진 이미지, RC카 목표)를 돌려준다.
