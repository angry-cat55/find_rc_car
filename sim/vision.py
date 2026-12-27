"""Gazebo RGB-D 영상에서 가상 RC카를 찾고 지도 좌표로 변환한다."""
import math  # 렌즈 각도와 지도 좌표를 계산한다.

import numpy as np  # RGB와 깊이 영상을 배열로 읽는다.
import cv2  # 시뮬레이션 차량의 파란색 영역을 찾는다.
from PIL import Image, ImageDraw, ImageFont  # 탐지 결과를 카메라 화면에 표시한다.

from maze import CAM, RC  # 고정 카메라의 설치 위치와 방향을 계산한다.

FIXED_X, FIXED_Y = CAM[0] + .04, CAM[1] + .09  # Gazebo 월드의 렌즈 위치다.
FIXED_YAW = math.atan2(RC[1] - CAM[1], RC[0] - CAM[0])
FIXED_PITCH = math.atan2(.865, math.hypot(RC[0] - CAM[0] - .04, RC[1] - CAM[1] - .09))
FONT = ImageFont.truetype('DejaVuSans.ttf', 12)  # 작게 보이지 않도록 글자 크기를 정한다.


def label_box(draw, text, x, y, width, color):
    """영상 밖으로 나가지 않는 검은 배경의 글자를 그린다."""
    left, top, right, bottom = draw.textbbox((0, 0), text, font=FONT)
    text_width, text_height = right-left, bottom-top
    x = max(0, min(int(x), width-text_width-4))
    y = max(0, int(y))
    draw.rectangle((x, y, x+text_width+4, y+text_height+4), fill='black')
    draw.text((x+2, y-top+2), text, fill=color, font=FONT)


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
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    radius = max(1, min(x2 - x1, y2 - y1) // 10)
    region = depth[max(0, cy-radius):min(depth.shape[0], cy+radius+1),
                   max(0, cx-radius):min(depth.shape[1], cx+radius+1)]
    values = region[np.isfinite(region) & (region > .03)]  # 무한대와 잘못된 거리값은 버린다.
    return float(np.median(values)) if values.size else None


class Vision:
    def observe(self, key, rgb_msg, depth_msg, bot):
        """파란 가상 RC카의 탐지 상자와 깊이로 지도 위치를 구한다."""
        w, h = rgb_msg.width, rgb_msg.height  # 영상의 가로와 세로 크기다.
        rgb = np.frombuffer(rgb_msg.data, dtype=np.uint8).reshape(h, w, 3)
        depth = np.frombuffer(depth_msg.data, dtype=np.float32).reshape(h, w)
        image = Image.fromarray(rgb.copy())  # 원본 영상에 영향을 주지 않는다.
        draw = ImageDraw.Draw(image)  # 화면에 탐지 결과를 그린다.
        mask = ((rgb[:, :, 2] > 170) & (rgb[:, :, 0] < 100) & (rgb[:, :, 1] < 150)).astype(np.uint8)
        count, _, stats, _ = cv2.connectedComponentsWithStats(mask, 8)  # 이어진 파란 부분을 찾는다.
        if count <= 1:
            return image, None  # 카메라에 차가 보이지 않으면 미탐지다.
        index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))  # 가장 큰 영역을 고른다.
        x, y, bw, bh, area = stats[index]  # 탐지 상자와 파란 픽셀 수다.
        if area < 15:
            return image, None  # 너무 작은 노이즈는 무시한다.
        box = (int(x), int(y), int(x+bw), int(y+bh))  # 파란 차체의 사각형이다.
        distance = depth_median(depth, box)  # 차체 가운데 거리의 중앙값을 사용한다.
        draw.rectangle(box, outline='lime', width=2)  # 탐지된 RC카 위치를 보여준다.
        text = 'rc_car conf N/A ' + (f'{distance:.2f}m' if distance else 'no depth')
        label_box(draw, text, x, y-18, w, 'lime')  # 색상 탐지는 모델 confidence가 없다.
        if distance is None:
            return image, None  # 거리를 모르면 이동 위치를 만들지 않는다.
        if key == 'front':
            bx, by, yaw = bot  # 촬영 시각의 터틀봇 지도 자세다.
            pose = (bx + .165 * math.cos(yaw), by + .165 * math.sin(yaw), yaw)
            pitch, fov = .22, 1.40  # 전방 카메라의 설치 각도와 시야각이다.
        else:
            pose, pitch, fov = (FIXED_X, FIXED_Y, FIXED_YAW), FIXED_PITCH, .85
        xy = project(x+bw/2, y+bh/2, distance, w, h, fov, pose, pitch)
        return image, (None, xy, distance)  # 추정 좌표를 주고 신뢰도는 비워 둔다.
