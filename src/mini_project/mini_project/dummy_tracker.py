"""카메라에서 확인한 더미 위치를 바로 등록하고 마지막 위치를 잠시 기억한다."""

import math  # 더미 사이의 거리와 로봇의 방향을 계산한다.


MERGE_DISTANCE = 0.30  # 서로 다른 영상에서 같은 더미로 볼 최대 위치 차이(m)
DUPLICATE_IOU = 0.60  # 같은 화면에서는 두 상자의 합집합 중 60% 이상이 겹쳐야 한다.


def box_iou(a, b):
    """두 탐지 상자의 전체 영역에서 겹치는 부분의 비율을 구한다."""
    x1, y1, x2, y2 = a
    u1, v1, u2, v2 = b
    width = max(0, min(x2, u2) - max(x1, u1))  # 겹친 가로 길이
    height = max(0, min(y2, v2) - max(y1, v1))  # 겹친 세로 길이
    overlap = width * height
    union = (x2 - x1) * (y2 - y1) + (u2 - u1) * (v2 - v1) - overlap
    return overlap / union if union > 0 else 0.0


def filter_duplicate_dummies(objects, dummy_class):
    """한 화면에서 상자와 깊이가 모두 비슷하면 더 가까운 더미 하나만 남긴다."""
    kept, candidates = [], []
    for item in objects:
        depth = item['distance']
        if item['name'] == dummy_class and depth is not None and math.isfinite(depth) and depth > 0:
            candidates.append(item)
        else:
            kept.append(item)  # RC카 및 거리 확인 실패 시 정지에 필요한 검출은 그대로 둔다.
    distinct = []
    for item in sorted(candidates, key=lambda obj: obj['distance']):
        if any(item['distance'] - other['distance'] <= MERGE_DISTANCE + 1e-9
               and box_iou(item['box'], other['box']) >= DUPLICATE_IOU for other in distinct):
            continue  # 나란히 있는 별개 상자는 깊이가 비슷해도 이 조건에 걸리지 않는다.
        distinct.append(item)
    return kept + distinct


class DummyTracker:
    """한 번 본 더미도 바로 사용한다. 시야에서 잠깐 사라져도 마지막 위치를 유지한다."""

    def __init__(self, ttl_sec=10.0, max_distance=2.0):
        self.ttl_sec = ttl_sec  # 기존 회피 중 기억 시간을 유지한다.
        self.max_distance = max_distance  # 전방 카메라에서 사용할 최대 거리(m)
        self.records = []  # odom 기준 (x, y, 마지막으로 본 시각)을 저장한다.

    def update(self, now, robot_pose, observed):
        rx, ry, _ = robot_pose  # 로봇 중심에서 더미까지의 거리를 계산한다.
        # 바로 앞에서 가려진 더미는 시간이 지나도 지우지 않는다. 멀어진 뒤에만 기록을 만료한다.
        self.records = [
            r for r in self.records
            if now - r[2] <= self.ttl_sec or math.hypot(r[0] - rx, r[1] - ry) <= self.max_distance
        ]
        current = [(x, y) for x, y in observed
                   if math.isfinite(x) and math.isfinite(y)
                   and math.hypot(x - rx, y - ry) <= self.max_distance]  # 유효한 좌표만 남긴다.

        # 기존 기록과 이번 관측 중 거리가 가장 가까운 쌍부터 하나씩 연결한다.
        pairs = []
        for i, (x, y) in enumerate(current):
            for j, (old_x, old_y, _) in enumerate(self.records):
                gap = math.hypot(x - old_x, y - old_y)
                if gap <= MERGE_DISTANCE + 1e-9:  # 정확히 30cm일 때의 소수점 오차를 허용한다.
                    pairs.append((gap, i, j))

        matched, used = set(), set()
        for _, i, j in sorted(pairs):
            if i in matched or j in used:
                continue  # 하나의 관측으로 여러 더미를 지우지 않는다.
            x, y = current[i]
            old_x, old_y, _ = self.records[j]
            current[i] = (0.6 * old_x + 0.4 * x, 0.6 * old_y + 0.4 * y)  # 깊이 흔들림을 줄인다.
            matched.add(i)
            used.add(j)

        self.records = [r for j, r in enumerate(self.records) if j not in used]  # 가려진 더미는 유지한다.
        self.records.extend((x, y, now) for x, y in current)  # 갱신한 위치와 처음 본 위치를 함께 저장한다.
        return [(x, y) for x, y, _ in self.records]  # Nav2와 RViz에서 같은 위치를 쓴다.


# 카메라가 추정한 더미 중심에 위치 오차 여유를 더해 반경 18cm를 장애물로 등록한다.
DUMMY_RADIUS = 0.18
POINT_STEP = 0.03  # 6cm 지도 셀의 절반 간격으로 내부까지 채운다.


def build_costmap_points(robot_pose, active_dummies, dummy_radius=DUMMY_RADIUS, clear_range=2.5, max_mark_range=2.15):
    """Nav2 ObstacleLayer가 이전 잔상을 지우고 현재 더미만 칠하도록 base_link 점군을 만든다."""
    rx, ry, ryaw = robot_pose  # 기준 좌표계에서 로봇의 현재 위치와 방향
    cos_yaw = math.cos(ryaw)  # 회전 변환에 쓸 코사인 값
    sin_yaw = math.sin(ryaw)  # 회전 변환에 쓸 사인 값
    points = []  # (x, y, z) 3차원 점들을 담을 목록

    for deg in range(0, 360, 1):  # 로봇 주변 360도 전 방향에 공간 비움(raytrace)용 먼 점을 두른다.
        rad = math.radians(deg)  # 각도를 라디안으로 변환한다.
        # clear_range(2.5m)는 obstacle_max_range(2.2m)보다 멀어서 장애물로 찍히지 않고 이전 잔상만 깨끗이 지운다.
        points.append((clear_range * math.cos(rad), clear_range * math.sin(rad), 0.15))

    steps = max(1, math.ceil(dummy_radius / POINT_STEP))  # 반경 안에 들어갈 점 간격 수
    for dx, dy in active_dummies:  # 현재 살아 있는 확정 더미들을 로봇 기준 좌표(base_link)로 바꾼다.
        rel_x = dx - rx  # 기준 좌표계에서의 가로 차이
        rel_y = dy - ry  # 기준 좌표계에서의 세로 차이
        bx = cos_yaw * rel_x + sin_yaw * rel_y  # 로봇 앞쪽(+X) 방향 거리로 회전 변환
        by = -sin_yaw * rel_x + cos_yaw * rel_y  # 로봇 왼쪽(+Y) 방향 거리로 회전 변환
        if math.hypot(bx, by) > max_mark_range:  # 로컬 코스트맵 표시 범위 밖이면 생략한다.
            continue  # 가까이 왔을 때만 코스트맵에 찍는다.
        # 점 사이가 벌어지지 않도록 원 둘레와 안쪽을 모두 채워 충돌 감시에도 보낸다.
        for i in range(-steps, steps + 1):
            for j in range(-steps, steps + 1):
                if i * i + j * j <= steps * steps:
                    points.append((bx + i * dummy_radius / steps, by + j * dummy_radius / steps, 0.15))

    return points  # 완성된 base_link 기준 3차원 점 목록을 돌려준다.
