"""고정 웹캠 목표와 정적 지도를 비교하는 계산이다."""

import math  # 지도 회전과 좌표 간 거리를 계산한다.


def map_cell(grid, x, y):
    """지도 안의 점이면 (열, 행), 지도 밖이거나 지도가 없으면 None이다."""
    if grid is None or grid.info.resolution <= 0 or not all(map(math.isfinite, (x, y))):
        return None  # 지도가 없거나 유효하지 않은 좌표는 사용하지 않는다.
    info = grid.info  # 지도 크기, 해상도와 원점을 읽는다.
    q = info.origin.orientation  # 원점의 회전을 반영한다.
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    dx, dy = x - info.origin.position.x, y - info.origin.position.y
    col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution)
    row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution)
    return (col, row) if 0 <= col < info.width and 0 <= row < info.height else None


def free_point(grid, x, y):
    """지도에서 빈 칸으로 확인된 점인지 확인한다."""
    cell = map_cell(grid, x, y)  # 지도 밖을 먼저 제외한다.
    return cell is not None and grid.data[cell[1] * grid.info.width + cell[0]] == 0


def nearby_free_goal(grid, goal, car, radius=1.0, min_car_distance=0.0):
    """원래 접근점 근처에서 빈 칸을 고르고 차를 바라보는 목표를 만든다."""
    if free_point(grid, *goal[:2]):
        return goal  # 기존 접근점이 빈 칸이면 그대로 사용한다.
    if grid is None or grid.info.resolution <= 0:
        return None  # 지도 없이는 빈 칸을 찾을 수 없다.
    info = grid.info  # 지도 회전과 원점으로 각 칸의 중심을 계산한다.
    q = info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    cosine, sine = math.cos(yaw), math.sin(yaw)
    dx, dy = goal[0] - info.origin.position.x, goal[1] - info.origin.position.y
    cx = math.floor((cosine * dx + sine * dy) / info.resolution)
    cy = math.floor((-sine * dx + cosine * dy) / info.resolution)
    cells = math.ceil(radius / info.resolution)  # 접근점 주변의 제한된 범위만 살핀다.
    best = None  # 원래 접근점에서 가장 가까운 빈 칸을 기억한다.
    for row in range(max(0, cy - cells), min(info.height, cy + cells + 1)):
        for col in range(max(0, cx - cells), min(info.width, cx + cells + 1)):
            if grid.data[row * info.width + col] != 0:
                continue  # 벽과 미확인 칸은 로봇 목표로 선택하지 않는다.
            lx, ly = (col + 0.5) * info.resolution, (row + 0.5) * info.resolution
            x = info.origin.position.x + cosine * lx - sine * ly
            y = info.origin.position.y + sine * lx + cosine * ly
            if math.hypot(x - car[0], y - car[1]) < min_car_distance:
                continue  # 대체 목표가 정차 거리보다 차에 더 가까워지지 않게 한다.
            distance = math.hypot(x - goal[0], y - goal[1])
            if distance <= radius and (best is None or distance < best[0]):
                best = (distance, x, y)  # 더 가까운 빈 칸을 발견했다.
    if best is None:
        return None  # 주변에 빈 칸이 없으면 Nav2 목표를 만들지 않는다.
    _, x, y = best
    return x, y, math.degrees(math.atan2(car[1] - y, car[0] - x))  # RC카를 바라본다.
