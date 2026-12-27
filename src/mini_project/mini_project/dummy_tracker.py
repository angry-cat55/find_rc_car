"""전방 카메라로 본 더미 블록을 짧은 시간 동안 기억하고 이동·소멸을 관리한다."""

import math  # 거리와 각도를 계산하는 기본 수학 도구


def angle_diff(target_angle, base_angle):
    """두 각도의 차이를 -pi부터 +pi 사이의 라디안 값으로 돌려준다."""
    return math.remainder(target_angle - base_angle, math.tau)  # 한 바퀴 넘게 차이 나지 않게 맞춘다.


class DummyRecord:
    """기억 중인 더미 블록 한 개의 위치와 관측 이력을 담는 그릇이다."""

    def __init__(self, x, y, now):
        self.x = float(x)  # 기준 좌표계(odom 또는 지도)에서의 가로 위치(m)
        self.y = float(y)  # 기준 좌표계에서의 세로 위치(m)
        self.hits = 1  # 연속으로 몇 번 관측됐는지 세는 숫자
        self.last_seen = float(now)  # 마지막으로 카메라에 포착된 시각(초)
        self.missing_since = None  # 카메라 시야 안에 있는데 안 보이기 시작한 시각(초)


class DummyTracker:
    """노이즈를 걸러내고 옮겨진 더미를 지우는 단기 기억 관리자다."""

    def __init__(
        self,
        min_distance=0.25,  # OAK-D 최소 깊이 측정 한계(사각지대) 밖부터 인정한다.
        max_distance=2.00,  # 깊이 오차가 작고 3x3m 로컬 코스트맵 안에 들어오는 거리만 쓴다.
        merge_radius=0.30,  # 더미 크기와 깊이 흔들림을 합친 반경 안이면 같은 더미로 묶는다.
        car_ignore_radius=0.30,  # 따라가야 할 RC카와 겹친 오탐 박스는 장애물에서 뺀다.
        confirm_hits=2,  # 1프레임 그림자 오탐을 막으려고 최소 2번 잡혀야 확정한다.
        tentative_timeout=1.0,  # 아직 확정 전인 후보가 1초 넘게 다시 안 잡히면 버린다.
        ttl_sec=10.0,  # 회피 중 시야 밖으로 나가도 로봇이 옆을 다 지나갈 10초 동안 기억한다.
        inner_fov_half=0.47,  # 화면 가장자리 잘림을 뺀 정면 안전 화각(약 좌우 27도)이다.
        clear_min_dist=0.35,  # 너무 가까워 카메라 아래로 잘리는 구간은 삭제 판정에서 뺀다.
        clear_max_dist=1.85,  # 멀어서 탐지가 깜빡이는 구간도 삭제 판정에서 뺀다.
        clear_missing_sec=0.9,  # 정면 시야 안에서 0.9초 내내 안 보이면 치워진 것으로 본다.
    ):
        self.min_distance = float(min_distance)  # 최소 유효 거리 저장
        self.max_distance = float(max_distance)  # 최대 유효 거리 저장
        self.merge_radius = float(merge_radius)  # 같은 더미로 합칠 반경 저장
        self.car_ignore_radius = float(car_ignore_radius)  # RC카 주변 제외 반경 저장
        self.confirm_hits = int(confirm_hits)  # 장애물 확정 최소 관측 횟수 저장
        self.tentative_timeout = float(tentative_timeout)  # 미확정 후보 유지 시간 저장
        self.ttl_sec = float(ttl_sec)  # 확정된 더미의 최대 수명(TTL) 저장
        self.inner_fov_half = float(inner_fov_half)  # 시야 내 소멸 검사용 반화각 저장
        self.clear_min_dist = float(clear_min_dist)  # 시야 내 소멸 검사용 최소 거리 저장
        self.clear_max_dist = float(clear_max_dist)  # 시야 내 소멸 검사용 최대 거리 저장
        self.clear_missing_sec = float(clear_missing_sec)  # 시야 내 미탐지 삭제 대기 시간 저장
        self.records = []  # 현재 기억하고 있는 DummyRecord 목록

    def prune(self, now):
        """수명이 다 끝난 더미와 오래된 미확정 후보를 목록에서 지운다."""
        now = float(now)  # 현재 시각을 실수로 맞춘다.
        kept = []  # 살아남을 기록만 담을 새 목록
        for rec in self.records:  # 기억 중인 모든 더미를 하나씩 확인한다.
            age = now - rec.last_seen  # 마지막으로 본 뒤 흐른 시간(초)을 계산한다.
            limit = self.ttl_sec if rec.hits >= self.confirm_hits else self.tentative_timeout  # 확정 여부에 따라 수명을 다르게 둔다.
            if age <= limit:  # 아직 수명이 남아 있으면 유지한다.
                kept.append(rec)  # 살아남은 목록에 넣는다.
        self.records = kept  # 정리된 목록으로 교체한다.

    def update(self, now, robot_pose, observed_dummies, car_xy=None):
        """새 카메라 프레임의 더미 좌표들로 기억 목록을 갱신하고 확정 좌표를 돌려준다."""
        now = float(now)  # 현재 시각(초)
        rx, ry, ryaw = robot_pose  # 촬영 시각 로봇의 위치(x, y)와 바라보는 각도(rad)
        self.prune(now)  # 먼저 시간 만료된 옛 기록부터 정리한다.

        matched_records = set()  # 이번 프레임에서 실제로 다시 관측된 기존 더미 표시용 집합
        for dx, dy in observed_dummies:  # 이번에 탐지된 각 더미 좌표를 하나씩 살핀다.
            if not (math.isfinite(dx) and math.isfinite(dy)):  # 숫자가 깨진 좌표는 건너뛴다.
                continue  # 다음 관측으로 넘어간다.
            dist = math.hypot(dx - rx, dy - ry)  # 로봇에서 더미까지의 수평 거리를 잰다.
            if not (self.min_distance <= dist <= self.max_distance):  # 신뢰 구간 밖 거리는 무시한다.
                continue  # 너무 가깝거나 먼 노이즈는 버린다.
            if car_xy is not None and math.hypot(dx - car_xy[0], dy - car_xy[1]) <= self.car_ignore_radius:  # RC카 위치와 겹치면
                continue  # 추적 대상인 RC카를 장애물로 막지 않도록 건너뛴다.

            nearest = None  # 가장 가까운 기존 더미 기록을 찾을 변수
            nearest_gap = self.merge_radius  # 합치기 허용 반경을 초기 기준으로 둔다.
            for rec in self.records:  # 기존 기록들과 거리를 비교한다.
                gap = math.hypot(dx - rec.x, dy - rec.y)  # 기존 더미와의 거리 차이 계산
                if gap <= nearest_gap:  # 허용 반경 안에서 가장 가까운 기록이면 고른다.
                    nearest = rec  # 합칠 대상으로 선택한다.
                    nearest_gap = gap  # 더 가까운 기록이 있는지 계속 비교한다.

            if nearest is not None:  # 이미 알던 더미 근처에 찍혔다면 새로 추가하지 않고 합친다.
                nearest.x = 0.6 * nearest.x + 0.4 * float(dx)  # 깊이 흔들림을 줄이려고 기존 위치와 평균낸다.
                nearest.y = 0.6 * nearest.y + 0.4 * float(dy)  # 세로 위치도 부드럽게 보정한다.
                nearest.hits += 1  # 연속 관측 횟수를 1 늘린다.
                nearest.last_seen = now  # 마지막 관측 시각을 지금으로 갱신한다.
                nearest.missing_since = None  # 다시 보였으므로 미탐지 타이머를 초기화한다.
                matched_records.add(nearest)  # 이번 프레임에 확인된 더미로 표시한다.
            else:  # 주변에 기존 더미가 없으면 새 후보로 등록한다.
                created = DummyRecord(dx, dy, now)  # 새 더미 기록 생성
                self.records.append(created)  # 기억 목록에 추가한다.
                matched_records.add(created)  # 방금 만든 기록도 이번 프레임 관측으로 표시한다.

        survivors = []  # 시야 내 소멸 검사까지 통과한 더미만 남길 목록
        for rec in self.records:  # 기억 중인 모든 더미에 대해 치워졌는지 확인한다.
            if rec in matched_records:  # 방금 카메라에 보인 더미는 당연히 유지한다.
                survivors.append(rec)  # 목록에 그대로 남긴다.
                continue  # 다음 기록을 확인한다.

            dist = math.hypot(rec.x - rx, rec.y - ry)  # 현재 로봇과 기억된 더미 사이의 거리
            dummy_ang = math.atan2(rec.y - ry, rec.x - rx)  # 로봇에서 더미를 바라보는 방향 각도
            bearing = abs(angle_diff(dummy_ang, ryaw))  # 로봇 정면에서 벗어난 각도
            in_safe_fov = (bearing <= self.inner_fov_half) and (self.clear_min_dist <= dist <= self.clear_max_dist)  # 정면 카메라 안에 들어와 있는지 판정
            blocked_by_car = False  # RC카가 카메라 시선 앞에서 더미를 가렸는지 여부
            if car_xy is not None:  # RC카 위치가 있을 때 시선 가림을 계산한다.
                car_dist = math.hypot(car_xy[0] - rx, car_xy[1] - ry)  # 로봇에서 RC카까지의 거리
                car_ang = math.atan2(car_xy[1] - ry, car_xy[0] - rx)  # 로봇에서 RC카를 보는 각도
                # 같은 시선 방향(약 12.5도 이내)에서 RC카가 더 앞에 있을 때만 가려진 것으로 본다.
                blocked_by_car = (abs(angle_diff(dummy_ang, car_ang)) <= 0.22) and (car_dist <= dist + 0.10)

            if in_safe_fov and not blocked_by_car:  # 정면 시야 안에 뻔히 있는데도 안 보인다면
                if rec.missing_since is None:  # 처음 안 보이기 시작한 순간이면
                    rec.missing_since = now  # 미탐지 시작 시각을 적어 둔다.
                elif now - rec.missing_since >= self.clear_missing_sec:  # 기준 시간 내내 계속 안 보이면
                    continue  # 더미가 다른 곳으로 옮겨졌거나 치워졌다고 보고 즉시 삭제한다.
            else:  # 로봇이 회피하느라 고개를 돌려 시야 밖으로 나간 경우라면
                rec.missing_since = None  # 지우지 않고 TTL 시간 동안 안전하게 기억을 유지한다.
            survivors.append(rec)  # 아직 유효한 기록이므로 남긴다.

        self.records = survivors  # 갱신된 목록을 저장한다.
        return self.active(now)  # 확정된 더미 좌표들만 돌려준다.

    def active(self, now):
        """현재 시각 기준으로 확정(confirm_hits 이상)된 더미의 (x, y) 목록을 돌려준다."""
        self.prune(now)  # 먼저 만료된 항목을 정리한다.
        return [(rec.x, rec.y) for rec in self.records if rec.hits >= self.confirm_hits]  # 확정된 위치만 추려서 반환한다.


def build_costmap_points(robot_pose, active_dummies, dummy_radius=0.08, clear_range=2.5, max_mark_range=2.15):
    """Nav2 ObstacleLayer가 이전 잔상을 지우고 현재 더미만 칠하도록 base_link 점군을 만든다."""
    rx, ry, ryaw = robot_pose  # 기준 좌표계에서 로봇의 현재 위치와 방향
    cos_yaw = math.cos(ryaw)  # 회전 변환에 쓸 코사인 값
    sin_yaw = math.sin(ryaw)  # 회전 변환에 쓸 사인 값
    points = []  # (x, y, z) 3차원 점들을 담을 목록

    for deg in range(0, 360, 1):  # 로봇 주변 360도 전 방향에 공간 비움(raytrace)용 먼 점을 두른다.
        rad = math.radians(deg)  # 각도를 라디안으로 변환한다.
        # clear_range(2.5m)는 obstacle_max_range(2.2m)보다 멀어서 장애물로 찍히지 않고 이전 잔상만 깨끗이 지운다.
        points.append((clear_range * math.cos(rad), clear_range * math.sin(rad), 0.15))

    for dx, dy in active_dummies:  # 현재 살아 있는 확정 더미들을 로봇 기준 좌표(base_link)로 바꾼다.
        rel_x = dx - rx  # 기준 좌표계에서의 가로 차이
        rel_y = dy - ry  # 기준 좌표계에서의 세로 차이
        bx = cos_yaw * rel_x + sin_yaw * rel_y  # 로봇 앞쪽(+X) 방향 거리로 회전 변환
        by = -sin_yaw * rel_x + cos_yaw * rel_y  # 로봇 왼쪽(+Y) 방향 거리로 회전 변환
        if math.hypot(bx, by) > max_mark_range:  # 로컬 코스트맵 표시 범위 밖이면 생략한다.
            continue  # 가까이 왔을 때만 코스트맵에 찍는다.
        points.append((bx, by, 0.15))  # 더미 중심점을 먼저 넣는다.
        for step in range(8):  # 더미 블록 부피(직경 약 16cm)가 빈틈없이 칠해지도록 둘레 점 8개를 더한다.
            ang = step * (math.tau / 8.0)  # 45도 간격 각도 계산
            points.append((bx + dummy_radius * math.cos(ang), by + dummy_radius * math.sin(ang), 0.15))

    return points  # 완성된 base_link 기준 3차원 점 목록을 돌려준다.
