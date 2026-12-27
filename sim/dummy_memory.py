"""시뮬레이션 전방 카메라가 찾은 더미를 단기 기억으로 관리하고 임시 장애물 격자를 만든다."""

import math  # 거리와 각도 차이를 계산한다.

from rc_prediction import StaticGrid  # 기존 미로 격자와 같은 충돌·경로 계산기를 사용한다.


def angle_diff(target_angle, base_angle):
    """두 각도의 차이를 -pi부터 +pi 사이 값으로 맞춘다."""
    return math.remainder(target_angle - base_angle, math.tau)


class SimDummyRecord:
    """시뮬레이션에서 관측한 더미 한 개의 추정 위치와 시각 정보를 담는다."""

    def __init__(self, x, y, now):
        self.x = float(x)  # 카메라 RGB-D로 추정한 지도 가로 좌표(m)
        self.y = float(y)  # 카메라 RGB-D로 추정한 지도 세로 좌표(m)
        self.hits = 1  # 연속으로 몇 프레임 잡혔는지 세는 횟수
        self.last_seen = float(now)  # 마지막으로 관측된 시뮬레이션 시각(초)
        self.missing_since = None  # 정면 시야 안에 있는데 안 보이기 시작한 시각(초)


class SimDummyMemory:
    """실물 패키지와 동일한 수치 근거로 시뮬레이션 더미의 생성·이동·소멸을 관리한다."""

    def __init__(
        self,
        min_distance=0.25,  # 스테레오 카메라 최소 유효 거리 하한(m)
        max_distance=2.00,  # 깊이 오차 안정 구간 및 로컬 코스트맵 반경 상한(m)
        merge_radius=0.30,  # 같은 더미 블록의 측정 흔들림을 묶는 반경(m)
        car_ignore_radius=0.30,  # RC카 근처 오탐 제외 반경(m)
        confirm_hits=2,  # 1프레임 오탐 제거를 위한 최소 연속 관측 프레임 수
        tentative_timeout=1.0,  # 미확정 후보 자동 폐기 시간(초)
        ttl_sec=10.0,  # 회피 회전 중 시야 밖으로 나간 더미를 유지할 시간(초)
        inner_fov_half=0.52,  # 시뮬레이션 전방 카메라(1.40rad) 안쪽 안전 반화각(약 30도)
        clear_min_dist=0.35,  # 너무 가까워 아래로 잘리는 거리 제외 하한(m)
        clear_max_dist=1.85,  # 시야 내 소멸 판정 최대 거리(m)
        clear_missing_sec=0.9,  # 정면 시야에서 0.9초 이상 사라지면 옮겨진 것으로 판단해 삭제
    ):
        self.min_distance = float(min_distance)  # 최소 인식 거리 저장
        self.max_distance = float(max_distance)  # 최대 인식 거리 저장
        self.merge_radius = float(merge_radius)  # 클러스터링 반경 저장
        self.car_ignore_radius = float(car_ignore_radius)  # RC카 보호 반경 저장
        self.confirm_hits = int(confirm_hits)  # 확정 프레임 수 저장
        self.tentative_timeout = float(tentative_timeout)  # 미확정 만료 시간 저장
        self.ttl_sec = float(ttl_sec)  # 최대 유지 수명(TTL) 저장
        self.inner_fov_half = float(inner_fov_half)  # 시야 비움 반화각 저장
        self.clear_min_dist = float(clear_min_dist)  # 시야 비움 최소 거리 저장
        self.clear_max_dist = float(clear_max_dist)  # 시야 비움 최대 거리 저장
        self.clear_missing_sec = float(clear_missing_sec)  # 시야 비움 대기 시간 저장
        self.records = []  # 기억 중인 더미 목록

    def reset(self):
        """카메라 중단 시 기억 목록을 비운다."""
        self.records.clear()  # 저장된 모든 기록 삭제

    def prune(self, now):
        """시간이 만료된 더미 기록을 정리한다."""
        kept = []  # 유지할 기록만 담을 목록
        for rec in self.records:  # 모든 기록을 순회한다.
            limit = self.ttl_sec if rec.hits >= self.confirm_hits else self.tentative_timeout  # 확정 여부에 따른 수명
            if now - rec.last_seen <= limit:  # 아직 수명 안이면 남긴다.
                kept.append(rec)
        self.records = kept  # 목록 교체

    def update(self, now, bot_pose, observed_dummies, car_xy=None):
        """전방 카메라가 추정한 더미 좌표들로 단기 기억을 갱신하고 확정 좌표를 돌려준다."""
        now = float(now)  # 현재 시뮬레이션 시각(초)
        bx, by, byaw = bot_pose  # 터틀봇의 현재 위치와 방향
        self.prune(now)  # 만료된 항목 먼저 제거

        matched = set()  # 이번 프레임에 관측된 기존 기록 집합
        for dx, dy in observed_dummies:  # 전방 카메라가 찾은 각 더미 위치를 확인한다.
            dist = math.hypot(dx - bx, dy - by)  # 로봇과의 수평 거리 계산
            if not (self.min_distance <= dist <= self.max_distance):  # 유효 거리 밖이면 무시한다.
                continue
            if car_xy is not None and math.hypot(dx - car_xy[0], dy - car_xy[1]) <= self.car_ignore_radius:  # RC카 근처 제외
                continue

            nearest = None  # 합칠 기존 더미 후보
            best_gap = self.merge_radius  # 합치기 기준 반경
            for rec in self.records:  # 기존 더미들과 거리 비교
                gap = math.hypot(dx - rec.x, dy - rec.y)
                if gap <= best_gap:  # 가장 가까운 기존 더미 선택
                    nearest, best_gap = rec, gap

            if nearest is not None:  # 같은 더미로 판단되면 위치를 부드럽게 평균 갱신한다.
                nearest.x = 0.6 * nearest.x + 0.4 * float(dx)  # 가로 좌표 보정
                nearest.y = 0.6 * nearest.y + 0.4 * float(dy)  # 세로 좌표 보정
                nearest.hits += 1  # 연속 탐지 횟수 증가
                nearest.last_seen = now  # 최근 관측 시각 갱신
                nearest.missing_since = None  # 미탐지 타이머 초기화
                matched.add(nearest)  # 이번 프레임 매칭 기록
            else:  # 새 위치의 더미면 후보로 추가한다.
                created = SimDummyRecord(dx, dy, now)
                self.records.append(created)
                matched.add(created)

        survivors = []  # 시야 내 소멸 검사 후 남길 목록
        for rec in self.records:  # 기존에 기억하던 더미가 치워졌는지 검사한다.
            if rec in matched:  # 방금 관측된 더미는 유지한다.
                survivors.append(rec)
                continue

            dist = math.hypot(rec.x - bx, rec.y - by)  # 로봇과 기억된 더미 사이 거리
            dummy_ang = math.atan2(rec.y - by, rec.x - bx)  # 로봇에서 더미를 바라보는 방향 각도
            bearing = abs(angle_diff(dummy_ang, byaw))  # 정면에서 벗어난 각도
            in_fov = (bearing <= self.inner_fov_half) and (self.clear_min_dist <= dist <= self.clear_max_dist)  # 안전 시야 내부 여부
            blocked = False  # RC카가 시선 앞에서 더미 자리를 가렸는지 여부
            if car_xy is not None:  # RC카 위치가 확인된 경우 시선 방향과 거리를 비교한다.
                car_dist = math.hypot(car_xy[0] - bx, car_xy[1] - by)  # 로봇에서 RC카까지 거리
                car_ang = math.atan2(car_xy[1] - by, car_xy[0] - bx)  # 로봇에서 RC카를 보는 각도
                blocked = (abs(angle_diff(dummy_ang, car_ang)) <= 0.22) and (car_dist <= dist + 0.10)

            if in_fov and not blocked:  # 정면 시야 안에 있는데 안 보인다면
                if rec.missing_since is None:  # 처음 놓친 시각 기록
                    rec.missing_since = now
                elif now - rec.missing_since >= self.clear_missing_sec:  # 0.9초 동안 계속 없으면 삭제
                    continue
            else:  # 회피 기동으로 시야 밖으로 나갔다면 TTL 동안 유지
                rec.missing_since = None
            survivors.append(rec)

        self.records = survivors  # 살아남은 목록 반영
        return self.active(now)  # 확정된 더미 좌표 목록 반환

    def active(self, now):
        """현재 확정 상태인 더미들의 (x, y) 좌표 목록을 돌려준다."""
        self.prune(float(now))  # 시간 만료 정리
        return [(rec.x, rec.y) for rec in self.records if rec.hits >= self.confirm_hits]


def overlay_dummies(base_grid, active_dummies, block_half_size=0.11):
    """활성 더미가 있을 때만 기본 격자 위에 임시 장애물 칸을 덧씌운 새 격자를 돌려준다."""
    if not active_dummies:  # 기억 중인 더미가 하나도 없으면
        return base_grid  # 원본 정적 격자를 그대로 써서 계산을 아낀다.
    data = list(base_grid.data)  # 원본 지도를 훼손하지 않도록 배열을 복사한다.
    res = base_grid.resolution  # 격자 한 칸 크기(0.05m)
    span = math.ceil(block_half_size / res) + 1  # 더미 반경만큼 주변 칸만 빠르게 확인한다.
    for dx, dy in active_dummies:  # 각 확정 더미마다 격자 칸을 채운다.
        cx, cy = base_grid.cell((dx, dy))  # 더미 중심이 놓인 격자 칸 번호
        for row in range(max(0, cy - span), min(base_grid.height, cy + span + 1)):  # 세로 주변 칸 순회
            for col in range(max(0, cx - span), min(base_grid.width, cx + span + 1)):  # 가로 주변 칸 순회
                px, py = base_grid.center((col, row))  # 해당 칸 중심의 실제 좌표(m)
                if max(abs(px - dx), abs(py - dy)) <= block_half_size:  # 정사각형 더미 블록 범위 안이면
                    data[row * base_grid.width + col] = 100  # 임시 장애물(100)로 표시한다.
    # 줄어든 안전 반경(base_grid.clearance)을 그대로 적용한 임시 격자를 만들어 반환한다.
    return StaticGrid(base_grid.width, base_grid.height, res, base_grid.origin, data, clearance=base_grid.clearance)
