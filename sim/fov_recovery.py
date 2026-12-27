"""화각 경계 이탈(FOV Exit)과 벽 가림(Occlusion)을 구분해 짧은 고속 회전으로 즉시 재포착한다."""

import math  # 방위각과 각속도(Bearing Rate) 계산에 사용하는 수학 도구


def wrap_angle(rad):
    """임의의 라디안 각도를 -pi부터 +pi 사이로 정규화한다."""
    return math.remainder(rad, math.tau)


class FovExitRecovery:
    """좌우 화각 밖으로 빠르게 벗어난 표적만 골라 최대 45도 이내로 빠르게 고개를 돌려 찾아본다."""

    def __init__(
        self,
        edge_bearing_rad=0.42,  # 전방 카메라 반화각(0.70rad=40도)의 바깥 40% 경계 구역(약 24도)
        min_bearing_rate=0.35,  # 경계 안쪽이었더라도 초당 약 20도 이상 옆으로 빠르게 가로지르면 이탈로 판정
        min_pan_rad=0.38,  # 최소 확인 회전각(약 22도)
        max_pan_rad=0.78,  # 최대 확인 회전각(약 45도, 반화각을 한 번 더 옆으로 확장해 확인하고 멈춤)
        lead_time_sec=0.45,  # 회전하는 동안에도 표적이 더 이동할 각도를 앞서 예측할 시간(초)
        extra_margin_rad=0.25,  # 화면 가장자리가 아닌 안쪽까지 끌어들이기 위한 여유 각도(약 14도)
        max_loss_gap_sec=0.65,  # 방금 전방 카메라로 보던 표적이 사라진 직후에만 동작하도록 제한(초)
        max_duration_sec=1.10,  # 1.1초 안에 못 찾으면 지체 없이 CV/CTRV 예상 경로 이동으로 넘긴다.
        pan_speed_rad_s=1.55,  # 평상시 스캔(0.65rad/s)보다 약 2.4배 빠른 고속 추격 회전 속도(rad/s)
    ):
        self.edge_bearing_rad = float(edge_bearing_rad)  # 화각 가장자리 판정 임계각 저장
        self.min_bearing_rate = float(min_bearing_rate)  # 횡방향 각속도 임계값 저장
        self.min_pan_rad = float(min_pan_rad)  # 최소 회전량 저장
        self.max_pan_rad = float(max_pan_rad)  # 최대 회전량 저장
        self.lead_time_sec = float(lead_time_sec)  # 각속도 외삽 시간 저장
        self.extra_margin_rad = float(extra_margin_rad)  # 시야 안쪽 안착 여유각 저장
        self.max_loss_gap_sec = float(max_loss_gap_sec)  # 유실 직후 유효 간격 저장
        self.max_duration_sec = float(max_duration_sec)  # 최대 고속 회전 허용 시간 저장
        self.pan_speed_rad_s = float(pan_speed_rad_s)  # 최대 회전 각속도 저장
        self.reset()  # 내부 이력 초기화

    def reset(self):
        """카메라 중단이나 완전 초기화 시 방위각 이력과 회전 상태를 모두 비운다."""
        self.last_t = None  # 마지막 전방 카메라 관측 시각(초)
        self.last_car_xy = None  # 마지막 전방 카메라 관측 지도 좌표(x, y)
        self.last_world_bearing = 0.0  # 로봇에서 표적을 바라본 절대 방위각(rad)
        self.last_rel_bearing = 0.0  # 로봇 정면 기준 표적의 상대 방위각(rad, +=왼쪽, -=오른쪽)
        self.bearing_rate = 0.0  # 로봇 주위를 횡방향으로 도는 방위각 변화율(rad/s)
        self.active = False  # 현재 고속 회전 재포착을 수행 중인지 여부
        self.exhausted = False  # 이번 유실에서 이미 고속 회전을 한 번 끝냈는지 여부
        self.pan_started_at = 0.0  # 고속 회전을 시작한 시각(초)
        self.target_world_yaw = 0.0  # 고속 회전으로 도달할 목표 차체 방향(rad)
        self.pan_sign = 1.0  # 회전 방향(+1.0=왼쪽, -1.0=오른쪽)

    def observe(self, now, car_xy, bot_pose, source='front'):
        """카메라가 RC카를 볼 때마다 상대 방위각과 횡방향 각속도(Bearing Rate)를 갱신한다."""
        now = float(now)  # 현재 시각(초)
        if car_xy is None or source != 'front':  # 고정 웹캠만 본 경우에는 전방 화각 이력을 덮어쓰지 않는다.
            if car_xy is not None and source == 'fixed':  # 고정 웹캠이 위치를 알고 있으면
                self.active = False  # 제자리 고속 회전을 멈추고 웹캠 좌표로 이동하게 한다.
            return

        bx, by, byaw = bot_pose  # 촬영 시각 터틀봇의 위치와 방향
        world_bearing = math.atan2(car_xy[1] - by, car_xy[0] - bx)  # 지도 기준 표적 방위각 계산
        rel_bearing = wrap_angle(world_bearing - byaw)  # 로봇 정면 기준 좌/우 치우침 각도 계산

        if self.last_t is not None:  # 직전 전방 관측이 있으면 횡방향 각속도를 계산한다.
            dt = now - self.last_t  # 프레임 간 시간 간격(초)
            if 0.02 <= dt <= 0.60:  # 정상 연속 프레임 간격일 때만 각속도를 갱신한다.
                inst_rate = wrap_angle(world_bearing - self.last_world_bearing) / dt  # 순간 방위각 변화율
                inst_rate = max(-3.0, min(3.0, inst_rate))  # 깊이 노이즈로 과도하게 튀는 값을 제한
                # 직전 각속도와 절반씩 섞어 한 프레임 흔들림을 줄인다.
                self.bearing_rate = 0.5 * self.bearing_rate + 0.5 * inst_rate
            elif dt > 0.60:  # 오래 끊겼다가 새로 잡힌 첫 프레임이면 이전 각속도를 버린다.
                self.bearing_rate = 0.0

        self.last_t = now  # 최근 전방 관측 시각 저장
        self.last_car_xy = (float(car_xy[0]), float(car_xy[1]))  # 최근 표적 좌표 저장
        self.last_world_bearing = world_bearing  # 최근 절대 방위각 저장
        self.last_rel_bearing = rel_bearing  # 최근 정면 상대 방위각 저장
        self.active = False  # 표적이 시야 안에 있으므로 회전 복구 해제
        self.exhausted = False  # 다음에 다시 놓치면 고속 회전을 쓸 수 있게 준비

    def should_trigger(self, now, bot_pose, grid=None):
        """방금 시야에서 사라진 원인이 벽 가림이 아닌 좌우 화각 경계 이탈인지 판정한다."""
        if self.last_t is None or self.exhausted:  # 전방 관측 이력이 없거나 이미 한 번 돌아봤으면 제외
            return False
        if not (0.0 <= now - self.last_t <= self.max_loss_gap_sec):  # 방금 전방에서 놓친 상황이 아니면 제외
            return False

        # 조건 1: 사라지기 직전 이미 화면 좌/우 가장자리 경계 구역에 위치했는가?
        near_edge = abs(self.last_rel_bearing) >= self.edge_bearing_rad
        # 조건 2: 화면 안쪽이었더라도 같은 바깥 방향으로 빠른 횡방향 각속도(Bearing Rate)를 가졌는가?
        moving_outward = (abs(self.last_rel_bearing) < 0.08) or (self.bearing_rate * self.last_rel_bearing >= 0.0)
        fast_lateral = (abs(self.bearing_rate) >= self.min_bearing_rate) and moving_outward
        if not (near_edge or fast_lateral):  # 정면 중앙에서 멈춰 있거나 곧장 멀어진 경우는 제외
            return False

        # 조건 3: 로봇과 마지막 관측 위치 사이가 정적 벽에 막힌 코너 가림이 아닌 열린 공간인가?
        if grid is not None and self.last_car_xy is not None:
            if not grid.line_free(bot_pose[:2], self.last_car_xy):
                return False
        return True  # 열린 공간에서 좌우 화각 밖으로 빠르게 벗어난 상황으로 판정

    def step_lost(self, now, bot_pose, grid=None):
        """유실 프레임에서 고속 회전이 필요하면 (각속도, 방향문자열)을, 아니면 None을 돌려준다."""
        now = float(now)  # 현재 시각(초)
        _, _, byaw = bot_pose  # 현재 터틀봇이 바라보는 방향(rad)

        if not self.active:  # 아직 고속 회전을 시작하지 않은 상태라면
            if not self.should_trigger(now, bot_pose, grid=grid):  # 화각 이탈 조건 검사
                self.exhausted = True  # 중앙 가림이면 이번 유실에서는 바로 CV/CTRV 예측으로 넘긴다.
                return None
            # 빠져나간 방향 결정: 가장자리 부호가 뚜렷하면 그 방향, 중앙 급횡단이면 각속도 방향을 따른다.
            cue = self.last_rel_bearing if abs(self.last_rel_bearing) >= 0.12 else self.bearing_rate
            self.pan_sign = 1.0 if cue >= 0.0 else -1.0  # +1=좌회전, -1=우회전
            # 방위각 외삽 공식: 마지막 치우침 + 각속도*선행시간 + 시야 안쪽 안착 여유각
            extrapolated = self.last_rel_bearing + self.bearing_rate * self.lead_time_sec + self.pan_sign * self.extra_margin_rad
            # 너무 적게 돌거나 과도하게 한 바퀴 돌지 않도록 [22도, 45도] 범위로 제한한다.
            pan_mag = min(self.max_pan_rad, max(self.min_pan_rad, abs(extrapolated)))
            self.target_world_yaw = wrap_angle(byaw + self.pan_sign * pan_mag)  # 목표 절대 방향 설정
            self.pan_started_at = now  # 회전 시작 시각 기록
            self.active = True  # 고속 회전 모드 진입

        err = wrap_angle(self.target_world_yaw - byaw)  # 목표 각도까지 남은 회전 오차(rad)
        # 목표 각도(최대 45도)까지 다 돌았거나 1.1초가 지났는데도 안 보이면 즉시 종료하고 CV/CTRV로 넘긴다.
        if (now - self.pan_started_at) > self.max_duration_sec or abs(err) <= 0.06:
            self.active = False  # 회전 모드 해제
            self.exhausted = True  # 이번 유실에서는 반복 회전하지 않음
            return None  # None을 반환해 같은 주기에 바로 CV/CTRV 예측이 이어지게 한다.

        # 남은 각도에 비례하되 끝까지 빠르게 돌아가도록 최소 0.55 ~ 최대 1.55 rad/s 속도를 낸다.
        raw_turn = 3.6 * err  # 비례 회전 제어량
        if abs(raw_turn) < 0.55:  # 목표 직전 느려져 시간을 끌지 않도록 최소 회전 속도 보장
            raw_turn = math.copysign(0.55, err)
        turn = max(-self.pan_speed_rad_s, min(self.pan_speed_rad_s, raw_turn))  # 최대 각속도 제한
        direction = 'LEFT' if self.pan_sign > 0.0 else 'RIGHT'  # 상태 표시용 방향 이름
        return (turn, direction)  # (제자리 회전 각속도, 회전 방향) 반환
