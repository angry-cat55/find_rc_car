"""실물 OAK-D 전방 카메라에서 좌우 화각 경계 이탈(FOV Exit) 시 단발 빠른 회전 각도를 계산한다."""

import math  # 삼각함수와 라디안 정규화에 쓰는 수학 도구


def wrap_angle(rad):
    """각도를 -pi부터 +pi 사이의 라디안 값으로 맞춘다."""
    return math.remainder(rad, math.tau)


class RealFovExitRecovery:
    """벽 뒤 가림과 좌우 화각 경계 이탈을 구분해 최대 45도(1.1초) 단발 빠른 회전을 지시한다."""

    def __init__(
        self,
        edge_bearing_rad=0.38,  # OAK-D RGB 반화각(약 36도=0.63rad)의 바깥 40% 경계 구역(약 22도)
        min_bearing_rate=0.35,  # 경계 전이라도 초당 약 20도 이상 옆으로 빠르게 가로지르면 화각 이탈로 판정
        min_pan_rad=0.38,  # Nav2 목표 허용오차(0.25rad)보다 충분히 큰 최소 회전각(약 22도)
        max_pan_rad=0.78,  # 최대 회전각(약 45도, 옆 공간 한 화각만 빠르게 확인하고 없으면 예측으로 전환)
        lead_time_sec=0.45,  # 회전 중 표적 추가 이동을 앞서 반영할 외삽 시간(초)
        extra_margin_rad=0.25,  # 가장자리가 아닌 화면 안쪽으로 포착하기 위한 여유 각도(약 14도)
        max_loss_gap_sec=0.75,  # 전방 카메라 추적 직후 유실일 때만 발동하도록 제한하는 시간(초)
        max_duration_sec=1.15,  # 회전 시작 후 최대 허용 시간(초), 초과 시 즉시 CV/CTRV로 전환
    ):
        self.edge_bearing_rad = float(edge_bearing_rad)  # 가장자리 임계각 저장
        self.min_bearing_rate = float(min_bearing_rate)  # 횡방향 각속도 임계값 저장
        self.min_pan_rad = float(min_pan_rad)  # 최소 회전량 저장
        self.max_pan_rad = float(max_pan_rad)  # 최대 회전량 저장
        self.lead_time_sec = float(lead_time_sec)  # 선행 예측 시간 저장
        self.extra_margin_rad = float(extra_margin_rad)  # 화면 안착 여유각 저장
        self.max_loss_gap_sec = float(max_loss_gap_sec)  # 유실 허용 간격 저장
        self.max_duration_sec = float(max_duration_sec)  # 최대 회전 지속 시간 저장
        self.reset()  # 상태 초기화

    def reset(self):
        """저장된 방위각 이력과 회전 진행 상태를 초기화한다."""
        self.last_t = None  # 마지막 전방 카메라 관측 시각(초)
        self.last_car_xy = None  # 마지막 전방 카메라 표적 지도 좌표(x, y)
        self.last_world_bearing = 0.0  # 마지막 지도 기준 표적 방위각(rad)
        self.last_rel_bearing = 0.0  # 마지막 로봇 정면 기준 표적 상대 방위각(rad)
        self.bearing_rate = 0.0  # 평활화된 횡방향 방위각 변화율(rad/s)
        self.active = False  # 현재 빠른 회전(QUICK_PAN)이 진행 중인지 여부
        self.exhausted = False  # 이번 유실에서 빠른 회전을 이미 시도했는지 여부
        self.pan_started_at = 0.0  # 빠른 회전을 시작한 시각(초)
        self.target_world_yaw = 0.0  # 빠른 회전 목표 절대 각도(rad)
        self.pan_sign = 1.0  # 회전 방향(+1=좌, -1=우)

    def observe(self, now, car_xy, robot_pose_rad, using_webcam=False):
        """전방 카메라로 RC카를 관측할 때마다 상대 방위각과 횡방향 각속도를 기록한다."""
        now = float(now)  # 현재 시각(초)
        if using_webcam or robot_pose_rad is None:  # 고정 웹캠 관측일 때는 회전 복구만 해제한다.
            self.active = False
            return

        rx, ry, ryaw = robot_pose_rad  # 촬영 시점 로봇의 지도 좌표와 각도(rad)
        world_bearing = math.atan2(car_xy[1] - ry, car_xy[0] - rx)  # 지도 기준 방위각
        rel_bearing = wrap_angle(world_bearing - ryaw)  # 로봇 정면 기준 좌/우 상대 방위각

        if self.last_t is not None:  # 이전 전방 관측과의 시간차로 방위각 각속도를 구한다.
            dt = now - self.last_t
            if 0.02 <= dt <= 0.65:
                inst_rate = max(-3.0, min(3.0, wrap_angle(world_bearing - self.last_world_bearing) / dt))
                self.bearing_rate = 0.5 * self.bearing_rate + 0.5 * inst_rate
            elif dt > 0.65:
                self.bearing_rate = 0.0

        self.last_t = now  # 최근 전방 관측 시각 갱신
        self.last_car_xy = (float(car_xy[0]), float(car_xy[1]))  # 최근 표적 위치 갱신
        self.last_world_bearing = world_bearing  # 최근 절대 방위각 갱신
        self.last_rel_bearing = rel_bearing  # 최근 정면 상대 방위각 갱신
        self.active = False  # 표적이 보이므로 회전 복구 비활성화
        self.exhausted = False  # 다음 유실 시 다시 사용 가능하도록 초기화

    def mark_finished(self):
        """Nav2 Spin 액션이 완료되었는데도 표적이 안 보일 때 즉시 다음 단계로 넘어가게 표시한다."""
        self.active = False  # 회전 종료
        self.exhausted = True  # 이번 유실에서는 재시도하지 않고 CV/CTRV로 넘긴다.

    def step_lost(self, now, robot_pose_rad, grid=None):
        """화각 경계 이탈 직후라면 ('QUICK_PAN', 회전라디안, 방향)을, 아니면 None을 돌려준다."""
        now = float(now)  # 현재 시각(초)
        _, _, ryaw = robot_pose_rad  # 현재 로봇 각도(rad)

        if not self.active:  # 아직 빠른 회전을 시작하지 않았을 때
            if self.last_t is None or self.exhausted or not (0.0 <= now - self.last_t <= self.max_loss_gap_sec):
                self.exhausted = True
                return None

            near_edge = abs(self.last_rel_bearing) >= self.edge_bearing_rad  # 화각 가장자리 근처였는지 확인
            moving_outward = (abs(self.last_rel_bearing) < 0.08) or (self.bearing_rate * self.last_rel_bearing >= 0.0)
            fast_lateral = (abs(self.bearing_rate) >= self.min_bearing_rate) and moving_outward  # 빠른 횡이탈 여부
            if not (near_edge or fast_lateral):  # 중앙 벽 가림이나 정지 유실이면 건너뛴다.
                self.exhausted = True
                return None
            if grid is not None and self.last_car_xy is not None and not grid.line_free(robot_pose_rad[:2], self.last_car_xy):
                self.exhausted = True  # 정적 지도 벽에 가려진 코너 유실이면 제자리 회전을 생략한다.
                return None

            cue = self.last_rel_bearing if abs(self.last_rel_bearing) >= 0.12 else self.bearing_rate
            self.pan_sign = 1.0 if cue >= 0.0 else -1.0  # 빠져나간 좌(+1) / 우(-1) 방향
            extrapolated = self.last_rel_bearing + self.bearing_rate * self.lead_time_sec + self.pan_sign * self.extra_margin_rad
            pan_mag = min(self.max_pan_rad, max(self.min_pan_rad, abs(extrapolated)))  # [22도, 45도] 범위로 제한
            self.target_world_yaw = wrap_angle(ryaw + self.pan_sign * pan_mag)  # 목표 절대 각도 계산
            self.pan_started_at = now  # 시작 시각 저장
            self.active = True  # 빠른 회전 활성화

        delta_rad = wrap_angle(self.target_world_yaw - ryaw)  # 현재 자세에서 목표 각도까지 남은 회전각
        if (now - self.pan_started_at) > self.max_duration_sec or abs(delta_rad) <= 0.07:
            self.mark_finished()  # 시간 초과 또는 목표 회전 도달 시 종료하고 CV/CTRV 예측으로 넘긴다.
            return None

        side = 'LEFT' if self.pan_sign > 0.0 else 'RIGHT'  # 로그 표시용 방향 문자열
        return ('QUICK_PAN', delta_rad, side)
