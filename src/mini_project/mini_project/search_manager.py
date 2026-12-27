"""실물 Nav2 추적 노드에서 유실 후 CV/CTRV 예상 경로 이동과 지정 웨이포인트 좌우 스캔을 관리한다."""

import math  # 거리·각도 변환과 회전 오차를 계산한다.
from pathlib import Path  # 설정 파일 저장 경로를 다룬다.
import yaml  # 웨이포인트 설정 YAML을 읽고 저장한다.

from mini_project.fov_recovery import RealFovExitRecovery  # 좌우 화각 경계 이탈 단발 고속 회전 복구기
from mini_project.rc_prediction import LostPath, StaticGrid  # 팀원의 CV/CTRV 유실 예측기와 정적 격자

USER_WAYPOINT_FILE = Path.home() / '.config' / 'mini_project' / 'search_waypoint.yaml'  # 재빌드 후에도 유지되는 사용자 저장 경로


def yaw_from_quat(q):
    """쿼터니언 회전값에서 수평 회전각(라디안)을 구한다."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def occupancy_to_static_grid(map_msg, clearance=0.20):
    """ROS OccupancyGrid 지도를 예측기용 StaticGrid로 변환한다(미확인 칸도 보수적으로 막는다)."""
    info = map_msg.info  # 지도의 크기, 해상도, 원점 정보
    if info.width <= 0 or info.height <= 0 or info.resolution <= 0:  # 비정상 지도 정보면
        return None  # 격자를 만들지 않는다.
    origin = (
        float(info.origin.position.x),  # 지도 원점 가로 좌표(m)
        float(info.origin.position.y),  # 지도 원점 세로 좌표(m)
        yaw_from_quat(info.origin.orientation),  # 지도 원점 회전각(rad)
    )
    # 점유값이 0~49인 확실한 빈 바닥만 그대로 두고, 미확인(-1)이나 벽(>=50)은 모두 장애물(100)로 처리한다.
    data = [int(v) if 0 <= int(v) < 50 else 100 for v in map_msg.data]
    return StaticGrid(info.width, info.height, info.resolution, origin, data, clearance=clearance)


def nearest_safe_map_xy(grid, x, y):
    """클릭한 지점이 벽 안전 여유 안에 걸치면 가장 가까운 안전한 바닥 좌표를 돌려준다."""
    if grid is None or grid.safe((x, y)):  # 격자가 아직 없거나 이미 안전하면
        return (float(x), float(y))  # 원래 좌표를 그대로 돌려준다.
    candidates = (
        grid.center((col, row))
        for col in range(grid.width)
        for row in range(grid.height)
        if grid.safe_cell((col, row))
    )  # 로봇이 부딪히지 않고 설 수 있는 모든 칸 중심점
    return min(candidates, key=lambda p: math.hypot(p[0] - x, p[1] - y), default=(float(x), float(y)))


def load_real_waypoint(package_yaml_path):
    """사용자 설정 폴더 또는 패키지 기본 YAML에서 실물 SLAM 웨이포인트 설정을 읽어 온다."""
    base = {'configured': False, 'x': 0.0, 'y': 0.0, 'yaw_deg': 180.0, 'sweep_deg': 15.0}  # 기본 틀
    for path in (Path(package_yaml_path), USER_WAYPOINT_FILE):  # 기본값 위에 사용자 저장값을 덮어쓴다.
        if path and path.is_file():  # 파일이 존재하면
            loaded = yaml.safe_load(path.read_text(encoding='utf-8')) or {}  # YAML 내용 읽기
            base.update(loaded)  # 읽은 항목 반영
    return {
        'configured': bool(base.get('configured', False)),  # 실측 SLAM 좌표가 지정되었는지 여부
        'x': float(base.get('x', 0.0)),  # SLAM map 가로 좌표(m)
        'y': float(base.get('y', 0.0)),  # SLAM map 세로 좌표(m)
        'yaw_deg': float(base.get('yaw_deg', 180.0)),  # 벽을 등지고 바라볼 기준 각도(도)
        'sweep_deg': max(5.0, min(175.0, float(base.get('sweep_deg', 15.0)))),  # 좌우 회전 반각(±도)
    }


def save_real_waypoint(waypoint_dict, extra_paths=()):
    """지정한 실물 SLAM 웨이포인트를 사용자 폴더와 소스 설정 파일에 함께 저장한다."""
    clean = {
        'configured': True,  # 사용자가 직접 지정 완료했음을 표시
        'x': round(float(waypoint_dict['x']), 3),  # 가로 좌표 소수 셋째 자리 반올림
        'y': round(float(waypoint_dict['y']), 3),  # 세로 좌표 소수 셋째 자리 반올림
        'yaw_deg': round(float(waypoint_dict['yaw_deg']), 1),  # 기준 방향 각도(도)
        'sweep_deg': round(float(waypoint_dict['sweep_deg']), 1),  # 좌우 회전 반각(도)
    }
    text = yaml.safe_dump(clean, sort_keys=False, allow_unicode=True)  # YAML 문자열로 변환
    USER_WAYPOINT_FILE.parent.mkdir(parents=True, exist_ok=True)  # ~/.config/mini_project 폴더 생성
    USER_WAYPOINT_FILE.write_text(text, encoding='utf-8')  # 재빌드에도 사라지지 않는 경로에 먼저 저장
    for path in extra_paths:  # 워크스페이스 소스 파일 등 추가 저장 경로가 있으면 함께 갱신한다.
        target = Path(path)
        if target.parent.is_dir():
            try:
                target.write_text(text, encoding='utf-8')
            except OSError:
                pass  # 읽기 전용 설치 경로면 건너뛴다.
    return clean  # 정리된 딕셔너리 반환


class RealSearchManager:
    """플로우차트(추적 -> CV/CTRV 예상 경로 이동 -> 지정 웨이포인트 좌우 스캔) 상태 관리자다."""

    def __init__(self, waypoint_cfg, lookahead_dist=0.35, arrival_radius=0.26):
        self.seen_car = False  # 실행 후 처음 RC카를 발견할 때까지 탐색하지 않는다.
        self.lost = LostPath()  # 팀원의 CV/CTRV 유실 예측기 인스턴스
        self.fov_recovery = RealFovExitRecovery()  # 화각 경계로 빠르게 벗어났을 때 먼저 고개를 돌리는 복구기
        self.grid = None  # SLAM OccupancyGrid에서 변환한 StaticGrid
        self.waypoint = dict(waypoint_cfg)  # 실물 탐색 웨이포인트 설정
        self.lookahead_dist = float(lookahead_dist)  # Nav2가 끊기지 않고 따라갈 예측 경로 전방 거리(m)
        self.arrival_radius = float(arrival_radius)  # Nav2 허용 오차(0.25m)에 맞춘 웨이포인트 도착 반경(m)
        self.arrived_waypoint = False  # 현재 지정 웨이포인트에 도착해 스캔 중인지 여부
        self.scan_dir = 1  # 기준 방향에서 왼쪽(+1)과 오른쪽(-1) 왕복 방향

    def set_map(self, map_msg):
        """새 SLAM 지도가 들어오면 예측기용 정적 격자를 갱신한다."""
        self.grid = occupancy_to_static_grid(map_msg, clearance=0.20)  # 로봇 반경 고려 안전 격자 생성

    def set_waypoint(self, x, y, yaw_deg, sweep_deg=None):
        """실행 중 클릭 창에서 새로 보낸 실물 웨이포인트를 즉시 반영한다."""
        sx, sy = nearest_safe_map_xy(self.grid, x, y)  # 벽 안전 거리 보정
        self.waypoint['configured'] = True  # 지정 완료 표시
        self.waypoint['x'] = sx  # 가로 위치 저장
        self.waypoint['y'] = sy  # 세로 위치 저장
        self.waypoint['yaw_deg'] = float(yaw_deg)  # 기준 시선 각도 저장
        if sweep_deg is not None and sweep_deg > 0.0:  # 유효한 스캔 반각이 함께 들어왔으면
            self.waypoint['sweep_deg'] = max(5.0, min(175.0, float(sweep_deg)))  # 스캔 반각 갱신
        self.arrived_waypoint = False  # 새 위치로 다시 이동할 수 있게 도착 상태를 초기화한다.
        self.scan_dir = 1  # 스캔 시작 방향 초기화

    def observe_car(self, now_sec, car_xy, robot_pose_rad=None, using_webcam=False):
        """카메라나 웹캠에 RC카가 보일 때마다 위치·방위각 이력을 기록해 다음 유실 대응을 준비한다."""
        self.seen_car = True  # 추적 노드가 웹캠 시작을 확인한 뒤부터 유실 탐색을 허용한다.
        self.arrived_waypoint = False  # 추적 중이므로 웨이포인트 도착 상태 해제
        self.scan_dir = 1  # 다음 스캔은 다시 정해진 방향부터 시작
        self.fov_recovery.observe(now_sec, car_xy, robot_pose_rad, using_webcam=using_webcam)
        self.lost.frame(float(now_sec), (float(car_xy[0]), float(car_xy[1])), robot_pose_rad, self.grid, healthy=True)

    def finish_quick_pan(self):
        """단발 빠른 회전(Spin) 액션이 끝났음을 알려 곧바로 CV/CTRV 예측 단계로 넘어가게 한다."""
        self.fov_recovery.mark_finished()

    def step_lost(self, now_sec, robot_pose_rad):
        """양쪽 카메라에서 놓쳤을 때 수행할 행동(QUICK_PAN / HOLD / PREDICT / WAYPOINT_MOVE / WAYPOINT_SCAN / WAIT)을 고른다."""
        if not self.seen_car:
            return ('WAIT', None, 'first_detection')  # 처음부터 안 보인 경우는 유실이 아니다.
        rx, ry, ryaw = robot_pose_rad  # 현재 SLAM 지도 위 로봇의 (x, y, yaw_rad)

        # 0. 벽 가림이 아니라 좌우 화각 가장자리로 빠르게 빠져나간 직후라면 먼저 최대 45도 빠른 회전을 1회 수행한다.
        quick = self.fov_recovery.step_lost(now_sec, robot_pose_rad, grid=self.grid)
        if quick is not None:
            return quick  # ('QUICK_PAN', delta_rad, 'LEFT' or 'RIGHT')

        out = self.lost.frame(float(now_sec), None, robot_pose_rad, self.grid, healthy=True)  # 예측기 단계 진행

        # 1. 아주 짧은 깜빡임(0.6초 이하) 동안에는 급정거하지 않고 직전 상태를 잠시 유지한다.
        if out.state == 'HOLD' and out.reason == 'short_gap':
            return ('HOLD', None, out.reason)

        # 2. 최근 이동 이력으로 CV(직진) 또는 CTRV(회전) 예상 경로가 만들어졌으면 그 경로를 먼저 따라간다.
        if out.state == 'PREDICTION' and out.path:
            self.arrived_waypoint = False  # 예상 경로 추종 중에는 웨이포인트 도착 상태가 아니다.
            chosen = out.path[-1]  # 기본은 예상 경로의 마지막 안전 지점
            for candidate in out.path:  # 너무 가까운 점(3cm 간격) 대신 전방 약 0.35m 앞 후보를 골라 부드럽게 주행한다.
                if math.hypot(candidate[0] - rx, candidate[1] - ry) >= self.lookahead_dist:
                    chosen = candidate
                    break
            model_name = out.forecast.model if out.forecast is not None else 'CV'  # 선택된 운동 모델 이름
            return ('PREDICT', (chosen[0], chosen[1], math.degrees(chosen[2])), model_name)

        # 3. 예상 경로가 없거나 끝까지 가도 못 찾았으면(SEARCH / 이력 없음 / 8초 만료) 지정 웨이포인트로 간다.
        if not self.waypoint.get('configured', False):  # 아직 교육장 SLAM 지도에서 위치를 안 찍었으면
            return ('WAIT', None, 'waypoint_not_configured')  # 잘못된 좌표로 가지 않고 안전하게 대기한다.

        wx, wy = nearest_safe_map_xy(self.grid, self.waypoint['x'], self.waypoint['y'])  # 웨이포인트 안전 좌표
        wyaw_deg = self.waypoint['yaw_deg']  # 벽을 등지고 바라볼 기준 각도(도)
        sweep_deg = self.waypoint['sweep_deg']  # 좌우 회전 반각(도)
        dist_to_wp = math.hypot(rx - wx, ry - wy)  # 웨이포인트까지 남은 거리(m)

        # 도착 경계에서 이동과 회전이 떨리지 않도록 히스테리시스(0.26m 진입 / 0.40m 이탈)를 둔다.
        if not self.arrived_waypoint and dist_to_wp <= self.arrival_radius:
            self.arrived_waypoint = True
        elif self.arrived_waypoint and dist_to_wp > 0.40:
            self.arrived_waypoint = False

        if not self.arrived_waypoint:  # 아직 지정한 웨이포인트에 도착하지 않았으면 먼저 그곳으로 이동한다.
            return ('WAYPOINT_MOVE', (wx, wy, wyaw_deg), 'move_to_waypoint')

        # 4. 웨이포인트에 도착했으면 벽을 등진 기준 각도에서 좌우(±sweep_deg)로만 부드럽게 왕복 회전 스캔한다.
        target_deg = wyaw_deg + self.scan_dir * sweep_deg  # 이번 스캔 끝점의 절대 지도 각도(도)
        delta_rad = math.radians(math.remainder(target_deg - math.degrees(ryaw), 360.0))  # 현재 로봇 각도와의 차이(rad)
        if abs(delta_rad) < 0.08:  # 이미 한쪽 끝(약 4.5도 이내)에 도달했으면 반대쪽으로 방향을 뒤집는다.
            self.scan_dir *= -1
            target_deg = wyaw_deg + self.scan_dir * sweep_deg
            delta_rad = math.radians(math.remainder(target_deg - math.degrees(ryaw), 360.0))
        return ('WAYPOINT_SCAN', delta_rad, f'±{sweep_deg:.0f}deg')
