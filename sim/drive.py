"""Gazebo 카메라 두 대와 위치를 받아 더미를 피해 추적하고 키·마우스로 RC카와 더미를 조작한다."""
import math  # 거리와 회전 각도를 계산한다.
import csv  # 실행 로그를 CSV 파일로 기록한다.
from datetime import datetime  # 실행 시각으로 고유한 파일 이름을 만든다.
from pathlib import Path  # 저장 폴더 경로를 다룬다.
import time  # 카메라 지연과 갱신 시각을 잰다.
import threading  # 영상 처리가 조종 화면을 멈추지 않게 한다.
from collections import deque  # 최근 자세와 깊이 영상을 보관한다.
import tkinter as tk  # 조종 및 관측 화면을 띄운다.

from PIL import ImageTk  # 카메라 이미지를 Tkinter 캔버스에 표시한다.
from gz.transport13 import Node  # Gazebo 통신 노드
from gz.msgs10.boolean_pb2 import Boolean  # set_pose 서비스 응답 형식
from gz.msgs10.image_pb2 import Image as Frame  # Gazebo 카메라 이미지 메시지
from gz.msgs10.pose_pb2 import Pose  # 더미 위치 이동 요청용 메시지
from gz.msgs10.pose_v_pb2 import Pose_V  # 월드 내 모델들의 실시간 자세 메시지
from gz.msgs10.twist_pb2 import Twist  # 차량 속도 명령 메시지

from dummy_memory import SimDummyMemory, overlay_dummies  # 전방 카메라 기반 더미 단기 기억과 격자 반영
from fov_recovery import FovExitRecovery, wrap_angle  # 좌우 화각 경계 이탈 시 짧은 고속 회전 재포착기
from maze import BORDER, CAM, DUMMY, DUMMY_SPOTS, LINES, grid_map, point  # 미로 치수와 초기 배치
from pick_waypoint import CONFIG_PATH as WAYPOINT_PATH, load_waypoint, nearest_safe_xy  # 지정한 단일 탐색 웨이포인트
from rc_prediction import LostPath  # 팀원의 유실 후 경로 예측 모듈
from vision import Vision  # 카메라 영상과 깊이로 RC카와 더미 위치를 계산한다.
import yaml  # 우클릭으로 바꾼 웨이포인트를 파일에도 즉시 반영한다.


def stamp(msg):
    """시뮬레이션 메시지의 촬영 시각을 초 단위 실수로 바꾼다."""
    t = msg.header.stamp
    return t.sec + t.nsec * 1e-9


def velocity(pub, speed=0., turn=0.):
    """차량에 전진 속도와 회전 속도 명령을 보낸다."""
    msg = Twist()
    msg.linear.x, msg.angular.z = speed, turn
    pub.publish(msg)


class Chase:
    def __init__(self):
        self.node = Node()  # 별도 Gazebo 파티션 안에서만 통신한다.
        self.rc = self.node.advertise('/model/rc/cmd_vel', Twist)  # RC카 수동 조종 토픽
        self.bot = self.node.advertise('/model/turtlebot/cmd_vel', Twist)  # 터틀봇 자동 주행 토픽
        self.poses = deque(maxlen=500)  # 영상 시각과 가장 가까운 자세를 찾는다.
        self.dummy_true = DUMMY  # 관찰자 지도 표시와 CSV 기록에만 쓰는 실제 더미 위치(예측·회피에는 미사용)
        self.spot_index = 0  # M 키로 더미를 옮길 후보 번호
        self.frames = {}  # 카메라별 최신 컬러 영상
        self.depths = {'front': deque(maxlen=30), 'fixed': deque(maxlen=30)}  # 촬영 시각이 가까운 깊이를 찾는다.
        self.observations = {}  # 카메라별 (촬영 시각, 표시 이미지, RC카 목표, 더미 좌표 목록) 저장
        self.vision = Vision()  # 카메라 영상에서 가상 RC카와 검은 더미를 찾는다.
        self.dummy_memory = SimDummyMemory()  # 전방 카메라로 본 더미의 단기 기억 관리자
        self.active_dummies = []  # 현재 확정되어 회피 중인 더미 좌표 목록
        self.vision_error = None  # 영상 처리 실패는 정상 미검출과 구별한다.
        self.stop_worker = threading.Event()  # 종료 시 백그라운드 스레드를 멈추는 신호
        self.base_grid = grid_map()  # 정적 벽만 들어 있는 기본 격자(안전 여유 0.75배 적용됨)
        self.waypoint = load_waypoint(self.base_grid)  # 완전 유실 시 이동해 좌우 스캔할 단일 웨이포인트
        self.scan_dir = 1  # 벽을 등진 기준 각도에서 왼쪽(+1)과 오른쪽(-1) 중 어느 쪽으로 돌지 기억한다.
        self.fov_recovery = FovExitRecovery()  # 좌우 급기동으로 화각만 벗어났을 때 빠르게 고개를 돌리는 복구기
        self.predictor = LostPath()  # 유실 시 CV/CTRV 예측기
        self.last = -1.  # 마지막으로 처리한 영상 시각
        self.updated = 0.  # 마지막 정상 제어 갱신 시각
        self.status = 'Waiting for cameras'  # 화면 오른쪽 위에 표시할 상태 문자열
        self.route = []  # 현재 계산된 터틀봇 주행 경로 점 목록
        self.node.subscribe(Pose_V, '/world/maze/dynamic_pose/info', self.pose)  # 실시간 모델 위치 구독
        for key in ('fixed', 'front'):
            self.node.subscribe(Frame, '/'+key+'/image', lambda m, k=key: self.frames.update({k: m}))
            self.node.subscribe(Frame, '/'+key+'/depth_image', lambda m, k=key: self.depths[k].append(m))
        self.worker = threading.Thread(target=self.process_images, daemon=True)
        self.worker.start()  # 영상 처리는 별도 작업에서 수행한다.

    def move_dummy(self, x, y):
        """Gazebo 서비스로 검은 dummy 블록을 새 지도 좌표로 옮긴다(더미 이동 상황 재현)."""
        req = Pose()  # 위치 변경 요청 메시지 생성
        req.name = 'dummy'  # 옮길 모델 이름 지정
        req.position.x, req.position.y, req.position.z = float(x), float(y), 0.07  # 바닥 위 높이 유지
        req.orientation.w = 1.0  # 회전 없음
        self.node.request('/world/maze/set_pose', req, Pose, Boolean, 300)  # Gazebo 월드에 즉시 반영

    def cycle_dummy(self):
        """M 키를 누를 때마다 미리 정한 위치들로 더미를 옮기거나 치운다."""
        self.spot_index = (self.spot_index + 1) % len(DUMMY_SPOTS)  # 다음 후보 위치 선택
        self.move_dummy(*DUMMY_SPOTS[self.spot_index])  # 해당 좌표로 더미 이동

    def clear_dummy(self):
        """C 키를 누르면 더미를 미로 밖으로 치워 시야 내 소멸 동작을 시험한다."""
        self.move_dummy(-3.0, -3.0)  # 카메라와 미로 바깥으로 이동

    def save_waypoint(self, x, y, yaw_deg=None):
        """지도 우클릭·드래그로 바꾼 탐색 웨이포인트와 기준 방향을 메모리에 반영하고 파일에 저장한다."""
        sx, sy = nearest_safe_xy(self.base_grid, x, y)  # 벽 충돌이 없는 안전 위치로 보정
        self.waypoint['x'] = round(sx, 3)  # 새 가로 좌표 저장
        self.waypoint['y'] = round(sy, 3)  # 새 세로 좌표 저장
        if yaw_deg is not None:  # 드래그로 방향까지 지정했으면
            self.waypoint['yaw_deg'] = round(float(yaw_deg), 1)  # 기준 시선 각도 갱신
        WAYPOINT_PATH.write_text(
            yaml.safe_dump(self.waypoint, sort_keys=False, allow_unicode=True),
            encoding='utf-8',
        )  # 다음 실행에서도 그대로 유지되도록 YAML에 기록한다.

    def process_images(self):
        """두 카메라의 컬러·깊이 영상과 촬영 당시 로봇 자세를 맞춰 물체를 탐지한다."""
        last = {'front': -1., 'fixed': -1.}  # 같은 영상을 두 번 사용하지 않는다.
        try:
            while not self.stop_worker.is_set():
                worked = False
                for key in ('front', 'fixed'):
                    frame = self.frames.get(key)
                    poses, depths = self.poses.copy(), self.depths[key].copy()
                    if frame is None or not poses or not depths or stamp(frame) <= last[key]:
                        continue
                    t = stamp(frame)
                    depth = min(depths, key=lambda msg: abs(stamp(msg)-t))
                    ts, _, bot = min(poses, key=lambda p: abs(p[0]-t))
                    if abs(stamp(depth)-t) > .05 or abs(ts-t) > .05:
                        continue  # 시간 차이가 큰 깊이와 로봇 자세는 섞지 않는다.
                    last[key] = t
                    image, target = self.vision.observe(key, frame, depth, bot)
                    dummies = list(self.vision.last_dummies[key])  # 같은 프레임에서 찾은 더미 좌표들
                    self.observations[key] = (t, image, target, dummies)
                    worked = True
                if not worked:
                    self.stop_worker.wait(.01)
        except Exception as error:
            self.vision_error = str(error)  # 추론이 실패하면 아래에서 정지한다.

    def pose(self, msg):
        """Gazebo가 보내는 차량과 더미의 실제 위치를 받아 기록한다."""
        poses = {}
        for p in msg.pose:
            if p.name in ('rc', 'turtlebot'):
                q = p.orientation
                poses[p.name] = (p.position.x, p.position.y, 2*math.atan2(q.z, q.w))
            elif p.name == 'dummy':
                self.dummy_true = (p.position.x, p.position.y)  # 관찰자 화면 표시용 실제 더미 위치
        if len(poses) == 2:
            self.poses.append((stamp(msg), poses['rc'], poses['turtlebot']))

    def update(self, hide=False, log=None):
        """전방 카메라의 더미 기억을 갱신하고 RC카 추적·예측·회피 속도를 명령한다."""
        obs = self.observations.copy()  # 추론 완료된 결과만 제어에 쓴다.
        if self.vision_error:
            self.status = 'Vision error: ' + self.vision_error
            velocity(self.bot)
            return
        if self.poses and len(obs) == 2:
            t = min(obs['front'][0], obs['fixed'][0])  # 두 카메라의 확인된 공통 시각이다.
            now, rc, bot = self.poses[-1]
            if t > self.last and now-t <= .75 and abs(obs['front'][0]-obs['fixed'][0]) <= .3:
                self.updated, self.last = time.monotonic(), t
                source = 'front' if obs['front'][2] else 'fixed' if obs['fixed'][2] else ''
                if hide:
                    source = ''  # L을 누르는 동안 RC카 관측만 차단해 유실을 시험한다.
                xy = obs[source][2][1] if source else None  # 좌표는 RGB-D에서 계산한 추정값이다.
                # 실물과 동일하게 터틀봇 전방 카메라가 본 더미 좌표만 단기 기억에 넣는다(정답 위치 미사용).
                front_dummies = obs['front'][3]
                self.active_dummies = self.dummy_memory.update(obs['front'][0], bot, front_dummies, car_xy=xy)
                speed, turn = self.plan(t, xy, bot, source)
                velocity(self.bot, speed, turn)
                if log:
                    log.writerow([
                        t, *rc, *bot, source, self.status.strip(), speed, turn,
                        *(xy if xy else ('', '')),
                        *self.dummy_true, len(self.active_dummies),
                    ])
                return
        if time.monotonic()-self.updated > 1.:
            self.predictor.reset()  # 영상 중단을 유실 예측으로 오인하지 않는다.
            self.fov_recovery.reset()  # 오래된 화각 이탈 이력도 함께 비운다.
            self.dummy_memory.reset()  # 오래된 더미 기억도 함께 초기화한다.
            self.active_dummies = []
            self.status, self.route = 'Waiting for cameras', []
            velocity(self.bot)

    def plan(self, t, xy, bot, source):
        """현재 살아 있는 더미를 임시 장애물로 반영한 격자 위에서 우회 경로를 계획한다."""
        grid = overlay_dummies(self.base_grid, self.active_dummies)  # 확정된 더미만 임시 반영한 격자
        if xy is not None:  # 전방 또는 고정 카메라에 RC카가 보이면 방위각·각속도 이력을 갱신한다.
            self.fov_recovery.observe(t, xy, bot, source=source)
        out = self.predictor.frame(t, xy, bot, grid, healthy=True)
        self.status = source + '  ' + out.state
        dummy_tag = f'  DUMMY:{len(self.active_dummies)}' if self.active_dummies else ''
        if dummy_tag:  # 회피 중인 더미 개수를 상태 표시줄에 함께 보여준다.
            self.status += dummy_tag
        self.route = []

        # 고속 회전 등으로 방금 RC카를 다시 포착한 첫 확인 프레임(confirm_detection)에서도 시선을 계속 맞춘다.
        if xy is not None and out.state == 'HOLD' and out.reason == 'confirm_detection':
            aim_err = wrap_angle(math.atan2(xy[1] - bot[1], xy[0] - bot[0]) - bot[2])
            self.status = f'{source}  REACQUIRE{dummy_tag}'
            return 0., max(-1.55, min(1.55, 3.6 * aim_err))

        # 양쪽 카메라에서 놓쳤을 때 좌우 화각 경계로 빠르게 빠져나간 경우라면 먼저 짧은 고속 회전을 수행한다.
        if xy is None:
            quick = self.fov_recovery.step_lost(t, bot, grid=self.base_grid)
            if quick is not None:
                turn_cmd, side = quick
                self.status = f'QUICK_PAN  {side}{dummy_tag}'
                return 0., turn_cmd

        if out.state == 'TRACKING':
            goal = xy  # 두 카메라 중 전방을 우선한다.
            self.scan_dir = 1  # 다음에 유실될 때는 다시 왼쪽부터 좌우 스캔을 시작한다.
        elif out.state == 'PREDICTION':
            goal = out.path[0][:2]  # 팀 모듈이 고른 다음 후보까지 이동한다.
            self.status += '  ' + out.forecast.model
        elif out.state == 'SEARCH' or out.reason in ('no_history', 'expired'):
            # 예상 경로로도 찾지 못하면 사용자가 지정한 단일 웨이포인트로 가서 좌우 스캔한다.
            goal = (self.waypoint['x'], self.waypoint['y'])
            if math.dist(bot[:2], goal) < .14:  # 지정한 벽 앞 웨이포인트에 도착했으면
                self.status = 'SEARCH  SCAN' + (f'  DUMMY:{len(self.active_dummies)}' if self.active_dummies else '')
                center_yaw = math.radians(self.waypoint['yaw_deg'])  # 벽을 등지고 바라볼 기준 각도(rad)
                sweep_rad = math.radians(self.waypoint['sweep_deg'])  # 좌우로 회전할 반각(rad)
                target_yaw = center_yaw + self.scan_dir * sweep_rad  # 이번 방향의 목표 회전각
                err = math.remainder(target_yaw - bot[2], math.tau)  # 목표 각도까지 남은 회전량
                if abs(err) < .05:  # 한쪽 끝 각도에 거의 도달하면 반대쪽으로 방향을 바꾼다.
                    self.scan_dir *= -1  # 좌(+1) <-> 우(-1) 반전
                    target_yaw = center_yaw + self.scan_dir * sweep_rad  # 반대쪽 끝 목표 각도
                    err = math.remainder(target_yaw - bot[2], math.tau)  # 새 회전 오차 계산
                # 카메라 영상이 흔들리지 않도록 부드러운 속도(최대 0.65 rad/s)로 좌우 회전만 수행한다.
                return 0., max(-.65, min(.65, 2.4 * err))
            self.status = 'SEARCH  MOVE' + (f'  DUMMY:{len(self.active_dummies)}' if self.active_dummies else '')
        else:
            self.status += '  ' + out.reason
            return 0., 0.

        if not grid.safe(goal):
            # 벽이나 더미 안전 반경 안에 걸친 목표는 가장 가까운 안전한 칸으로 옮긴다.
            candidates = (grid.center((i, j)) for i in range(grid.width)
                          for j in range(grid.height) if grid.safe_cell((i, j)))
            goal = min(candidates, key=lambda p: math.dist(goal, p), default=goal)
        if not grid.safe(bot):
            # 더미를 로봇 바로 코앞으로 옮겼을 때도 멈추지 않도록 가장 가까운 안전 칸부터 빠져나온다.
            escape = min(
                (grid.center((i, j)) for i in range(grid.width)
                 for j in range(grid.height) if grid.safe_cell((i, j))),
                key=lambda p: math.dist(bot[:2], p),
                default=None,
            )
            self.route = [escape] if escape else []
        else:
            self.route = grid.route(bot, goal)  # 벽과 활성 더미를 모두 피해 갈 경로를 구한다.
        if not self.route:
            self.status += '  blocked'
            return 0., 0.
        x, y = self.route[0]
        error = math.remainder(math.atan2(y-bot[1], x-bot[0])-bot[2], math.tau)
        speed = min(.40, math.dist(bot[:2], (x, y))*1.7)
        if xy and math.dist(bot[:2], xy) <= .75 and self.base_grid.line_free(bot, xy):
            speed = 0.  # 벽을 사이에 두고 멈추지 않도록 확인한다.
        return (speed if abs(error) < .32 else 0.), max(-1.8, min(1.8, 4*error))


def main():
    # 원본 좌표와 추적·더미 상태를 실행별 CSV로 남긴다.
    folder = Path(__file__).resolve().parents[1] / 'experiments/runs'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime('sim_%Y%m%d_%H%M%S_%f.csv')
    recording = path.open('x', buffering=1, newline='')
    log = csv.writer(recording)
    log.writerow([
        'sim_s', 'rc_true_x', 'rc_true_y', 'rc_yaw', 'bot_x', 'bot_y', 'bot_yaw',
        'source', 'state', 'speed_mps', 'turn_rad_s', 'observed_x', 'observed_y',
        'dummy_true_x', 'dummy_true_y', 'active_dummies',
    ])
    chase = Chase()
    win = tk.Tk()
    win.title('RC pursuit   /   Gazebo')
    canvas = tk.Canvas(win, width=820, height=652, bg='#142132', highlightthickness=0)
    canvas.pack()
    keys = set()  # 누르고 있는 동안만 주행한다.

    def screen(x, y, *_):
        """지도 좌표(m)를 상단 관찰자 캔버스의 픽셀 좌표로 바꾼다."""
        return 410+(x-2.3)*43, 301-y*43

    def world_from_screen(px, py):
        """상단 지도를 마우스로 클릭했을 때 해당 위치의 지도 좌표(m)를 계산한다."""
        return (px - 410) / 43.0 + 2.3, (301 - py) / 43.0

    def on_key_press(event):
        """단발성 더미 조작 키(M/C)와 연속 주행 키(W/A/S/D/L)를 구분해 처리한다."""
        key = event.keysym.lower()
        if key == 'm':
            chase.cycle_dummy()  # M을 누르면 더미를 다음 시험 위치로 이동
        elif key == 'c':
            chase.clear_dummy()  # C를 누르면 더미를 치움
        else:
            keys.add(key)

    right_drag = {'active': False}  # 우클릭 드래그로 웨이포인트 방향을 바꾸는 중인지 표시

    def on_map_click(event):
        """위쪽 지도 영역을 좌클릭하면 그 위치로 검은 dummy 블록을 즉시 옮긴다."""
        if event.y <= 315:  # 아래쪽 카메라 화면 클릭은 무시하고 위쪽 지도 클릭만 반영한다.
            chase.move_dummy(*world_from_screen(event.x, event.y))

    def on_right_press(event):
        """위쪽 지도를 우클릭하면 완전 유실 탐색 웨이포인트를 그 자리로 옮긴다."""
        if event.y <= 315:
            chase.save_waypoint(*world_from_screen(event.x, event.y))
            right_drag['active'] = True

    def on_right_drag(event):
        """우클릭한 채 드래그하면 탐색 웨이포인트의 기준 시선 방향을 갱신한다."""
        if right_drag['active'] and event.y <= 330:
            wx, wy = chase.waypoint['x'], chase.waypoint['y']
            px, py = screen(wx, wy)
            if math.hypot(event.x - px, event.y - py) >= 8:
                deg = math.degrees(math.atan2(py - event.y, event.x - px))
                chase.save_waypoint(wx, wy, yaw_deg=deg)

    win.bind('<KeyPress>', on_key_press)
    win.bind('<KeyRelease>', lambda e: keys.discard(e.keysym.lower()))
    win.bind('<Button-1>', on_map_click)
    win.bind('<ButtonPress-3>', on_right_press)
    win.bind('<B3-Motion>', on_right_drag)
    win.bind('<ButtonRelease-3>', lambda _e: right_drag.update({'active': False}))
    win.bind('<FocusOut>', lambda e: keys.clear())
    win.bind('<Escape>', lambda e: win.destroy())
    photos = {}

    for line in LINES+[BORDER]:
        canvas.create_line(*[screen(*point(*p)) for p in line],
                           fill='#ffd356' if line is BORDER else '#e6ebf1', width=2)
    for x, label in [(210, 'FRONT'), (620, 'FIXED')]:
        canvas.create_text(x, 327, fill='white', text=label)
    canvas.create_text(
        410, 14, fill='#8cdfff',
        text='W/S/A/D Drive  L Loss  L-Click/M Move dummy  C Clear  R-Click+Drag Set scan waypoint  Esc Exit',
    )

    def tick():
        v = .56*(('w' in keys)-('s' in keys))
        w = 1.9*(('a' in keys)-('d' in keys))
        velocity(chase.rc, v, w) if 'space' not in keys else velocity(chase.rc)
        chase.update('l' in keys, log)
        canvas.delete('live')
        if chase.poses:
            _, rc, bot = chase.poses[-1]
            # 0. 지정된 완전 유실 탐색 웨이포인트와 좌우 스캔 범위(보라색 부채꼴 + 화살표)를 표시한다.
            wpx, wpy = screen(chase.waypoint['x'], chase.waypoint['y'])
            wp_yaw = chase.waypoint['yaw_deg']
            wp_sweep = chase.waypoint['sweep_deg']
            fan_r = 26
            canvas.create_arc(
                wpx-fan_r, wpy-fan_r, wpx+fan_r, wpy+fan_r,
                start=wp_yaw-wp_sweep, extent=wp_sweep*2,
                outline='#d980fa', width=2, tags='live',
            )
            wp_rad = math.radians(wp_yaw)
            canvas.create_line(
                wpx, wpy, wpx+18*math.cos(wp_rad), wpy-18*math.sin(wp_rad),
                fill='#e89bf3', width=2, tags='live',
            )
            canvas.create_oval(wpx-4, wpy-4, wpx+4, wpy+4, fill='#d980fa', outline='white', tags='live')
            # 1. 로봇이 카메라로 기억 중인 더미의 회피 반경(주황 점선 원)을 지도에 표시한다.
            for dx, dy in chase.active_dummies:
                sx, sy = screen(dx, dy)
                rad = (.11 + chase.base_grid.clearance) * 43  # 블록 반경 + 0.75배 축소된 안전 여유
                canvas.create_oval(sx-rad, sy-rad, sx+rad, sy+rad, outline='#ff9f43', width=2, dash=(3, 2), tags='live')
            # 2. 실제 Gazebo 월드에 놓인 검은 dummy 블록 위치(검은 사각형 + 흰 테두리)를 그린다.
            if chase.dummy_true[0] > -2.0:
                dx, dy = screen(*chase.dummy_true)
                canvas.create_rectangle(dx-5, dy-5, dx+5, dy+5, fill='#111318', outline='#ffb347', width=2, tags='live')
            # 3. 더미와 벽을 피해 계산된 터틀봇 경로와 차량들을 그린다.
            if chase.route:
                canvas.create_line(*[screen(*p) for p in [bot]+chase.route], fill='#5edaca', tags='live')
            for p, color in [(CAM, '#50d391'), (bot, '#ff665c'), (rc, '#299eff')]:
                x, y = screen(*p)
                canvas.create_oval(x-5, y-5, x+5, y+5, fill=color, tags='live')
                if len(p) == 3:
                    canvas.create_line(x, y, x+13*math.cos(p[2]), y-13*math.sin(p[2]), fill=color, width=3, tags='live')
        for key, x in [('front', 10), ('fixed', 420)]:
            observation = chase.observations.get(key)
            if observation:
                photos[key] = ImageTk.PhotoImage(observation[1])  # RC카(초록)와 더미(주황) 상자를 표시한다.
                canvas.create_image(x, 342, image=photos[key], anchor='nw', tags='live')
        canvas.create_text(575, 70, text=chase.status, fill='#68efd6', tags='live')
        win.after(33, tick)  # 조종과 화면 갱신을 반복한다.

    try:
        tick()
        win.mainloop()
    finally:
        chase.stop_worker.set()  # 종료할 때 추론 스레드도 함께 정리한다.
        chase.worker.join(timeout=1.)
        velocity(chase.rc)
        velocity(chase.bot)
        recording.close()


if __name__ == '__main__':
    main()
