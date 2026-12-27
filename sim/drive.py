"""Gazebo 카메라 두 대와 위치를 받아 추적하고 키 입력으로 RC카를 움직인다."""
import math
import csv
from datetime import datetime
from pathlib import Path
import time
import threading  # 영상 처리가 조종 화면을 멈추지 않게 한다.
from collections import deque
import tkinter as tk

import numpy as np
from PIL import Image, ImageTk
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image as Frame
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist

from maze import BORDER, CAM, LINES, SCALE, grid_map, point
from rc_prediction import LostPath
from vision import Vision  # 카메라 영상과 깊이로 RC카 위치를 계산한다.


def stamp(msg):
    t = msg.header.stamp  # 시뮬레이션의 촬영 시각을 초로 바꾼다.
    return t.sec + t.nsec * 1e-9


def velocity(pub, speed=0., turn=0.):
    msg = Twist()  # 전진 속도와 회전 속도만 사용한다.
    msg.linear.x, msg.angular.z = speed, turn
    pub.publish(msg)


class Chase:
    def __init__(self):
        self.node = Node()  # 별도 Gazebo 파티션 안에서만 통신한다.
        self.rc = self.node.advertise('/model/rc/cmd_vel', Twist)
        self.bot = self.node.advertise('/model/turtlebot/cmd_vel', Twist)
        self.poses = deque(maxlen=500)  # 영상 시각과 가장 가까운 자세를 찾는다.
        self.frames = {}
        self.depths = {'front': deque(maxlen=30), 'fixed': deque(maxlen=30)}  # 촬영 시각이 가까운 깊이를 찾는다.
        self.observations = {}  # 카메라별 촬영 시각, 이미지와 계산된 위치다.
        self.vision = Vision()  # 카메라 영상에서 가상 RC카를 찾는다.
        self.vision_error = None  # 영상 처리 실패는 정상 미검출과 구별한다.
        self.stop_worker = threading.Event()
        self.grid = grid_map()
        self.predictor = LostPath()
        self.last = -1.
        self.updated = 0.
        self.status = 'Waiting for cameras'
        self.route = []
        self.index = 0
        self.scan_until = 0.
        self.node.subscribe(Pose_V, '/world/maze/dynamic_pose/info', self.pose)
        for key in ('fixed', 'front'):
            self.node.subscribe(Frame, '/'+key+'/image', lambda m, k=key: self.frames.update({k: m}))
            self.node.subscribe(Frame, '/'+key+'/depth_image', lambda m, k=key: self.depths[k].append(m))
        self.worker = threading.Thread(target=self.process_images, daemon=True)
        self.worker.start()  # 영상 처리는 별도 작업에서 수행한다.

    def process_images(self):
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
                    self.observations[key] = (t, image, target)
                    worked = True
                if not worked:
                    self.stop_worker.wait(.01)
        except Exception as error:
            self.vision_error = str(error)  # 추론이 실패하면 아래에서 정지한다.

    def pose(self, msg):
        poses = {}
        for p in msg.pose:
            if p.name in ('rc', 'turtlebot'):
                q = p.orientation
                poses[p.name] = (p.position.x, p.position.y, 2*math.atan2(q.z, q.w))
        if len(poses) == 2:
            self.poses.append((stamp(msg), poses['rc'], poses['turtlebot']))

    def update(self, hide=False, log=None):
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
                    source = ''  # L을 누르는 동안 양쪽 카메라의 관측을 가린다.
                xy = obs[source][2][1] if source else None  # 좌표는 RGB-D에서 계산한 추정값이다.
                speed, turn = self.plan(t, xy, bot, source)
                velocity(self.bot, speed, turn)
                if log:
                    log.writerow([t, *rc, *bot, source, self.status.strip(), speed, turn,
                                  *(xy if xy else ('', ''))])
                return
        if time.monotonic()-self.updated > 1.:
            self.predictor.reset()  # 영상 중단을 유실 예측으로 오인하지 않는다.
            self.status, self.route = 'Waiting for cameras', []
            velocity(self.bot)

    def plan(self, t, xy, bot, source):
        out = self.predictor.frame(t, xy, bot, self.grid, healthy=True)
        self.status = source + '  ' + out.state
        self.route = []
        if out.state == 'TRACKING':
            goal = xy  # 두 카메라 중 전방을 우선한다.
            self.scan_until = 0.
        elif out.state == 'PREDICTION':
            goal = out.path[0][:2]  # 팀 모듈이 고른 다음 후보까지 이동한다.
            self.status += '  ' + out.forecast.model
        elif out.state == 'SEARCH' or out.reason in ('no_history', 'expired'):
            # 칸막이 아래와 양쪽 통로를 번갈아 살핀다.
            spots = [point(582, 477), point(493, 330), point(671, 330)]
            goal = spots[self.index]
            self.status = 'SEARCH  '+str(self.index+1)
            if math.dist(bot[:2], goal) < .13:
                if not self.scan_until:
                    self.scan_until = t+math.tau/1.2  # 도착하면 한 바퀴 돌며 살핀다.
                if t >= self.scan_until:
                    self.index = (self.index+1) % len(spots)
                    self.scan_until = 0.
                return 0., 1.2
        else:
            self.status += '  ' + out.reason
            return 0., 0.

        if not self.grid.safe(goal):
            # 경계에 붙은 차는 가장 가까운 안전한 칸까지만 따라간다.
            candidates = (self.grid.center((i,j)) for i in range(self.grid.width)
                          for j in range(self.grid.height) if self.grid.safe_cell((i,j)))
            goal = min(candidates, key=lambda p: math.dist(goal, p))
        self.route = self.grid.route(bot, goal)  # 칸막이를 피해 갈 경로를 구한다.
        if not self.route:
            self.status += '  blocked'
            return 0., 0.
        x, y = self.route[0]
        error = math.remainder(math.atan2(y-bot[1], x-bot[0])-bot[2], math.tau)
        speed = min(.40, math.dist(bot[:2], (x,y))*1.7)
        if xy and math.dist(bot[:2], xy) <= .75 and self.grid.line_free(bot, xy):
            speed = 0.  # 벽을 사이에 두고 멈추지 않도록 확인한다.
        return (speed if abs(error) < .32 else 0.), max(-1.8, min(1.8, 4*error))


def main():
    # 원본 좌표와 추적 상태를 실행별 CSV로 남긴다.
    folder = Path(__file__).resolve().parents[1] / 'experiments/runs'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime('sim_%Y%m%d_%H%M%S_%f.csv')
    recording = path.open('x', buffering=1, newline='')
    log = csv.writer(recording)
    log.writerow(['sim_s','rc_true_x','rc_true_y','rc_yaw','bot_x','bot_y','bot_yaw',
                  'source','state','speed_mps','turn_rad_s','observed_x','observed_y'])
    chase = Chase()
    win = tk.Tk()
    win.title('RC pursuit   /   Gazebo')
    canvas = tk.Canvas(win, width=820, height=652, bg='#142132', highlightthickness=0)
    canvas.pack()
    keys = set()  # 누르고 있는 동안만 주행한다.
    win.bind('<KeyPress>', lambda e: keys.add(e.keysym.lower()))
    win.bind('<KeyRelease>', lambda e: keys.discard(e.keysym.lower()))
    win.bind('<FocusOut>', lambda e: keys.clear())
    win.bind('<Escape>', lambda e: win.destroy())
    photos = {}

    def screen(x, y, *_):
        return 410+(x-2.3)*43, 301-y*43  # 지도 좌표를 화면에 표시한다.

    for line in LINES+[BORDER]:
        canvas.create_line(*[screen(*point(*p)) for p in line],
                           fill='#ffd356' if line is BORDER else '#e6ebf1', width=2)
    for x, label in [(210,'FRONT'), (620,'FIXED')]:
        canvas.create_text(x, 327, fill='white', text=label)
    canvas.create_text(410, 14, fill='#8cdfff', text='W / S   Drive     A / D   Turn     Space   Brake     L   Simulate loss     Esc   Exit')

    def tick():
        v = .56*(('w' in keys)-('s' in keys))
        w = 1.9*(('a' in keys)-('d' in keys))
        velocity(chase.rc, v, w) if 'space' not in keys else velocity(chase.rc)
        chase.update('l' in keys, log)
        canvas.delete('live')
        if chase.poses:
            _, rc, bot = chase.poses[-1]
            if chase.route:
                canvas.create_line(*[screen(*p) for p in [bot]+chase.route], fill='#5edaca', tags='live')
            for p, color in [(CAM,'#50d391'), (bot,'#ff665c'), (rc,'#299eff')]:
                x, y = screen(*p)
                canvas.create_oval(x-5,y-5,x+5,y+5,fill=color,tags='live')
                if len(p)==3:
                    canvas.create_line(x,y,x+13*math.cos(p[2]),y-13*math.sin(p[2]),fill=color,width=3,tags='live')
        for key, x in [('front',10), ('fixed',420)]:
            observation = chase.observations.get(key)
            if observation:
                photos[key] = ImageTk.PhotoImage(observation[1])  # 탐지 상자와 거리를 표시한다.
                canvas.create_image(x,342,image=photos[key],anchor='nw',tags='live')
        canvas.create_text(575,70,text=chase.status,fill='#68efd6',tags='live')
        win.after(33,tick)  # 조종과 화면 갱신을 반복한다.

    try:
        tick()
        win.mainloop()
    finally:
        velocity(chase.rc)
        velocity(chase.bot)
        chase.stop_worker.set()  # 추론 작업을 종료한다.
        chase.worker.join()  # 추론이 끝난 뒤 Python을 종료한다.
        recording.close()


if __name__ == '__main__':
    main()
