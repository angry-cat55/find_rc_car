"""교육장 실물 SLAM 지도(OccupancyGrid)를 화면에 띄워 완전 유실 탐색 웨이포인트를 마우스로 지정한다."""

import math  # 좌표 회전 변환과 각도 계산 도구
from pathlib import Path  # 소스·설치 설정 파일 경로 탐색용
import sys  # 실행 인자(--auto-only) 확인용
import tkinter as tk  # SLAM 지도 클릭·드래그 창 표시용

from ament_index_python.packages import get_package_share_path  # 설치된 패키지 config 경로 조회
from geometry_msgs.msg import PointStamped, PoseStamped  # RViz 클릭 점 및 웨이포인트 발행 메시지
from nav_msgs.msg import OccupancyGrid  # map_server가 발행하는 실제 SLAM 지도
import numpy as np  # 지도 격자를 화면 이미지로 빠르게 바꾸는 배열 도구
from PIL import Image, ImageTk  # SLAM 지도를 Tkinter 캔버스 크기로 렌더링하는 도구
import rclpy  # ROS 2 파이썬 기본 도구
from rclpy.executors import ExternalShutdownException  # 종료 예외 처리
from rclpy.node import Node  # ROS 2 노드 기본 클래스
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # 저장된 지도와 설정을 받는 QoS
from rclpy.time import Time  # 최신 TF 조회용
from tf2_ros import Buffer, TransformException, TransformListener  # 로봇 현재 위치 표시용 TF

from mini_project.search_manager import (
    load_real_waypoint, nearest_safe_map_xy, occupancy_to_static_grid, save_real_waypoint, yaw_from_quat,
)  # 웨이포인트 저장·로드 및 안전 위치 보정 도우미

CAMERA_HALF_FOV_DEG = 40.0  # OAK-D 수평 화각(약 75~80도)의 절반 각도


def find_source_yaml():
    """현재 워크스페이스 소스 폴더가 있으면 그 안의 config/search_waypoint.yaml 경로도 함께 찾는다."""
    candidates = [
        Path.cwd() / 'src' / 'mini_project' / 'config' / 'search_waypoint.yaml',
        Path.home() / 'cobot3' / 'src' / 'mini_project' / 'config' / 'search_waypoint.yaml',
    ]  # 자주 실행하는 워크스페이스 위치 후보들
    return [p for p in candidates if p.parent.is_dir()]  # 실제로 폴더가 있는 경로만 추린다.


class SlamWaypointPicker(Node):
    """SLAM 지도를 받아 클릭·드래그로 웨이포인트와 좌우 스캔 범위를 지정·발행하는 노드다."""

    def __init__(self):
        super().__init__('waypoint_picker')  # 노드 이름 설정
        pkg_yaml = get_package_share_path('mini_project') / 'config' / 'search_waypoint.yaml'  # 기본 YAML 경로
        self.pkg_yaml = pkg_yaml  # 패키지 설치 설정 경로 보관
        self.state = load_real_waypoint(pkg_yaml)  # 기존 저장값(또는 sweep_deg=15도 기본값) 로드
        self.map_msg = None  # 수신한 SLAM OccupancyGrid 메시지
        self.static_grid = None  # 벽 안전 거리 보정용 StaticGrid
        self.tf_buffer = Buffer(node=self)  # 로봇 현재 위치 조회용 TF 버퍼
        self.tf_listener = TransformListener(self.tf_buffer, self)  # TF 수신 시작

        latched_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )  # 늦게 켜진 노드도 마지막 지도와 웨이포인트를 받게 하는 설정
        self.create_subscription(OccupancyGrid, 'map', self.receive_map, latched_qos)  # SLAM 지도 구독
        self.create_subscription(PointStamped, '/clicked_point', self.receive_rviz_point, 1)  # RViz Publish Point 연동
        self.wp_pub = self.create_publisher(PoseStamped, 'search_waypoint', latched_qos)  # nav_follow_car로 실시간 전달
        self.latest_rviz_click = None  # RViz에서 찍은 좌표가 들어오면 화면에도 동기화한다.

    def receive_map(self, msg):
        """map_server로부터 SLAM 지도를 한 번 받아 안전 격자를 준비한다."""
        if self.map_msg is None and msg.info.width > 0 and msg.info.height > 0:
            self.map_msg = msg  # 지도 메시지 저장
            self.static_grid = occupancy_to_static_grid(msg, clearance=0.20)  # 안전 바닥 격자 생성

    def receive_rviz_point(self, msg):
        """RViz의 Publish Point로 점을 찍어도 이 창에 똑같이 반영한다."""
        if msg.header.frame_id in ('map', '/map'):
            self.latest_rviz_click = (msg.point.x, msg.point.y)

    def current_robot_pose(self):
        """현재 SLAM 지도 위 터틀봇의 (x, y, yaw_deg)를 구한다(아직 없으면 None)."""
        try:
            tf_msg = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            t = tf_msg.transform.translation
            return (t.x, t.y, math.degrees(yaw_from_quat(tf_msg.transform.rotation)))
        except TransformException:
            return None

    def publish_waypoint(self):
        """저장된 실물 웨이포인트와 스캔 반각을 실행 중인 nav_follow_car 노드에 즉시 보낸다."""
        msg = PoseStamped()  # 표준 위치+방향 메시지 생성
        msg.header.stamp = self.get_clock().now().to_msg()  # 현재 시각 기록
        msg.header.frame_id = 'map'  # SLAM 지도 좌표계 명시
        msg.pose.position.x = float(self.state['x'])  # 가로 위치(m)
        msg.pose.position.y = float(self.state['y'])  # 세로 위치(m)
        msg.pose.position.z = float(self.state['sweep_deg'])  # z 칸을 활용해 좌우 스캔 반각(도)을 함께 전달한다.
        half_rad = math.radians(float(self.state['yaw_deg'])) * 0.5  # 쿼터니언 변환용 절반 각도
        msg.pose.orientation.z = math.sin(half_rad)  # 수평 회전 z 성분
        msg.pose.orientation.w = math.cos(half_rad)  # 수평 회전 w 성분
        self.wp_pub.publish(msg)  # 추적 노드로 발행


def run_gui(node):
    """수신한 SLAM 지도를 화면에 그리고 사용자의 클릭·드래그 저장을 처리한다."""
    info = node.map_msg.info  # SLAM 지도 메타데이터
    w, h, res = info.width, info.height, info.resolution  # 격자 가로·세로 칸 수와 한 칸 크기(m)
    ox, oy = info.origin.position.x, info.origin.position.y  # 지도 원점 위치(m)
    oyaw = yaw_from_quat(info.origin.orientation)  # 지도 원점 회전각(rad)

    # OccupancyGrid 배열을 보기 편한 컬러 지도 이미지(빈 바닥=밝은 남색, 미확인=어두운 회색, 벽=흰색)로 만든다.
    grid_np = np.array(node.map_msg.data, dtype=np.int16).reshape((h, w))
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[:, :] = (24, 36, 52)  # 미확인(-1) 영역 배경색
    rgb[(grid_np >= 0) & (grid_np < 50)] = (44, 68, 98)  # 주행 가능한 빈 바닥 색
    rgb[grid_np >= 50] = (232, 238, 245)  # 박스 벽과 장애물 색
    rgb = np.flipud(rgb)  # 지도 위쪽(+Y)이 화면 위쪽으로 오게 상하 반전

    scale = min(820.0 / max(1, w), 450.0 / max(1, h))  # 창 크기에 딱 맞게 배율 자동 계산
    disp_w, disp_h = max(1, int(round(w * scale))), max(1, int(round(h * scale)))  # 표시 픽셀 크기
    pil_map = Image.fromarray(rgb).resize((disp_w, disp_h), Image.NEAREST)  # 격자가 선명하게 보이도록 확대
    pad_x, pad_y = (860 - disp_w) // 2, (470 - disp_h) // 2  # 캔버스 정중앙 배치 여백

    def world_to_screen(wx, wy):
        """SLAM map 좌표(m)를 화면 캔버스 픽셀로 바꾼다."""
        dx, dy = wx - ox, wy - oy
        gx = (math.cos(oyaw) * dx + math.sin(oyaw) * dy) / res
        gy = (-math.sin(oyaw) * dx + math.cos(oyaw) * dy) / res
        return pad_x + gx * scale, pad_y + (h - gy) * scale

    def screen_to_world(px, py):
        """화면 클릭 픽셀을 SLAM map 좌표(m)로 바꾼다."""
        gx = (px - pad_x) / scale
        gy = h - (py - pad_y) / scale
        lx, ly = gx * res, gy * res
        return ox + math.cos(oyaw) * lx - math.sin(oyaw) * ly, oy + math.sin(oyaw) * lx + math.cos(oyaw) * ly

    # 처음 열렸을 때 아직 미설정 상태면 지도 중앙 근처의 안전한 빈 칸을 초기 미리보기 위치로 잡는다.
    if not node.state['configured']:
        cx, cy = screen_to_world(430, 235)
        sx, sy = nearest_safe_map_xy(node.static_grid, cx, cy)
        node.state['x'], node.state['y'] = round(sx, 3), round(sy, 3)

    win = tk.Tk()
    win.title('실물 SLAM 완전 유실 탐색 웨이포인트 지정 (클릭: 위치 / 드래그: 방향)')
    win.configure(bg='#142132')
    win.attributes('-topmost', True)
    win.after(500, lambda: win.attributes('-topmost', False))

    tk.Label(
        win,
        text='실물 SLAM 지도 위에서 벽을 등질 위치를 클릭하고 바라볼 방향으로 드래그한 뒤 [저장하고 적용]을 누르세요.',
        fg='#8cdfff', bg='#142132', font=('DejaVu Sans', 10, 'bold'), pady=8,
    ).pack()

    canvas = tk.Canvas(win, width=860, height=470, bg='#142132', highlightthickness=0)
    canvas.pack()
    bg_photo = ImageTk.PhotoImage(pil_map)  # 배경 SLAM 지도 이미지
    canvas.create_image(pad_x, pad_y, image=bg_photo, anchor='nw')

    controls = tk.Frame(win, bg='#142132', pady=8)
    controls.pack(fill='x', padx=20)
    yaw_var = tk.DoubleVar(value=node.state['yaw_deg'])
    sweep_var = tk.DoubleVar(value=node.state['sweep_deg'])
    status_var = tk.StringVar()
    dragging = {'active': False}

    def redraw(*_):
        """선택한 웨이포인트 부채꼴과 현재 로봇 위치를 SLAM 지도 위에 다시 그린다."""
        node.state['yaw_deg'] = round(float(yaw_var.get()), 1)
        node.state['sweep_deg'] = round(float(sweep_var.get()), 1)
        canvas.delete('overlay')

        bot = node.current_robot_pose()
        if bot is not None:  # 현재 터틀봇 위치가 확인되면 빨간 점으로 함께 보여준다.
            bx, by = world_to_screen(bot[0], bot[1])
            canvas.create_oval(bx - 6, by - 6, bx + 6, by + 6, fill='#ff665c', outline='white', tags='overlay')

        px, py = world_to_screen(node.state['x'], node.state['y'])
        screen_yaw = node.state['yaw_deg'] - math.degrees(oyaw)  # 지도 원점 회전을 보정한 화면 각도
        sweep = node.state['sweep_deg']
        total_half = min(180.0, sweep + CAMERA_HALF_FOV_DEG)
        cam_r = max(35.0, min(140.0, (1.8 / res) * scale))
        nose_r = cam_r * 0.5

        canvas.create_arc(
            px - cam_r, py - cam_r, px + cam_r, py + cam_r,
            start=screen_yaw - total_half, extent=total_half * 2.0,
            fill='#1e4d5c', outline='#5edaca', dash=(4, 3), tags='overlay',
        )
        canvas.create_arc(
            px - nose_r, py - nose_r, px + nose_r, py + nose_r,
            start=screen_yaw - sweep, extent=sweep * 2.0,
            outline='#ffb347', width=2, tags='overlay',
        )
        rad = math.radians(screen_yaw)
        canvas.create_line(px, py, px + 40 * math.cos(rad), py - 40 * math.sin(rad),
                           fill='#ffda79', width=3, arrow=tk.LAST, tags='overlay')
        canvas.create_oval(px - 6, py - 6, px + 6, py + 6, fill='#ff9f43', outline='white', width=2, tags='overlay')
        status_var.set(
            f"SLAM 좌표: ({node.state['x']:.2f}m, {node.state['y']:.2f}m)  |  "
            f"기준 방향: {node.state['yaw_deg']:.1f}°  |  좌우 회전: ±{sweep:.0f}°"
        )

    def on_press(event):
        wx, wy = screen_to_world(event.x, event.y)
        sx, sy = nearest_safe_map_xy(node.static_grid, wx, wy)
        node.state['x'], node.state['y'] = round(sx, 3), round(sy, 3)
        dragging['active'] = True
        redraw()

    def on_drag(event):
        if dragging['active']:
            wx, wy = screen_to_world(event.x, event.y)
            if math.hypot(wx - node.state['x'], wy - node.state['y']) >= 0.08:
                yaw_var.set(round(math.degrees(math.atan2(wy - node.state['y'], wx - node.state['x'])), 1))
                redraw()

    def save_and_close(*_):
        redraw()
        node.state = save_real_waypoint(node.state, extra_paths=[*find_source_yaml(), node.pkg_yaml])
        node.publish_waypoint()
        rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info(f"실물 탐색 웨이포인트 저장 완료: {node.state}")
        win.destroy()

    def poll_ros():
        """창이 열려 있는 동안에도 TF와 RViz Publish Point 클릭을 계속 받아 화면에 반영한다."""
        rclpy.spin_once(node, timeout_sec=0.01)
        if node.latest_rviz_click is not None:
            sx, sy = nearest_safe_map_xy(node.static_grid, *node.latest_rviz_click)
            node.state['x'], node.state['y'] = round(sx, 3), round(sy, 3)
            node.latest_rviz_click = None
        redraw()
        win.after(150, poll_ros)

    canvas.bind('<ButtonPress-1>', on_press)
    canvas.bind('<B1-Motion>', on_drag)
    canvas.bind('<ButtonRelease-1>', lambda _e: dragging.update({'active': False}))
    tk.Scale(
        controls, from_=-180, to=180, resolution=1, orient='horizontal', length=250,
        label='기준 시선 각도 (°)', variable=yaw_var, command=redraw,
        bg='#142132', fg='white', highlightthickness=0, troughcolor='#243b55',
    ).pack(side='left', padx=8)
    tk.Scale(
        controls, from_=5, to=150, resolution=5, orient='horizontal', length=250,
        label='좌우 회전 반각 (±°)', variable=sweep_var, command=redraw,
        bg='#142132', fg='white', highlightthickness=0, troughcolor='#243b55',
    ).pack(side='left', padx=8)
    tk.Button(
        controls, text='저장하고 적용 (Enter)', command=save_and_close,
        bg='#22c773', fg='black', font=('DejaVu Sans', 11, 'bold'), padx=16, pady=8,
    ).pack(side='right', padx=10)
    tk.Label(win, textvariable=status_var, fg='#68efd6', bg='#142132', font=('DejaVu Sans', 10), pady=4).pack()

    win.bind('<Return>', save_and_close)
    win.bind('<Escape>', lambda _e: win.destroy())
    poll_ros()
    win.mainloop()


def main(args=None):
    """SLAM 지도를 기다려 지정 창을 띄운다(--auto-only일 때는 이미 저장된 경우 바로 종료한다)."""
    auto_only = '--auto-only' in sys.argv  # launch 자동 실행 여부 확인
    pkg_yaml = get_package_share_path('mini_project') / 'config' / 'search_waypoint.yaml'
    if auto_only and load_real_waypoint(pkg_yaml).get('configured', False):
        return 0  # 이미 교육장 SLAM 좌표가 저장되어 있으면 매번 창을 다시 띄우지 않는다.

    rclpy.init(args=args)
    node = None
    try:
        node = SlamWaypointPicker()
        node.get_logger().info('SLAM 지도(map) 수신을 기다리는 중입니다...')
        while rclpy.ok() and node.map_msg is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.map_msg is not None:
            run_gui(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
