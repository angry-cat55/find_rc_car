"""실습처럼 도킹·언도킹하고, 전방 카메라에 보이는 RC카를 Nav2로 따라간다."""

from collections import deque  # 최근에 도착한 도킹 상태만 보관한다.
import math  # 지도 위 거리와 방향을 계산한다.
import time  # 영상이 끊겼는지와 목표 전송 간격을 잰다.

import rclpy
from action_msgs.msg import GoalStatus  # 결과 응답이 늦을 때도 목표가 끝났는지 상태로 확인한다.
from ament_index_python.packages import get_package_share_path  # 추적 전용 Nav2 설정을 찾는다.
from geometry_msgs.msg import PointStamped, PoseStamped  # 시각과 좌표계가 붙은 RC카 및 탐색 웨이포인트 위치
from irobot_create_msgs.msg import DockStatus  # 도킹 여부와 로봇이 확인한 시각
from lifecycle_msgs.srv import GetState  # AMCL과 Nav2의 준비 상태를 확인한다.
from nav_msgs.msg import OccupancyGrid  # 웹캠이 계산한 위치가 주행할 수 있는 지도에 있는지 확인한다.
from nav2_msgs.action import Spin  # 웨이포인트에서 사용할 느린 Nav2 회전 액션
from builtin_interfaces.msg import Duration  # 회전의 제한 시간
from rclpy.action import ActionClient  # 별도의 느린 회전 서버에 요청한다.
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # 마지막 도킹 상태도 받는다.
from rclpy.signals import SignalHandlerOptions  # Ctrl+C 때 Nav2 목표를 먼저 취소한다.
from rclpy.time import Time
from std_msgs.msg import Bool  # 전방 카메라에서 더미의 거리를 확인했는지 받는다.
import tf2_geometry_msgs  # PointStamped를 TF로 변환할 수 있게 등록한다.
from tf2_ros import Buffer, TransformException, TransformListener
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator
from mini_project.search_manager import (
    RealSearchManager, load_real_waypoint, yaw_from_quat,
)  # 유실 시 CV/CTRV 예상 경로 이동과 지정 웨이포인트 좌우 스캔 관리자
from mini_project.webcam_goal import map_cell, nearby_free_goal  # 웹캠 위치와 접근 지점을 지도에서 확인한다.


def wait_state(node, name):
    """서비스가 실제로 응답하고 원하는 상태가 될 때까지 기다린다."""
    client = node.create_client(GetState, f'{name}/get_state')
    # Nav2가 켜진 뒤에도 상태 응답이 밀릴 수 있어 추적 시작 전에 한 번 더 기다릴 여유를 둔다.
    timeout = 90.0 if name == 'bt_navigator' else 45.0
    deadline = time.monotonic() + timeout
    state = '서비스 연결 대기'  # 실패 시 마지막으로 확인한 상황을 출력한다.
    try:
        while rclpy.ok():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'{name} 상태 확인 시간 초과 (마지막 상태 {state}).')
            node.get_logger().info(f'{name} 준비를 기다리는 중입니다.', throttle_duration_sec=5.0)
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(GetState.Request())
                # 늦은 응답도 받을 수 있도록 남은 준비 시간 동안 같은 요청을 유지한다.
                remaining = max(0.0, deadline - time.monotonic())
                rclpy.spin_until_future_complete(node, future, timeout_sec=remaining)
                if future.done():
                    state = future.result().current_state.label
                    if state == 'active':
                        return state
                else:
                    state = '응답 지연'
                    client.remove_pending_request(future)  # 끝난 요청은 더 이상 기다리지 않는다.
                # 센서 메시지가 오면 spin_once가 즉시 끝나므로 실제 경과 시간으로 간격을 지킨다.
                retry_at = time.monotonic() + 0.5
                while rclpy.ok() and (remaining := retry_at - time.monotonic()) > 0:
                    rclpy.spin_once(node, timeout_sec=remaining)  # 기다리는 동안에도 TF와 영상을 받는다.
    finally:
        node.destroy_client(client)
    raise ExternalShutdownException()


def wait_tf(node, buffer, target, source):
    """정해진 초를 자는 대신 두 좌표계가 실제로 연결될 때까지 기다린다."""
    while rclpy.ok():
        if buffer.can_transform(target, source, Time()):
            return
        node.get_logger().info(f'TF {target} <- {source} 기다리는 중입니다.',
                               throttle_duration_sec=5.0)
        rclpy.spin_once(node, timeout_sec=0.2)
    raise ExternalShutdownException()


def wait_dock_status(node, statuses, newer_than=-1, expected=None):
    """저장된 상태를 읽고, 도킹 동작 후에는 동작 전보다 새 상태를 확인한다."""
    deadline = time.monotonic() + 10.0
    first_sample = None
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        samples = [(stamp, state) for stamp, state in statuses if stamp > newer_than]
        if not samples:
            continue
        if first_sample is None:
            first_sample = time.monotonic()
        if time.monotonic() - first_sample < 1.0:
            continue  # 여러 발행자가 보낸 저장 상태를 수신할 시간을 준다.

        latest_stamp, state = max(samples)
        # 오래된 발행 기록은 제외하고, 최신 시각 부근의 상태끼리 비교한다.
        recent_states = {value for stamp, value in samples if latest_stamp - stamp <= 1_000_000_000}
        if len(recent_states) > 1:
            node.get_logger().warning('도킹 상태 발행자들의 값이 서로 다릅니다.',
                                      throttle_duration_sec=3.0)
            continue
        # 시작할 때는 도킹 여부를 읽고, 이동 후에는 요청한 상태인지 확인한다.
        if expected is None or state == expected:
            return latest_stamp, state
    raise RuntimeError('도킹 상태를 확인하지 못했습니다. 다음 이동을 시작하지 않습니다.')


def prepare_robot(args=None):
    """도크에서 언도킹한 뒤 출발 좌표를 설정하고 지도 연결을 확인한다."""
    rclpy.init(args=args)
    node = TurtleBot4Navigator()
    statuses = deque(maxlen=64)  # 여러 발행자에서 받은 상태와 확인 시각을 기억한다.

    def receive_dock_status(msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        statuses.append((stamp, msg.is_docked))

    # 실습 API의 일반 구독은 이후에 새로 발행된 메시지를 받는다.
    # 이 구독은 현재 로봇이 저장해 둔 마지막 메시지까지 받는다.
    dock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)  # 이 노드에서 로봇의 TF를 받는다.
    try:
        x = node.declare_parameter('initial_x', 0.0).value
        y = node.declare_parameter('initial_y', 0.0).value
        yaw = node.declare_parameter('initial_yaw_deg', 180.0).value
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError('초기 위치와 각도는 유효한 숫자여야 합니다.')

        wait_state(node, 'map_server')  # 실습의 자동 시작이 맵을 열 때까지 기다린다.
        wait_state(node, 'amcl')  # 위치 추정이 준비되기 전에는 로봇을 움직이지 않는다.
        node.info('맵과 AMCL이 활성화됐습니다.')
        status_sub = node.create_subscription(DockStatus, 'dock_status', receive_dock_status, dock_qos)
        node.info('로봇의 도킹 상태를 기다리는 중입니다.')
        stamp, started_docked = wait_dock_status(node, statuses)
        if not started_docked:  # 도크 밖에서 시작하면 먼저 도킹한다.
            node.info('도크 밖에 있어 먼저 도킹합니다.')
            node.dock()
            stamp, _ = wait_dock_status(node, statuses, newer_than=stamp, expected=True)
        node.info('도킹을 확인했습니다. 언도킹합니다.')
        node.undock()  # 두 경우 모두 도크에서 한 번만 출발한다.
        wait_dock_status(node, statuses, newer_than=stamp, expected=False)  # 실제로 나온 뒤에 위치를 설정한다.
        node.destroy_subscription(status_sub)  # 출발 준비가 끝나면 구독을 해제한다.

        wait_tf(node, buffer, 'odom', 'base_link')  # 로봇이 보내는 위치 정보를 확인한다.
        auto_pose = node.declare_parameter('auto_initial_pose', True).value
        if auto_pose:  # 기본 실행에서는 두 경우 모두 도크 앞 좌표를 자동 적용한다.
            node.info(f'언도킹 위치를 맵에 설정합니다. x={x}, y={y}, 각도={yaw}도')
            node.setInitialPose(node.getPoseStamped([x, y], yaw))  # 로봇을 돌리는 명령은 아니다.
        else:
            node.info('지도 위치를 기다립니다. RViz의 2D Pose Estimate로 현재 위치와 방향을 지정해 주세요.')
        wait_tf(node, buffer, 'map', 'base_link')  # AMCL이 맵과 로봇을 연결해야 다음으로 간다.
        node.info('위치 추정이 준비됐습니다. Nav2와 RC카 탐지를 시작합니다.')
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1  # 준비 도중 종료되면 launch에서 추적을 시작하지 않는다.
    except RuntimeError as error:
        node.error(str(error))
        return 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


def approach_pose(robot_x, robot_y, car_x, car_y, stop_distance):
    """로봇과 차 사이에서 차와 지정한 거리만큼 떨어진 지도 좌표를 구한다."""
    dx, dy = car_x - robot_x, car_y - robot_y
    distance = math.hypot(dx, dy)
    if distance <= stop_distance:
        return None  # 이미 가까우면 이동 목표를 만들지 않는다.
    scale = (distance - stop_distance) / distance  # 차까지 가는 선에서 멈출 지점을 찾는다.
    return robot_x + dx * scale, robot_y + dy * scale, math.degrees(math.atan2(dy, dx))


def yaw_degrees(rotation):
    """TF의 회전에서 지도 위 로봇 방향을 구한다."""
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


class NavFollowCar(TurtleBot4Navigator):
    def __init__(self):
        super().__init__()
        self.stop_distance = self.declare_parameter('stop_distance', 0.75).value
        self.lost_seconds = self.declare_parameter('lost_seconds', 0.5).value
        self.webcam_lost_seconds = 2.0  # 출동 중 고정 웹캠 검출이 잠깐 끊겨도 기다린다.
        if not all(math.isfinite(v) and v > 0 for v in (self.stop_distance, self.lost_seconds)):
            raise ValueError('정차 거리와 RC카 유실 시간은 0보다 커야 합니다.')

        self.buffer = Buffer(node=self)
        self.waypoint_spin_client = ActionClient(self, Spin, 'waypoint_spin')  # 느린 회전만 따로 요청한다.
        self.listener = TransformListener(self.buffer, self)  # 카메라와 로봇 위치를 map으로 바꾼다.
        self.create_subscription(PointStamped, 'object_depth/target_3d', self.receive_target, 1)
        self.dummy_unresolved = True  # 첫 거리 영상이 준비되기 전까지 이동을 보류한다.
        self.create_subscription(Bool, 'object_depth/dummy_unresolved', self.receive_depth_status, 1)
        self.webcam_enabled = self.declare_parameter('webcam', True).value
        self.webcam_target = None
        self.ready_stamp = 0  # Nav2가 준비된 시각보다 오래된 웹캠 영상은 무시한다.
        self.static_map = None
        self.onboard_tracking = False  # 현재 전방 카메라가 추적을 맡고 있는지 기억한다.
        self.last_onboard_candidate = 0  # 전방 카메라에 연속해서 보일 때만 추적을 넘긴다.
        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # 유실 예측(CV/CTRV)과 웨이포인트 안전 검사를 위해 SLAM 지도는 항상 받아 둔다.
        self.create_subscription(OccupancyGrid, 'map', self.receive_static_map, latched_qos)
        if self.webcam_enabled:
            self.create_subscription(PointStamped, 'webcam/target_map', self.receive_webcam_target, 1)
        wp_yaml = get_package_share_path('mini_project') / 'config/search_waypoint.yaml'
        self.search = RealSearchManager(load_real_waypoint(wp_yaml))  # 유실 예측 및 단일 웨이포인트 스캔 관리자
        # 클릭 지정 창(pick_waypoint)에서 저장 즉시 보내는 새 웨이포인트도 실시간으로 받는다.
        self.create_subscription(PoseStamped, 'search_waypoint', self.receive_search_waypoint, latched_qos)
        self.last_recorded_stamp = 0  # 같은 카메라 프레임을 예측기에 중복 입력하지 않도록 기억한다.
        self.active_mode = 'idle'  # 현재 실행 중인 동작 종류(track / predict / waypoint_move / waypoint_scan)
        self.target = None  # 새 영상에서 찾은 카메라 기준 RC카 위치
        self.last_tf_ok = -math.inf  # 마지막 좌표 변환 성공 시각
        self.latest_stamp = 0  # 뒤늦게 온 옛 영상은 무시한다.
        self.tree = str(get_package_share_path('mini_project') / 'behavior_trees/follow_car.xml')
        self.last_sent = -math.inf  # Nav2에 목표를 다시 보내는 간격을 제한한다.
        self.last_goal = None  # 최근에 보낸 목표의 지도 좌표
        self.active_goal = False  # 현재 우리가 보낸 목표가 실행 중인지 기억한다.
        self.cancel_requested = False  # 같은 목표에 취소 요청을 반복하지 않는다.
        self.cancel_future = None  # 응답을 기다리는 동안에도 영상과 Nav2 결과를 계속 읽는다.
        self.cancel_retry_at = 0.0

    def receive_static_map(self, msg):
        if msg.header.frame_id == 'map':
            self.static_map = msg
            self.search.set_map(msg)  # 예측 경로와 탐색 웨이포인트가 벽을 피하도록 격자를 갱신한다.

    def receive_search_waypoint(self, msg):
        """지정 창에서 새로 찍은 완전 유실 탐색 웨이포인트와 좌우 스캔 반각을 즉시 적용한다."""
        yaw_deg = math.degrees(yaw_from_quat(msg.pose.orientation))  # 바라볼 기준 각도(도)
        sweep_deg = msg.pose.position.z if msg.pose.position.z > 0.0 else None  # z에 실어 보낸 좌우 스캔 반각
        self.search.set_waypoint(msg.pose.position.x, msg.pose.position.y, yaw_deg, sweep_deg)
        self.get_logger().info(
            f'완전 유실 탐색 웨이포인트 적용: x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}, '
            f'기준={yaw_deg:.1f}도, 좌우=±{self.search.waypoint["sweep_deg"]:.0f}도'
        )

    def receive_webcam_target(self, msg):
        if Time.from_msg(msg.header.stamp).nanoseconds <= self.ready_stamp:
            return  # 준비 중에 찍힌 웹캠 좌표로 출발하지 않는다.
        if msg.header.frame_id == 'map' and all(math.isfinite(v) for v in (msg.point.x, msg.point.y)):
            self.webcam_target = msg  # 웹캠 노드가 이미 지도 좌표로 바꾼 점이다.
            self.get_logger().info(f'고정 웹캠 RC카 좌표 수신. x={msg.point.x:.2f}, y={msg.point.y:.2f}',
                                   throttle_duration_sec=3.0)

    def receive_target(self, msg):
        if not self.search.seen_car:
            return  # 웹캠으로 시작하기 전에는 전방 카메라의 RC카 좌표를 저장하지 않는다.
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.latest_stamp:
            return  # 이미 확인한 영상보다 늦게 도착한 과거 위치는 버린다.
        self.latest_stamp = stamp
        p = msg.point
        if msg.header.frame_id and p.z > 0 and all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.target = msg
        else:
            self.target = None  # 이번 영상에서 차를 잃으면 바로 멈추도록 한다.

    def receive_depth_status(self, msg):
        self.dummy_unresolved = msg.data  # 더미가 보이는데 거리가 없으면 정지한다.

    def waypoint_spin(self, angle):
        """느린 Nav2 Spin도 기존 목표 취소·결과 처리와 같은 방식으로 사용한다."""
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        goal.time_allowance = Duration(sec=30)  # 느린 회전과 넓은 스캔을 고려한다.
        future = self.waypoint_spin_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warning('웨이포인트 회전 요청이 거절됐습니다.')
            return False
        self.goal_handle = handle
        self.result_future = handle.get_result_async()  # RC카 발견 시 기존 취소 로직이 사용한다.
        return True

    def cancel_goal(self):
        if self.active_goal and not self.cancel_requested:
            self.cancel_requested = True
            self.last_goal = None  # 다음에 새로 찾은 RC카를 따라갈 수 있게 한다.
            self.get_logger().info('Nav2 이동 목표를 취소합니다.')
            self.send_cancel_request()

    def send_cancel_request(self):
        """취소 응답이 들어올 때까지 제어 루프를 막지 않는다."""
        self.cancel_future = self.goal_handle.cancel_goal_async()
        self.cancel_retry_at = time.monotonic() + 1.0

    def update_goal(self):
        terminal_states = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
        if self.active_goal and (self.result_future.done() or self.goal_handle.status in terminal_states):
            status = self.goal_handle.status
            if self.result_future.done() and self.isTaskComplete():
                status = self.status  # 결과가 들어왔으면 최종 결과를 사용한다.
            finished_mode = self.active_mode  # 방금 끝난 동작 종류를 기억한다.
            self.active_goal = False
            self.active_mode = 'idle'
            self.cancel_requested = False
            if finished_mode == 'quick_pan':  # 단발 시야 이탈 빠른 회전이 끝났는데도 못 찾았으면
                self.search.finish_quick_pan()  # 다음 주기부터 곧바로 CV/CTRV 예상 경로 이동으로 넘긴다.
            if self.cancel_future is not None and not self.cancel_future.done():
                self.cancel_future.cancel()
            self.cancel_future = None
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.last_goal = None  # 다음 유효한 관측이 들어오면 다시 시도할 수 있다.

        now = time.monotonic()
        if self.cancel_requested:
            if now >= self.cancel_retry_at:
                if not self.cancel_future.done():
                    self.cancel_future.cancel()  # 지난 응답이 유실됐으면 같은 목표의 취소를 다시 보낸다.
                    self.send_cancel_request()
                elif not self.cancel_future.result().goals_canceling:
                    self.send_cancel_request()
            return  # 취소가 확인되기 전에는 새 목표를 보내지 않는다.

        if self.dummy_unresolved:
            self.cancel_goal()  # 웹캠 접근과 웨이포인트 탐색도 함께 멈춘다.
            self.get_logger().warning('깊이 영상 또는 더미 거리 확인 대기 중', throttle_duration_sec=3.0)
            return

        # 카메라가 찍은 시각부터 계산해 전송과 탐지에 걸린 시간까지 포함한다.
        age = (self.get_clock().now().nanoseconds - self.latest_stamp) / 1e9
        if self.target is not None and not -0.1 <= age <= self.lost_seconds:
            self.get_logger().warning(f'카메라 목표 시각이 현재 시각과 {age:.2f}초 차이 납니다.',
                                      throttle_duration_sec=5.0)
        car = None
        if self.target is None or not -0.1 <= age <= self.lost_seconds:
            self.target = None
            self.last_onboard_candidate = 0
        else:
            try:
                car = self.buffer.transform(self.target, 'map').point  # 전방 카메라의 새 위치를 쓴다.
            except TransformException:
                self.get_logger().warning('전방 카메라의 지도 좌표를 기다리는 중입니다.',
                                          throttle_duration_sec=5.0)
                if self.onboard_tracking and age <= 0.25 and now - self.last_tf_ok <= 0.25:
                    return  # 바로 직전까지 좌표가 유효했다면 잠깐 들어올 TF를 기다린다.
        if car is not None and not self.onboard_tracking:
            # 웹캠에서 전방 카메라로 넘길 때 연속 검출을 확인한다.
            previous_stamp = self.last_onboard_candidate
            self.last_onboard_candidate = self.latest_stamp
            # 같은 프레임을 여러 번 읽거나 한 프레임만 탐지된 경우에는 전환하지 않는다.
            if not previous_stamp or not 0 < self.latest_stamp - previous_stamp <= 500_000_000:
                car = None

        if car is not None:
            self.last_tf_ok = now
            if not self.onboard_tracking:
                self.onboard_tracking = True
                self.last_goal = None  # 웹캠 목표는 전방 카메라의 첫 목표로 바로 바꾼다.
                self.last_sent = -math.inf
                self.get_logger().info('터틀봇 전방 카메라로 추적을 이어갑니다.')

        webcam_car = None
        if self.webcam_target is not None:
            stamp = Time.from_msg(self.webcam_target.header.stamp).nanoseconds
            webcam_age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if -0.1 <= webcam_age <= self.webcam_lost_seconds:
                webcam_car = self.webcam_target.point

        using_webcam = car is None and webcam_car is not None
        if not self.search.seen_car and not using_webcam:
            return  # 시작 전에는 전방 단독 추적이나 유실 탐색을 실행하지 않는다.
        if using_webcam:
            if self.onboard_tracking:
                if now - self.last_tf_ok < 0.6:
                    return  # 전방 카메라 검출이 잠깐 흔들릴 때 목표를 두 센서 사이에서 바꾸지 않는다.
                self.onboard_tracking = False
                self.last_onboard_candidate = 0
                self.last_goal = None
                self.last_sent = -math.inf
                self.get_logger().info('전방에서 놓친 RC카가 고정 웹캠에 보여 다시 접근합니다.')
            car = webcam_car
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            self.get_logger().warning('로봇의 지도 좌표를 기다리는 중입니다.',
                                      throttle_duration_sec=5.0)
            self.cancel_goal()
            return
        robot = transform.translation
        robot_yaw_deg = yaw_degrees(transform.rotation)  # 지도 기준 현재 로봇 각도(도)
        robot_pose_rad = (robot.x, robot.y, math.radians(robot_yaw_deg))  # 예측기에 넣을 (x, y, rad)

        if car is None:
            # 0단계(좌우 화각 이탈 빠른 회전) -> 1단계(CV/CTRV 예상 경로) -> 2단계(지정 웨이포인트 좌우 스캔) 순서로 대응한다.
            action, target_data, detail = self.search.step_lost(now, robot_pose_rad)
            if action == 'QUICK_PAN':
                if self.active_goal and self.active_mode != 'quick_pan':
                    self.cancel_goal()  # 직전 전진 주행을 즉시 멈추고 제자리 빠른 회전으로 전환한다.
                    return
                if self.active_goal:
                    return  # 이미 단발 빠른 회전(Spin)이 돌고 있으면 완료 또는 재발견까지 유지한다.
                if not self.spin_client.server_is_ready():
                    return
                self.last_sent = now
                self.last_goal = None
                # 시야에서 빠르게 벗어난 경우 기존 Nav2 회전 속도를 유지한다.
                if self.spin(spin_dist=float(target_data), time_allowance=2):
                    self.active_goal = True
                    self.active_mode = 'quick_pan'
                    self.get_logger().info(
                        f'좌우 화각 이탈 감지({detail}): 예상 경로 이동 전 {math.degrees(float(target_data)):.0f}도 빠른 회전으로 재탐색합니다.'
                    )
                return
            if action == 'HOLD':
                return  # 0.6초 이내의 아주 짧은 깜빡임은 직전 동작을 유지한다.
            if action == 'WAIT':
                if detail == 'first_detection':
                    return  # 첫 발견 전에는 주행과 회전 명령을 보내지 않는다.
                self.last_goal = None
                self.cancel_goal()
                self.get_logger().info(
                    'RC카 완전 유실: 탐색 웨이포인트가 아직 지정되지 않아 대기합니다(pick_waypoint로 지정 가능).',
                    throttle_duration_sec=5.0,
                )
                return
            if action in ('PREDICT', 'WAYPOINT_MOVE'):
                if self.active_goal and self.active_mode in ('waypoint_scan', 'quick_pan'):
                    self.cancel_goal()  # 제자리 회전(Spin) 중이었다면 먼저 회전을 멈춘 뒤 이동한다.
                    return
                goal = target_data  # (목표 x, 목표 y, 목표 yaw_deg)
                if now - self.last_sent < 0.4:
                    return
                if self.last_goal is not None and math.dist(goal[:2], self.last_goal[:2]) < 0.12:
                    if self.active_goal:
                        return  # 이미 같은 예상 지점 또는 웨이포인트로 이동 중이면 유지한다.
                if not self.nav_to_pose_client.server_is_ready():
                    return
                self.last_sent = now
                pose = self.getPoseStamped(goal[:2], goal[2])
                previous = self.goal_handle
                if not self.goToPose(pose, behavior_tree=self.tree):
                    self.goal_handle = previous
                    self.cancel_goal()
                    return
                self.active_goal = True
                self.active_mode = 'predict' if action == 'PREDICT' else 'waypoint_move'
                self.last_goal = goal
                if action == 'PREDICT':
                    self.get_logger().info(f'RC카 유실: {detail} 예상 경로로 추적 이동합니다.', throttle_duration_sec=2.0)
                else:
                    self.get_logger().info(
                        f'예상 경로 종료: 지정 웨이포인트({goal[0]:.2f}, {goal[1]:.2f})로 이동합니다.',
                        throttle_duration_sec=3.0,
                    )
                return
            if action == 'WAYPOINT_SCAN':
                if self.active_goal and self.active_mode != 'waypoint_scan':
                    self.cancel_goal()  # 주행 목표가 남아 있으면 먼저 종료한 뒤 제자리 스캔을 시작한다.
                    return
                if self.active_goal:
                    return  # 이번 방향의 좌/우 회전(Spin)이 끝날 때까지 기다린다(카메라 발견 시 즉시 취소됨).
                if now - self.last_sent < 0.3 or not self.waypoint_spin_client.server_is_ready():
                    return
                self.last_sent = now
                self.last_goal = None
                # 넓은 좌우 스캔도 느린 속도에서 끝낼 수 있도록 충분히 기다린다.
                if self.waypoint_spin(float(target_data)):
                    self.active_goal = True
                    self.active_mode = 'waypoint_scan'
                    self.get_logger().info(f'웨이포인트 좌우 스캔 회전 중 ({detail})', throttle_duration_sec=3.0)
                return
            return

        # 카메라(전방 또는 웹캠)에서 새 프레임으로 RC카가 확인되면 예측기·방위각 이력에 한 번만 기록한다.
        if using_webcam and map_cell(self.static_map, car.x, car.y) is None:
            self.get_logger().warning('웹캠 좌표가 지도 밖이거나 지도를 아직 받지 못했습니다.',
                                      throttle_duration_sec=5.0)
            self.cancel_goal()
            return  # 지도 밖의 좌표로 숨바꼭질을 시작하지 않는다.
        obs_stamp = Time.from_msg(self.webcam_target.header.stamp).nanoseconds if using_webcam else self.latest_stamp
        if obs_stamp != self.last_recorded_stamp:
            if not self.search.seen_car:
                self.latest_stamp = obs_stamp  # 시작보다 먼저 찍힌 전방 영상은 늦게 도착해도 버린다.
                self.get_logger().info('고정 웹캠에서 RC카 첫 발견! 숨바꼭질을 시작합니다.')
            self.last_recorded_stamp = obs_stamp
            self.search.observe_car(now, (car.x, car.y), robot_pose_rad, using_webcam=using_webcam)

        if self.active_goal and self.active_mode in ('waypoint_scan', 'quick_pan'):
            self.cancel_goal()  # 빠른 회전 또는 스캔 중 RC카를 발견하면 즉시 회전을 멈추고 추적으로 복귀한다.
            return

        goal = approach_pose(robot.x, robot.y, car.x, car.y, self.stop_distance)
        if goal is None and using_webcam:
            # 이미 가까우면 더 전진하지 않고 차가 전방 카메라에 들어오도록 방향만 맞춘다.
            yaw = math.degrees(math.atan2(car.y - robot.y, car.x - robot.x))
            if abs(math.remainder(yaw - yaw_degrees(transform.rotation), 360.0)) > 15.0:
                goal = (robot.x, robot.y, yaw)
        if goal is None:
            self.cancel_goal()
            self.get_logger().info('RC카 앞 정차 거리 안에 있습니다.', throttle_duration_sec=5.0)
            return
        if using_webcam:
            original_goal = goal  # 기본 접근점이 막히면 주변 빈 칸을 찾는다.
            minimum = min(self.stop_distance, math.hypot(car.x - robot.x, car.y - robot.y))
            goal = nearby_free_goal(self.static_map, goal, (car.x, car.y), min_car_distance=minimum)
            if goal is None:
                self.get_logger().warning('웹캠 접근 지점 주변에서 빈 바닥을 찾지 못했습니다.',
                                          throttle_duration_sec=5.0)
                self.cancel_goal()  # 빈 칸이 없으면 이동을 요청하지 않는다.
                return
            if goal != original_goal:
                self.get_logger().info(f'주변 빈 바닥으로 접근합니다. x={goal[0]:.2f}, y={goal[1]:.2f}',
                                       throttle_duration_sec=5.0)
        interval = 0.5 if using_webcam else 0.2
        min_distance = 0.15 if using_webcam else 0.05
        if now - self.last_sent < interval:
            return
        if self.last_goal is not None and math.dist(goal[:2], self.last_goal[:2]) < min_distance:
            yaw_change = abs(math.remainder(goal[2] - self.last_goal[2], 360.0))
            if not using_webcam or yaw_change < 15.0:
                return  # 웹캠의 작은 검출 흔들림에는 목표를 바꾸지 않는다.
        if not self.nav_to_pose_client.server_is_ready():
            return

        self.last_sent = now
        pose = self.getPoseStamped(goal[:2], goal[2])  # 차 앞에 서서 차 쪽을 바라본다.
        previous = self.goal_handle  # 새 목표가 거절되면 이전 목표도 중단한다.
        if not self.goToPose(pose, behavior_tree=self.tree):
            self.goal_handle = previous
            self.cancel_goal()
            return
        self.active_goal = True
        self.active_mode = 'track'
        self.last_goal = goal
        if using_webcam:
            self.get_logger().info('고정 웹캠으로 발견한 RC카 쪽으로 출동합니다.', once=True)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = NavFollowCar()
        wait_state(node, 'bt_navigator')  # Nav2가 목표를 받을 준비가 된 뒤 추적한다.
        if not node.nav_to_pose_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Nav2 이동 목표 서버에 연결하지 못했습니다.')
        node.target = None  # 준비 끝나기 전에 받은 영상은 쓰지 않는다.
        node.webcam_target = None  # 준비 중 수신한 웹캠 좌표도 비운다.
        node.ready_stamp = node.get_clock().now().nanoseconds  # 두 카메라의 시작 시각을 맞춘다.
        node.latest_stamp = node.ready_stamp  # 늦게 도착한 전방 영상도 걸러낸다.
        node.info('Nav2 준비 완료. 고정 웹캠에 RC카가 보일 때까지 제자리에서 기다립니다.')
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)  # 새 영상과 취소 요청을 자주 확인한다.
            node.update_goal()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        if node is not None:
            node.error(str(error))
        return 1
    finally:
        if node is not None:
            if rclpy.ok() and node.active_goal and not node.cancel_requested:
                # 종료할 때는 취소 응답을 오래 기다리며 launch를 막지 않는다.
                future = node.goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
            node.listener.unregister()
            node.destroy_node()
        rclpy.try_shutdown()
