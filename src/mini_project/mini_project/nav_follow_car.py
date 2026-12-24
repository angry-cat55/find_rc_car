"""실습처럼 도킹·언도킹하고, 전방 카메라에 보이는 RC카를 Nav2로 따라간다."""

from collections import deque  # 최근에 도착한 도킹 상태만 보관한다.
import math  # 지도 위 거리와 방향을 계산한다.
import time  # 영상이 끊겼는지와 목표 전송 간격을 잰다.

import rclpy
from action_msgs.msg import GoalStatus  # 결과 응답이 늦을 때도 목표가 끝났는지 상태로 확인한다.
from ament_index_python.packages import get_package_share_path  # 추적 전용 Nav2 설정을 찾는다.
from geometry_msgs.msg import PointStamped  # 시각과 좌표계가 붙은 RC카 위치
from irobot_create_msgs.msg import DockStatus  # 도킹 여부와 로봇이 확인한 시각
from lifecycle_msgs.srv import GetState  # AMCL과 Nav2의 준비 상태를 확인한다.
from nav_msgs.msg import OccupancyGrid  # 웹캠이 계산한 위치가 주행할 수 있는 지도에 있는지 확인한다.
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # 마지막 도킹 상태도 받는다.
from rclpy.signals import SignalHandlerOptions  # Ctrl+C 때 Nav2 목표를 먼저 취소한다.
from rclpy.time import Time
import tf2_geometry_msgs  # PointStamped를 TF로 변환할 수 있게 등록한다.
from tf2_ros import Buffer, TransformException, TransformListener
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator


def wait_state(node, name):
    """서비스가 실제로 응답하고 원하는 상태가 될 때까지 기다린다."""
    client = node.create_client(GetState, f'{name}/get_state')
    deadline = time.monotonic() + 45.0  # 시작 실패 후 무한 대기를 막는다.
    try:
        while rclpy.ok():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'{name} 상태 확인 시간 초과. 위의 lifecycle_manager 로그를 확인하세요.')
            node.get_logger().info(f'{name} 준비를 기다리는 중입니다.', throttle_duration_sec=5.0)
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
                if future.done():
                    state = future.result().current_state.label
                    if state == 'active':
                        return state
                if not future.done():
                    client.remove_pending_request(future)
                rclpy.spin_once(node, timeout_sec=0.5)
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
    """로봇이 출발 자세로 돌아오고 위치 추정이 준비되면 성공으로 종료한다."""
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
        stamp, is_docked = wait_dock_status(node, statuses)
        node.info(f'도킹 상태를 받았습니다. is_docked={is_docked}')
        if not is_docked:  # 지금 도크 밖이라면 도킹부터 한다.
            node.dock()  # 3_1_a 실습에서 사용한 TurtleBot4 API다.
            stamp, _ = wait_dock_status(node, statuses, newer_than=stamp, expected=True)
        node.undock()  # 도크에서 나와 지정된 출발 자세에 선다.
        wait_dock_status(node, statuses, newer_than=stamp, expected=False)
        node.destroy_subscription(status_sub)  # 언도킹이 확인되면 이 구독은 더 이상 필요 없다.

        wait_tf(node, buffer, 'odom', 'base_link')  # 로봇이 보내는 위치 정보를 확인한다.
        if node.declare_parameter('auto_initial_pose', True).value:
            node.info(f'언도킹 위치를 맵에 설정합니다. x={x}, y={y}, 각도={yaw}도')
            node.setInitialPose(node.getPoseStamped([x, y], yaw))  # 로봇을 돌리는 명령은 아니다.
        else:
            node.info('RViz에서 2D Pose Estimate로 언도킹 후 실제 위치와 방향을 알려주세요.')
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


def is_free_map_point(grid, x, y):
    """지도 경계 안에 있는 빈 바닥인지 확인한다."""
    if grid is None or grid.info.resolution <= 0:
        return False
    info = grid.info
    dx, dy = x - info.origin.position.x, y - info.origin.position.y
    yaw = math.radians(yaw_degrees(info.origin.orientation))
    col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution)
    row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution)
    return (0 <= col < info.width and 0 <= row < info.height
            and grid.data[row * info.width + col] == 0)


class NavFollowCar(TurtleBot4Navigator):
    def __init__(self):
        super().__init__()
        self.stop_distance = self.declare_parameter('stop_distance', 0.75).value
        self.lost_seconds = self.declare_parameter('lost_seconds', 0.5).value
        self.webcam_lost_seconds = 2.0  # 출동 중 고정 웹캠 검출이 잠깐 끊겨도 기다린다.
        if not all(math.isfinite(v) and v > 0 for v in (self.stop_distance, self.lost_seconds)):
            raise ValueError('정차 거리와 RC카 유실 시간은 0보다 커야 합니다.')

        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)  # 카메라와 로봇 위치를 map으로 바꾼다.
        self.create_subscription(PointStamped, 'object_depth/target_3d', self.receive_target, 1)
        self.webcam_enabled = self.declare_parameter('webcam', False).value
        self.webcam_target = None
        self.static_map = None
        self.onboard_tracking = False  # 현재 전방 카메라가 추적을 맡고 있는지 기억한다.
        self.last_onboard_candidate = 0  # 전방 카메라에 연속해서 보일 때만 추적을 넘긴다.
        if self.webcam_enabled:
            map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, 'map', self.receive_static_map, map_qos)
            self.create_subscription(PointStamped, 'webcam/target_map', self.receive_webcam_target, 1)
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

    def receive_webcam_target(self, msg):
        if msg.header.frame_id == 'map' and all(math.isfinite(v) for v in (msg.point.x, msg.point.y)):
            self.webcam_target = msg  # 웹캠 노드가 이미 지도 좌표로 바꾼 점이다.
            self.get_logger().info(f'고정 웹캠 RC카 좌표 수신. x={msg.point.x:.2f}, y={msg.point.y:.2f}',
                                   throttle_duration_sec=3.0)

    def receive_target(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.latest_stamp:
            return  # 이미 확인한 영상보다 늦게 도착한 과거 위치는 버린다.
        self.latest_stamp = stamp
        p = msg.point
        if msg.header.frame_id and p.z > 0 and all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.target = msg
        else:
            self.target = None  # 이번 영상에서 차를 잃으면 바로 멈추도록 한다.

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
            self.active_goal = False
            self.cancel_requested = False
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
        if car is not None and not self.onboard_tracking and self.webcam_enabled:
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
        if car is None:
            if self.active_goal and self.webcam_target is not None and not self.onboard_tracking:
                self.get_logger().info('고정 웹캠에서 새 위치를 받지 못해 정차합니다.')
            self.last_goal = None
            self.cancel_goal()  # 미탐지 또는 영상 중단 시 이전 목표를 취소한다.
            self.get_logger().info('RC카를 기다리는 중입니다.', throttle_duration_sec=5.0)
            return

        try:
            transform = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            self.get_logger().warning('로봇의 지도 좌표를 기다리는 중입니다.',
                                      throttle_duration_sec=5.0)
            self.cancel_goal()
            return
        robot = transform.translation
        if using_webcam and not is_free_map_point(self.static_map, car.x, car.y):
            self.get_logger().warning('웹캠 목표가 지도에서 빈 바닥으로 확인되지 않았습니다.',
                                      throttle_duration_sec=5.0)
            self.cancel_goal()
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
        if using_webcam and not is_free_map_point(self.static_map, *goal[:2]):
            self.get_logger().warning(f'웹캠 접근 지점 x={goal[0]:.2f}, y={goal[1]:.2f}이 지도에서 빈 바닥이 아닙니다.',
                                      throttle_duration_sec=5.0)
            self.cancel_goal()  # 계산한 접근 지점 자체가 벽이나 미확인 영역이면 보내지 않는다.
            return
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
        node.info('Nav2가 준비됐습니다. 카메라에서 RC카를 기다립니다.')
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
