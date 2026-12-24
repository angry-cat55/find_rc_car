"""RC카를 따라가서 0.75m 앞에서 멈추는 노드.

object_depth 노드가 보내는 RC카의 방향과 거리를 받아 로봇을 움직인다.
장애물을 피하는 기능은 없으므로 넓고 빈 곳에서 사용한다.
"""

import math  # 숫자가 올바른지 확인하는 도구
import time  # 시간을 재는 도구

from geometry_msgs.msg import PointStamped, TwistStamped  # RC카 위치, 로봇 속도 메시지
import rclpy  # ROS 2를 파이썬에서 쓰는 도구
from rclpy.executors import ExternalShutdownException  # 밖에서 ROS를 껐다는 신호
from rclpy.node import Node  # ROS 노드의 기본 틀
from rclpy.signals import SignalHandlerOptions  # Ctrl+C를 처리하는 방법


class FollowCar(Node):
    def __init__(self):
        super().__init__('follow_car')  # 노드 이름

        # ---------- 바꿀 수 있는 설정 ----------
        cmd_topic = self.declare_parameter('cmd_vel_topic', '/robot6/cmd_vel').value
        self.stop_distance = self.declare_parameter('stop_distance', 0.75).value  # 멈출 거리(m)
        self.max_speed = self.declare_parameter('max_speed', 0.15).value  # 가장 빠른 앞 속도(m/s)
        self.max_turn = self.declare_parameter('max_turn', 0.6).value  # 가장 빠른 회전 속도(rad/s)
        # RC카 소식이 이 시간(초) 동안 없으면 멈춘다.
        self.lost_seconds = self.declare_parameter('lost_seconds', 0.5).value
        if min(self.stop_distance, self.max_speed, self.max_turn, self.lost_seconds) <= 0.0:
            raise ValueError('설정값은 모두 0보다 커야 합니다.')

        # ---------- 기억할 값 ----------
        self.offset = 0.0  # RC카 방향: -1은 왼쪽 끝, 0은 가운데, 1은 오른쪽 끝
        self.distance = 0.0  # RC카까지의 거리(m)
        self.last_seen = None  # RC카를 마지막으로 본 시간
        self.arrived = False  # 멈출 거리까지 왔는지 여부
        self.state = ''  # 지금 하는 일

        # ---------- 받을 것과 보낼 것 ----------
        self.create_subscription(PointStamped, '/object_depth/target', self.receive_target, 1)
        self.cmd_pub = self.create_publisher(TwistStamped, cmd_topic, 10)
        self.create_timer(0.05, self.control)  # 1초에 20번 로봇 속도를 정한다.
        self.get_logger().info(f'{cmd_topic}로 로봇을 움직입니다. 멈출 거리: {self.stop_distance}m')

    def receive_target(self, msg):
        """RC카의 방향과 거리를 받아서 기억한다."""
        # 잘못된 값으로 로봇이 움직이지 않도록 먼저 확인한다.
        if not math.isfinite(msg.point.x) or not math.isfinite(msg.point.z) or msg.point.z <= 0:
            return
        self.offset = msg.point.x
        self.distance = msg.point.z
        self.last_seen = time.monotonic()

    def control(self):
        """로봇이 할 일을 정하고 속도를 보낸다."""
        # RC카를 본 적이 없거나, 본 지 오래됐으면 멈춘다.
        if self.last_seen is None or time.monotonic() - self.last_seen > self.lost_seconds:
            self.arrived = False
            self.show_state('RC카가 안 보여서 멈춤')
            self.send_speed(0.0, 0.0)
            return

        # RC카가 보이면 상황에 맞게 앞 속도를 정한다.
        self.check_arrived()
        if self.arrived:
            self.show_state('도착해서 멈춤. RC카 쪽만 바라봄')
            speed = 0.0
        elif abs(self.offset) > 0.4:
            # RC카가 화면 옆쪽에 있으면 먼저 돌기만 한다.
            self.show_state('RC카 쪽으로 도는 중')
            speed = 0.0
        else:
            self.show_state('RC카에게 가는 중')
            speed = self.choose_speed()
        self.send_speed(speed, self.choose_turn())

    def check_arrived(self):
        """멈출 거리까지 왔는지 확인한다."""
        if self.distance <= self.stop_distance:
            self.arrived = True
        # 5cm보다 더 멀어지면 다시 따라간다. 거리값이 조금 흔들려도 덜컥거리지 않는다.
        elif self.distance > self.stop_distance + 0.05:
            self.arrived = False

    def choose_speed(self):
        """앞으로 가는 속도를 정한다. 뒤로는 가지 않는다."""
        # 남은 거리가 짧을수록 천천히 간다. 너무 느려서 서지 않게 0.04는 유지한다.
        speed = max(0.04, 0.4 * (self.distance - self.stop_distance))
        return min(speed, self.max_speed)

    def choose_turn(self):
        """도는 속도를 정한다. 양수는 왼쪽, 음수는 오른쪽으로 돈다."""
        if abs(self.offset) < 0.08:
            return 0.0  # 거의 가운데면 돌지 않는다.
        turn = -0.6 * self.offset  # RC카가 오른쪽(+)에 있으면 오른쪽(-)으로 돈다.
        return max(-self.max_turn, min(turn, self.max_turn))

    def send_speed(self, speed, turn):
        """로봇에게 속도를 보낸다."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()  # 지금 시간
        msg.header.frame_id = 'base_link'  # 로봇 몸체 기준
        msg.twist.linear.x = float(speed)  # 앞으로 가는 속도
        msg.twist.angular.z = float(turn)  # 도는 속도
        self.cmd_pub.publish(msg)

    def show_state(self, state):
        """하는 일이 바뀌었을 때만 터미널에 알려준다."""
        if state != self.state:
            self.state = state
            self.get_logger().info(state)


def main(args=None):
    # Ctrl+C를 눌렀을 때 ROS가 먼저 꺼지면 멈춤 명령을 보낼 수 없다.
    # 그래서 ROS가 Ctrl+C를 처리하지 않게 하고, 아래에서 직접 처리한다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = FollowCar()
        rclpy.spin(node)  # 끝낼 때까지 계속 실행
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C를 누르면 끝낸다.
    finally:
        if node is not None:
            # 끝내기 전에 멈춤 명령을 여러 번 보낸다.
            for _ in range(5):
                node.send_speed(0.0, 0.0)
                time.sleep(0.05)
            node.destroy_node()  # 노드 정리
        rclpy.try_shutdown()  # ROS 끝내기
