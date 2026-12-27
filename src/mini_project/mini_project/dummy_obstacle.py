"""전방 카메라가 찾은 더미 3D 좌표를 단기 기억으로 관리해 Nav2 코스트맵과 RViz에 보낸다."""

from collections import deque  # 영상보다 늦게 도착하는 좌표 변환을 잠깐 기다린다.
import math  # 쿼터니언에서 로봇 회전각(yaw)을 구하는 데 쓴다.

from geometry_msgs.msg import PointStamped, PoseArray  # 카메라에서 온 3D 좌표 메시지
import rclpy  # ROS 2 파이썬 기본 라이브러리
from rclpy.executors import ExternalShutdownException  # 종료 신호 예외 처리용
from rclpy.node import Node  # ROS 2 노드 기본 클래스
from rclpy.time import Time  # 영상 촬영 시각을 읽는다.
from sensor_msgs.msg import PointCloud2  # Nav2 ObstacleLayer에 넣을 점군 메시지
from sensor_msgs_py import point_cloud2  # ROS 2 표준 점군 생성 도우미 API
from std_msgs.msg import Header  # 메시지에 시각과 좌표계 이름을 붙이는 헤더
import tf2_geometry_msgs  # PointStamped의 TF 좌표 변환 기능을 등록한다.
from tf2_ros import Buffer, TransformException, TransformListener  # 수업 예제에서 쓴 TF 변환 도구
from visualization_msgs.msg import Marker, MarkerArray  # RViz에서 더미 블록을 눈으로 확인할 마커

from mini_project.dummy_tracker import DummyTracker, build_costmap_points  # 더미 단기 기억과 점군 계산기


def yaw_from_quaternion(q):
    """TF 회전 쿼터니언에서 수평면 회전각(라디안)을 계산한다."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DummyObstacleNode(Node):
    """탐지된 더미를 odom 기준으로 기억하고 local_costmap용 점군과 RViz 마커를 발행한다."""

    def __init__(self):
        super().__init__('dummy_obstacle')  # 노드 이름을 dummy_obstacle로 정한다.

        # ---------- 바꿀 수 있는 설정 ----------
        self.global_frame = self.declare_parameter('global_frame', 'odom').value  # 로컬 코스트맵과 같은 기준 좌표계
        self.robot_frame = self.declare_parameter('robot_frame', 'base_link').value  # 로봇 몸체 중심 좌표계
        self.tracker = DummyTracker(
            ttl_sec=self.declare_parameter('ttl_sec', 10.0).value,  # 가려진 더미를 기억할 시간
            max_distance=self.declare_parameter('max_distance', 2.0).value,  # 기존 최대 거리 유지
        )
        self.tf_buffer = Buffer(node=self)  # 촬영 당시 로봇과 카메라의 위치를 찾는다.
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseArray, 'object_depth/dummies_3d', self.receive_dummies, 1)  # 최신 영상만 받는다.
        self.cloud_pub = self.create_publisher(PointCloud2, 'dummy/points', 1)  # Nav2 장애물 위치
        self.marker_pub = self.create_publisher(MarkerArray, 'dummy/markers', 1)  # RViz 주황색 상자
        self.last_stamp = 0  # 늦게 도착한 예전 위치는 사용하지 않는다.
        self.last_count = 0  # 더미 수가 바뀔 때만 로그를 남긴다.
        self.pending = deque(maxlen=16)  # 좌표 변환을 기다리는 최근 영상만 보관한다.
        self.create_timer(0.05, self.retry_transform)  # 같은 위치를 새 관측으로 재발행하지 않는다.

    def retry_transform(self):
        """TF가 늦으면 촬영 시각에 맞는 변환이 생겼을 때 처리한다."""
        while self.pending:
            msg = self.pending[0]
            if not self.try_frame(msg):
                break  # 아직 TF가 없으면 다음 주기에 다시 확인한다.
            self.pending.popleft()

    def receive_dummies(self, msg):
        """유효한 영상 하나를 받으면 타이머를 기다리지 않고 바로 반영한다."""
        self.retry_transform()  # 먼저 온 더미의 위치를 놓치지 않는다.
        if not self.try_frame(msg):
            self.pending.append(msg)

    def try_frame(self, msg):
        """TF를 기다려야 할 때만 False를 반환한다."""
        stamp = Time.from_msg(msg.header.stamp)  # PC 수신 시각 대신 카메라 촬영 시각을 사용한다.
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        if not msg.header.frame_id or stamp.nanoseconds <= self.last_stamp or not -0.1 <= age <= 0.5:
            return True  # 오래된 영상은 버리고 다음 영상을 받는다.
        try:
            # 같은 촬영 시각을 사용해야 로봇이 회전해도 더미가 따라 움직이지 않는다.
            tf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, stamp).transform
            robot_pose = (tf.translation.x, tf.translation.y, yaw_from_quaternion(tf.rotation))
            observed = []  # 카메라 기준 위치를 바닥의 odom 좌표로 변환한다.
            for pose in msg.poses:
                point = PointStamped(header=msg.header, point=pose.position)
                p = self.tf_buffer.transform(point, self.global_frame).point
                observed.append((p.x, p.y))
        except TransformException as error:
            self.get_logger().warning(f'더미 좌표 변환 대기 중 {error}', throttle_duration_sec=3.0)
            return False  # 좌표 변환 실패를 빈 바닥으로 처리하지 않는다.

        self.last_stamp = stamp.nanoseconds  # 같은 관측을 중복 처리하지 않는다.
        active = self.tracker.update(self.last_stamp / 1e9, robot_pose, observed)
        self.publish_obstacles(robot_pose, active, msg.header.stamp)  # 첫 관측부터 바로 전달한다.
        if len(active) != self.last_count:
            self.last_count = len(active)
            self.get_logger().info(f'더미 {len(active)}개 등록, Nav2 점군과 RViz 마커 발행')
        return True

    def publish_obstacles(self, robot_pose, active_dummies, stamp_msg):
        """동일한 위치와 시각으로 Nav2 점군과 RViz 상자를 발행한다."""
        # 1. Nav2 local_costmap의 dummy_layer가 읽을 PointCloud2 발행
        points = build_costmap_points(robot_pose, active_dummies)  # 비움용 원 + 활성 더미 점 생성
        cloud_header = Header(stamp=stamp_msg, frame_id=self.robot_frame)  # base_link 기준 헤더 작성
        cloud_msg = point_cloud2.create_cloud_xyz32(cloud_header, points)  # 표준 API로 점군 메시지 생성
        self.cloud_pub.publish(cloud_msg)  # 코스트맵으로 점군 전송

        # 2. RViz에서 더미 위치를 직관적으로 확인할 3D 상자 MarkerArray 발행
        markers = MarkerArray()  # 마커 묶음 메시지 생성
        clear_marker = Marker()  # 이전 프레임에 그렸던 옛 마커를 지우는 명령 마커
        clear_marker.header = Header(stamp=stamp_msg, frame_id=self.global_frame)  # odom 좌표계 지정
        clear_marker.action = Marker.DELETEALL  # 기존 마커 전체 지우기
        markers.markers.append(clear_marker)  # 첫 번째로 넣는다.

        for index, (dx, dy) in enumerate(active_dummies):  # 현재 살아 있는 더미마다 상자 마커를 하나씩 만든다.
            box = Marker()  # 새 상자 마커 생성
            box.header = Header(stamp=stamp_msg, frame_id=self.global_frame)  # odom 기준 위치로 표시
            box.ns = 'dummy_blocks'  # 마커 묶음 이름
            box.id = index + 1  # 각 더미마다 고유 번호 부여
            box.lifetime.sec = 1  # 영상이 끊기면 오래된 표시를 지운다.
            box.type = Marker.CUBE  # 네모 블록 모양 선택
            box.action = Marker.ADD  # 화면에 추가
            box.pose.position.x = dx  # 더미 가로 위치(m)
            box.pose.position.y = dy  # 더미 세로 위치(m)
            box.pose.position.z = 0.075  # 바닥 위에 놓인 15cm 높이 블록의 중심 높이
            box.pose.orientation.w = 1.0  # 회전 없음
            box.scale.x = 0.18  # 블록 가로 크기 18cm
            box.scale.y = 0.18  # 블록 세로 크기 18cm
            box.scale.z = 0.15  # 블록 높이 15cm
            box.color.r = 1.0  # RViz 어두운 배경에서도 잘 보이도록 주황색 테두리 느낌으로 표시
            box.color.g = 0.45  # 초록 비율 설정
            box.color.b = 0.05  # 파랑 비율 설정
            box.color.a = 0.85  # 약간 투명하게 표시해 아래 코스트맵도 같이 보이게 한다.
            markers.markers.append(box)  # 마커 목록에 추가

        self.marker_pub.publish(markers)  # RViz 확인용 마커 토픽 발행


def main(args=None):
    """노드를 실행하고 종료 신호가 오면 깔끔하게 정리한다."""
    rclpy.init(args=args)  # ROS 2 통신 초기화
    node = None  # 예외 발생 시에도 안전하게 정리하기 위한 변수
    try:
        node = DummyObstacleNode()  # 더미 장애물 관리 노드 생성
        rclpy.spin(node)  # 메시지와 타이머를 계속 처리한다.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C 종료는 정상 종료로 처리한다.
    finally:
        if node is not None:  # 노드가 만들어져 있다면
            node.destroy_node()  # 노드 자원을 정리한다.
        rclpy.try_shutdown()  # ROS 2 통신 종료
