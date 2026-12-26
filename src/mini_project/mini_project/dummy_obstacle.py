"""전방 카메라가 찾은 더미 3D 좌표를 단기 기억으로 관리해 Nav2 코스트맵과 RViz에 보낸다."""

import math  # 쿼터니언에서 로봇 회전각(yaw)을 구하는 데 쓴다.

from geometry_msgs.msg import PointStamped, PoseArray  # 카메라에서 온 3D 좌표 메시지
import rclpy  # ROS 2 파이썬 기본 라이브러리
from rclpy.executors import ExternalShutdownException  # 종료 신호 예외 처리용
from rclpy.node import Node  # ROS 2 노드 기본 클래스
from rclpy.time import Time  # 메시지 촬영 시각과 최신 TF를 다루는 도구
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
        min_dist = self.declare_parameter('min_distance', 0.25).value  # OAK-D 최소 유효 거리(m)
        max_dist = self.declare_parameter('max_distance', 2.00).value  # 로컬 코스트맵 대응 최대 유효 거리(m)
        confirm_hits = self.declare_parameter('confirm_hits', 2).value  # 확정까지 필요한 연속 탐지 프레임 수
        ttl_sec = self.declare_parameter('ttl_sec', 10.0).value  # 시야 밖으로 나간 더미를 기억할 수명(초)
        clear_sec = self.declare_parameter('clear_missing_sec', 0.9).value  # 정면 시야에서 사라졌을 때 지울 시간(초)

        # ---------- 단기 기억과 TF 준비 ----------
        self.tracker = DummyTracker(
            min_distance=min_dist,
            max_distance=max_dist,
            confirm_hits=confirm_hits,
            ttl_sec=ttl_sec,
            clear_missing_sec=clear_sec,
        )  # 더미 클러스터링·시야 소멸·TTL 만료를 담당하는 객체
        self.tf_buffer = Buffer(node=self)  # 과거·현재 좌표 변환 정보를 담는 통
        self.tf_listener = TransformListener(self.tf_buffer, self)  # 로봇의 TF 토픽을 자동으로 받아온다.
        self.latest_car_xy = None  # 가장 최근에 확인된 RC카의 기준 좌표계 위치
        self.latest_car_time = -math.inf  # RC카 위치가 갱신된 시각(초)

        # ---------- 받을 토픽 ----------
        self.create_subscription(PoseArray, 'object_depth/dummies_3d', self.receive_dummies, 5)  # 매 프레임 더미 3D 목록
        self.create_subscription(PointStamped, 'object_depth/target_3d', self.receive_car, 1)  # RC카와 더미 겹침 방지용

        # ---------- 보낼 토픽 ----------
        self.cloud_pub = self.create_publisher(PointCloud2, 'dummy/points', 5)  # Nav2 local_costmap에 전달할 점군
        self.marker_pub = self.create_publisher(MarkerArray, 'dummy/markers', 5)  # RViz에서 더미 상자를 보여줄 마커
        self.create_timer(0.2, self.publish_obstacles)  # 로컬 코스트맵 갱신 주기(5Hz)에 맞춰 점군을 보낸다.

    def now_sec(self):
        """현재 ROS 시계의 시각을 초 단위 실수로 돌려준다."""
        return self.get_clock().now().nanoseconds / 1e9

    def lookup_robot_pose(self, stamp=None):
        """지정한 시각(없으면 최신)에 global_frame 기준 로봇의 (x, y, yaw)를 구한다."""
        query_time = Time() if stamp is None else stamp  # 시각 지정이 없으면 최신 TF를 찾는다.
        tf_msg = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, query_time)  # 로봇 자세 조회
        trans = tf_msg.transform.translation  # 로봇 중심의 위치
        yaw = yaw_from_quaternion(tf_msg.transform.rotation)  # 로봇이 바라보는 방향(rad)
        return (trans.x, trans.y, yaw)  # (가로, 세로, 회전각)으로 묶어 돌려준다.

    def receive_car(self, msg):
        """추적 중인 RC카 위치를 global_frame으로 변환해 더미 오탐 제외에 사용한다."""
        if not msg.header.frame_id or msg.point.z <= 0.0:  # 이번 프레임에 RC카를 못 찾았으면
            return  # 이전 기록만 두고 넘어간다.
        try:
            car_pt = self.tf_buffer.transform(msg, self.global_frame)  # 카메라 기준 RC카 좌표를 odom으로 변환
            self.latest_car_xy = (car_pt.point.x, car_pt.point.y)  # 변환된 RC카 평면 위치 저장
            self.latest_car_time = self.now_sec()  # 방금 확인한 시각 기록
        except TransformException:  # 아직 TF가 준비되지 않았으면
            return  # 다음 프레임을 기다린다.

    def receive_dummies(self, msg):
        """카메라 프레임마다 들어오는 더미 3D 점들을 변환해 단기 기억을 갱신한다."""
        if not msg.header.frame_id:  # 좌표계 이름이 비어 있으면 변환할 수 없다.
            return  # 무시하고 돌아간다.
        try:
            # 촬영 시각의 TF가 아직 안 들어왔으면 최신 TF로 대체해 지연을 막는다.
            stamp = Time.from_msg(msg.header.stamp)  # 영상을 찍은 시각
            use_stamp = stamp if self.tf_buffer.can_transform(self.global_frame, msg.header.frame_id, stamp) else Time()
            robot_pose = self.lookup_robot_pose(use_stamp if use_stamp.nanoseconds else None)  # 로봇 자세 조회
        except TransformException:  # 아직 로봇 TF가 연결되지 않았으면
            return  # 준비될 때까지 기다린다.

        observed = []  # global_frame으로 변환된 이번 프레임 더미 (x, y) 목록
        for pose in msg.poses:  # 탐지된 각 더미의 카메라 3D 좌표를 순회한다.
            pt = PointStamped()  # TF 변환 함수에 넣을 점 메시지 생성
            pt.header.frame_id = msg.header.frame_id  # 카메라 광학 좌표계 이름 복사
            pt.header.stamp = use_stamp.to_msg()  # 변환 가능한 시각 설정
            pt.point = pose.position  # 카메라 기준 (X, Y, Z) 대입
            try:
                world_pt = self.tf_buffer.transform(pt, self.global_frame)  # odom 좌표계로 변환
                observed.append((world_pt.point.x, world_pt.point.y))  # 바닥 평면 (x, y) 저장
            except TransformException:  # 변환 중 순간 오류가 나면
                continue  # 해당 점만 건너뛴다.

        now = self.now_sec()  # 현재 시각(초)
        car_xy = self.latest_car_xy if (now - self.latest_car_time) <= 1.0 else None  # 1초 이내의 RC카 위치만 참조
        self.tracker.update(now, robot_pose, observed, car_xy=car_xy)  # 단기 기억 갱신(클러스터링·소멸 판정)

    def publish_obstacles(self):
        """확정된 더미들을 base_link 점군과 RViz 마커로 주기적으로 발행한다."""
        try:
            robot_pose = self.lookup_robot_pose()  # 현재 최신 로봇 위치를 가져온다.
        except TransformException:  # 아직 TF 준비 전이면
            return  # 발행하지 않고 다음 주기를 기다린다.

        now = self.now_sec()  # 현재 시각(초)
        active_dummies = self.tracker.active(now)  # 살아 있는 확정 더미 좌표 목록 조회
        stamp_msg = self.get_clock().now().to_msg()  # 발행 메시지에 찍을 현재 시각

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
