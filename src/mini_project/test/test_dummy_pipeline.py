"""로봇을 움직이지 않고 실제 ROS 메시지와 가상의 카메라 좌표 변환으로 확인한다."""

from collections import deque
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Header
from tf2_ros import Buffer

from mini_project.dummy_obstacle import DummyObstacleNode
from mini_project.dummy_tracker import DummyTracker
from mini_project.object_depth import ObjectDepth


def test_depth_to_costmap_and_marker():
    # 카메라 중심에 더미가 있고 로봇은 odom 원점에 정지한 상황이다.
    t = Time(seconds=20).to_msg()
    header = Header(frame_id='camera', stamp=t)
    camera = Mock(dummy_class='dummy')
    camera.camera_info = CameraInfo(header=header, width=640, height=480)
    camera.camera_info.k = [500., 0., 320., 0., 500., 240., 0., 0., 1.]
    camera.project_box_to_3d = lambda *args: ObjectDepth.project_box_to_3d(camera, *args)
    dummy = dict(name='dummy', distance=1., box=(300, 220, 340, 260))
    ObjectDepth.send_dummies(camera, [dummy], (480, 640), header, True)
    msg = camera.dummies_pub.publish.call_args.args[0]
    assert len(msg.poses) == 1
    assert not camera.depth_blocked_pub.publish.call_args.args[0].data

    # 카메라의 앞쪽 Z축을 로봇의 앞쪽 X축으로 변환한다.
    node = Mock(global_frame='odom', robot_frame='base_link', last_stamp=0, last_count=0)
    node.tracker = DummyTracker()
    node.pending = deque()
    node.try_frame = lambda frame: DummyObstacleNode.try_frame(node, frame)
    node.retry_transform = lambda: DummyObstacleNode.retry_transform(node)
    node.tf_buffer = Buffer()
    for parent, child in [('odom', 'base_link'), ('base_link', 'camera')]:
        tf = TransformStamped(header=Header(frame_id=parent, stamp=t), child_frame_id=child)
        q = tf.transform.rotation
        if child == 'camera':
            q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        else:
            q.w = 1.
        node.tf_buffer.set_transform_static(tf, 'test')
    node.get_clock().now.return_value = Time.from_msg(t)
    node.publish_obstacles = lambda *args: DummyObstacleNode.publish_obstacles(node, *args)
    DummyObstacleNode.receive_dummies(node, msg)
    assert not node.pending  # 정상 시 첫 관측으로 바로 발행한다.
    cloud = node.cloud_pub.publish.call_args.args[0]
    assert cloud.header.frame_id == 'base_link' and cloud.width == 473
    assert (1., 0.) in [tuple(p[:2]) for p in read_points_numpy(cloud)[360:]]
    marker = node.marker_pub.publish.call_args.args[0].markers[1]
    assert marker.header.frame_id == 'odom' and marker.pose.position.x == 1.
    assert marker.pose.position.y == 0. and marker.ns == 'dummy_blocks'

    # 화면에는 남아 있어도 거리값이 없으면 빈 바닥으로 발행하지 않는다.
    dummy['distance'] = None
    ObjectDepth.send_dummies(camera, [dummy], (480, 640), header, True)
    assert camera.depth_blocked_pub.publish.call_args.args[0].data
    assert camera.dummies_pub.publish.call_count == 1

    # 늦게 도착한 영상으로 장애물 위치를 갱신하지 않는다.
    msg.header.stamp = Time(seconds=21).to_msg()
    node.get_clock().now.return_value = Time.from_msg(Time(seconds=22).to_msg())
    DummyObstacleNode.receive_dummies(node, msg)
    assert node.cloud_pub.publish.call_count == 1


def test_depth_failure_cancels_tracking():
    """웹캠이 RC카를 계속 보고 있어도 거리 확인 전까지 주행을 멈춘다."""
    from mini_project.nav_follow_car import NavFollowCar
    node = Mock(active_goal=True, cancel_requested=False, dummy_unresolved=True)
    node.result_future.done.return_value = False
    node.cancel_goal = lambda: NavFollowCar.cancel_goal(node)
    NavFollowCar.update_goal(node)
    node.send_cancel_request.assert_called_once()
    node.goToPose.assert_not_called()
    node.spin.assert_not_called()
