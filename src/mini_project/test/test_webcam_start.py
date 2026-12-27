"""실제 차량에 목표를 보내지 않고 카메라 시작 조건과 편집 모드를 검사한다."""

from pathlib import Path
import runpy
from unittest.mock import Mock

from geometry_msgs.msg import PointStamped, TransformStamped
from launch import LaunchContext
from launch.actions import OpaqueFunction, TimerAction
from launch_ros.actions import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time

from mini_project.nav_follow_car import NavFollowCar
from mini_project.search_manager import RealSearchManager


def test_only_webcam_starts_then_front_can_track():
    """전방 단독, 오래된 웹캠, 지도 밖 좌표는 무시하고 웹캠을 본 뒤에만 전방으로 전환한다."""
    grid = OccupancyGrid()
    grid.info.resolution = 0.1
    grid.info.width = grid.info.height = 50
    grid.info.origin.position.x = grid.info.origin.position.y = -2.5
    grid.data = [0] * 2500
    node = Mock(active_goal=False, cancel_requested=False, dummy_unresolved=False, static_map=grid,
                target=None, latest_stamp=0, last_recorded_stamp=0, ready_stamp=1, last_onboard_candidate=0,
                webcam_target=None, webcam_lost_seconds=2., lost_seconds=0.5, onboard_tracking=False,
                stop_distance=0.75, last_sent=-100., last_goal=None)
    node.search = RealSearchManager(dict(configured=True, x=1., y=1., yaw_deg=0., sweep_deg=20.))
    node.get_clock().now.return_value = Time(seconds=10)
    node.buffer.lookup_transform.return_value = TransformStamped()
    node.buffer.transform.side_effect = lambda msg, frame: msg
    node.goToPose.return_value = False  # 대체 함수로 목표 전송 요청만 기록한다.

    def camera(t, x, webcam=False):
        msg = PointStamped()
        msg.header.stamp = Time(seconds=t).to_msg()
        msg.header.frame_id = 'map' if webcam else 'camera'
        msg.point.x, msg.point.z = x, 1.0
        callback = NavFollowCar.receive_webcam_target if webcam else NavFollowCar.receive_target
        callback(node, msg)
        NavFollowCar.update_goal(node)

    camera(9.7, 1.)
    camera(9.8, 1.)
    camera(7., 1., True)
    camera(9.9, 5., True)
    assert not node.search.seen_car
    node.goToPose.assert_not_called()
    node.spin.assert_not_called()
    camera(10., 1., True)
    assert node.search.seen_car and not node.onboard_tracking
    node.goToPose.assert_called_once()
    node.get_clock().now.return_value = Time(seconds=10.3)
    camera(10.1, 1.)
    camera(10.2, 1.)
    assert node.onboard_tracking


def test_editor_disables_motion_even_with_follow():
    """편집 모드는 저장된 좌표가 있어도 편집 창을 열고 도킹과 추적을 끈다."""
    module = runpy.run_path(str(Path(__file__).parents[1] / 'launch/navigation.launch.py'))
    desc = module['generate_launch_description']()
    stationary = next(a for a in desc.entities if isinstance(a, OpaqueFunction))
    timer = next(a for a in desc.entities if isinstance(a, TimerAction) and isinstance(a.actions[0], Node))
    ctx = LaunchContext()
    ctx.launch_configurations.update(namespace='robot6', dummy_check='false', follow='true',
                                     webcam='true', edit_waypoint='true')
    assert not timer.actions[0].condition.evaluate(ctx)
    assert stationary.condition.evaluate(ctx)
    assert [a.node_executable for a in stationary.execute(ctx)] == ['pick_waypoint']
    ctx.launch_configurations.update(edit_waypoint='false')
    assert timer.actions[0].condition.evaluate(ctx)
    ctx.launch_configurations.update(webcam='false')
    assert not timer.actions[0].condition.evaluate(ctx)
