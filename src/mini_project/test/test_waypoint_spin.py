"""느린 회전 요청과 재발견 시 취소 연결을 로봇 없이 검사한다."""

from unittest.mock import Mock

from mini_project import nav_follow_car as nav


def test_slow_spin_uses_cancelable_goal(monkeypatch):
    node = Mock(active_goal=True, cancel_requested=False, last_goal=None)
    goal_handle = Mock(accepted=True)
    node.waypoint_spin_client.send_goal_async.return_value.result.return_value = goal_handle
    monkeypatch.setattr(nav.rclpy, 'spin_until_future_complete', Mock())

    assert nav.NavFollowCar.waypoint_spin(node, -0.7)
    goal = node.waypoint_spin_client.send_goal_async.call_args.args[0]
    assert abs(goal.target_yaw + 0.7) < 1e-6
    assert goal.time_allowance.sec == 30
    assert node.goal_handle is goal_handle
    assert node.result_future is goal_handle.get_result_async.return_value

    # RC카를 발견하면 같은 목표 핸들의 취소를 요청한다.
    node.send_cancel_request = lambda: nav.NavFollowCar.send_cancel_request(node)
    nav.NavFollowCar.cancel_goal(node)
    goal_handle.cancel_goal_async.assert_called_once()


def test_rejected_spin_is_not_active(monkeypatch):
    node = Mock()
    node.waypoint_spin_client.send_goal_async.return_value.result.return_value = Mock(accepted=False)
    monkeypatch.setattr(nav.rclpy, 'spin_until_future_complete', Mock())
    assert not nav.NavFollowCar.waypoint_spin(node, 0.3)
