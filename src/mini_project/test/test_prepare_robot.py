"""실제 주행 명령 없이 도크 안팎에서의 준비 동작을 확인한다."""

from unittest.mock import Mock, call

import pytest

from mini_project import nav_follow_car as nav


@pytest.mark.parametrize('docked, auto_pose', [(False, True), (False, False), (True, True), (True, False)])
def test_start_from_dock(monkeypatch, docked, auto_pose):
    node = Mock()  # 실제 터틀봇을 대신해 호출된 명령만 기록한다.
    node.declare_parameter.side_effect = lambda name, default: Mock(
        value=auto_pose if name == 'auto_initial_pose' else default)
    monkeypatch.setattr(nav, 'TurtleBot4Navigator', Mock(return_value=node))
    for name in ('rclpy', 'Buffer', 'TransformListener', 'wait_state', 'wait_tf'):
        monkeypatch.setattr(nav, name, Mock())  # 통신이나 주행 없이 검사한다.
    status = Mock(side_effect=[(10, True), (11, False)] if docked else [(9, False), (10, True), (11, False)])
    monkeypatch.setattr(nav, 'wait_dock_status', status)

    assert nav.prepare_robot() == 0
    moves = [c for c in node.method_calls if c[0] in ('dock', 'undock')]
    assert moves == ([call.undock()] if docked else [call.dock(), call.undock()])
    if not docked:
        assert status.call_args_list[1].kwargs == {'newer_than': 9, 'expected': True}
    assert status.call_args.kwargs == {'newer_than': 10, 'expected': False}
    if auto_pose:
        node.getPoseStamped.assert_called_once_with([0.0, 0.0], 180.0)
        node.setInitialPose.assert_called_once()
    else:
        node.setInitialPose.assert_not_called()  # 수동 설정을 명시한 경우만 자동 좌표 입력을 생략한다.
    assert nav.wait_tf.call_args.args[2:] == ('map', 'base_link')


def test_nav_ready_after_delayed_response(monkeypatch):
    """센서가 계속 들어와도 상태 요청 간격을 지키고 응답이 복구되면 시작한다."""
    node = Mock()
    client = node.create_client.return_value
    clock = Mock(monotonic=Mock(return_value=0.0))
    monkeypatch.setattr(nav, 'time', clock)
    monkeypatch.setattr(nav, 'rclpy', Mock())
    requests = []

    def receive_sensor(node, timeout_sec):
        clock.monotonic.return_value += min(0.125, timeout_sec)  # 센서가 대기를 일찍 깨운다.

    def request_state(request):
        requests.append(clock.monotonic())
        future = Mock()
        future.done.return_value = len(requests) != 2  # 두 번째 응답은 누락한다.
        future.result.return_value.current_state.label = 'inactive' if len(requests) == 1 else 'active'
        return future

    nav.rclpy.spin_once.side_effect = receive_sensor
    client.call_async.side_effect = request_state
    assert nav.wait_state(node, 'bt_navigator') == 'active'
    assert requests == [0.0, 0.5, 1.0]
    client.remove_pending_request.assert_called_once()
    node.destroy_client.assert_called_once_with(client)
