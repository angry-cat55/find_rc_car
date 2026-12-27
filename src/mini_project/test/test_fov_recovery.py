"""좌우 화각 경계 이탈(FOV Exit)과 중앙 가림(Occlusion) 구분 및 CV/CTRV 전환을 검증한다."""

import math  # 라디안-도 변환 검증용
from types import SimpleNamespace as Obj  # 합성 지도 생성용
import unittest  # 파이썬 기본 단위 테스트 도구

from mini_project.search_manager import RealSearchManager


def open_room_map():
    """장애물이 없는 6m x 6m 합성 SLAM 지도를 생성한다."""
    q = Obj(x=0.0, y=0.0, z=0.0, w=1.0)
    origin = Obj(position=Obj(x=-3.0, y=-3.0), orientation=q)
    info = Obj(width=60, height=60, resolution=0.1, origin=origin)
    return Obj(info=info, data=[0] * (60 * 60))


class FovExitRecoveryTest(unittest.TestCase):
    """화각 경계로 빠르게 빠진 경우에만 짧은 고속 회전이 먼저 수행되는지 확인한다."""

    def test_lateral_fast_exit_triggers_quick_pan_before_ctrv_and_falls_back(self):
        """RC카가 로봇 시선 왼쪽으로 빠르게 가로질러 사라지면 먼저 좌측 QUICK_PAN을 하고, 못 찾으면 PREDICT로 넘어가야 한다."""
        cfg = {'configured': True, 'x': -1.5, 'y': -1.2, 'yaw_deg': 135.0, 'sweep_deg': 15.0}
        mgr = RealSearchManager(cfg)
        mgr.set_map(open_room_map())

        robot = (0.0, 0.0, 0.0)  # 원점에서 +X 정면을 바라보는 로봇
        # RC카가 정면 1.0m 앞에서 왼쪽(+Y)으로 빠르게 횡이동해 화각 가장자리 밖으로 빠져나간다.
        for idx, y_pos in enumerate((0.05, 0.22, 0.40, 0.58)):
            mgr.observe_car(1.0 + idx * 0.2, (1.0, y_pos), robot, using_webcam=False)

        # 유실된 첫 순간(1.75초): 0.6초 대기나 CTRV 대신 즉시 왼쪽(+) QUICK_PAN이 발동해야 한다.
        action, spin_rad, side = mgr.step_lost(1.75, robot)
        self.assertEqual(action, 'QUICK_PAN')
        self.assertEqual(side, 'LEFT')
        self.assertGreaterEqual(math.degrees(spin_rad), 22.0)
        self.assertLessEqual(math.degrees(spin_rad), 45.1)

        # 빠른 회전 1회를 마쳤는데도 여전히 못 찾았다면(finish_quick_pan) 곧바로 CV/CTRV 예상 경로(PREDICT)로 넘어가야 한다.
        mgr.finish_quick_pan()
        action_after, _, model = mgr.step_lost(2.35, robot)
        self.assertEqual(action_after, 'PREDICT')
        self.assertIn(model, ('CV', 'CTRV'))

    def test_central_occlusion_skips_quick_pan(self):
        """화면 정중앙에서 곧장 멀어지다 가려진 경우에는 제자리 고개 돌리기(QUICK_PAN)를 하지 않아야 한다."""
        cfg = {'configured': True, 'x': -1.5, 'y': -1.2, 'yaw_deg': 135.0, 'sweep_deg': 15.0}
        mgr = RealSearchManager(cfg)
        mgr.set_map(open_room_map())

        robot = (0.0, 0.0, 0.0)
        for idx in range(4):  # 정면 중앙(y=0)으로만 직진하다가 가려짐
            mgr.observe_car(1.0 + idx * 0.2, (0.8 + idx * 0.15, 0.0), robot, using_webcam=False)

        action, _, _ = mgr.step_lost(1.75, robot)
        self.assertNotEqual(action, 'QUICK_PAN')  # 불필요한 좌우 회전 없이 HOLD -> PREDICT로 가야 한다.
        self.assertEqual(action, 'HOLD')


if __name__ == '__main__':
    unittest.main()
