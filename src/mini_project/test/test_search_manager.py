"""실물 추적용 유실 예측(CV/CTRV) -> 지정 웨이포인트 이동 -> 좌우 왕복 스캔 상태 전환을 검증한다."""

import math  # 각도 라디안 검증용
from types import SimpleNamespace as Obj  # 가짜 OccupancyGrid 메시지 생성용
import unittest  # 표준 단위 테스트 도구

from mini_project.search_manager import RealSearchManager


def open_room_map():
    """사방이 빈 6m x 6m 합성 SLAM 지도를 만들어 돌려준다."""
    q = Obj(x=0.0, y=0.0, z=0.0, w=1.0)
    origin = Obj(position=Obj(x=-3.0, y=-3.0), orientation=q)
    info = Obj(width=60, height=60, resolution=0.1, origin=origin)
    return Obj(info=info, data=[0] * (60 * 60))


class SearchManagerTest(unittest.TestCase):
    """플로우차트의 C -> CTRV/CV -> SCAN(단일 웨이포인트 좌우 스캔) 순서대로 전환되는지 확인한다."""

    def test_wait_until_first_detection(self):
        """유실 탐색기는 추적 노드가 승인한 첫 관측을 받을 때까지 대기한다."""
        robot = (0.0, 0.0, 0.0)  # 출발 위치에서 기다린다.
        for webcam in (True, False):  # 유실 탐색기에 전달된 관측의 종류를 각각 확인한다.
            with self.subTest(webcam=webcam):
                mgr = RealSearchManager({'configured': False})  # 새 실행마다 처음부터 대기한다.
                mgr.set_map(open_room_map())
                mgr.set_waypoint(1.5, 0.0, 90.0, 15.0)  # 지도에서 위치를 찍어도 출발하면 안 된다.
                for t in (0.0, 10.0, 600.0):
                    self.assertEqual(mgr.step_lost(t, robot), ('WAIT', None, 'first_detection'))
                mgr.observe_car(601.0, (1.0, 0.0), robot, using_webcam=webcam)  # 첫 발견
                self.assertEqual(mgr.step_lost(620.0, robot)[0], 'WAYPOINT_MOVE')  # 실제 유실

    def test_prediction_then_waypoint_move_and_left_right_scan(self):
        """이동 중 놓치면 예상 경로를 먼저 따라가고, 그 뒤 지정 웨이포인트로 가서 ±15도 좌우 스캔해야 한다."""
        cfg = {'configured': True, 'x': -1.5, 'y': -1.2, 'yaw_deg': 135.0, 'sweep_deg': 15.0}
        mgr = RealSearchManager(cfg, lookahead_dist=0.30, arrival_radius=0.25)
        mgr.set_map(open_room_map())

        # 1. RC카가 +X 방향으로 직진하는 관측 이력을 4프레임 쌓는다.
        robot = (-0.5, 0.0, 0.0)
        for idx in range(4):
            t = 1.0 + idx * 0.25
            mgr.observe_car(t, (0.2 + idx * 0.12, 0.0), robot)

        # 2. 유실 직후 0.3초는 짧은 간격(HOLD)이어야 한다.
        action, _, _ = mgr.step_lost(2.0, robot)
        self.assertEqual(action, 'HOLD')

        # 3. 0.6초가 넘으면 먼저 CV/CTRV 예상 경로(PREDICT)로 이동 목표를 내야 한다.
        action, pred_goal, model = mgr.step_lost(2.5, robot)
        self.assertEqual(action, 'PREDICT')
        self.assertIn(model, ('CV', 'CTRV'))
        self.assertGreater(pred_goal[0], 0.5)

        # 4. 유실 후 8초가 지나 예상 이력이 만료되면 지정한 단일 웨이포인트로 이동(WAYPOINT_MOVE)해야 한다.
        action, wp_goal, _ = mgr.step_lost(10.5, robot)
        self.assertEqual(action, 'WAYPOINT_MOVE')
        self.assertAlmostEqual(wp_goal[0], -1.5)
        self.assertAlmostEqual(wp_goal[1], -1.2)
        self.assertAlmostEqual(wp_goal[2], 135.0)

        # 5. 로봇이 웨이포인트에 도착(135도 정면)하면 벽을 등진 채 +15도 / -15도 좌우 왕복 스캔을 내야 한다.
        at_wp_center = (-1.5, -1.2, math.radians(135.0))
        action, spin_rad_1, _ = mgr.step_lost(11.0, at_wp_center)
        self.assertEqual(action, 'WAYPOINT_SCAN')
        self.assertAlmostEqual(math.degrees(spin_rad_1), 15.0, places=1)

        # 왼쪽 끝(150도)에 도달하면 다음 스캔 명령은 반대쪽 끝(120도, 즉 -30도 회전)으로 뒤집혀야 한다.
        at_wp_left = (-1.5, -1.2, math.radians(150.0))
        action, spin_rad_2, _ = mgr.step_lost(12.0, at_wp_left)
        self.assertEqual(action, 'WAYPOINT_SCAN')
        self.assertAlmostEqual(math.degrees(spin_rad_2), -30.0, places=1)


if __name__ == '__main__':
    unittest.main()
