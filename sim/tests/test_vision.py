"""RGB-D의 지도 변환과 유효하지 않은 깊이 처리를 검사한다."""
import math
from types import SimpleNamespace
import unittest
import numpy as np
from dummy_memory import SimDummyMemory, overlay_dummies
from fov_recovery import FovExitRecovery
from maze import grid_map
from vision import Vision, project, depth_median


class VisionTest(unittest.TestCase):
    def test_center_depth_and_robot_rotation(self):
        # 화면 가운데에 있는 물체가 회전한 로봇 앞에 있어야 한다.
        xy = project(200, 150, 2., 400, 300, 1.4, (1., 2., math.pi / 2), 0.)
        self.assertAlmostEqual(xy[0], 1.)
        self.assertAlmostEqual(xy[1], 4.)

    def test_depth_ignores_invalid_samples(self):
        # 무효 깊이를 제외하고 남은 측정값의 중앙값을 사용해야 한다.
        depth = np.full((20, 20), np.inf, dtype=np.float32)
        depth[10, 10], depth[10, 11] = 1., 3.
        self.assertEqual(depth_median(depth, (0, 0, 20, 20)), 2.)
        self.assertIsNone(depth_median(np.full((20,20), np.inf), (0,0,20,20)))

    def test_detects_black_dummy_and_updates_avoidance_grid(self):
        # 파란 RC카와 검은 dummy 블록을 각각 구분해 탐지하고 임시 격자 경로가 더미를 우회해야 한다.
        rgb = np.full((300, 400, 3), 130, dtype=np.uint8)  # 밝은 회색 바닥 배경
        rgb[135:165, 185:215] = (15, 15, 18)  # 화면 정중앙에 검은색 dummy 블록 배치
        depth = np.full((300, 400), 1.0, dtype=np.float32)  # 1.0m 거리 깊이 영상
        rgb_msg = SimpleNamespace(width=400, height=300, data=rgb.tobytes())
        depth_msg = SimpleNamespace(width=400, height=300, data=depth.tobytes())

        vision = Vision()
        _, car_target = vision.observe('front', rgb_msg, depth_msg, (1.0, 2.0, 0.0))
        self.assertIsNone(car_target)  # 파란 RC카는 없으므로 None이어야 한다.
        self.assertEqual(len(vision.last_dummies['front']), 1)  # 검은 dummy 1개가 탐지되어야 한다.

        mem = SimDummyMemory()
        mem.update(1.0, (1.0, 2.0, 0.0), vision.last_dummies['front'])
        active = mem.update(1.2, (1.0, 2.0, 0.0), vision.last_dummies['front'])
        self.assertEqual(len(active), 1)  # 2프레임 연속 관측 후 확정된다.

        base = grid_map()
        blocked_grid = overlay_dummies(base, active)  # 확정된 더미를 임시 격자에 반영
        self.assertFalse(blocked_grid.safe(active[0]))  # 더미 위치는 이제 안전하지 않은 칸이어야 한다.

    def test_fov_exit_quick_pan_vs_central_loss(self):
        # 좌우로 빠르게 가로질러 화각을 벗어난 경우에만 짧은 고속 회전을 내고 45도 도달 후 종료해야 한다.
        rec = FovExitRecovery()
        bot = (1.0, 1.0, 0.0)
        for idx, y_off in enumerate((0.0, -0.20, -0.45)):  # 오른쪽(-Y)으로 빠르게 횡이탈
            rec.observe(1.0 + idx * 0.15, (2.0, 1.0 + y_off), bot, source='front')
        out = rec.step_lost(1.40, bot)
        self.assertIsNotNone(out)
        turn_cmd, side = out
        self.assertEqual(side, 'RIGHT')
        self.assertLess(turn_cmd, -0.5)  # 오른쪽(음수 각속도)으로 빠르게 고개를 돌려야 한다.
        # 최대 허용 시간(1.1초)이 지나도 못 찾으면 None을 돌려주어 CV/CTRV 예측으로 넘겨야 한다.
        self.assertIsNone(rec.step_lost(2.65, bot))

        # 정면 중앙에서 사라진 경우에는 QUICK_PAN을 발동하지 않아야 한다.
        rec_center = FovExitRecovery()
        for idx in range(3):
            rec_center.observe(1.0 + idx * 0.15, (1.8 + idx * 0.1, 1.0), bot, source='front')
        self.assertIsNone(rec_center.step_lost(1.40, bot))


if __name__ == '__main__':
    unittest.main()
