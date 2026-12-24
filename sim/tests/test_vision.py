"""RGB-D의 지도 변환과 유효하지 않은 깊이 처리를 검사한다."""
import math
import unittest
import numpy as np
from vision import project, depth_median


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


if __name__ == '__main__':
    unittest.main()
