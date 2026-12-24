"""고정 웹캠 목표의 지도 경계와 대체 접근 지점을 확인한다."""

import math  # 회전된 지도도 검사한다.
from types import SimpleNamespace as Obj  # ROS 없이 가상의 지도 메시지를 만든다.
import unittest  # 서로 다른 지도 상황을 확인한다.

from mini_project.webcam_goal import map_cell, nearby_free_goal


def grid(yaw=0.0):
    q = Obj(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    origin = Obj(position=Obj(x=2., y=3.), orientation=q)
    return Obj(info=Obj(width=10, height=10, resolution=0.1, origin=origin), data=[0] * 100)


class WebcamGoalTest(unittest.TestCase):
    def test_bounds_and_rotated_map(self):
        g = grid(math.pi / 2)  # 지도 원점이 회전해도 안팎을 구분해야 한다.
        g.data[5 * 10 + 5] = -1  # 미확인 칸도 웹캠 좌표 자체로는 허용한다.
        self.assertEqual(map_cell(g, 1.45, 3.55), (5, 5))
        self.assertIsNone(map_cell(g, 2.05, 3.5))
        self.assertIsNone(map_cell(None, 1., 1.))

    def test_blocked_goal_finds_free_cell_and_keeps_distance(self):
        g = grid()
        g.data[5 * 10 + 5] = 100  # 접근점이 벽에 있으면 주변 빈 칸을 찾는다.
        target = (2.55, 3.55, 0.)
        car = (2.9, 3.55)
        result = nearby_free_goal(g, target, car, radius=.25, min_car_distance=.35)
        self.assertIsNotNone(result)
        self.assertEqual(g.data[map_cell(g, *result[:2])[1] * 10 + map_cell(g, *result[:2])[0]], 0)
        self.assertGreaterEqual(math.dist(result[:2], car), .35)

    def test_no_free_cell(self):
        g = grid()
        g.data = [-1] * 100  # 전체가 미확인일 때 이동 목표를 만들지 않는다.
        self.assertIsNone(nearby_free_goal(g, (2.5, 3.5, 0.), (2.9, 3.9)))


if __name__ == '__main__':
    unittest.main()
