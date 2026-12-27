"""더미 단기 기억(거리·클러스터링·시야 삭제·TTL)과 Nav2 설정 보정을 검증한다."""

import unittest  # 파이썬 기본 단위 테스트 도구

from mini_project.dummy_tracker import DummyTracker, build_costmap_points, filter_duplicate_dummies  # 실물 패키지 더미 단기 기억
from mini_project.nav2_config import customize_nav2_dict  # 더미 레이어와 로컬 지도 설정


class DummyTrackerTest(unittest.TestCase):
    """더미 탐지 노이즈 제거와 위치 변경 시 삭제 규칙을 확인한다."""

    def test_first_hit_and_close_neighbors(self):
        """첫 프레임에서 가까운 두 물체를 각각 등록하고 새 위치를 바로 반영한다."""
        tracker = DummyTracker()
        robot = (0.0, 0.0, 0.0)
        points = [(1.0, 0.0), (1.0, 0.2)]
        self.assertEqual(tracker.update(1.0, robot, points), points)
        self.assertEqual(tracker.update(1.1, robot, [(1.1, 0.0)]), [(1.0, 0.2), (1.04, 0.0)])

    def test_merge_distance_and_smoothing(self):
        robot = (0., 0., 0.)
        for gap in (0.19, 0.25, 0.30, 0.31):
            tracker = DummyTracker()
            tracker.update(0., robot, [(1., 0.)])
            result = tracker.update(1., robot, [(1. + gap, 0.)])
            self.assertEqual(len(result), 1 if gap <= 0.30 else 2)
            if gap <= 0.30:
                self.assertAlmostEqual(result[0][0], 1. + 0.4 * gap)

    def test_duplicate_boxes(self):
        a = dict(name='dummy', distance=1., box=(0, 0, 100, 100))
        duplicate = dict(a, distance=1.2, box=(5, 5, 105, 105))
        side = dict(a, box=(90, 0, 190, 100))
        behind = dict(a, distance=1.5)
        missing = dict(a, distance=None)
        car = dict(a, name='rc_car')
        result = filter_duplicate_dummies([duplicate, side, a, behind, missing, car], 'dummy')
        self.assertCountEqual(result, [side, a, behind, missing, car])

    def test_range_and_memory(self):
        """먼 점과 잘못된 점만 제외한다. 가까운 장애물은 가려져도 유지한다."""
        tracker = DummyTracker()
        robot = (0.0, 0.0, 0.0)
        points = [(0.2, 0.0), (2.4, 0.0), (float('nan'), 0.0)]
        self.assertEqual(tracker.update(1.0, robot, points), points[:1])
        self.assertEqual(tracker.update(3.0, robot, []), points[:1])
        self.assertEqual(tracker.update(11.1, robot, []), points[:1])
        self.assertEqual(tracker.update(60., robot, []), points[:1])  # 정지 중에는 사라지지 않는다.
        self.assertEqual(tracker.update(61., (2.4, 0., 0.), []), [])  # 2m 밖으로 지나간 뒤 만료한다.

    def test_monitor_keeps_lidar(self):
        """주행 모드에서만 충돌 감시에 카메라 점군을 더한다."""
        params = {'observation_sources': ['scan'], 'source_timeout': 1.0}
        data = {'collision_monitor': {'ros__parameters': params}}
        customize_nav2_dict(data)
        self.assertEqual(params['observation_sources'], ['scan'])
        customize_nav2_dict(data, monitor_dummy=True)
        self.assertEqual(params['observation_sources'], ['scan', 'dummy_cloud'])
        self.assertEqual(params['dummy_cloud']['topic'], 'dummy/points')
        self.assertEqual(params['source_timeout'], 1.0)

    def test_waypoint_spin_does_not_slow_quick_pan(self):
        """기존 서버 속도는 유지하고 웨이포인트 전용 서버만 낮춘다."""
        params = {'min_rotational_vel': 0.4, 'max_rotational_vel': 1.0,
                  'rotational_acc_lim': 3.2, 'behavior_plugins': ['spin'],
                  'spin': {'plugin': 'nav2_behaviors::Spin'}}
        data = {'behavior_server': {'ros__parameters': params}}
        customize_nav2_dict(data)
        self.assertEqual(params['max_rotational_vel'], 1.0)
        self.assertEqual(params['min_rotational_vel'], 0.4)
        slow = data['waypoint_behavior_server']['ros__parameters']
        self.assertEqual(slow['behavior_plugins'], ['waypoint_spin'])
        self.assertEqual(slow['waypoint_spin']['plugin'], 'nav2_behaviors::Spin')
        self.assertEqual((slow['min_rotational_vel'], slow['max_rotational_vel']), (0.15, 0.25))
        self.assertEqual(slow['rotational_acc_lim'], 3.2)

    def test_nav2_config_scales_inflation_and_inserts_dummy_layer(self):
        """벽과 더미 비용이 독립적이고 여러 번 적용해도 반경이 바뀌지 않아야 한다."""
        sample = {
            'local_costmap': {'local_costmap': {'ros__parameters': {
                'plugins': ['static_layer', 'voxel_layer', 'inflation_layer'],
                'inflation_layer': {'inflation_radius': 0.45},
            }}},
            'global_costmap': {'global_costmap': {'ros__parameters': {
                'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
                'track_unknown_space': True,
                'inflation_layer': {'inflation_radius': 0.45},
            }}},
        }  # 기존 nav2.yaml 구조 모사
        out = customize_nav2_dict(sample)
        customize_nav2_dict(out)  # 같은 설정을 재사용해도 더미 레이어가 중복되면 안 된다.
        local = out['local_costmap']['local_costmap']['ros__parameters']
        global_map = out['global_costmap']['global_costmap']['ros__parameters']
        for params, radius, mode in [(local, 0.40, 1), (global_map, 0.30, 2)]:
            self.assertEqual(params['inflation_layer']['inflation_radius'], radius)
            self.assertEqual(params['plugins'][-2:], ['inflation_layer', 'dummy_layer'])
            self.assertEqual(params['plugins'].count('dummy_layer'), 1)
            layer = params['dummy_layer']
            self.assertEqual(layer['plugin'], 'nav2_costmap_2d::PluginContainerLayer')
            self.assertEqual(layer['combination_method'], mode)
            self.assertEqual(layer['plugins'], ['blocks', 'padding'])
            self.assertEqual(layer['blocks']['dummy_points']['topic'], 'dummy/points')
            self.assertEqual(layer['padding']['inflation_radius'], 0.42)
            self.assertEqual(layer['padding']['cost_scaling_factor'], 3.0)

    def test_solid_dummy_padding(self):
        """6cm 격자 3칸 반경까지 중심과 가장자리를 채운다."""
        pts = build_costmap_points((0.0, 0.0, 0.0), [(1.0, 0.0)])
        disk = {(round(x - 1.0, 2), round(y, 2)) for x, y, _ in pts[360:]}
        self.assertEqual(len(disk), 113)
        for k in range(-6, 7):  # 로봇 앞뒤와 좌우 방향을 모두 검사한다.
            self.assertIn((round(k * 0.03, 2), 0.0), disk)
            self.assertIn((0.0, round(k * 0.03, 2)), disk)


if __name__ == '__main__':
    unittest.main()
