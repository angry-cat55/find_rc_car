"""더미 단기 기억(거리·클러스터링·시야 삭제·TTL)과 Nav2 설정 보정을 검증한다."""

import unittest  # 파이썬 기본 단위 테스트 도구

from mini_project.dummy_tracker import DummyTracker, build_costmap_points  # 실물 패키지 더미 단기 기억
from mini_project.nav2_config import customize_nav2_dict  # Inflation 0.75배 축소 및 더미 레이어 병합


class DummyTrackerTest(unittest.TestCase):
    """더미 탐지 노이즈 제거와 위치 변경 시 삭제 규칙을 확인한다."""

    def test_requires_two_hits_and_merges_jitter(self):
        """1프레임 단발 오탐은 무시하고, 2프레임 연속 관측 시 하나로 묶어 확정해야 한다."""
        tracker = DummyTracker()  # 기본 파라미터로 단기 기억 생성
        pose = (0.0, 0.0, 0.0)  # 원점에서 +X 방향을 보는 로봇

        # 첫 프레임에서는 아직 확정되지 않아 빈 목록이어야 한다.
        self.assertEqual(tracker.update(1.0, pose, [(1.0, 0.0)]), [])
        # 두 번째 프레임에서 10cm 옆에 약간 흔들려 찍혀도 같은 더미로 묶여 1개만 확정되어야 한다.
        active = tracker.update(1.2, pose, [(1.1, 0.0)])
        self.assertEqual(len(active), 1)
        self.assertAlmostEqual(active[0][0], 1.04, places=3)

    def test_range_and_rc_car_overlap_filters(self):
        """유효 거리(0.25~2.0m) 밖이거나 RC카 위치와 겹치는 점은 장애물에서 제외해야 한다."""
        tracker = DummyTracker()  # 단기 기억 생성
        pose = (0.0, 0.0, 0.0)  # 로봇 자세
        for t in (1.0, 1.2):  # 2프레임 연속으로 넣어도 조건 밖이면 확정되면 안 된다.
            active = tracker.update(
                t, pose,
                [(0.15, 0.0), (2.40, 0.0), (1.20, 0.05)],  # 너무 가까움, 너무 멈, RC카와 겹침
                car_xy=(1.20, 0.0),
            )
        self.assertEqual(active, [])  # 세 점 모두 걸러져야 한다.

    def test_clears_quickly_in_fov_and_keeps_ttl_outside_fov(self):
        """정면 시야 안에서 치워지면 0.9초 뒤 즉시 지우고, 회피로 시야 밖으로 나가면 TTL(10초) 동안 유지해야 한다."""
        tracker = DummyTracker()  # 단기 기억 생성
        forward_pose = (0.0, 0.0, 0.0)  # +X 정면을 바라보는 자세
        turned_pose = (0.0, 0.0, 1.2)  # 회피하느라 옆으로 고개를 돌린 자세(시야 이탈)

        tracker.update(1.0, forward_pose, [(1.0, 0.0)])  # 1회 관측
        self.assertEqual(len(tracker.update(1.2, forward_pose, [(1.0, 0.0)])), 1)  # 2회 관측 확정

        # 로봇이 고개를 돌려 시야 밖으로 나갔을 때는 5초가 지나도 지워지지 않고 유지되어야 한다.
        self.assertEqual(len(tracker.update(6.0, turned_pose, [])), 1)
        # 하지만 마지막 관측(1.2초) 뒤 TTL 10초가 지난 11.5초에는 자동 소멸해야 한다.
        self.assertEqual(tracker.update(11.5, turned_pose, []), [])

        # 다시 정면에 새 더미가 나타나 확정된 뒤 치워진 상황을 검사한다.
        tracker.update(12.0, forward_pose, [(1.1, 0.0)])
        self.assertEqual(len(tracker.update(12.2, forward_pose, [(1.1, 0.0)])), 1)
        # 정면 시야 안에 있는데 안 보이기 시작해 0.9초 이상 지나면 TTL을 기다리지 않고 즉시 삭제되어야 한다.
        self.assertEqual(len(tracker.update(12.4, forward_pose, [])), 1)
        self.assertEqual(tracker.update(13.4, forward_pose, []), [])

    def test_nav2_config_scales_inflation_and_inserts_dummy_layer(self):
        """Nav2 설정의 안전 반경이 0.75배(0.45 -> 0.34m)가 되고 inflation 앞에 dummy_layer가 들어가야 한다."""
        sample = {
            'local_costmap': {'local_costmap': {'ros__parameters': {
                'plugins': ['static_layer', 'voxel_layer', 'inflation_layer'],
                'inflation_layer': {'inflation_radius': 0.45},
            }}},
            'global_costmap': {'global_costmap': {'ros__parameters': {
                'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
                'inflation_layer': {'inflation_radius': 0.45},
            }}},
        }  # 기존 nav2.yaml 구조 모사
        out = customize_nav2_dict(sample, inflation_scale=0.75)  # 0.75배 축소 및 레이어 추가 실행
        local_params = out['local_costmap']['local_costmap']['ros__parameters']
        global_params = out['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(local_params['inflation_layer']['inflation_radius'], 0.34)
        self.assertEqual(global_params['inflation_layer']['inflation_radius'], 0.34)
        self.assertEqual(local_params['plugins'], ['static_layer', 'voxel_layer', 'dummy_layer', 'inflation_layer'])
        self.assertIn('dummy_layer', local_params)

        # 점군은 360도 비움 원(360개)과 활성 더미 점(중심 1 + 둘레 8 = 9개)을 포함해야 한다.
        pts = build_costmap_points((0.0, 0.0, 0.0), [(1.0, 0.0)])
        self.assertEqual(len(pts), 360 + 9)


if __name__ == '__main__':
    unittest.main()
