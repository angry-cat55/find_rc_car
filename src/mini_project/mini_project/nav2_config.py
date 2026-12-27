"""벽과 더미의 인플레이션을 따로 계산하고 큰 비용을 적용한다."""

from pathlib import Path  # 파일 경로를 다루는 도구
from copy import deepcopy  # 기존 Nav2 회전 설정은 유지하고 느린 서버용으로 복사한다.
import tempfile  # 실행용 임시 YAML 파일을 만드는 도구
import yaml  # YAML 설정 파일을 읽고 쓰는 도구

# 현장 점검용 초기값이다. 벽은 기존보다 좁게, 더미는 더 멀리서부터 우회하도록 설정한다.
WALL_RADIUS = {'local_costmap': 0.40, 'global_costmap': 0.30}  # 벽과 라이다 장애물 주변 비용 반경(m)
DUMMY_INFLATION_RADIUS = 0.42  # 점군 반경 0.18m를 포함해 중심부터 약 0.60m까지 비용을 준다.


def dummy_layer_config():
    """2D LiDAR 광선에 지워지지 않도록 분리한 더미 전용 ObstacleLayer 설정을 돌려준다."""
    return {
        'plugin': 'nav2_costmap_2d::ObstacleLayer',  # Nav2 기본 2D 장애물 레이어 플러그인 사용
        'enabled': True,  # 레이어 활성화
        'combination_method': 0,  # 더미 전용 지도 안에서 비워진 칸은 이전 비용도 지운다.
        'observation_sources': 'dummy_points',  # 구독할 관측 소스 이름
        'dummy_points': {
            'topic': 'dummy/points',  # DummyObstacleNode가 발행하는 점군 토픽
            'data_type': 'PointCloud2',  # 3차원 점군 메시지 형식
            'marking': True,  # 활성 더미 위치를 장애물로 칠한다.
            'clearing': True,  # 치워지거나 만료된 더미 위치를 비움 점군으로 즉시 지운다.
            'min_obstacle_height': 0.0,  # 바닥 근처 낮은 더미도 놓치지 않도록 0m부터 허용
            'max_obstacle_height': 2.0,  # 일반 장애물 허용 최대 높이
            'obstacle_min_range': 0.0,  # 로봇 바로 앞 점도 표시 허용
            'obstacle_max_range': 2.2,  # 2.2m 안쪽 점만 실제 장애물로 칠한다.
            'raytrace_min_range': 0.0,  # 로봇 중심부터 광선 추적 시작
            'raytrace_max_range': 3.0,  # 2.5m 비움용 원이 이전 잔상을 깨끗이 지우도록 3.0m까지 허용
        },
    }


def customize_nav2_dict(data, monitor_dummy=False):
    """벽과 더미가 서로의 반경을 키우지 않도록 계산 순서를 분리한다."""
    behavior = data.get('behavior_server', {}).get('ros__parameters', {})
    if behavior:
        # Nav2 Jazzy의 Spin은 서버 단위로 속도를 읽으므로 별도 서버에 느린 회전을 둔다.
        slow = deepcopy(behavior)
        slow['behavior_plugins'] = ['waypoint_spin']  # 액션 이름도 기존 spin과 구분한다.
        slow['waypoint_spin'] = {'plugin': 'nav2_behaviors::Spin'}
        slow['max_rotational_vel'] = 0.25  # 최대 약 14도/초
        slow['min_rotational_vel'] = 0.15
        data['waypoint_behavior_server'] = {'ros__parameters': slow}
    for costmap_name in ('local_costmap', 'global_costmap'):
        outer = data.get(costmap_name, {})  # 상위 코스트맵 블록 조회
        inner = outer.get(costmap_name, {})  # 내부 노드 이름 블록 조회
        params = inner.get('ros__parameters', {})  # ROS 파라미터 딕셔너리 조회
        if not params:  # 해당 블록이 없으면 건너뛴다.
            continue

        # 벽과 라이다 점에만 기존 인플레이션 레이어를 적용한다.
        inflation = params.setdefault('inflation_layer', {})
        inflation.setdefault('plugin', 'nav2_costmap_2d::InflationLayer')
        inflation['inflation_radius'] = WALL_RADIUS[costmap_name]
        obstacle = 'voxel_layer' if costmap_name == 'local_costmap' else 'obstacle_layer'
        original = params.get('plugins', ['static_layer', obstacle, 'inflation_layer'])
        plugins = [name for name in original if name != 'dummy_layer']
        if 'inflation_layer' not in plugins:
            plugins.append('inflation_layer')
        params['plugins'] = [*plugins, 'dummy_layer']  # 벽 계산이 끝난 뒤 더미 결과를 합친다.

        # 별도 지도에서 더미만 부풀린다. 기존 벽은 지우지 않고 미확인 구역도 보존한다.
        params['dummy_layer'] = {
            'plugin': 'nav2_costmap_2d::PluginContainerLayer',
            'enabled': True,
            'combination_method': 2 if params.get('track_unknown_space', False) else 1,
            'plugins': ['blocks', 'padding'],
            'blocks': dummy_layer_config(),  # 카메라가 보낸 더미 점군
            'padding': {
                'plugin': 'nav2_costmap_2d::InflationLayer',
                'inflation_radius': DUMMY_INFLATION_RADIUS,
                'cost_scaling_factor': 3.0,  # 벽의 4.0보다 천천히 비용을 낮춰 여유를 둔다.
            },
        }

    if monitor_dummy:  # 자동 추적 시에만 카메라 점군을 충돌 감시에도 연결한다.
        monitor = data['collision_monitor']['ros__parameters']
        sources = monitor['observation_sources']  # 기존 라이다 감시 설정은 그대로 둔다.
        if 'dummy_cloud' not in sources:
            sources.append('dummy_cloud')
        monitor['dummy_cloud'] = {
            'type': 'pointcloud', 'topic': 'dummy/points',  # 로컬 지도가 받는 것과 같은 점군
            'min_height': 0.0, 'max_height': 2.0,  # 더미 점 높이 0.15m를 포함한다.
            'enabled': True,  # 영상 수신 중단 시 기존 source_timeout을 적용한다.
        }

    return data  # 수정된 설정 딕셔너리를 돌려준다.


def build_nav2_config_file(source_yaml_path, monitor_dummy=False):
    """원본 nav2.yaml을 읽어 더미 회피 설정을 합친 임시 YAML 파일 경로를 돌려준다."""
    raw = yaml.safe_load(Path(source_yaml_path).read_text(encoding='utf-8'))  # 원본 YAML 읽기
    updated = customize_nav2_dict(raw, monitor_dummy=monitor_dummy)
    temp = tempfile.NamedTemporaryFile(
        mode='w', prefix='mini_project_nav2_', suffix='.yaml', delete=False, encoding='utf-8',
    )  # launch가 실행되는 동안 읽을 임시 설정 파일 생성
    with temp:  # 파일을 안전하게 열고 닫는다.
        yaml.safe_dump(updated, temp, sort_keys=False, allow_unicode=True)  # 수정된 YAML 기록
    return temp.name  # 생성된 YAML 파일의 절대 경로 반환
