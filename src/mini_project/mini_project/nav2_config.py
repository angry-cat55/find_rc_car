"""기존 TurtleBot4 Nav2 설정을 유지한 채 Inflation 축소와 더미 전용 레이어만 덧붙인다."""

from pathlib import Path  # 파일 경로를 다루는 도구
import tempfile  # 실행용 임시 YAML 파일을 만드는 도구
import yaml  # YAML 설정 파일을 읽고 쓰는 도구

DEFAULT_INFLATION_RADIUS = 0.45  # 기존 Nav2 기본 안전 반경(m)
MIN_SAFE_INFLATION_RADIUS = 0.20  # 터틀봇 외곽 반경(0.189m)보다 작아지지 않게 지키는 하한값(m)


def dummy_layer_config():
    """2D LiDAR 광선에 지워지지 않도록 분리한 더미 전용 ObstacleLayer 설정을 돌려준다."""
    return {
        'plugin': 'nav2_costmap_2d::ObstacleLayer',  # Nav2 기본 2D 장애물 레이어 플러그인 사용
        'enabled': True,  # 레이어 활성화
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


def customize_nav2_dict(data, inflation_scale=0.75):
    """Nav2 설정 딕셔너리의 Inflation 반경을 0.75배로 줄이고 local_costmap에 dummy_layer를 넣는다."""
    for costmap_name in ('local_costmap', 'global_costmap'):  # 로컬·글로벌 코스트맵 둘 다 안전 반경을 조정한다.
        outer = data.get(costmap_name, {})  # 상위 코스트맵 블록 조회
        inner = outer.get(costmap_name, {})  # 내부 노드 이름 블록 조회
        params = inner.get('ros__parameters', {})  # ROS 파라미터 딕셔너리 조회
        if not params:  # 해당 블록이 없으면 건너뛴다.
            continue

        inflation = params.setdefault('inflation_layer', {})  # inflation_layer 설정 가져오기
        old_radius = float(inflation.get('inflation_radius', DEFAULT_INFLATION_RADIUS))  # 기존 반경 읽기
        # 기존 반경(예: 0.45m)에 0.75를 곱해 약 0.34m로 줄이되 로봇 반경보다는 크게 유지한다.
        inflation['inflation_radius'] = max(MIN_SAFE_INFLATION_RADIUS, round(old_radius * inflation_scale, 2))

        if costmap_name == 'local_costmap':  # 길을 꽉 막지 않는 더미 회피는 로컬 코스트맵에서만 가볍게 처리한다.
            plugins = list(params.get('plugins', ['static_layer', 'voxel_layer', 'inflation_layer']))  # 기존 플러그인 순서 복사
            if 'dummy_layer' not in plugins:  # 아직 더미 레이어가 없다면
                if 'inflation_layer' in plugins:  # inflation_layer 바로 앞에 넣어야 더미 주변에도 안전 반경이 생긴다.
                    idx = plugins.index('inflation_layer')  # inflation_layer 위치 찾기
                    plugins.insert(idx, 'dummy_layer')  # 그 바로 앞에 dummy_layer 삽입
                else:  # 혹시 inflation_layer가 없으면 맨 끝에 추가한다.
                    plugins.append('dummy_layer')
            params['plugins'] = plugins  # 갱신된 플러그인 목록 저장
            params['dummy_layer'] = dummy_layer_config()  # 더미 전용 레이어 세부 설정 등록

    return data  # 수정된 설정 딕셔너리를 돌려준다.


def build_nav2_config_file(source_yaml_path, inflation_scale=0.75):
    """원본 nav2.yaml을 읽어 더미 회피 설정을 합친 임시 YAML 파일 경로를 돌려준다."""
    raw = yaml.safe_load(Path(source_yaml_path).read_text(encoding='utf-8'))  # 원본 YAML 읽기
    updated = customize_nav2_dict(raw, inflation_scale=inflation_scale)  # Inflation 축소 및 dummy_layer 추가
    temp = tempfile.NamedTemporaryFile(
        mode='w', prefix='mini_project_nav2_', suffix='.yaml', delete=False, encoding='utf-8',
    )  # launch가 실행되는 동안 읽을 임시 설정 파일 생성
    with temp:  # 파일을 안전하게 열고 닫는다.
        yaml.safe_dump(updated, temp, sort_keys=False, allow_unicode=True)  # 수정된 YAML 기록
    return temp.name  # 생성된 YAML 파일의 절대 경로 반환
