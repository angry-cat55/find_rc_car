from setuptools import find_packages, setup

package_name = 'mini_project'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
         ['config/webcam_map.yaml', 'config/search_waypoint.yaml']),
        ('share/' + package_name + '/behavior_trees',
         ['behavior_trees/follow_car.xml']),  # RC카를 따라갈 때 쓸 Nav2 실행 순서
        ('share/' + package_name + '/launch',
         ['launch/navigation.launch.py']),  # ros2 launch에서 이 파일을 찾을 수 있게 설치한다.
        ('share/' + package_name + '/models',
         ['models/best.pt', 'models/webcam_best.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='team@example.com',
    description='RC카를 찾고 따라가기',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'object_depth = mini_project.object_depth:main',  # 물체 찾기
        'dummy_obstacle = mini_project.dummy_obstacle:main',  # 더미 단기 기억 및 코스트맵 점군 발행
        'pick_waypoint = mini_project.waypoint_picker:main',  # 실물 SLAM 완전 유실 탐색 웨이포인트 클릭 지정 창
        'prepare_robot = mini_project.nav_follow_car:prepare_robot',  # 도킹·언도킹과 위치 추정 준비
        'nav_follow_car = mini_project.nav_follow_car:main',  # Nav2로 RC카 따라가기
        'map_xy = mini_project.map_xy:main',  # 현재 지도 좌표를 한 번 출력
        'follow_car = mini_project.follow_car:main',  # RC카 따라가기
        'webcam_object_detect = mini_project.webcam_object_detect:main',  # 웹캠으로 물체 찾기
        'webcam_target = mini_project.webcam_object_detect:target_main',  # 웹캠 RC카 지도 좌표 발행
    ]},
)
