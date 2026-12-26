"""실제 터틀봇에서 저장한 맵으로 위치 추정과 주행 준비를 시작한다."""

from pathlib import Path  # 홈 폴더에서 맵 파일 위치를 찾는다.

from ament_index_python.packages import get_package_share_path  # 설치된 ROS 패키지 위치를 찾는다.
from launch import LaunchDescription  # 실행할 목록을 만든다.
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition  # 옵션에 따라 실행할 대상을 고른다.
from launch.event_handlers import OnExecutionComplete, OnProcessExit  # 준비가 끝난 다음 단계로 간다.
from launch.events import Shutdown  # 준비가 실패하면 실행을 마무리한다.
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution  # 실행 옵션과 경로를 읽는다.
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from launch_ros.descriptions import ComposableNode  # Nav2가 제공하는 기존 노드들을 불러온다.
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue  # YAML 설정과 옵션을 읽는다.
from nav2_common.launch import RewrittenYaml  # YAML 설정을 로봇 이름 아래에 둔다.

from mini_project.component_loader import ConfirmComponents
from mini_project.nav2_config import build_nav2_config_file  # Inflation 0.75배 축소와 더미 레이어를 합친다.


def generate_launch_description():
    # 수업 예제에서 썼던 터틀봇의 위치 추정, Nav2, RViz 실행 파일을 가져온다.
    turtlebot_nav = get_package_share_path('turtlebot4_navigation')
    viz_launch = get_package_share_path('turtlebot4_viz') / 'launch'
    default_map = Path.home() / 'rokey_ws/maps/first_map.yaml'  # SLAM으로 저장해 둔 맵이다.

    # 실제 로봇 시간과 같은 로봇 이름을 세 실행 파일에 전달한다.
    robot_args = {'namespace': LaunchConfiguration('namespace'), 'use_sim_time': 'false'}
    namespace = LaunchConfiguration('namespace')
    follow = LaunchConfiguration('follow')
    webcam = LaunchConfiguration('webcam')
    tf_remaps = [
        ('/tf', PathJoinSubstitution(['/', namespace, 'tf'])),
        ('/tf_static', PathJoinSubstitution(['/', namespace, 'tf_static'])),
    ]  # 내부에서 생성하는 노드도 모두 같은 TF 토픽을 쓴다.
    setup_robot = Node(
        package='mini_project', executable='prepare_robot', name='prepare_robot',
        namespace=namespace, output='screen', remappings=tf_remaps,
        parameters=[{
            'initial_x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
            'initial_y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
            'initial_yaw_deg': ParameterValue(LaunchConfiguration('initial_yaw_deg'), value_type=float),
            'auto_initial_pose': ParameterValue(LaunchConfiguration('auto_initial_pose'), value_type=bool),
        }],
        condition=IfCondition(follow),  # 기존 지도 확인 모드에서는 도킹 명령을 보내지 않는다.
    )

    def config_file(filename):
        return ParameterFile(RewrittenYaml(
            source_file=str(turtlebot_nav / 'config' / filename),
            root_key=namespace, param_rewrites={}, convert_types=True,
        ))

    def nav2_config_file():
        # 원본 TurtleBot4 nav2.yaml을 유지한 채 안전 반경 0.75배 축소와 더미 레이어만 덧붙인다.
        merged_yaml = build_nav2_config_file(turtlebot_nav / 'config' / 'nav2.yaml', inflation_scale=0.75)
        return ParameterFile(RewrittenYaml(
            source_file=merged_yaml,
            root_key=namespace, param_rewrites={}, convert_types=True,
        ))

    def managed_container(container, manager, components, node_names, config, remaps=(),
                          on_loaded=None, condition=None):
        # 상태 관리자를 마지막에 불러온다. 그때부터 모든 노드를 순서대로 활성화한다.
        manager_node = ComposableNode(
            package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
            name=manager, parameters=[{
                'autostart': True, 'node_names': node_names,
            }],
        )
        loader = ConfirmComponents(
            PathJoinSubstitution(['/', namespace, container]), [*components, manager_node],
        )
        actions = [
            PushRosNamespace(namespace),  # 컨테이너와 그 안의 노드를 같은 로봇 아래에 둔다.
            SetParameter('use_sim_time', False),  # 실제 로봇에서는 시스템 시간을 쓴다.
            *(SetRemap(source, target) for source, target in remaps),
            Node(
                package='rclcpp_components', executable='component_container_isolated',
                name=container, output='screen', parameters=[config], remappings=tf_remaps,
            ),
        ]
        if on_loaded is not None:
            def after_load(event, context):
                # 전체 노드가 등록된 경우에만 카메라와 추적 노드를 켠다.
                return on_loaded() if loader.loaded and not context.is_shutdown else []

            actions.append(RegisterEventHandler(OnExecutionComplete(
                target_action=loader, on_completion=after_load,
            )))
        return GroupAction([*actions, loader], condition=condition)

    def start_localization():
        config = config_file('localization.yaml')  # 수업에서 쓰는 AMCL 설정
        return managed_container('localization_container', 'lifecycle_manager_localization', [
            ComposableNode(
                package='nav2_map_server', plugin='nav2_map_server::MapServer', name='map_server',
                parameters=[config, {'yaml_filename': LaunchConfiguration('map')}], remappings=tf_remaps,
            ),
            ComposableNode(
                package='nav2_amcl', plugin='nav2_amcl::AmclNode', name='amcl',
                parameters=[config], remappings=tf_remaps,
            ),
        ], ['map_server', 'amcl'], config)

    def start_nav2(on_loaded=None, condition=None):
        config = nav2_config_file()  # 더미 전용 레이어와 줄어든 안전 반경이 반영된 설정을 읽는다.
        # TurtleBot4 navigation_launch.py의 노드와 플러그인 조합을 사용한다.
        specs = [
            ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
            ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server'),
            ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
            ('nav2_route', 'nav2_route::RouteServer', 'route_server'),
            ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
            ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother'),
            ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor'),
            ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
            ('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', 'waypoint_follower'),
            ('opennav_docking', 'opennav_docking::DockingServer', 'docking_server'),
        ]
        velocity_nodes = {'controller_server', 'behavior_server', 'velocity_smoother'}
        components = [
            ComposableNode(package=package, plugin=plugin, name=name, parameters=[config],
                           remappings=tf_remaps + ([('cmd_vel', 'cmd_vel_nav')]
                                                  if name in velocity_nodes else []))
            for package, plugin, name in specs
        ]
        scan = PathJoinSubstitution(['/', namespace, 'scan'])
        dummy_points = PathJoinSubstitution(['/', namespace, 'dummy/points'])  # 더미 장애물 점군 토픽
        scan_remaps = [
            *[(PathJoinSubstitution(['/', namespace, costmap, 'scan']), scan)
              for costmap in ('global_costmap', 'local_costmap')],
            # local_costmap 내부 노드가 같은 로봇 네임스페이스의 dummy/points를 받도록 연결한다.
            (PathJoinSubstitution(['/', namespace, 'local_costmap/dummy/points']), dummy_points),
        ]
        # 내부 비용 지도가 전체 YAML을 읽도록 컨테이너에도 같은 설정을 넘긴다.
        return managed_container('nav2_container', 'lifecycle_manager_navigation',
                                 components, [name for _, _, name in specs], config,
                                 scan_remaps, on_loaded, condition)

    def start_following():
        return [
            Node(
                package='mini_project', executable='webcam_target', namespace=namespace, output='screen',
                condition=IfCondition(webcam),
                parameters=[{'show_window': ParameterValue(LaunchConfiguration('rviz'), value_type=bool)}],
            ),  # 고정 웹캠에서 찾은 RC카의 지도 좌표를 발행한다.
            Node(
                package='mini_project', executable='object_depth', namespace=namespace, output='screen',
                remappings=[('/object_depth/image/compressed', 'object_depth/image/compressed'),
                            ('/object_depth/target', 'object_depth/target')],
                parameters=[{
                    'rgb_topic': 'oakd/rgb/image_raw/compressed',
                    'depth_topic': 'oakd/stereo/image_raw/compressedDepth',
                    'camera_info_topic': 'oakd/rgb/camera_info',
                    'show_window': ParameterValue(LaunchConfiguration('rviz'), value_type=bool),
                }],  # 전방 카메라를 읽고 탐지 박스가 그려진 영상을 보여준다.
            ),
            Node(
                package='mini_project', executable='dummy_obstacle', name='dummy_obstacle',
                namespace=namespace, output='screen', remappings=tf_remaps,
            ),  # 전방 카메라의 dummy를 단기 기억으로 관리해 local_costmap과 RViz에 보낸다.
            Node(
                package='mini_project', executable='pick_waypoint', name='waypoint_picker',
                namespace=namespace, output='screen', remappings=tf_remaps,
                arguments=['--auto-only'],
                condition=IfCondition(LaunchConfiguration('pick_waypoint')),
            ),  # 아직 실물 탐색 웨이포인트를 안 찍었으면 SLAM 지도 클릭 창을 자동으로 띄운다.
            Node(
                package='mini_project', executable='nav_follow_car', name='nav_follow_car',
                namespace=namespace, output='screen', remappings=tf_remaps,
                parameters=[{
                    'stop_distance': ParameterValue(LaunchConfiguration('stop_distance'), value_type=float),
                    'webcam': ParameterValue(webcam, value_type=bool),
                }],
            ),  # Nav2 준비가 끝나면 이 노드가 RC카 추적 목표를 보낸다.
        ]

    def after_robot_setup(event, context):
        if context.is_shutdown:
            return []  # 종료 도중에는 새 노드를 켜지 않는다.
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='로봇 준비 실패. prepare_robot 로그를 확인하세요.'))]
        return [start_nav2(on_loaded=start_following)]

    # 실행 파일마다 설정을 분리해 서로의 기본 옵션에 영향을 주지 않게 한다.
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot6', description='로봇 이름'),
        DeclareLaunchArgument('map', default_value=str(default_map), description='저장한 맵 YAML 경로'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='RViz를 같이 띄울지 선택'),
        DeclareLaunchArgument('follow', default_value='false', choices=['true', 'false'],
                              description='자동 도킹·언도킹과 RC카 추적을 시작할지 선택'),
        DeclareLaunchArgument('webcam', default_value='false', choices=['true', 'false'],
                              description='RC카를 처음 찾을 때 고정 웹캠도 사용할지 선택'),
        DeclareLaunchArgument('initial_x', default_value='0.0', description='언도킹 위치의 맵 x(m)'),
        DeclareLaunchArgument('initial_y', default_value='0.0', description='언도킹 위치의 맵 y(m)'),
        DeclareLaunchArgument('initial_yaw_deg', default_value='180.0',
                              description='언도킹 후 맵에서 바라보는 각도(도)'),
        DeclareLaunchArgument('auto_initial_pose', default_value='true', choices=['true', 'false'],
                              description='false면 RViz에서 2D Pose Estimate를 입력할 때까지 기다림'),
        DeclareLaunchArgument('stop_distance', default_value='0.75', description='RC카 앞 정차 거리(m)'),
        DeclareLaunchArgument('pick_waypoint', default_value='true', choices=['true', 'false'],
                              description='미설정 시 완전 유실 탐색 웨이포인트 SLAM 클릭 창을 띄울지 선택'),
        start_localization(),
        start_nav2(condition=UnlessCondition(follow)),  # 기존 지도 확인 모드
        # 위치 추정이 먼저 통신을 시작하도록 RViz와 준비 노드의 실행을 나눈다.
        TimerAction(period=8.0, actions=[
            GroupAction([
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(viz_launch / 'view_navigation.launch.py')),
                    launch_arguments=robot_args.items(),
                ),
            ], condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
        RegisterEventHandler(OnProcessExit(target_action=setup_robot, on_exit=after_robot_setup)),
        TimerAction(period=6.0, actions=[setup_robot]),  # 실제 active 상태는 노드에서 확인한다.
    ])
