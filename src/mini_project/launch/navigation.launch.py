"""실제 터틀봇에서 저장한 맵으로 위치 추정과 주행 준비를 시작한다."""

from pathlib import Path  # 홈 폴더에서 맵 파일 위치를 찾는다.

from ament_index_python.packages import get_package_share_path  # 설치된 ROS 패키지 위치를 찾는다.
from launch import LaunchDescription  # 실행할 목록을 만든다.
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, GroupAction, OpaqueFunction, RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition  # 옵션에 따라 실행할 대상을 고른다.
from launch.event_handlers import OnExecutionComplete, OnProcessExit  # 준비가 끝난 다음 단계로 간다.
from launch.events import Shutdown  # 준비가 실패하면 실행을 마무리한다.
import tempfile  # 터틀봇 기본 RViz 설정을 보존하고 복사본만 수정한다.
import yaml  # RViz 화면에 더미 상자 표시를 추가한다.
from launch.substitutions import AllSubstitution, LaunchConfiguration, NotSubstitution, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from launch_ros.descriptions import ComposableNode  # Nav2가 제공하는 기존 노드들을 불러온다.
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue  # YAML 설정과 옵션을 읽는다.
from nav2_common.launch import RewrittenYaml  # YAML 설정을 로봇 이름 아래에 둔다.

from mini_project.component_loader import ConfirmComponents
from mini_project.nav2_config import build_nav2_config_file  # 로컬 지도와 더미 레이어 설정을 합친다.


def dummy_rviz_config():
    """기존 지도와 웨이포인트를 유지하고 더미 표시를 추가한다."""
    source = get_package_share_path('turtlebot4_viz') / 'rviz/navigation.rviz'
    config = yaml.safe_load(source.read_text(encoding='utf-8'))
    config['Visualization Manager']['Displays'].append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Dummy blocks',
        'Enabled': True, 'Value': True,
        'Topic': {'Value': 'dummy/markers', 'Durability Policy': 'Volatile',
                  'Reliability Policy': 'Reliable', 'Depth': 1},
    })  # 로봇 네임스페이스 아래의 마커만 표시한다.
    with tempfile.NamedTemporaryFile(mode='w', suffix='.rviz', delete=False) as out:
        yaml.safe_dump(config, out, sort_keys=False)
        return out.name


def generate_launch_description():
    # 수업 예제에서 썼던 터틀봇의 위치 추정, Nav2, RViz 실행 파일을 가져온다.
    turtlebot_nav = get_package_share_path('turtlebot4_navigation')
    default_map = Path.home() / 'rokey_ws/maps/first_map.yaml'  # SLAM으로 저장해 둔 맵이다.

    # 실제 로봇 시간과 같은 로봇 이름을 세 실행 파일에 전달한다.
    namespace = LaunchConfiguration('namespace')
    check = LaunchConfiguration('dummy_check')
    edit = LaunchConfiguration('edit_waypoint')
    webcam = LaunchConfiguration('webcam')
    # 고정 웹캠을 끄거나 점검·편집을 선택하면 도킹·언도킹과 추적도 시작하지 않는다.
    follow = AllSubstitution(LaunchConfiguration('follow'), webcam, NotSubstitution(check), NotSubstitution(edit))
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
        condition=IfCondition(follow),  # 지도 확인 모드에서는 언도킹하지 않는다.
    )

    def config_file(filename):
        return ParameterFile(RewrittenYaml(
            source_file=str(turtlebot_nav / 'config' / filename),
            root_key=namespace, param_rewrites={}, convert_types=True,
        ))

    def nav2_config_file(monitor_dummy):
        # 원본 TurtleBot4 nav2.yaml은 보존하고 실행용 설정만 만든다.
        merged_yaml = build_nav2_config_file(turtlebot_nav / 'config' / 'nav2.yaml', monitor_dummy=monitor_dummy)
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

    def start_nav2(on_loaded=None, monitor_dummy=True):
        config = nav2_config_file(monitor_dummy)  # 카메라가 켜질 때만 점군 수신을 요구한다.
        # TurtleBot4 navigation_launch.py의 노드와 플러그인 조합을 사용한다.
        specs = [
            ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
            ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server'),
            ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
            ('nav2_route', 'nav2_route::RouteServer', 'route_server'),
            ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
            ('nav2_behaviors', 'behavior_server::BehaviorServer', 'waypoint_behavior_server'),
            ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother'),
            ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor'),
            ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
            ('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', 'waypoint_follower'),
            ('opennav_docking', 'opennav_docking::DockingServer', 'docking_server'),
        ]
        velocity_nodes = {'controller_server', 'behavior_server', 'waypoint_behavior_server', 'velocity_smoother'}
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
            # 전역 경로를 계산할 때도 로컬 지도와 같은 장애물을 사용한다.
            *[(PathJoinSubstitution(['/', namespace, costmap, 'dummy/points']), dummy_points)
              for costmap in ('global_costmap', 'local_costmap')],
        ]
        # 내부 비용 지도가 전체 YAML을 읽도록 컨테이너에도 같은 설정을 넘긴다.
        return managed_container('nav2_container', 'lifecycle_manager_navigation',
                                 components, [name for _, _, name in specs], config,
                                 scan_remaps, on_loaded)

    def camera_nodes():
        return [
            Node(
                package='mini_project', executable='object_depth', namespace=namespace, output='screen',
                remappings=[('/object_depth/image/compressed', 'object_depth/image/compressed')],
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
        ]

    def start_stationary(context):
        nodes = []
        if IfCondition(edit).evaluate(context):
            # 저장한 위치가 있어도 편집 창을 열어 준다. 저장 전에는 기존 좌표를 유지한다.
            nodes.append(Node(package='mini_project', executable='pick_waypoint', name='waypoint_picker',
                              namespace=namespace, output='screen', remappings=tf_remaps))
        if IfCondition(check).evaluate(context):
            return [*nodes, start_nav2(), *camera_nodes()]  # 편집과 더미 점검을 한 번에 할 수 있다.
        if nodes:
            return nodes  # 편집만 할 때는 지도와 편집 창만 있으면 된다.
        return [start_nav2(monitor_dummy=False)]  # 지도만 볼 때는 카메라를 요구하지 않는다.

    def start_following():
        return [
            Node(
                package='mini_project', executable='webcam_target', namespace=namespace, output='screen',
                condition=IfCondition(webcam),
                parameters=[{'show_window': ParameterValue(LaunchConfiguration('rviz'), value_type=bool)}],
            ),  # 고정 웹캠에서 찾은 RC카의 지도 좌표를 발행한다.
            *camera_nodes(),  # 자동 추적과 정지 점검이 같은 카메라 처리를 사용한다.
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
                              description='도크 밖이면 먼저 도킹하고 언도킹 후 고정 웹캠 탐지를 기다린다'),
        DeclareLaunchArgument('dummy_check', default_value='false', choices=['true', 'false'],
                              description='자동 주행을 끄고 전방 카메라와 더미 장애물을 점검한다'),
        DeclareLaunchArgument('edit_waypoint', default_value='false', choices=['true', 'false'],
                              description='자동 주행을 끄고 기존 웨이포인트를 다시 지정한다'),
        DeclareLaunchArgument('webcam', default_value='true', choices=['true', 'false'],
                              description='고정 웹캠으로 추적을 시작한다. false면 자동 주행을 끈다'),
        DeclareLaunchArgument('initial_x', default_value='0.0', description='언도킹 위치의 맵 x(m)'),
        DeclareLaunchArgument('initial_y', default_value='0.0', description='언도킹 위치의 맵 y(m)'),
        DeclareLaunchArgument('initial_yaw_deg', default_value='180.0',
                              description='언도킹 후 맵에서 바라보는 각도(도)'),
        DeclareLaunchArgument('auto_initial_pose', default_value='true', choices=['true', 'false'],
                              description='언도킹 후 도크 앞 좌표를 자동 설정한다'),
        DeclareLaunchArgument('stop_distance', default_value='0.75', description='RC카 앞 정차 거리(m)'),
        DeclareLaunchArgument('pick_waypoint', default_value='true', choices=['true', 'false'],
                              description='미설정 시 완전 유실 탐색 웨이포인트 SLAM 클릭 창을 띄울지 선택'),
        start_localization(),
        OpaqueFunction(function=start_stationary, condition=UnlessCondition(follow)),
        # 위치 추정이 먼저 통신을 시작하도록 RViz와 준비 노드의 실행을 나눈다.
        TimerAction(period=8.0, actions=[
            GroupAction([
                Node(package='rviz2', executable='rviz2', name='rviz2', namespace=namespace,
                     arguments=['-d', dummy_rviz_config()], remappings=tf_remaps,
                     parameters=[{'use_sim_time': False}], output='screen'),  # 지도 위에 더미 상자를 표시한다.
            ], condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
        RegisterEventHandler(OnProcessExit(target_action=setup_robot, on_exit=after_robot_setup)),
        TimerAction(period=6.0, actions=[setup_robot]),  # 실제 active 상태는 노드에서 확인한다.
    ])
