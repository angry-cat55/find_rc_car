# 터틀봇 RC카 미니프로젝트

## 저장한 맵으로 Nav2 준비하기

```bash
cd ~/cobot3
source install/setup.bash
ros2 launch mini_project navigation.launch.py
```

이 명령은 `/robot6`의 맵 서버, AMCL, Nav2, RViz를 켠다. 전에 SLAM으로 저장한 `~/rokey_ws/maps/first_map.yaml`과 그 안에 적힌 `first_map.pgm`을 쓴다.

1. 로봇을 켜고 실제 시작 위치와 방향을 확인한다.
2. RViz의 **2D Pose Estimate**로 맵 위에 실제 위치와 방향을 알려준다. LiDAR 점이 맵 벽과 맞는지 확인한다.
3. 다른 터미널에서 `ros2 lifecycle get /robot6/bt_navigator`를 실행해 `active`인지 확인한다.

RViz 없이 띄울 때는 명령 끝에 `rviz:=false`를 붙인다. 이 경우에도 다른 ROS 노드 등에서 AMCL에 초기 위치와 방향을 알려주는 과정은 필요하다. 다른 맵을 쓰려면 `map:=/절대경로/맵.yaml`을 붙인다.

위 명령의 기본 모드는 지도와 Nav2를 켠다. 도킹·언도킹과 RC카 추적을 같이 하려면 아래 추적 모드를 사용한다.

## 언도킹 후 RC카 따라가기

```bash
cd ~/cobot3
source install/setup.bash
ros2 launch mini_project navigation.launch.py follow:=true
```

1. 로봇을 켜고 도크 주변과 이동 공간을 비운다. 기존에 켠 localization, Nav2, RViz, `follow_car`는 종료한다.
2. launch를 실행하면 맵과 RViz를 켜고, 도크 밖이면 도킹한 뒤 언도킹한다. 맵에서 출발 위치는 실습과 같이 `(0, 0, 180°)`로 설정한다.
3. AMCL이 로봇 위치를 잡으면 Nav2와 카메라 탐지를 시작한다. 터미널에 **Nav2가 준비됐습니다**가 나오면 터틀봇 카메라 앞에 RC카를 둔다.
4. 카메라 창에서 탐지 박스를, RViz에서 맵과 이동 경로를 확인한다. RC카 앞 기본 0.75m에 정차하고, RC카가 움직이면 새 목표를 보낸다. 카메라에서 놓치면 진행 중인 목표를 취소하고 기다린다.

RViz에서 직접 초기 위치를 맞추면서 시험하려면 `auto_initial_pose:=false`를 붙인다. 언도킹이 끝났다는 로그가 나온 뒤 **2D Pose Estimate**를 사용한다. 자동 초기 위치가 다르면 `initial_x:=...`, `initial_y:=...`, `initial_yaw_deg:=...`로 바꿀 수 있다. `stop_distance:=0.9`처럼 정차 거리도 바꿀 수 있다.

이 모드는 OAK-D의 RGB 영상에 깊이 영상이 픽셀 단위로 정렬되어 있다는 전제에서 RC카와 `dummy`의 3차원 위치를 계산한다. 전방 카메라에 `dummy`가 0.25~2.0m 거리에서 2프레임 이상 연속 탐지되면 단기 기억 노드(`dummy_obstacle`)가 `dummy/points`(`PointCloud2`)와 `dummy/markers`(`MarkerArray`)를 발행해 Nav2 `local_costmap`의 전용 `dummy_layer`에 장애물로 등록한다. 정면 시야 안에서 0.9초 동안 보이지 않으면 옮겨진 것으로 판단해 즉시 지우고, 회피 중 시야 밖으로 나가면 10초(TTL) 동안 유지한 뒤 자동 소멸시킨다. 통로 주행 여유를 확보하기 위해 Inflation 반경은 기본값의 0.75배(예: `0.45m → 0.34m`)로 줄여서 실행한다. 두 카메라에서 모두 RC카를 놓쳤을 때, 직전 상대 방위각이나 횡방향 각속도(Bearing Rate)가 커서 **좌우 화각 경계로 빠르게 빠져나간 경우라면 먼저 빠져나간 방향으로 최대 45° 단발 빠른 회전(`QUICK_PAN`)을 수행해 제자리 재포착**을 시도한다. 정면 가림이거나 빠른 회전 후에도 안 보이면 최근 이동 이력으로 CV/CTRV 예상 경로를 따라가고, 그래도 찾지 못하면 지정된 단일 웨이포인트로 이동해 벽을 등진 기준 각도에서 좌우(`±15°`) 왕복 스캔(`Spin`)을 수행한다. 처음 실행 시 실물 SLAM 지도 클릭 지정 창이 자동으로 뜨며, 언제든 `ros2 run mini_project pick_waypoint`로 다시 찍을 수 있다. 기존 `follow_car`는 속도를 직접 보내므로 Nav2 추적 모드와 동시에 실행하지 않는다.

고정 웹캠도 함께 쓰려면 `follow:=true webcam:=true`를 지정한다. 웹캠에서 변환한 RC카 좌표가 지도 안이면 그 칸이 벽이나 미확인으로 기록되어 있어도 접근을 시도한다. 기본 접근 지점이 빈 칸이 아니면 주변 1m 이내의 빈 칸 중 가까운 곳을 선택한다. 대체 지점은 RC카와 정차 거리보다 더 가깝지 않게 고르며 실제 경로 가능 여부는 Nav2가 판단한다. 대체 지점이 없거나 Nav2가 경로를 찾지 못하면 이동하지 못할 수 있다. 터틀봇 전방 카메라가 RC카를 연속으로 확인하면 전방 카메라의 좌표로 추적을 이어간다. 웹캠의 지도 밖 좌표나 유효하지 않은 변환은 사용하지 않는다.

소스를 변경한 뒤에는 교육장 노트북에서 `colcon build --packages-select mini_project`를 실행하고 새 터미널에서 `source install/setup.bash`를 해야 변경된 코드가 실행된다. 웹캠 좌표가 실제 위치와 다를 수 있으므로 RViz에서 목표 위치를 확인한다.

## 참고할 수업 코드

수업 자료는 워크스페이스의 [dummy/to_students-main](../../dummy/to_students-main)에 있다.

- `day2/2_4_d_yolov8_obj_det_wc.py`와 `day2/2_4_i_yolov8_obj_det_track.py`에서 웹캠 탐지와 YOLO 추적 API 사용법을 볼 수 있다.
- `day3/3_3_d_depth_to_nav_goal_ts.py`에서 실제 RGB-D 영상의 시간 맞추기와 지도 좌표로 바꾸는 흐름을 볼 수 있다.
- `src/ros_exercise_3/ros_exercise_3/3_1_a_nav_to_pose.py`에서 `TurtleBot4Navigator`로 목표 위치를 만들고 이동을 요청하는 방법을 볼 수 있다. 이 예제를 실행하면 도킹·언도킹과 고정 좌표 이동까지 수행한다.
