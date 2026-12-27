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

위 명령의 기본 모드는 지도와 Nav2를 켠다. RC카를 추적하려면 아래 추적 모드를 사용한다.

## 탐색 웨이포인트 다시 지정하기

기존 launch를 종료하고 `ros2 launch mini_project navigation.launch.py edit_waypoint:=true rviz:=false`를 실행한다. 저장한 위치가 있어도 편집 창이 열린다. 자동 도킹·언도킹과 추적은 꺼진다. 빈 바닥을 클릭하고 바라볼 방향으로 드래그한다. Enter를 누르면 저장되고 Esc를 누르면 기존 위치를 유지한다. 창을 닫고 터미널에서 Ctrl+C를 누른다. 따로 빌드하지 않아도 다음 실행에서 적용된다.

## 언도킹 후 RC카 따라가기

```bash
cd ~/cobot3
source install/setup.bash
export ROS_SUPER_CLIENT=False
ros2 launch mini_project navigation.launch.py follow:=true webcam:=true
```

`ROS_SUPER_CLIENT=False`는 이 터미널의 노드가 필요한 연결 정보만 받게 해 통신량을 줄인다. 이 터미널에서는 `ros2 topic list`에 일부만 나올 수 있으므로 점검은 다른 터미널에서 한다. 실행 전 `ros2 topic info /robot6/scan --no-daemon --spin-time 10`의 Publisher count가 1인지 확인한다.

1. 로봇을 켜고 도크 주변과 이동 공간을 비운다. 기존에 켠 localization, Nav2, RViz는 종료한다.
2. 도크 밖이면 먼저 도킹한다. 이미 도킹 중이면 이 단계를 건너뛴다. 도킹 확인 후 한 번 언도킹하고 출발 위치 `(0, 0, 180°)`를 자동 설정한다. 기본 실행에서는 2D Pose Estimate를 입력하지 않는다.
3. AMCL이 로봇 위치를 잡으면 Nav2와 카메라 탐지를 시작한다. 터미널에 **Nav2 준비 완료**가 나오면 고정 웹캠에 RC카를 보여 준다. 전방 카메라에만 보여서는 추적이나 유실 탐색이 시작되지 않는다.
4. 카메라 창에서 탐지 박스를, RViz에서 맵과 이동 경로를 확인한다. RC카 앞 기본 0.75m에 정차하고, RC카가 움직이면 새 목표를 보낸다. 처음 발견한 뒤 놓치면 유실 탐색을 시작한다.

수동으로 초기 위치를 설정해야 할 때만 `auto_initial_pose:=false`를 붙인다. 언도킹이 끝났다는 로그가 나온 뒤 **2D Pose Estimate**를 사용한다. 자동 초기 위치가 다르면 `initial_x:=...`, `initial_y:=...`, `initial_yaw_deg:=...`로 바꿀 수 있다. `stop_distance:=0.9`처럼 정차 거리도 바꿀 수 있다.

## 더미 장애물 정지 점검

기존 주행을 종료한 뒤 아래 명령을 사용한다. 점검 모드는 자동 도킹·언도킹과 추적을 실행하지 않는다. RViz에서 주행 목표를 보내지 않는다.

```bash
cd ~/cobot3
source install/setup.bash
ros2 launch mini_project navigation.launch.py dummy_check:=true
```

1. RViz의 **2D Pose Estimate**로 실제 위치와 방향을 지정한다. 라이다와 지도 벽이 겹치는지 확인한다.
2. 전방 약 1m에 더미를 놓는다. 터틀봇 카메라의 더미 상자 위에 실제와 비슷한 거리가 표시되는지 확인한다.
3. RViz에서 주황색 **Dummy blocks**와 **Local Costmap**의 장애물 및 주변 색 띠를 모두 확인한다. 상자만 보이면 주행을 시작하지 않는다.
4. 필요하면 다른 터미널에서 `ros2 topic info /robot6/dummy/points -v`로 local_costmap과 collision_monitor의 구독을 확인한다. `ros2 topic echo /robot6/dummy/points --field width`는 비움용 점 360개에 더미마다 113개씩 추가된다. 더미 1개면 473개다.
5. 점검을 끝내고 Ctrl+C로 종료한다. 실제 추적은 기존 시작 위치를 확인한 뒤 실행한다.

터틀봇의 RGB와 깊이 영상이 픽셀 단위로 정렬돼 있어야 한다. 더미 중심의 깊이 중앙값과 카메라 보정값을 사용한다. 로봇 중심에서 2m 이내의 유효한 더미는 첫 관측부터 등록한다. 같은 화면에서 더미 상자 겹침 비율(IoU)이 60% 이상이고 깊이 차가 30cm 이내면 가까운 쪽만 남긴다. 이전 기록과 30cm 이내인 관측은 가까운 쌍부터 일대일 연결하고 이전 위치 60%와 새 위치 40%로 갱신한다. 로컬 지도는 3m 정사각형이므로 정면 약 1.5m를 넘으면 상자만 먼저 보일 수 있다. 전역 경로와 로컬 주행 지도에 모두 더미를 반영한다. 마지막 위치가 로봇에서 2m 이내이면 가려져도 유지한다. 2m 밖으로 벗어나고 마지막 관측에서 10초가 지난 경우에만 기록을 지운다. 더미를 치워도 로봇 근처에는 이전 위치가 남을 수 있다. 더미 중심에서 반경 18cm를 3cm 간격의 점으로 채운다. RViz 주황색 상자는 더미의 추정 크기이며 로컬 지도에는 더 넓게 표시된다. 벽과 라이다 장애물의 비용 반경은 로컬 0.40m, 전역 0.30m다. 더미는 별도의 지도에서 점군 바깥으로 0.42m까지 비용을 적용해 중심에서 약 0.60m까지 표시한다. 두 비용은 합산하지 않고 더 높은 값을 사용한다. 이 값은 현장 점검용 초기값이다. 비용 반경은 로봇과 물체 사이의 최소 거리를 보장하지 않는다.

더미가 보이는데 거리를 읽지 못하거나 깊이 영상이 없으면 자동 추적 목표를 취소한다. 점군 수신이 끊기면 Nav2 충돌 감시기의 기존 센서 시간 제한이 적용된다. 고정 웹캠의 더미는 주행에 사용하지 않는다.

## RC카 유실 탐색

두 카메라에서 모두 RC카를 놓쳤을 때, 직전 상대 방위각이나 횡방향 각속도(Bearing Rate)가 커서 **좌우 화각 경계로 빠르게 빠져나간 경우라면 먼저 빠져나간 방향으로 최대 45° 단발 빠른 회전(`QUICK_PAN`)을 수행해 제자리 재포착**을 시도한다. 정면 가림이거나 빠른 회전 후에도 안 보이면 최근 이동 이력으로 CV/CTRV 예상 경로를 따라가고, 그래도 찾지 못하면 지정된 단일 웨이포인트로 이동해 벽을 등진 기준 각도에서 좌우(`±75°`) 왕복 스캔(`Spin`, 최대 0.25rad/s)을 수행한다. 처음 실행 시 실물 SLAM 지도 클릭 지정 창이 자동으로 뜨며, 언제든 `ros2 run mini_project pick_waypoint`로 다시 찍을 수 있다.

고정 웹캠이 최초 시작 조건이다. `webcam:=false`를 명시하면 자동 도킹·언도킹과 추적도 꺼진다. 웹캠에서 변환한 RC카 좌표가 지도 안이면 그 칸이 벽이나 미확인으로 기록되어 있어도 접근을 시도한다. 기본 접근 지점이 빈 칸이 아니면 주변 1m 이내의 빈 칸 중 가까운 곳을 선택한다. 대체 지점은 RC카와 정차 거리보다 더 가깝지 않게 고르며 실제 경로 가능 여부는 Nav2가 판단한다. 대체 지점이 없거나 Nav2가 경로를 찾지 못하면 이동하지 못할 수 있다. 터틀봇 전방 카메라가 RC카를 연속으로 확인하면 전방 카메라의 좌표로 추적을 이어간다. 웹캠의 지도 밖 좌표나 유효하지 않은 변환은 사용하지 않는다.

소스를 변경한 뒤에는 교육장 노트북에서 `colcon build --packages-select mini_project`를 실행하고 새 터미널에서 `source install/setup.bash`를 해야 변경된 코드가 실행된다. 웹캠 좌표가 실제 위치와 다를 수 있으므로 RViz에서 목표 위치를 확인한다.

## 참고할 수업 코드

수업 자료는 워크스페이스의 [dummy/to_students-main](../../dummy/to_students-main)에 있다.

- `day2/2_4_d_yolov8_obj_det_wc.py`와 `day2/2_4_i_yolov8_obj_det_track.py`에서 웹캠 탐지와 YOLO 추적 API 사용법을 볼 수 있다.
- `day3/3_3_d_depth_to_nav_goal_ts.py`에서 실제 RGB-D 영상의 시간 맞추기와 지도 좌표로 바꾸는 흐름을 볼 수 있다.
- `src/ros_exercise_3/ros_exercise_3/3_1_a_nav_to_pose.py`에서 `TurtleBot4Navigator`로 목표 위치를 만들고 이동을 요청하는 방법을 볼 수 있다. 이 예제를 실행하면 도킹·언도킹과 고정 좌표 이동까지 수행한다.
