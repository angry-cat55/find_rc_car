# 검증 및 실험 기록

[참고 프로젝트 기록 방식](https://github.com/CHOI-510/rokey10_b2_mini_project/blob/main/experiments/README.md)을 바탕으로 원본을 보존합니다. 실행 PC의 runs/ 원본은 Git에서 제외됩니다. 모든 원본과 별도 분석·시각자료를 세션별 팀 공유 공간으로 복사하고 링크를 기록합니다. validation/에는 검증에 사용한 자료 사본을 둡니다.

## 2026-12-25 · sim_20261225_023950_469318

초기 커밋 작업본, ROS 2 Jazzy, Gazebo Sim 8.15.0, Xvfb 가상 화면에서 실행했습니다. 로컬 보관 중이며 별도 팀 공유 위치는 지정되지 않았습니다.

| 구분 | 재현 방법과 기준 | 결과 |
|---|---|---|
| 합성 좌표 | sim 폴더에서 python3 -m unittest test_lost | PASS 6/6. 직진·회전·재발견·정지·오류·벽 |
| 월드 | python3 sim/maze.py 실행 후 gz sdf -k sim/maze.sdf | PASS. 초기 중복 이름을 수정함 |
| 시작 시야 | ./sim/run.sh 실행 직후 [고정](validation/fixed.png)에만 파란 차가 보이고 [전방](validation/front.png)에서는 안 보임 | PASS. 초기 거치대 가림을 렌즈 이동으로 수정함 |
| 접근 | 별도 Gazebo 실행에서 RC카를 정지시키고 경로와 중심 거리 확인 | PASS. 칸막이 아래로 우회, 전방 전환 후 약 0.73m 정차 |
| 수동 유실 | ./sim/run.sh 실행 후 W를 누르고 약 1.2초 후 L 추가, 0.9초 뒤 W 해제, 0.4초 뒤 L 해제 | PASS. [화면](validation/control.png)과 [CSV](validation/sim_20261225_023950_469318.csv)에서 이동 및 예측 후 복귀 확인 |
| 실물 주행·실제 센서 정확도 | 교육장 지도와 실기 필요 | NOT RUN |

CSV의 시간은 Gazebo 초, 위치는 m, 방향은 rad입니다. rc_true 열은 시뮬레이션 정답이며 유실 중 예측기에는 전달되지 않습니다. 마지막 두 열은 터틀봇 명령입니다. 3.134초 HOLD, 3.734초 PREDICTION CV, 4.600초 고정 추적 복귀, 6.400초 전방 추적 전환을 관측했습니다. 회전 예측은 합성 테스트로만 확인했습니다.

## 2026-12-25 · webcam_goal

기준 커밋 `a3ccbe2` 위의 로컬 변경이다. 합성 지도 단위 테스트 `PYTHONPATH=src/mini_project python3 -m unittest discover -s src/mini_project/test -v`는 3개 통과했다. 회전된 지도 안팎, 막힌 접근점의 대체, 빈 칸이 없는 경우를 검사했다. [원본 로그](validation/webcam_goal_20261225/unittest.log).

ROS 2 Jazzy에서 별도 임시 빌드 경로로 `colcon build --packages-select mini_project` 빌드에 성공했다. [빌드 로그](validation/webcam_goal_20261225/build.log). 실제 맵, 웹캠, 로봇 및 Nav2 통합 주행은 장비가 없어 NOT RUN이다. 팀 공유 저장소에는 아직 업로드하지 않았다.

## 2026-12-25 · rgbd_vision

기준 커밋 `f81191e` 위의 로컬 변경이다. Jazzy, Gazebo Sim 8, CPU PyTorch와 Ultralytics 8.4.254에서 시뮬레이션했다. `sim/run.sh`의 조종 창에서 자동 접근 후 W로 차를 움직이고 L로 두 카메라 관측을 차단했다. [원본 CSV](validation/rgbd_vision_20261225/sim_20261225_031637_061126.csv)에서 전방 관측 후 19.534초에 CV 예측, 20.734초에 전방 재검출을 확인했다. 차단 중 `observed_x`, `observed_y`는 비어 있다. 전방 관측 204개의 위치 추정값과 Gazebo 정답 간 평균 오차는 해당 단일 실행에서 약 0.115m다. 실측 성능이 아니다.

실물 학습 모델은 파란 가상 차량을 dummy로 오인해 시뮬레이션 색상 보조 탐지로 RC카 좌표를 계산했다. [화면](validation/rgbd_vision_20261225/annotated.png)에는 모델 confidence와 별도로 `SIM color conf N/A`가 표시된다. 좌표 투영·깊이 유효성 단위 테스트 2개는 [통과](validation/rgbd_vision_20261225/unit.log)했다. 두 번째 [화면 검증 CSV](validation/rgbd_vision_20261225/sim_20261225_031804_002051.csv)도 보관한다. 실물 YOLO·RGB-D·실제 TF·Nav2 연동 및 CTRV 회전 유실 실험은 NOT RUN이다. 팀 공유 저장소에는 아직 업로드하지 않았다.

## 2026-12-25 · sim_car

사용자 요청에 따라 가상 파란 차량만 색상으로 찾아 `rc_car`로 표시하고 실물 YOLO 모델은 사용하지 않는다. RGB-D 좌표 계산은 유지한다. `sim/run.sh`에서 자동 접근 후 W로 이동하고 L을 눌러 관측을 차단했다. [기록](validation/sim_car_20261225/sim_20261225_032744_750376.csv)에서 전방 추적 7.0초, CV 예측 15.8초, 전방 재탐지 17.0초를 확인했다. [추적 화면](validation/sim_car_20261225/tracking.png), [예측 화면](validation/sim_car_20261225/prediction.png), [단위 테스트](validation/sim_car_20261225/test.log)를 보관한다. 실제 로봇 주행과 CTRV 주행은 실행하지 않았다. 팀 공유 저장소에는 아직 업로드하지 않았다.

## 2026-12-27 · dummy_avoidance_20261227 (세션 `sim_20261227_050130_252532`)

기준 커밋 `01f5e08`(`sim/camera-rc-prediction`) 위의 변경이다. 환경은 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8, Xvfb 가상 화면이다. 개발 과정에서 생성된 중간 실행 원본 CSV 2건(`experiments/runs/sim_20261227_045830_120200.csv`, `sim_20261227_050005_851375.csv`)과 최종 검증 원본(`experiments/runs/sim_20261227_050130_252532.csv`)은 덮어쓰지 않고 로컬 `experiments/runs/`에 그대로 보존했으며, 검증 사본과 로그·화면은 `experiments/validation/dummy_avoidance_20261227/`에 분리 저장했다. 별도 외부 팀 공유 저장소 경로가 지정되지 않아 외부 공유 저장소에는 미업로드 상태다(GitHub PR 브랜치에는 `validation/` 자료 포함).

| 구분 | 명령·재현 방법 및 판정 기준 | 결과 |
|---|---|---|
| 실물 패키지 합성 단위 테스트 | `PYTHONPATH=src/mini_project python3 -m unittest discover -s src/mini_project/test -v` (2프레임 확정·클러스터링, 거리·RC카 필터, 시야 0.9초 삭제·시야 밖 10초 TTL, Nav2 Inflation 0.75배 `0.34m` 및 `dummy_layer` 삽입 검사) | **PASS** (7/7, [unittest.log](validation/dummy_avoidance_20261227/unittest.log)) |
| 시뮬레이션 합성 단위 테스트 | `(cd sim && python3 -m unittest test_lost tests/test_vision.py -v)` 및 `python3 sim/maze.py && gz sdf -k sim/maze.sdf` | **PASS** (9/9 및 SDF Valid, [unittest.log](validation/dummy_avoidance_20261227/unittest.log)) |
| ROS 2 패키지 빌드 | 임시 빌드 경로에서 `colcon build --packages-select mini_project` | **PASS** ([build.log](validation/dummy_avoidance_20261227/build.log)) |
| ROS 2 Jazzy `nav2_costmap_2d` C++ 통합 테스트 | `nav2_costmap_2d` 실제 노드 + `dummy_obstacle` 실행 후 정면 1.0m 더미 입력 시 중심 비용 `100`, 0.25m 지점 인플레이션 비용 `99`, `0.34m` 축소 반경 바깥(0.50m) 비용 `0` 확인, 이후 빈 프레임 1.2초 입력 시 비용 `0` 및 RViz 마커 `0개` 복귀 확인 | **PASS** ([nav2_costmap_integration.log](validation/dummy_avoidance_20261227/nav2_costmap_integration.log)) |
| Gazebo 시뮬레이션 더미 우회·이동·즉시 소멸 | `./sim/run.sh` 실행 시 초기 경로 위 검은 `dummy` 전방 RGB-D 탐지 및 비충돌 우회(최소 중심 거리 `> 0.25m`), 지도 클릭으로 정면 시야 내 더미 이동 탐지, `C` 키 제거 후 10초 TTL 전 빠른 시야 소멸 및 후방 더미 10초 TTL 자동 만료 확인 | **PASS** (최소 중심 거리 `0.332m`, 시야 제거 `1.07초`, 후방 TTL 만료 `17.0초`, [gazebo_e2e.log](validation/dummy_avoidance_20261227/gazebo_e2e.log), [CSV](validation/dummy_avoidance_20261227/sim_20261227_050130_252532.csv), [우회 화면](validation/dummy_avoidance_20261227/avoiding_dummy.png), [이동 화면](validation/dummy_avoidance_20261227/relocated_dummy.png), [소멸 화면](validation/dummy_avoidance_20261227/cleared_dummy.png)) |
| 교육장 실물 터틀봇4·OAK-D·SLAM 맵 주행 | 교육장 노트북에서 `first_map.yaml`과 실물 로봇 연결 후 `ros2 launch mini_project navigation.launch.py follow:=true webcam:=true` 실행 및 실제 검은 `dummy` 블록 배치·이동 확인 필요 | **NOT RUN** (현재 PC에 실물 터틀봇4, OAK-D 센서, 교육장 SLAM 맵 `~/rokey_ws/maps/first_map.yaml` 없음) |

## 2026-12-27 · waypoint_scan_20261227 (세션 `sim_20261227_052226_506759`)

기준 커밋 `fbb3b4e`(`feat/dummy-obstacle-avoidance`) 위의 추가 변경이다. 사용자가 `sim/pick_waypoint.py` GUI에서 직접 지정한 단일 완전 유실 탐색 웨이포인트(`x=4.313m, y=0.275m, yaw=136.2°, sweep=±15.0°`)를 가제보(`sim/search_waypoint.yaml`)에 저장하고, 팀 지침에 따라 실물 좌표계와는 분리해 `src/mini_project/config/search_waypoint.yaml`(`configured: false, sweep_deg: 15.0`) 및 SLAM 지도 클릭 지정 창(`pick_waypoint`), `nav_follow_car`의 `CV/CTRV 예측 -> 단일 웨이포인트 이동 -> ±15° 좌우 스캔(Spin)`을 연결했다. 원본 CSV(`experiments/runs/sim_20261227_052226_506759.csv`)는 로컬에 보존하고 검증 사본은 `experiments/validation/waypoint_scan_20261227/`에 분리 보관했다(외부 팀 공유 저장소 미지정으로 미업로드).

| 구분 | 명령·재현 방법 및 판정 기준 | 결과 |
|---|---|---|
| 합성 단위 테스트 (유실 예측 → 웨이포인트 이동 → 좌우 스캔 포함) | `PYTHONPATH=src/mini_project python3 -m unittest discover -s src/mini_project/test -v` (8개) 및 `(cd sim && python3 -m unittest test_lost tests/test_vision.py -v)` (9개) | **PASS** (총 17/17, [unittest.log](validation/waypoint_scan_20261227/unittest.log)) |
| ROS 2 패키지 빌드 및 모듈 구문 검사 | 임시 빌드 경로에서 `colcon build --packages-select mini_project` 및 파이썬 모듈 import·컴파일 확인 | **PASS** ([build.log](validation/waypoint_scan_20261227/build.log)) |
| Gazebo 완전 유실 → CV 예측 → 지정 웨이포인트 이동 → ±15° 좌우 스캔 → 재탐지 | `./sim/run.sh` 실행 후 W로 RC카 이동, L 유지로 양쪽 카메라 차단 → `3.27초` `PREDICTION CV` → 예측 종료 후 `10.80초` `SEARCH MOVE` → `19.27초` 우측 하단 웨이포인트 도착 후 선속도 `0`에서 좌우 양방향(`±15°`, 최대 `147.8°`) 왕복 스캔 → L 해제 시 `24.27초` 전방 카메라 직접 재포착(`front TRACKING`) | **PASS** ([gazebo_waypoint_scan.log](validation/waypoint_scan_20261227/gazebo_waypoint_scan.log), [CSV](validation/waypoint_scan_20261227/sim_20261227_052226_506759.csv), [이동 화면](validation/waypoint_scan_20261227/waypoint_move.png), [스캔 화면](validation/waypoint_scan_20261227/waypoint_scan.png)) |
| 교육장 실물 SLAM 지도 웨이포인트 클릭 및 실기 스캔 주행 | 교육장 노트북에서 `ros2 launch mini_project navigation.launch.py follow:=true webcam:=true` 실행 시 자동 열리는 SLAM 지정 창에서 모서리 클릭·저장 후 RC카 가림 시험 필요 | **NOT RUN** (현재 PC에 실물 터틀봇4 및 `~/rokey_ws/maps/first_map.yaml` 없음) |

## 2026-12-27 · fov_quick_pan_20261227 (세션 `sim_20261227_053231_629117`)

기준 커밋 `f4e4386`(`feat/dummy-obstacle-avoidance`)에서 분기한 `feat/fov-exit-quick-reorient` 브랜치 변경이다. 모바일 로봇 시각 추적 연구(*Dai et al., IEEE TCST 2024*; *Algabri & Choi, Applied Sciences 2021*; *Ye et al., ICRA 2023*)의 화각 경계 이탈(FOV-Boundary Exit) vs 구조적 가림(Occlusion) 분리 및 방위각 변화율(Bearing Rate) 외삽 회전 복구 기법을 가제보(`sim/fov_recovery.py`)와 실물 패키지(`src/mini_project/mini_project/fov_recovery.py`) 양쪽에 구현했다. 우측 이탈 시험 원본(`experiments/runs/sim_20261227_053129_471984.csv`)과 좌측 이탈·CTRV 전환 최종 검증 원본(`experiments/runs/sim_20261227_053231_629117.csv`)은 로컬에 그대로 보존하고 검증 사본은 `experiments/validation/fov_quick_pan_20261227/`에 분리 보관했다(외부 팀 공유 저장소 미지정으로 미업로드).

| 구분 | 명령·재현 방법 및 판정 기준 | 결과 |
|---|---|---|
| 합성 단위 테스트 (횡방향 급이탈 QUICK_PAN vs 중앙 가림 분리 및 CTRV 폴백) | `PYTHONPATH=src/mini_project python3 -m unittest discover -s src/mini_project/test -v` (10개) 및 `(cd sim && python3 -m unittest test_lost tests/test_vision.py -v)` (10개) | **PASS** (총 20/20, [unittest.log](validation/fov_quick_pan_20261227/unittest.log)) |
| ROS 2 패키지 빌드 | 임시 빌드 경로에서 `colcon build --packages-select mini_project` | **PASS** ([build.log](validation/fov_quick_pan_20261227/build.log)) |
| Gazebo 좌우 급기동 화각 이탈 즉시 회전 재포착 및 미발견 시 CTRV 폴백 | 전방 추적 정차 후 RC카가 횡방향으로 급기동해 화각을 벗어날 때 즉시 `QUICK_PAN`(`±1.55 rad/s`) 발동·재포착 여부 및 `L` 장기 차단 시 최대 `45°`(`≤1.1초`) 확인 후 `PREDICTION CTRV` 전환 확인 | **PASS** (우측 이탈 `-1.55 rad/s` `0.07초` 재포착 / 좌측 이탈 `+1.55 rad/s` `0.13초` 재포착 / 장기 차단 시 `12.07초` `PREDICTION CTRV` 정상 전환, [gazebo_quick_pan.log](validation/fov_quick_pan_20261227/gazebo_quick_pan.log), [CSV](validation/fov_quick_pan_20261227/sim_20261227_053231_629117.csv), [회전 화면](validation/fov_quick_pan_20261227/quick_pan_active.png), [재포착 화면](validation/fov_quick_pan_20261227/quick_pan_reacquired.png)) |
| 교육장 실물 터틀봇4 좌우 급기동 회전 재포착 주행 | 교육장 노트북에서 `ros2 launch mini_project navigation.launch.py follow:=true webcam:=true` 실행 후 RC카를 전방 카메라 좌우 밖으로 빠르게 통과시켜 단발 `Spin` 재포착 확인 필요 | **NOT RUN** (현재 PC에 실물 터틀봇4, OAK-D 센서, `first_map.yaml` 없음) |

## 2026-12-27 · real_robot_20261227 (교육장 실물)

기준 커밋 `1512abb`(`main`) 위의 변경이다. Ubuntu 24.04, ROS 2 Jazzy, TurtleBot4 `/robot6`, 무선 연결 PC, 교육장 [SLAM 지도](validation/real_robot_20261227/map/first_map.yaml)를 사용했다. 실물 주행은 미사용 코드를 빼기 전의 같은 패키지로 했고, 정리한 버전은 빌드·단위 테스트·PC 단독 실행만 했다.

주행 명령은 `ros2 launch mini_project navigation.launch.py follow:=true webcam:=true`이다. 17:23 실행은 로봇 재부팅 뒤 `ROS_SUPER_CLIENT=False`를 적용했다. 17:33 실행의 환경 변수 값은 로그에 남지 않아 확인하지 못했다. 판정 기준은 Nav2 준비 완료, 웹캠 최초 발견 후 출동, 전방 추적 전환, 운행 중 1초 이상의 라이다 지연 경고 없음이다.

| 실행 | 결과 | 확인한 내용 |
|---|---|---|
| [16:52](validation/real_robot_20261227/runs/1652_fail_scan_delay) | **FAIL** | 준비 약 86초. 출동 직후 라이다 지연이 최대 약 8초로 늘어 충돌 감시가 정지시킴 |
| [17:10](validation/real_robot_20261227/runs/1710_fail_odom_timeout) | **FAIL** | Nav2가 `odom` TF를 60초 동안 받지 못해 시작 중단 |
| [17:15](validation/real_robot_20261227/runs/1715_fail_scan_lost) | **FAIL** | Nav2는 준비됐지만 상태 응답 유실, 라이다 수신 중단 |
| [17:23](validation/real_robot_20261227/runs/1723_pass) | **PASS** | 추적 노드 기준 약 18초에 준비, Nav2 목표 3회 도착 |
| [17:33](validation/real_robot_20261227/runs/1733_pass) | **PASS (끝부분 실패 1회)** | 약 7초에 준비, Nav2 목표 10회 도착, 더미 최대 2개 등록. 느린 회전 1.65rad를 7.10초에 완료(평균 0.23rad/s), 다음 스캔 중 RC카 재발견. 종료 3초 전 `Failed to make progress`로 목표 1회 실패 |

통신 원인 비교는 [요약 CSV](validation/real_robot_20261227/discovery/summary.csv)와 같은 폴더의 원본 로그에 있다. 이동 목표 없이 Nav2만 켰을 때 PC 내부 통신은 약 2.7초에 준비됐고, 로봇 discovery 서버를 거친 5회는 32~50초 안에 준비되지 않았다. 재부팅과 환경 변수를 함께 바꿨으므로 개선 원인은 하나로 확정하지 않는다.

| 구분 | 결과 |
|---|---|
| `colcon build --packages-select mini_project` | **PASS** ([build.log](validation/real_robot_20261227/build.log)) |
| `python3 -m pytest src/mini_project/test` | **PASS** 26/26 ([pytest.log](validation/real_robot_20261227/pytest.log)) |
| `cd sim && python3 -m unittest test_lost tests/test_vision.py` | **PASS** 10/10 ([sim_unittest.log](validation/real_robot_20261227/sim_unittest.log)) |
| 정리한 버전의 `dummy_check:=true rviz:=false` PC 단독 실행 (합성 TF) | **PASS** Nav2 전체 활성화 ([local_smoke.log](validation/real_robot_20261227/local_smoke.log)) |
| 정리한 버전의 실물 주행 | **NOT RUN** |
| 더미와 실제 최소 이격 거리 측정 | **NOT RUN** |

실행에 쓴 전체 Nav2 수치는 [nav2_effective.yaml](validation/real_robot_20261227/config/nav2_effective.yaml)에 있다. 모델 비교 자료는 [전방 카메라](models/onboard_20261224)와 [고정 웹캠](models/webcam_20261223)에 있다. 이날의 다른 실행 로그는 교육장 PC의 `~/.ros/log/`에만 있고 업로드하지 않았다. 학습 이미지와 전체 학습 시도 자료도 용량 때문에 업로드하지 않았다.
