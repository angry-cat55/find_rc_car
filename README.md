# 🤖 터틀봇4 RC카 자율 추적 시스템

> **ROS 2 Jazzy · TurtleBot 4 · OAK-D RGB-D · 고정 웹캠 연동 실물 자율주행 프로젝트**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E) ![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420) ![Python](https://img.shields.io/badge/Python-3.12-3776AB) ![Nav2](https://img.shields.io/badge/Nav2-AMCL%20%2B%20Costmap-0A7BBB) ![YOLO](https://img.shields.io/badge/YOLO-11n%20%2F%20v8n-008080) ![OpenCV](https://img.shields.io/badge/OpenCV-RGB--D%20%26%20Homography-5C3EE8) ![Robot](https://img.shields.io/badge/Robot-TurtleBot%204%20%2B%20OAK--D-008B8B)

터틀봇4가 박스 미로에서 소형 RC카를 찾아 따라가고, 라이다에 잡히지 않는 낮은 장애물(`dummy`)을 피해 주행하는 ROS 2 프로젝트입니다. 출발 위치에서는 벽 때문에 RC카가 보이지 않으므로 외부 고정 웹캠으로 먼저 위치를 잡아 출동한 뒤, 터틀봇 전방 RGB-D 카메라로 추적을 이어갑니다. 시야에서 RC카를 놓치면 좌우 빠른 회전, 이동 경로 예측(CV·CTRV), 지정 위치 스캔 순서로 다시 찾아냅니다.

![교육장 실물 SLAM 지도와 보정 구역·탐색 위치](docs/readme_assets/slam_map_annotated.png)

## 목차

- [실물 시연](#demo)
1. [선정 배경과 해결 과제](#background)
2. [주요 기능](#features)
3. [시스템 설계와 동작 원리](#architecture)
4. [지도와 공간 구성](#map)
5. [비전 모델 비교](#vision)
6. [개발 환경과 패키지 구조](#environment)
7. [실행](#run)
8. [검증 · 한계](#test)
9. [문서와 기록](#docs)

---

<a id="demo"></a>
## 🎬 실물 시연

교육장 실물 터틀봇4(`/robot6`), OAK-D RGB-D, 고정 USB 웹캠, Nav2 환경에서 촬영한 시연 영상입니다. 왼쪽은 전체 촬영 화면, 오른쪽은 노트북의 전방 카메라·웹캠·RViz 화면이며, 시간차를 맞춘 뒤 배속 편집했습니다.

### ① 고정 웹캠 최초 탐지 → 출동 & `dummy` 장애물 우회

고정 웹캠이 칸막이 너머의 RC카를 발견해 지도 좌표로 보내면 터틀봇이 출동합니다. 이동 중 라이다에 잡히지 않는 검은 `dummy` 블록을 전방 카메라로 찾아 RViz 비용 지도에 표시하고 옆으로 피해 갑니다 (`2.5x` 배속).

![고정 웹캠 최초 탐지 후 출동 및 dummy 장애물 우회](docs/readme_assets/demo_01_webcam_dummy_avoid.gif)

### ② 전방 카메라 인계 & 이동 RC카 추적 · 정차

RC카가 전방 카메라에 연속으로 잡히면 고정 웹캠에서 전방 카메라로 추적을 넘깁니다. RC카가 움직이면 경로를 다시 계산해 따라가고, 앞 `0.75 m` 거리에서 멈춥니다 (`2.0x` 배속).

![전방 RGB-D 카메라 인계 및 실시간 RC카 추적 정차](docs/readme_assets/demo_02_front_tracking.gif)

### ③ 유실 후 지정 위치 좌우 스캔 → RC카 재발견

양쪽 카메라에서 RC카를 놓치면 지정된 탐색 위치로 이동해 천천히 좌우(`±75°`)를 살핍니다. 스캔 도중 전방 카메라에 RC카가 잡히면 즉시 회전을 멈추고 다시 따라갑니다 (`3.0x` 배속).

![유실 후 지정 위치 좌우 회전 스캔 및 전방 카메라 RC카 재발견](docs/readme_assets/demo_03_lost_scan_reacquire.gif)

| 고정 웹캠 RC카 최초 탐지 | `dummy` 비용 지도 등록 및 빠른 회전 | 스캔 중 RC카 재발견 (`1.35 m`) |
| --- | --- | --- |
| ![고정 웹캠이 RC카를 탐지하고 Nav2가 출동 경로를 생성한 모습](docs/readme_assets/shot_01_webcam_detect.jpg) | ![RViz에 주황 dummy 마커와 비용 지도 회피 반경이 표시된 모습](docs/readme_assets/shot_02_dummy_costmap.jpg) | ![스캔 도중 전방 카메라가 1.35m 앞 RC카를 다시 포착한 모습](docs/readme_assets/shot_04_scan_reacquire.jpg) |

---

<a id="background"></a>
## 1. 🎯 선정 배경과 해결 과제

| 현장 문제 | 접근 방식 | 결과 |
|---|---|---|
| 출발지에서 벽 때문에 RC카가 안 보임 | 고정 웹캠 화면을 4점 원근 변환으로 SLAM 지도 좌표에 연결 | 최초 포착 즉시 출동 후 전방 카메라로 인계 |
| 검은 `dummy` 블록이 낮아 2D 라이다에 안 잡힘 | 전방 RGB-D 깊이로 3D 좌표를 구해 Nav2 전용 레이어와 충돌 감시기에 입력 | 라이다에 지워지지 않고 전역·로컬 경로 모두 우회 |
| RC카가 좌우로 빠르게 지나가 화면 끝으로 빠짐 | 벽 가림과 화각 이탈을 구분해 빠져나간 쪽으로 먼저 `45°` 이내 빠른 회전 | 불필요한 이동 전에 제자리에서 빠르게 재포착 |
| 코너나 벽 뒤로 사라져 양쪽 카메라 모두 놓침 | 직전 이동 기록으로 경로 예측(CV·CTRV) → 실패 시 지정 위치 좌우 스캔 | 시야에서 완전히 사라져도 재탐색 후 추적 복귀 |
| 무선 환경에서 통신·라이다 지연 발생 | `ROS_SUPER_CLIENT=False` 적용으로 불필요한 탐색 트래픽 차단 | 준비 시간 `86 s → 7~18 s` 단축, 지연 정지 해소 |

---

<a id="features"></a>
## 2. 📌 주요 기능

| 기능 | 구현 내용 |
|---|---|
| 고정 웹캠 초기 출동 | 4개 바닥 기준점으로 웹캠 픽셀을 SLAM 지도 좌표로 변환. 접근점이 벽에 걸리면 주변 `1.0 m` 안에서 가장 가까운 빈 바닥을 자동 탐색 |
| 전방 RGB-D 추적 | RGB와 정렬된 깊이 영상 중앙값으로 RC카 3D 좌표를 계산해 `map` 좌표로 변환. 5 Hz 경로 재계산으로 추격하고 `0.75 m` 앞에서 정차 |
| `dummy` 장애물 회피 | 로봇 `2.0 m` 안쪽의 `dummy`를 전용 `dummy_layer`와 `collision_monitor`에 반영. 중복 박스 제거(`IoU ≥ 60%`)와 위치 평균 보정 적용 |
| 화각 이탈 빠른 회전 | RC카가 화면 좌우 가장자리(`≥ 22°`)나 빠른 횡방향 각속도(`≥ 20°/s`)로 빠지면 최대 `45°` 단발 회전으로 먼저 확인 |
| 이동 경로 예측 (CV·CTRV) | 칼만 필터로 속도와 회전 각속도를 추정해 직진(CV) 또는 곡선(CTRV) 예상 경로를 생성. 벽을 통과하는 예측점은 자동 제외 |
| 지정 위치 좌우 스캔 | 예측으로도 찾지 못하면 SLAM 지도 클릭 창으로 지정한 1곳으로 이동해 `0.25 rad/s` 저속으로 좌우 `±75°` 왕복 스캔 |

---

<a id="architecture"></a>
## 3. 🏗️ 시스템 설계와 동작 원리

### 3-1. 전체 구성 (`/robot6` 네임스페이스)

```mermaid
flowchart LR
  subgraph SENSORS["센서"]
    WC["고정 USB 웹캠"]
    OAK["전방 OAK-D RGB-D"]
    LIDAR["2D LiDAR"]
  end
  subgraph PERC["인식 · 장애물 (mini_project)"]
    WCN["webcam_target<br/>YOLOv8n · 원근 변환"]
    ODN["object_depth<br/>YOLO11n · 3D 좌표"]
    DMN["dummy_obstacle<br/>더미 기억 · 점군/마커"]
    WPP["pick_waypoint<br/>탐색 위치 지정 창"]
  end
  subgraph CTRL["추적 · 유실 복구"]
    NFC["nav_follow_car<br/>추적 · 빠른 회전 · CV/CTRV · 스캔"]
    PREP["prepare_robot<br/>도킹 · 언도킹 · 초기 위치"]
  end
  subgraph NAV["Nav2 주행"]
    LOC["map_server · AMCL"]
    CM["Costmap<br/>(voxel + dummy_layer)"]
    BT["bt_navigator (5 Hz)<br/>controller · planner · Spin"]
    COL["collision_monitor"]
  end
  WC --> WCN -->|webcam/target_map| NFC
  OAK --> ODN -->|object_depth/target_3d| NFC
  ODN -->|object_depth/dummies_3d| DMN
  WPP -->|search_waypoint| NFC
  DMN -->|dummy/points| CM & COL
  DMN -->|dummy/markers| RVIZ["RViz2"]
  LIDAR --> LOC & CM & COL
  LOC -->|map · TF| NFC & DMN & WPP
  PREP --> BT
  NFC -->|goToPose · Spin| BT --> COL --> TB4["TurtleBot 4"]
```

### 3-2. 추적 및 유실 복구 흐름

![팀 추적 및 유실 복구 플로우차트](docs/readme_assets/flowchart.png)

### 3-3. 핵심 동작 원리

- **고정 웹캠 좌표 변환 (Homography)**: 바닥 4곳의 `(화면 픽셀 ↔ 실제 SLAM 지도 좌표)`를 미리 맞춰 두고([webcam_map.yaml](src/mini_project/config/webcam_map.yaml)), 탐지된 RC카 상자의 바닥 중심을 지도 좌표로 바꿉니다.
- **전용 `dummy_layer` 장애물 회피**: 터틀봇 상단 라이다는 낮은 `dummy` 블록 위를 통과하므로, 기존 라이다 레이어에 더미를 넣으면 라이다 광선이 매초 더미를 빈 공간으로 지워 버립니다. 이를 막기 위해 `dummy_layer`를 별도 레이어로 분리해 `local_costmap`·`global_costmap`·`collision_monitor`에 함께 공급합니다. 더미 중심에서 반경 `18 cm`를 점군(`113개`)으로 채우고 바깥 `0.42 m`(중심 기준 약 `0.60 m`) 안전 반경을 적용하며, 로봇이 `2.0 m` 밖으로 벗어나 `10 초`가 지나면 기록을 비웁니다.
- **화각 이탈 빠른 회전 (`QUICK_PAN`)**: 모바일 로봇 시각 추적 연구(*Dai et al., IEEE TCST 2024*; *Algabri & Choi, Applied Sciences 2021*; *Ye et al., ICRA 2023*)를 참고해 벽 가림과 좌우 화각 이탈을 구분했습니다. 벽이 아닌 열린 공간에서 좌우 가장자리(`≥ 22°`)나 빠른 각속도(`≥ 0.35 rad/s`)로 빠져나가면, 경로 이동 전에 빠져나간 쪽으로 최대 `45°`만 빠르게 돌려(`1.0 rad/s`) 옆 공간을 먼저 확인합니다.
- **경로 예측 (CV · CTRV)**: 카메라에서 놓친 직전의 지도 좌표 기록을 칼만 필터로 부드럽게 다듬어 움직임을 예측합니다. 직진하던 RC카는 같은 속도로 앞으로 이어지는 직선 경로(CV)를, 핸들을 꺾어 회전하던 RC카는 속력과 회전 각속도를 함께 반영한 곡선 원호 경로(CTRV)를 앞으로 3초간 계산합니다. SLAM 지도 벽을 뚫는 예측점은 미리 잘라내고 안전한 지점까지만 따라갑니다.
- **단일 위치 저속 스캔**: 예측으로도 찾지 못하면 팀 구역이 한눈에 보이는 벽 앞 1곳([search_waypoint.yaml](src/mini_project/config/search_waypoint.yaml))으로 이동해 앞쪽 `±75°`만 왕복 회전합니다. 회전 속도를 `0.25 rad/s` 이하로 낮춰 화면 번짐으로 인한 미탐지를 줄였습니다.

---

<a id="map"></a>
## 4. 🗺️ 지도와 공간 구성

| 초기 공간 스케치 | 실측 SLAM 지도 · 보정 구역 · 탐색 위치 |
| --- | --- |
| ![박스 벽, 터틀봇 출발점, RC카 초기 위치, 고정 웹캠 스케치](docs/readme_assets/sketch.png) | ![실측 SLAM 지도 위에 터틀봇 출발점, 웹캠 4점 구역, 탐색 위치와 ±75도 범위를 표시한 지도](docs/readme_assets/slam_map_annotated.png) |

- **터틀봇 출발 위치**: 언도킹 후 SLAM 지도 원점 `(0.00 m, 0.00 m, 180°)` 자동 설정.
- **고정 웹캠 기준점 4곳** ([webcam_map.yaml](src/mini_project/config/webcam_map.yaml)): `(-2.115, 1.747)`, `(-1.498, 1.841)`, `(-1.816, 2.584)`, `(-1.112, 2.522)`.
- **탐색 위치** ([search_waypoint.yaml](src/mini_project/config/search_waypoint.yaml)): `(-0.068 m, 3.516 m)`, 기준 각도 `-143.3°`, 좌우 스캔 `±75°`.

---

<a id="vision"></a>
## 5. 🤖 비전 모델 비교

교육장 실측 데이터로 후보 모델을 비교해, 검은 `dummy`를 `rc_car`로 오인하는 오류(`0건`)와 실시간 추론 속도를 기준으로 모델을 선정했습니다.

| 카메라 | 선정 모델 | 임계값 | 주요 지표 | 비교 범위 |
|---|---|---:|---|---|
| 전방 OAK-D (`best.pt`) | **YOLO11n** | `0.80` | Test `mAP50 99.83%`, `mAP50-95 86.87%`, 오인 `0건`, `2.24 ms` | YOLOv5nu · v8n · 11n · 11s (4종) |
| 고정 웹캠 (`webcam_best.pt`) | **YOLOv8n** | `0.50` | Val `mAP50 99.94%`, Test 정확도 `96.15%`, 오인 `0건`, `90.7 FPS` | YOLOv8n/s · 11n · RT-DETR · Faster R-CNN · SSDLite (6종) |

| 전방 카메라 4종 비교 | 고정 웹캠 6종 정확도 · 지연시간 비교 |
| --- | --- |
| ![전방 카메라 YOLO 4종 비교 그래프](experiments/models/onboard_20261224/model_comparison_final.png) | ![고정 웹캠 6종 재현율 대 추론 지연시간 그래프](experiments/models/webcam_20261223/graphs/13_tradeoff.png) |

---

<a id="environment"></a>
## 6. 💻 개발 환경과 패키지 구조

| 구분 | 구성 |
|---|---|
| OS / ROS | Ubuntu 24.04 · ROS 2 Jazzy (Fast DDS, `ROS_SUPER_CLIENT=False`) |
| 로봇 · 센서 | TurtleBot 4 (`/robot6`) · OAK-D RGB-D · 2D RPLIDAR · USB 웹캠 (`640×480`) |
| 주행 · 인식 | Nav2 · AMCL · `map_server` · Ultralytics YOLO · OpenCV · Python 3.12 |

```text
src/mini_project/
├── launch/navigation.launch.py      # 측위 · Nav2(더미 레이어 병합) · 추적 · 점검 통합 런치
├── behavior_trees/follow_car.xml    # 5 Hz 경로 재계산 전용 Behavior Tree
├── config/                          # webcam_map.yaml · search_waypoint.yaml
├── models/                          # best.pt (YOLO11n) · webcam_best.pt (YOLOv8n)
├── mini_project/
│   ├── object_depth.py              # 전방 RGB-D 동기화 · YOLO 탐지 · 3D 역투영
│   ├── webcam_object_detect.py      # 고정 웹캠 탐지 · 원근 변환 좌표 발행
│   ├── webcam_goal.py               # 지도 경계 검사 · 주변 1 m 빈 바닥 대체 탐색
│   ├── dummy_tracker.py             # 더미 단기 기억 · IoU 중복 제거 · 원형 점군 생성
│   ├── dummy_obstacle.py            # dummy/points · dummy/markers 발행 노드
│   ├── nav2_config.py               # Nav2 기본 설정 + dummy_layer · 인플레이션 병합
│   ├── fov_recovery.py              # 좌우 화각 이탈 빠른 회전(QUICK_PAN) 판별
│   ├── search_manager.py            # QUICK_PAN → CV/CTRV → 저속 스캔 상태 관리
│   ├── rc_prediction/               # 칼만 필터 기반 CV · CTRV 예측기 및 정적 격자
│   ├── waypoint_picker.py           # SLAM 지도 클릭 탐색 위치 지정 창
│   ├── nav_follow_car.py            # 도킹·언도킹 준비(prepare_robot) 및 통합 추적 노드
│   └── component_loader.py          # Nav2 컴포넌트 로딩 확인
└── test/                            # 단위 테스트 26건
```

---

<a id="run"></a>
## 7. 🚀 실행

### 7-1. 빌드 및 단위 테스트

```bash
cd ~/cobot3
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mini_project
source install/setup.bash
python3 -m pytest src/mini_project/test
```

### 7-2. 실물 주행

```bash
cd ~/cobot3
source install/setup.bash
export ROS_SUPER_CLIENT=False
ros2 launch mini_project navigation.launch.py follow:=true webcam:=true
```

| 용도 | 명령어 |
|---|---|
| 탐색 위치 재지정 | `ros2 launch mini_project navigation.launch.py edit_waypoint:=true rviz:=false` |
| 더미 비용 지도 정지 점검 | `ros2 launch mini_project navigation.launch.py dummy_check:=true` |
| 지도 · Nav2 단독 확인 | `ros2 launch mini_project navigation.launch.py` |

---

<a id="test"></a>
## 8. 🧪 검증 · 한계

### 8-1. 자동화 테스트

| 구분 | 명령 | 결과 | 기록 |
|---|---|---|---|
| 패키지 빌드 | `colcon build --packages-select mini_project` | **PASS** | [build.log](experiments/validation/real_robot_20261227/build.log) |
| 단위 테스트 | `python3 -m pytest src/mini_project/test` | **PASS (26/26)** | [pytest.log](experiments/validation/real_robot_20261227/pytest.log) |
| Nav2 C++ 코스트맵 연동 | `dummy_layer` 표시 · 인플레이션 · 비움 시험 | **PASS** | [nav2_costmap_integration.log](experiments/validation/dummy_avoidance_20261227/nav2_costmap_integration.log) |
| PC 단독 Nav2 스모크 | `dummy_check:=true rviz:=false` (합성 TF) | **PASS** | [local_smoke.log](experiments/validation/real_robot_20261227/local_smoke.log) |

### 8-2. 교육장 실물 주행과 트러블슈팅

| 실행 | 결과 | 확인 내용 |
|---|---|---|
| `16:52` | **FAIL** | 준비 `86 s`. 출동 직후 라이다 지연이 최대 `8 s`까지 벌어져 충돌 감시 정지 |
| `17:10` · `17:15` | **FAIL** | `odom` TF 60초 타임아웃 및 라이다 수신 중단 (무선 Discovery 통신 병목 확인) |
| `17:23` | **PASS** | 로봇 재부팅 + `ROS_SUPER_CLIENT=False` 적용. `18 s` 만에 준비, 목표 3회 도착 |
| `17:33` | **PASS** *(끝 1회 실패)* | `7 s` 만에 준비, 목표 10회 도착, 더미 최대 2개 등록, 저속 스캔(`0.23 rad/s`) 중 RC카 재발견. 종료 3초 전 `Failed to make progress` 1회 기록 |

**한계**: 미사용 코드를 정리한 최종 커밋(`84f29c1`)은 빌드·단위 테스트 26건·PC 스모크까지 확인했으며, 정리본 기준 추가 실주행과 더미 실제 최소 이격 거리 측정은 미실행 상태입니다.

---

<a id="docs"></a>
## 9. 📂 문서와 기록

| 문서 | 내용 |
|---|---|
| [src/mini_project/README.md](src/mini_project/README.md) | 상세 실행 옵션, 더미 정지 점검 절차, 수업 코드 참고 목록 |
| [experiments/README.md](experiments/README.md) | 테스트 · 코스트맵 · 교육장 실물 주행 성공/실패 전수 기록 |
| [webcam_model_comparison.md](experiments/models/webcam_20261223/webcam_model_comparison.md) | 고정 웹캠 6종 모델 비교 분석 |
| [final_metrics.csv](experiments/models/onboard_20261224/final_metrics.csv) | 전방 OAK-D `YOLO11n` 최종 배포 성능 지표 |
| [nav2_effective.yaml](experiments/validation/real_robot_20261227/config/nav2_effective.yaml) | 교육장 실물 주행에 적용된 Nav2 유효 파라미터 전체 |
| [AGENTS.md](AGENTS.md) | 작업 지침 및 검증 기록 규칙 |
