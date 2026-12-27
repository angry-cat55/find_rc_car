# 🤖 터틀봇4 멀티 카메라 RC카 자율 추적 & 동적 장애물 회피

> **ROS 2 Jazzy · TurtleBot 4 · OAK-D RGB-D · 고정 웹캠 협업 추적 미니 프로젝트**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white) ![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white) ![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white) ![Nav2](https://img.shields.io/badge/Navigation-Nav2%20%2B%20AMCL-0A7BBB) ![YOLO](https://img.shields.io/badge/Vision-YOLO11n%20%2F%20YOLOv8n-00FFFF?logo=ultralytics&logoColor=black) ![OpenCV](https://img.shields.io/badge/OpenCV-RGB--D%20%26%20Homography-5C3EE8?logo=opencv&logoColor=white) ![Robot](https://img.shields.io/badge/Robot-TurtleBot%204%20%2B%20OAK--D-008B8B)

**터틀봇4 RC카 자율 추적 시스템**은 박스 미로 환경에서 **외부 고정 웹캠**과 **터틀봇 전방 RGB-D 카메라(OAK-D)**를 연동해 소형 RC카를 탐지·추적하고, 2D LiDAR에 잡히지 않는 낮은 검은색 장애물(`dummy`)을 피해 주행하는 ROS 2 자율주행 프로젝트입니다. 고정 웹캠에서 원근 변환(Homography)으로 RC카의 SLAM 지도 좌표를 계산해 출동한 뒤, 전방 카메라로 추적을 인계받습니다. 주행 중 RC카가 시야에서 사라지면 **화각 경계 이탈 고속 회전(`QUICK_PAN`) → 궤적 예측(`CV / CTRV`) → 지정 웨이포인트 저속 스캔(`±75°`)**의 3단계 복구 전략으로 끝까지 다시 찾아냅니다.

![교육장 실물 SLAM 지도와 보정 구역·탐색 웨이포인트](docs/readme_assets/slam_map_annotated.png)

## 목차

- [🎬 실물 시연 (Real Robot E2E)](#demo)
1. [선정 배경과 해결 과제](#background)
2. [핵심 알고리즘 쉽게 이해하기](#algorithms)
3. [시스템 아키텍처와 의사결정 흐름](#architecture)
4. [공간 구성과 실물 SLAM 지도](#map)
5. [비전 모델 비교와 선정 근거](#vision)
6. [개발 환경 · 하드웨어 · 패키지 구조](#environment)
7. [빌드 및 실행 방법](#run)
8. [실물 검증 · 트러블슈팅 · 한계](#test)
9. [관련 문서 및 실험 기록](#docs)

---

<a id="demo"></a>
## 🎬 실물 시연 (Real Robot E2E)

아래 GIF와 캡처는 모두 **교육장 실물 터틀봇4(`/robot6`) + OAK-D RGB-D + 고정 USB 웹캠 + Nav2** 환경에서 촬영한 실제 시연 영상(아이폰 전체 촬영본 + 노트북 전방캠·웹캠·RViz 녹화본 시간 동기화)입니다. 빠른 확인을 위해 배속 편집했습니다.

### ① 고정 웹캠 최초 탐지 → 자동 출동 & 저높이 `dummy` 장애물 회피

터틀봇 출발 위치에서는 칸막이 때문에 RC카가 보이지 않습니다. 외부 고정 웹캠이 RC카를 포착하자마자 SLAM 지도 좌표로 변환해 터틀봇이 출동하고, 진입 도중 2D LiDAR에 잡히지 않는 바닥의 검은 `dummy` 블록을 전방 RGB-D 카메라로 탐지해 RViz Costmap에 주황색 장애물로 등록한 뒤 부드럽게 우회합니다 (`2.5x` 배속).

![고정 웹캠 최초 탐지 후 출동 및 dummy 장애물 우회 시연](docs/readme_assets/demo_01_webcam_dummy_avoid.gif)

### ② 전방 OAK-D 카메라 추적 인계 & 이동 RC카 추격 · 정차

`dummy`를 지나쳐 RC카가 전방 카메라에 연속 포착되면 고정 웹캠에서 전방 RGB-D 카메라로 제어권을 인계(Handover)합니다. RC카가 움직이면 5 Hz로 경로를 재계산하며 따라가고, 충돌을 막기 위해 중심 기준 `0.75 m` 앞 정차 거리에서 멈춥니다 (`2.0x` 배속).

![전방 RGB-D 카메라 인계 및 실시간 RC카 추적 정차 시연](docs/readme_assets/demo_02_front_tracking.gif)

### ③ 시야 유실 대응 (`QUICK_PAN` · 지정 웨이포인트 좌우 스캔) → 전방 카메라 재발견

RC카가 시야를 벗어나 완전히 사라지면, 지정해 둔 탐색 웨이포인트로 이동해 모션 블러를 줄인 저속(`0.25 rad/s`)으로 좌우 `±75°` 스캔을 수행하다가 전방 카메라에 RC카가 잡히는 즉시 회전을 취소하고 추격을 재개합니다 (`3.0x` 배속).

![유실 후 웨이포인트 좌우 회전 스캔 및 전방 카메라 RC카 재발견 시연](docs/readme_assets/demo_03_lost_scan_reacquire.gif)

| 고정 웹캠 RC카 최초 포착 | `dummy` Costmap 등록 & `QUICK_PAN` 발동 | 웨이포인트 스캔 중 RC카 재발견 (`1.35 m`) |
| --- | --- | --- |
| ![고정 웹캠이 RC카를 탐지하고 Nav2가 출동 경로를 생성한 장면](docs/readme_assets/shot_01_webcam_detect.jpg) | ![RViz에 주황 dummy 마커와 Costmap 회피 반경이 뜨고 화각 이탈 회전이 발동한 장면](docs/readme_assets/shot_02_dummy_costmap.jpg) | ![웨이포인트 스캔 도중 전방 카메라가 1.35m 앞 RC카를 다시 포착한 장면](docs/readme_assets/shot_04_scan_reacquire.jpg) |

---

<a id="background"></a>
## 1. 🎯 선정 배경과 해결 과제

단순히 "카메라 가운데로 RC카를 따라가는" 수준을 넘어, **실제 미로 현장에서 반드시 부딪히는 5가지 물리적 제약**을 공학적으로 해결하는 데 집중했습니다.

| 현장의 물리적 한계 | 우리 팀의 해결 전략 | 실물에서 확인한 결과 |
|---|---|---|
| **출발지에서 RC카가 벽에 가려 안 보임** | 외부 고정 웹캠의 픽셀 좌표를 **4점 원근 변환(Homography)**으로 SLAM 지도 좌표에 연결해 초기 출동 | 칸막이 너머 RC카 포착 즉시 출동 후 전방 카메라로 매끄럽게 인계 |
| **검은 `dummy` 블록이 낮아 2D LiDAR에 안 잡힘** | 전방 RGB-D 깊이로 `dummy` 3D 좌표를 구해 **전용 Nav2 `dummy_layer` + `collision_monitor`**에 이중 주입 | LiDAR 광선에 지워지지 않고 로컬/전역 경로 모두 더미를 우회 |
| **RC카가 좌우로 휙 지나가 화각(FOV)만 벗어남** | 벽 가림과 화각 이탈을 구분해, 빠져나간 쪽으로 **최대 45° 단발 빠른 회전(`QUICK_PAN`)** 먼저 수행 | 불필요한 경로 이동 전에 제자리에서 빠르게 재포착 |
| **벽·코너 뒤로 사라져 양쪽 카메라 모두 유실** | **CV(직진) · CTRV(회전) 궤적 예측**으로 예상 경로를 먼저 추격 → 그래도 없으면 **단일 명당 웨이포인트 좌우 스캔** | 예측 경로 실패 시에도 벽 앞 지정 위치에서 `±75°` 저속 스캔으로 재발견 |
| **무선 LAN 환경에서 ROS 2 통신·LiDAR 지연** | `ROS_SUPER_CLIENT=False`로 불필요한 토픽 탐색 트래픽 차단 및 통신 경로 진단 | 준비 시간 `86 s → 7~18 s` 단축, LiDAR 지연 정지 해소 |

---

<a id="algorithms"></a>
## 2. 🧠 핵심 알고리즘 쉽게 이해하기

로봇 자율주행의 복잡한 개념들을 현장에서 왜 필요했는지, 어떻게 동작하는지 쉽게 풀어 정리했습니다.

### 2-1. 고정 웹캠 → SLAM 지도 좌표 변환 (Homography & 안전 접근점)

- **원리**: 천장·거치대에 고정된 웹캠 화면은 바닥을 비스듬히 내려다보는 2차원 사진입니다. 바닥 위의 기준점 4곳에 대해 `(웹캠 픽셀 x, y) ↔ (SLAM 지도 실제 좌표 x, y)` 쌍을 측정해 두면([webcam_map.yaml](src/mini_project/config/webcam_map.yaml)), **원근 변환 행렬(Homography)** 하나로 화면 속 RC카 발밑 위치를 실제 지도 위 미터 좌표로 바꿀 수 있습니다.
- **현장 보완**: 변환된 RC카 좌표가 지도 가장자리나 벽 근처라 기본 정차 위치(`0.75 m` 앞)가 막혀 있을 때는, 목표를 포기하지 않고 **주변 `1.0 m` 반경에서 가장 가까운 빈 바닥**을 자동으로 찾아 접근합니다([webcam_goal.py](src/mini_project/mini_project/webcam_goal.py)).

### 2-2. 2D LiDAR 사각지대를 메우는 RGB-D `dummy` 장애물 회피

- **왜 그냥 기존 장애물 지도에 넣으면 안 될까?**
  터틀봇4의 2D LiDAR는 로봇 꼭대기(약 25~30 cm 높이)에 달려 있어, 키가 낮은 `dummy` 블록 위를 레이저가 허공으로 통과해 버립니다. 만약 기존 LiDAR 장애물 레이어(`voxel_layer` / `obstacle_layer`)에 더미를 같이 넣으면, **LiDAR가 "여긴 뚫려 있네!"라며 매초 10번씩 더미 장애물을 지워버리는 문제**가 생깁니다.
- **해결 구조 ([dummy_tracker.py](src/mini_project/mini_project/dummy_tracker.py), [dummy_obstacle.py](src/mini_project/mini_project/dummy_obstacle.py), [nav2_config.py](src/mini_project/mini_project/nav2_config.py))**:
  1. **전용 `dummy_layer` 분리**: Nav2의 `local_costmap`과 `global_costmap`에 LiDAR와 완전히 분리된 **`dummy_layer`(PointCloud2 구독)**를 추가하고, `collision_monitor`에도 같은 점군을 연결해 비상 정지까지 이중으로 보호합니다.
  2. **중복 제거 & 부드러운 위치 보정**: `2.0 m` 이내의 유효한 `dummy`를 첫 관측부터 즉시 등록하되, 같은 화면에서 겹친 박스(`IoU ≥ 60%`, 깊이 차 `≤ 30 cm`)는 하나로 합치고, 이전 기록과 `30 cm` 이내면 `기존 60% + 신규 40%` 이동 평균으로 깊이 흔들림(벽처럼 번지는 현상)을 억제합니다.
  3. **시야 밖 회피 유지 + 거리·시간 기반 정리**: 로봇이 더미를 피하느라 고개를 돌려 화면에서 사라져도 로봇 반경 `2.0 m` 안에서는 기억을 유지해 안전하게 스쳐 지나가며, 로봇이 `2.0 m` 밖으로 멀어지고 마지막 관측 후 `10 초`가 지나면 기록을 비워 맵이 영구 오염되지 않도록 합니다.
  4. **안전 반경 분리 설계**: 좁은 미로 통로 주행 여유를 위해 일반 벽/LiDAR 인플레이션은 `로컬 0.40 m / 전역 0.30 m`로 두고, 낮은 더미는 반경 `18 cm`를 3 cm 간격 점군(`113개`)으로 채운 뒤 바깥 `0.42 m`(중심 기준 약 `0.60 m`)의 전용 안전 반경을 적용합니다.

### 2-3. "벽 뒤에 숨었나, 옆으로 스쳐 갔나?" — 화각 경계 이탈 빠른 회전 (`QUICK_PAN`)

- **직관적인 비유**: 눈앞의 사람이 갑자기 **옆으로 휙** 지나가 시야에서 사라지면, 무작정 앞으로 뛰어가지 않고 **먼저 그쪽으로 고개만 휙 돌려** 확인합니다. 반대로 **벽 모퉁이 뒤로 사라진 경우**에는 제자리에서 고개를 돌려봐야 벽만 보이므로 코너 쪽으로 직접 걸어가야 합니다.
- **참고 논문 기반 설계**: 모바일 로봇 시각 추적 연구(*Dai et al., IEEE TCST 2024*; *Algabri & Choi, Applied Sciences 2021*; *Ye et al., IEEE ICRA 2023*)의 **화각 경계 이탈(FOV-Boundary Exit) vs 구조적 가림(Occlusion) 분리** 기법을 적용했습니다([fov_recovery.py](src/mini_project/mini_project/fov_recovery.py)).
- **동작 조건**:
  - 전방 카메라가 RC카를 놓치기 직전, RC카가 **카메라 좌/우 가장자리 바깥 40% 구역(`≥ 22°`)**에 있었거나, 로봇 정면을 가로지르는 **횡방향 방위각 속도(Bearing Rate)가 초당 `20°` (`0.35 rad/s`) 이상**이었고 벽에 막힌 위치가 아니면 `QUICK_PAN`을 즉시 발동합니다.
  - 빠져나간 방향으로 **최소 `22°` ~ 최대 `45°`**(`0.38 ~ 0.78 rad`, 터틀봇4 최대 회전 속도 `1.0 rad/s` Nav2 `Spin`)만 짧게(`≤ 1.15 s`) 고개를 돌려 옆 시야 한 화각을 즉시 확인합니다. 잡히면 곧바로 추적으로 복귀하고, 없으면 미련 없이 다음 단계인 **CV/CTRV 궤적 예측**으로 넘어갑니다.

### 2-4. 벽 뒤로 사라진 RC카의 경로 예측 — `CV / CTRV` 운동 모델 + 칼만 필터

RC카가 실제로 벽이나 코너 뒤로 숨었을 때는 마지막으로 보였던 **지도 좌표 이력 `(t, x, y)`**을 바탕으로 *"잠시 뒤 RC카가 어디쯤 가 있을지"*를 물리 모델로 추론합니다([rc_prediction/](src/mini_project/mini_project/rc_prediction)).

- **CV 모델 (Constant Velocity, 등속 직진 모델)**:
  - 직전까지 **똑바로 달리던** RC카는 관성상 같은 속도와 방향으로 조금 더 직진할 것이라 예측합니다.
- **CTRV 모델 (Constant Turn Rate and Velocity, 등속·등각속도 회전 모델)**:
  - 핸들을 꺾어 **코너를 휘어 돌던** RC카를 단순 직진(CV)으로 예측하면 엉뚱한 벽 쪽을 찍게 됩니다. CTRV는 속력($v$)뿐 아니라 **회전하는 빠르기(각속도 $\omega$)**까지 함께 추정해, **굽은 원호(곡선) 궤적**을 따라 앞으로 3초간의 예상 경로를 그려냅니다.
- **칼만 필터 & 벽 충돌 사전 차단**:
  - RGB-D 깊이 측정값의 미세한 흔들림을 **칼만 필터(Kalman Filter)**로 걸러 부드러운 속도·각속도를 추출하고, 예측된 점이 SLAM 지도의 벽(`StaticGrid`)을 뚫고 나가면 그 직전 안전 바닥까지만 경로를 잘라 Nav2에 전방 주시 목표(`lookahead 0.35 m`)로 전달합니다.

### 2-5. 완전 유실 시 단일 명당 웨이포인트 저속 스캔 (`±75°`, `0.25 rad/s`)

- 예상 경로 끝까지 따라갔는데도 없거나 유실 후 `8 초`가 지나 예측 이력이 만료되면, 무작정 미로 전체를 헤매는 대신 **우리 팀 구역의 양쪽 통로가 한눈에 내려다보이는 벽 앞 단일 명당 웨이포인트**(`(-0.068 m, 3.516 m)`)로 이동합니다([search_waypoint.yaml](src/mini_project/config/search_waypoint.yaml), [waypoint_picker.py](src/mini_project/mini_project/waypoint_picker.py)).
- 뒤쪽 벽을 등지고 있으므로 불필요한 360° 회전 대신 앞쪽 **`±75°` 부채꼴 범위만 왕복 회전**하며, 빠른 회전 시 발생하는 카메라 모션 블러로 YOLO가 RC카를 놓치지 않도록 회전 속도를 **`0.25 rad/s` 이하 저속**으로 제어합니다.

---

<a id="architecture"></a>
## 3. 🏗️ 시스템 아키텍처와 의사결정 흐름

### 3-1. ROS 2 노드 및 토픽 구성 (`/robot6` 네임스페이스)

```mermaid
flowchart LR
  subgraph SENSORS["센서 · 외부 입력"]
    WC["고정 USB 웹캠<br/>640×480"]
    OAK["터틀봇4 OAK-D<br/>RGB + 정렬 Depth"]
    LIDAR["2D LiDAR<br/>/robot6/scan"]
  end

  subgraph PERC["인식 · 장애물 기억 (mini_project)"]
    WCN["webcam_target<br/>YOLOv8n + 4점 Homography"]
    ODN["object_depth<br/>YOLO11n + 3D 역투영"]
    DMN["dummy_obstacle<br/>단기 기억 · 중복 제거 · 점군/마커"]
    WPP["pick_waypoint<br/>SLAM 웨이포인트 GUI"]
  end

  subgraph CTRL["추적 · 유실 복구 판단"]
    NFC["nav_follow_car<br/>추적 · QUICK_PAN · CV/CTRV · 스캔"]
    PREP["prepare_robot<br/>도킹·언도킹 · 초기 자세"]
  end

  subgraph NAV["Nav2 자율주행 스택"]
    LOC["map_server · AMCL"]
    CM["local / global Costmap<br/>(voxel + 전용 dummy_layer)"]
    BT["bt_navigator (5 Hz 재계획)<br/>controller · planner · Spin"]
    COL["collision_monitor<br/>(scan + dummy/points 이중 감시)"]
  end

  WC --> WCN -->|webcam/target_map| NFC
  OAK --> ODN -->|object_depth/target_3d| NFC
  ODN -->|object_depth/dummies_3d| DMN
  WPP -->|search_waypoint| NFC
  DMN -->|dummy/points| CM & COL
  DMN -->|dummy/markers| RVIZ["RViz2 시각화"]
  LIDAR --> LOC & CM & COL
  LOC -->|map · TF| NFC & DMN & WPP
  PREP -->|초기 자세 완료| BT
  NFC -->|goToPose · Spin| BT --> COL --> TB4["TurtleBot 4<br/>/robot6/cmd_vel"]
```

### 3-2. 추적 · 유실 복구 의사결정 플로우차트

![팀 추적 및 유실 복구 플로우차트](docs/readme_assets/flowchart.png)

> 실제 구현에서는 플로우차트의 `C (예상 경로 이동)` 진입 직전에 **화각 경계 이탈(`QUICK_PAN`) 0단계**를 추가해, 벽 뒤에 숨지 않고 좌우로 빠르게 스쳐 지나간 경우 `CV/CTRV` 이동 없이 제자리에서 먼저 재포착합니다.

---

<a id="map"></a>
## 4. 🗺️ 공간 구성과 실물 SLAM 지도

박스 벽으로 구성된 공동 미로에서 우리 팀 구역과 센서 시야를 설계한 초기 스케치와, 실제 교육장에서 2D LiDAR SLAM(`slam_toolbox`)으로 작성한 `5 cm` 격자 실측 지도(`first_map.pgm`)입니다.

| 초기 팀 구역 설계 스케치 | 교육장 실측 SLAM 지도 · 보정 구역 · 탐색 웨이포인트 |
| --- | --- |
| ![박스 벽, 터틀봇 출발점, RC카 초기 위치, 고정 웹캠, 가상 팀 구역 스케치](docs/readme_assets/sketch.png) | ![실측 SLAM 지도 위에 터틀봇 출발점, 웹캠 4점 보정 사각형, 탐색 웨이포인트와 ±75도 부채꼴을 표시한 지도](docs/readme_assets/slam_map_annotated.png) |

- **좌표계 분리 원칙**: 스케치 그림에서 추정한 치수와 교육장 실측 SLAM 좌표는 원점·회전·축척이 다르므로 코드와 설정을 엄격히 분리해 관리합니다.
- **실측 기준 설정**:
  - **터틀봇 출발 자세**: 언도킹 후 SLAM 지도 원점 `(0.00 m, 0.00 m, 180.0°)` 자동 설정(고정 웹캠 시야 바깥).
  - **고정 웹캠 4점 보정 구역** ([webcam_map.yaml](src/mini_project/config/webcam_map.yaml)): `(-2.115, 1.747)` · `(-1.498, 1.841)` · `(-1.816, 2.584)` · `(-1.112, 2.522)` 4개 실측 바닥점으로 원근 변환 행렬 계산.
  - **실측 탐색 웨이포인트** ([search_waypoint.yaml](src/mini_project/config/search_waypoint.yaml)): SLAM 지도 클릭 도구(`edit_waypoint:=true`)로 지정한 `(-0.068 m, 3.516 m)`, 기준 방향 `-143.3°`, 좌우 스캔 `±75.0°`.

---

<a id="vision"></a>
## 5. 🤖 비전 모델 비교와 선정 근거

단순히 최신 모델을 감으로 고르지 않고, **실제 교육장 촬영 데이터로 후보 모델을 정량 비교**해 전방 카메라와 고정 웹캠 각각의 운용 목적에 가장 맞는 경량 모델을 선정했습니다. 특히 **검은 `dummy` 블록을 `rc_car`로 오인(False Follow)하는 오류를 `0건`으로 억제**하는 것을 핵심 기준으로 삼았습니다.

| 적용 카메라 | 최종 모델 | 운용 임계값 | 검증 성능 (정량 지표) | 선정 이유 |
|---|---|---:|---|---|
| **전방 OAK-D** (`best.pt`) | **YOLO11n** | `conf = 0.80` | Test `mAP50 99.83%`, `mAP50-95 86.87%`<br>RC카 Recall `99.0%`, **`dummy→rc_car` 오인 `0건`**, 추론 `2.24 ms` | YOLOv5nu · YOLOv8n · YOLO11n · YOLO11s 4종 비교에서 최고 `mAP50-95(68.32%)`·최저 오추적률(`val`)과 `1.83 ms` 실시간 속도 달성 |
| **고정 웹캠** (`webcam_best.pt`) | **YOLOv8n** | `conf = 0.50` | Val `mAP50 99.94%`, Test 정확도 `96.15%`<br>RC카 Recall `96.3%`, **`dummy→rc_car` 오인 `0건`**, `90.7 FPS` (`11.0 ms`) | YOLOv8n/s · YOLO11n · RT-DETR-L · Faster R-CNN · SSDLite 6종 비교에서 최고 정확도와 최고 속도 동시 달성 |

| 전방 카메라 4종 모델 비교 (`onboard_20261224`) | 고정 웹캠 6종 모델 정확도-지연시간 비교 (`webcam_20261223`) |
| --- | --- |
| ![전방 카메라 YOLO 4종 성능 및 오추적률 비교 그래프](experiments/models/onboard_20261224/model_comparison_final.png) | ![고정 웹캠 6종 모델의 RC카 재현율 대 추론 지연시간 트레이드오프 그래프](experiments/models/webcam_20261223/graphs/13_tradeoff.png) |

---

<a id="environment"></a>
## 6. 💻 개발 환경 · 하드웨어 · 패키지 구조

### 6-1. 개발 환경 및 장비

| 구분 | 구성 |
|---|---|
| OS / 미들웨어 | Ubuntu 24.04 · ROS 2 Jazzy (Fast DDS, `ROS_SUPER_CLIENT=False`) |
| 로봇 · 센서 | TurtleBot 4 (`/robot6`) · OAK-D RGB-D(정렬 깊이 `16UC1`) · 2D RPLIDAR · 고정 USB 웹캠(`640×480`) |
| 주행 · 측위 | Nav2 (`nav2_bt_navigator`, `nav2_controller`, `nav2_planner`, `nav2_behaviors`, `nav2_collision_monitor`) · AMCL · `map_server` |
| 비전 · 연산 | Python 3.12 · Ultralytics (YOLO11n / YOLOv8n) · OpenCV · NumPy · TF2 |

### 6-2. 패키지 구조 (`src/mini_project`)

```text
src/mini_project/
├── launch/
│   └── navigation.launch.py         # Localization · Nav2(더미 레이어 병합) · 추적 · 점검 모드 통합 런치
├── behavior_trees/
│   └── follow_car.xml               # 5 Hz 경로 재계산(ComputePathToPose) + FollowPath 전용 BT
├── config/
│   ├── webcam_map.yaml              # 고정 웹캠 640×480 <-> SLAM map 4점 원근 변환 기준점
│   └── search_waypoint.yaml         # 실측 SLAM 단일 탐색 웨이포인트 및 ±75° 스캔 설정
├── models/
│   ├── best.pt                      # 전방 OAK-D용 YOLO11n 가중치 (rc_car, dummy)
│   └── webcam_best.pt               # 고정 웹캠용 YOLOv8n 가중치 (rc_car, dummy)
├── mini_project/
│   ├── object_depth.py              # 전방 RGB-D 시간 동기화 · YOLO 탐지 · 3D 역투영 발행
│   ├── webcam_object_detect.py      # 고정 웹캠 YOLO 탐지 · 원근 변환 지도 좌표 발행
│   ├── webcam_goal.py               # 웹캠 좌표 지도 범위 검사 및 1m 주변 빈 바닥 대체 탐색
│   ├── dummy_tracker.py             # 더미 단기 기억 · IoU 중복 제거 · 113점 원형 점군 생성
│   ├── dummy_obstacle.py            # dummy/points(PointCloud2) & dummy/markers(RViz) 발행 노드
│   ├── nav2_config.py               # TurtleBot4 기본 nav2.yaml + 전용 dummy_layer/인플레이션 동적 병합
│   ├── fov_recovery.py              # 좌우 화각 경계 이탈(QUICK_PAN) 판별 및 회전각 계산
│   ├── search_manager.py            # QUICK_PAN -> CV/CTRV -> 단일 웨이포인트 저속 스캔 상태 관리
│   ├── rc_prediction/               # 칼만 필터 기반 CV / CTRV 궤적 예측 및 정적 격자 모듈
│   ├── waypoint_picker.py           # 실물 SLAM 지도 클릭·드래그 탐색 웨이포인트 지정 GUI
│   ├── nav_follow_car.py            # 도킹·언도킹 준비(prepare_robot) 및 통합 추적 제어(nav_follow_car)
│   └── component_loader.py          # Nav2 ComposableNode 로딩 완료 확인 도우미
└── test/                            # 26개 단위 테스트 (더미·화각이탈·예측·웹캠·스캔·준비 단계)
```

---

<a id="run"></a>
## 7. 🚀 빌드 및 실행 방법 (실물 터틀봇4)

### 7-1. 빌드 및 테스트

```bash
cd ~/cobot3
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mini_project
source install/setup.bash
python3 -m pytest src/mini_project/test
```

### 7-2. 교육장 실물 주행 실행

```bash
cd ~/cobot3
source install/setup.bash
export ROS_SUPER_CLIENT=False
ros2 launch mini_project navigation.launch.py follow:=true webcam:=true
```

| 실행 모드 | 명령어 | 용도 |
|---|---|---|
| **기본 추적 (최종 시연)** | `ros2 launch mini_project navigation.launch.py follow:=true webcam:=true` | 도킹·언도킹 → 초기 자세 자동 설정 → 고정 웹캠 최초 탐지 출동 → 전방 추적·더미 회피·유실 복구 |
| **탐색 웨이포인트 편집** | `ros2 launch mini_project navigation.launch.py edit_waypoint:=true rviz:=false` | SLAM 지도 클릭 창만 열어 벽 앞 탐색 웨이포인트와 스캔 방향 수정 (재빌드 불필요) |
| **더미 장애물 정지 점검** | `ros2 launch mini_project navigation.launch.py dummy_check:=true` | 로봇 이동 없이 전방 1 m 더미의 RViz `Dummy blocks`·`Local Costmap`·`collision_monitor` 구독 상태 점검 |
| **지도·Nav2 단독 실행** | `ros2 launch mini_project navigation.launch.py` | 수동 `2D Pose Estimate`로 지도 정합 및 AMCL 상태만 확인 |

---

<a id="test"></a>
## 8. 🧪 실물 검증 · 트러블슈팅 · 한계

### 8-1. 자동화 테스트 및 PC 스모크 검증

| 검증 항목 | 명령 | 결과 | 근거 |
|---|---|---|---|
| 패키지 빌드 | `colcon build --packages-select mini_project` | **PASS** | [build.log](experiments/validation/real_robot_20261227/build.log) |
| 단위 테스트 (더미·화각 이탈·CTRV·웨이포인트·웹캠·준비) | `python3 -m pytest src/mini_project/test` | **PASS (26/26)** | [pytest.log](experiments/validation/real_robot_20261227/pytest.log) |
| `nav2_costmap_2d` C++ 실제 레이어 연동 | `dummy_layer` 점군 표시·인플레이션·즉시 비움 시험 | **PASS** | [nav2_costmap_integration.log](experiments/validation/dummy_avoidance_20261227/nav2_costmap_integration.log) |
| `dummy_check:=true` PC 단독 기동 (합성 TF) | Nav2 전체 Lifecycle 활성화 및 점군 수신 확인 | **PASS** | [local_smoke.log](experiments/validation/real_robot_20261227/local_smoke.log) |

### 8-2. 교육장 실물 주행 검증 및 무선 통신 트러블슈팅

실제 교육장 무선 환경(`/robot6`, [first_map.yaml](experiments/validation/real_robot_20261227/map/first_map.yaml))에서 겪은 초기 장애를 원인 분석 로그와 함께 해결했습니다 ([상세 분석 기록](experiments/validation/real_robot_20261227/discovery/summary.csv)).

| 실행 시각 | 결과 | 관측된 현상 및 원인 분석 | 조치 · 결과 |
|---|---|---|---|
| `16:52` | **FAIL** | Nav2 준비에 `86 초` 소요, 출동 직후 LiDAR 지연이 최대 `8 초`까지 증가해 `collision_monitor`가 정지시킴 | Fast DDS Discovery 서버 경유 시 PC ↔ 로봇 무선 통신 병목 확인 |
| `17:10` / `17:15` | **FAIL** | `odom` TF 60초 타임아웃 및 LiDAR 스캔 수신 중단 | 로봇 재부팅 + `ROS_SUPER_CLIENT=False` 적용으로 불필요한 Discovery 브로드캐스트 차단 |
| **`17:23`** | **PASS** | 추적 노드 **`18 초`** 만에 정상 준비, 웹캠 출동·전방 인계·Nav2 목표 **3회 연속 도착** | 무선 지연 경고 0건으로 안정 완주 |
| **`17:33`** | **PASS** *(끝부분 1회 실패)* | **`7 초`** 만에 준비 완료, Nav2 목표 **10회 도착**, `dummy` 최대 **2개 동시 등록**, 저속 스캔(`1.65 rad` / `7.10 s`, 평균 `0.23 rad/s`) 중 **RC카 재발견 성공** | 종료 3초 전 좁은 구간 `Failed to make progress` 1회 기록까지 투명하게 보존 |

### 8-3. 확인된 한계 및 향후 과제

- **최종 정리본 실주행 및 정밀 이격 측정**: 미사용 코드(`follow_car.py`, `map_xy.py`)를 정리한 직후 커밋(`84f29c1`)은 빌드·단위 테스트 26건·PC 단독 Nav2 스모크까지 통과했으며, 정리본 기준 추가 실주행과 더미 실제 최소 이격 거리 실측은 향후 현장 재검증 항목입니다.
- **좁은 공간 유실 종료 시 진전 실패**: `17:33` 주행 종료 3초 전 관측된 `Failed to make progress`는 벽과 더미 인플레이션이 겹치는 협소 구간에서 발생했으며, 현장 통로 폭에 맞춘 인플레이션 미세 조정 여지가 있습니다.

---

<a id="docs"></a>
## 9. 📂 관련 문서 및 실험 기록

| 문서 / 자료 | 설명 |
|---|---|
| [src/mini_project/README.md](src/mini_project/README.md) | 패키지 상세 실행 절차, `dummy_check` 점검법, 참고 수업 코드 안내 |
| [experiments/README.md](experiments/README.md) | 단위 테스트, 코스트맵 연동, 교육장 실물 실패·성공 전수 검증 기록 |
| [웹캠 모델 비교 보고서](experiments/models/webcam_20261223/webcam_model_comparison.md) | 고정 웹캠 6종 모델 정량 비교 분석 및 그래프 모음 |
| [전방 카메라 모델 지표](experiments/models/onboard_20261224/final_metrics.csv) | 전방 OAK-D `YOLO11n` 최종 배포 성능 및 임계값 선정 데이터 |
| [실물 Nav2 유효 파라미터](experiments/validation/real_robot_20261227/config/nav2_effective.yaml) | 교육장 실물 시연에 실제 적용된 전체 Nav2 설정 스냅샷 |
| [AGENTS.md](AGENTS.md) | 한글 주석, 수업 API 우선 활용, 파라미터 정당성 및 검증 자료 보존 규칙 |
