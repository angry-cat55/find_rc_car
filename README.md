# 터틀봇 RC카 추적

[실물 ROS 2 패키지](src/mini_project) · [팀원 예측 모듈 안내](sim/README.md) · [검증 기록](experiments/README.md) · [원본 플로우차트](docs/readme_assets/flowchart.png)

## Gazebo에서 조종하기

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8 환경에서 아래 명령을 실행합니다. Python 3의 gz.transport13, gz.msgs10, NumPy, Tkinter, Pillow(ImageTk)가 필요합니다.

```bash
cd ~/cobot3
./sim/run.sh
```

Gazebo 서버와 조종 창이 함께 열립니다. 조종 창을 클릭하고 **W/S**로 전진·후진, **A/D**로 좌우 회전하세요. 키를 놓거나 Space를 누르면 RC카가 멈춥니다. Esc로 종료하고 다시 실행하면 초기 배치로 돌아옵니다. 흰색 표시가 RC카 앞쪽입니다.

![조종 창](experiments/validation/control.png)

- 위쪽은 관찰자용 전체 지도입니다. 파란 점은 RC카, 빨간 점은 터틀봇, 초록 점은 고정 웹캠, 검은 네모는 위치가 바뀔 수 있는 `dummy` 장애물입니다. 주황 점선 원은 전방 카메라가 기억 중인 더미 회피 반경이고, 하늘색 선은 현재 주행 경로입니다. 아래에는 전방 영상과 고정 웹캠 영상이 나옵니다.
- 처음에는 조작 없이 두면 터틀봇이 아래 통로로 돌아서 접근하며, 경로 위의 검은 `dummy` 블록을 전방 카메라로 발견해 옆으로 피해 간 뒤 가시거리 안에서 중심 간 0.75m를 기준으로 정차합니다.
- 주행 중 위쪽 지도를 **마우스로 클릭**하거나 **M**을 누르면 `dummy` 블록을 다른 위치로 옮길 수 있고, **C**를 누르면 미로 밖으로 치울 수 있습니다. 정면 시야 안에서 치워진 더미는 약 0.9초 뒤 즉시 지워지고, 회피 중 시야 밖으로 나간 더미는 10초(TTL) 동안 유지된 뒤 자동 소멸합니다.
- 유실을 재현하려면 시작 후 RC카를 W로 약 1초 움직이고, W를 유지하면서 **L**을 누르세요. L은 영상 표시를 유지한 채 두 카메라의 관측만 차단합니다. 벽 뒤에 숨지 않고 **좌우로 빠르게 움직여 전방 화각(FOV) 가장자리 밖으로만 벗어난 경우에는 먼저 빠져나간 쪽으로 최대 45° 짧은 고속 회전(`QUICK_PAN`)을 수행해 즉시 재포착**을 시도하고, 정면 가림이거나 빠른 회전으로도 안 보이면 HOLD → PREDICTION(CV/CTRV) → **단일 탐색 웨이포인트 이동(`SEARCH MOVE`) 및 좌우(`±15°`) 왕복 스캔(`SEARCH SCAN`)** 순서로 전환합니다.
- 완전 유실 탐색 웨이포인트는 `python3 sim/pick_waypoint.py` 창에서 클릭·드래그로 지정하거나, 조종 창 위쪽 지도를 **마우스 우클릭+드래그**해 실시간으로 바꿀 수 있습니다(보라색 부채꼴로 표시).
- Gazebo 3D 창도 보려면 `./sim/run.sh --gui`로 실행하세요. 키 입력은 조종 창에서 받습니다. 실물 명령은 보내지 않습니다.

## 지도와 검증 범위

![팀 구역 스케치](docs/readme_assets/sketch.png)

[maze.py](sim/maze.py)에서 원본 픽셀을 임시로 80px/m로 환산해 실행마다 maze.sdf와 5cm 격자를 만듭니다. 노란 구역은 약 4.44 × 3.98m입니다. 검은 벽은 높이 30cm, 가정 두께 5cm입니다. 노란 선에는 충돌이 없으며 터틀봇 경로만 구역 안으로 제한합니다. 고정 렌즈는 약 86.5cm 높이에서 왼쪽 RC카 출발점을 봅니다. 실측 지도와 독립된 좌표계입니다.

[drive.py](sim/drive.py)는 RGB 영상의 파란 가상 차량을 `rc_car`로 탐지하고 Gazebo 깊이 영상과 카메라 자세로 관측 위치를 계산합니다. 전방 카메라는 촬영 시각의 로봇 자세를 사용합니다. 두 영상의 관측이 없으면 팀원의 LostPath에 None을 전달합니다. 정답 위치는 관찰자 지도와 CSV의 비교용 열에만 사용합니다. 예측기는 직진(CV)과 회전(CTRV)을 구분합니다.

녹색 박스의 `rc_car conf N/A`와 주황 박스의 `dummy conf N/A`는 시뮬레이션 색상 탐지 결과입니다. 신뢰도는 학습 모델의 출력이 아니므로 표시하지 않습니다. 거리는 각 카메라에서 해당 물체까지 측정한 깊이(m)입니다. 탐색은 임시 세 지점을 순회하고 회전하며 차체는 평면 속도 제어용 단순 모델입니다. 실물 패키지(`src/mini_project`)에는 로컬·전역 지도 모두에 더미 전용 레이어가 있습니다. 벽 비용 반경은 로컬 `0.40m`, 전역 `0.30m`이고 더미는 점군 바깥 `0.42m`입니다. 실물 기억 규칙과 수치는 시뮬레이션과 다릅니다. 교육장 주행 결과는 [검증 기록](experiments/README.md)에 있습니다.

실물에서는 교육장 first_map.yaml과 연결된 지도 이미지가 필요합니다. 웹캠과 전방 추적을 함께 켜는 옵션은 `follow:=true webcam:=true`입니다. 실물 패키지(`nav_follow_car`)에도 유실 시 팀원의 CV/CTRV 예상 경로 이동 후 지정 웨이포인트로 가서 좌우(`±75°`)로 천천히 회전 스캔하는 흐름이 연결되어 있으며, 지침에 따라 스케치 추정 좌표와 실물 SLAM 좌표를 분리해 실물 좌표는 교육장 SLAM 지도에서 직접 지정했습니다. 다시 지정하려면 `edit_waypoint:=true`로 실행합니다.

## 팀 플로우차트

```mermaid
flowchart TD
    START([시작])
    A{"터틀봇 캠에 RC카가<br/>보이는가?"}
    B{"웹캠에 RC카가<br/>보이는가?"}
    C{"RC카의 마지막<br/>이동 경로가 예상되는가?"}
    D{"RC카가 정지되어<br/>있는가?"}
    APPROACH["RC카 근처까지 접근한다."]
    TRACK["RC카를 추적한다."]
    TF["TF 좌표 변환을 통해<br/>RC카가 있는 곳으로 이동한다."]
    CTRV["CTRV 모델로 움직임을 예측해<br/>예상 경로로 이동한다."]
    SCAN["계산된 웨이포인트로 이동하여<br/>스캔을 진행한다."]
    STOP([정차])
    START --> A
    A -->|Yes| APPROACH
    A -->|No| B
    APPROACH --> D
    D -->|Yes| STOP
    D -->|No| TRACK
    TRACK --> A
    B -->|Yes| TF
    B -->|No| C
    TF --> A
    C -->|Yes| CTRV
    C -->|No| SCAN
    CTRV --> A
    SCAN --> A
    classDef start fill:#22C773,stroke:#22C773,color:#000
    classDef stop fill:#A5E582,stroke:#A5E582,color:#000
    classDef decision fill:#E89BF3,stroke:#E89BF3,color:#000
    classDef action fill:#A6EDC9,stroke:#A6EDC9,color:#000
    class START start
    class STOP stop
    class A,B,C,D decision
    class APPROACH,TRACK,TF,CTRV,SCAN action
    linkStyle default stroke:#153F32,stroke-width:1.5px
```
