# RC카 시야 유실 후 경로 예측 | 팀 통합 안내

**복사할 폴더는 rc_prediction/ 하나입니다.** Python 3.10 이상, 표준 라이브러리만 사용합니다. 팀 Python 패키지 안에 넣을 경우 하위 패키지도 설치 대상에 포함하고 상대 import를 사용하세요. example.py와 test_lost.py는 통합 예시와 테스트입니다.

## 연결 순서

1. **감지 담당**은 정상 추종 중부터 RC카 중심을 영상 촬영 시각의 TF로 map 좌표(m)로 변환해 전달합니다. 화면 오프셋이나 픽셀은 사용할 수 없습니다.
2. **관제 담당**은 대상별로 LostPath를 한 번 생성합니다. 같은 객체에 매 새 프레임을 시간순으로 넣습니다. 시야를 벗어난 뒤 처음 생성하면 움직임을 추정할 수 없습니다.
3. **주행 담당**은 PREDICTION에서만 남은 후보를 순서대로 받아 경로를 계획합니다. 재감지·오류·탐색 전환 시 이전 목표를 취소하고 종료를 확인한 뒤 제어권을 넘깁니다.

```python
from rc_prediction import LostPath, StaticGrid

# 초기화 시 한 번. 지도 변경 시 grid를 다시 만들고 predictor.reset() 호출
predictor = LostPath()
grid = StaticGrid(width, height, resolution, (origin_x, origin_y, origin_yaw),
                  data, clearance=0.22)

# 매 새 영상 처리 후 호출
out = predictor.frame(stamp_sec, rc_xy, (robot_x, robot_y, robot_yaw),
                      grid, healthy=sensors_ok, blocked=route_failed)
```

| 입력 | 전달 기준 |
|---|---|
| stamp_sec | 영상 획득 시각(초). ROS라면 sec + nanosec * 1e-9. 시간 역행·시뮬레이션 재시작 시 reset() |
| rc_xy | 검출 시 (x, y), 정상 영상에서 미검출일 때만 None. 유실 후 실제 차량 좌표 입력 금지 |
| robot | 동일한 지도 좌표계의 로봇 자세 (x, y, yaw). m, rad. 반시계 양수 |
| grid | OccupancyGrid의 폭·높이(셀), 해상도(m/셀), 원점과 행 우선 1차원 data. 미확인 -1 및 50 이상 차단. 0.22m는 원본 시연값으로 팀 로봇 크기에 맞게 조정 |
| healthy | 영상·시간·TF·위치 정보가 유효할 때만 True. 검출됐지만 깊이를 못 구한 경우 False |
| blocked | 현재 예측 경로로 진행 불가가 확정되면 True, 기본 False |

**영상 자체가 끊기면 호출도 끊깁니다.** 관제에서 별도 수신 시간 제한을 두고 목표 취소·정지 후 reset()을 호출하세요. 미수신을 미검출로 넣지 마세요. 대상 ID가 바뀔 때도 이력을 초기화합니다.

## 반환값과 제어권

| out.state | 관제 처리 |
|---|---|
| TRACKING | 정상 추종 담당으로 연결. 재감지라면 예측 목표 취소 후 복귀 |
| HOLD | 예측 이동 금지. 관측 확인 중, 짧은 미검출, 센서 이상, 이력 만료 등은 out.reason으로 구분 |
| PREDICTION | out.path의 (x, y, yaw) 후보를 순서대로 검사. 첫 후보까지는 로봇 현재 위치에서 별도 경로 계획 필요 |
| SEARCH | 정지 대상, 경로 소진·차단 등. 기존 예측 목표 취소 후 팀 탐색 담당에 인계 |

out.path는 **RC카 예상 궤적에서 뽑은 후보**입니다. yaw는 대상 진행 방향입니다. Nav2가 로봇의 도달 가능성, 동적 장애물과 추종 거리를 확인해야 합니다. 동일 목표를 프레임마다 재발행하지 마세요. 진행은 실제 로봇 위치를 기준으로 갱신합니다. 이 모듈은 cmd_vel이나 Nav2 액션을 발행하지 않습니다.

## 계산 기준과 적용 범위

- 최종본 tracker.py 기준으로 마지막 유효 관측 후 **0.6초 초과** 시 예측 시작. 직전 1.8초 자료를 중심으로 가중 최소제곱을 적용해 직진(CV)과 일정 속력·회전율(CTRV) 중 선택합니다. 짧거나 회전 근거가 약한 관측은 CV로 처리합니다. 축별 선형 Kalman Filter는 위치 불확실성 계산에 사용합니다.
- 마지막 관측을 0초로 두고 **3초까지 0.2초 간격**으로 생성합니다. 유실 판정부터 새로 3초를 더하지 않습니다. 8초는 관측 이력 만료 기준입니다. 정지 판정(속력 0.03m/s 이하)에서는 예측 주행을 생략합니다.
- out.forecast는 유실 경로 생성 당시의 결과입니다. model, speed_mps, heading_rad, turn_rad_s와 cv_path, ctrv_path를 제공합니다. 원시 궤적은 (상대 초, x, y)이며 지도 검사 전입니다. forecast.xy는 생성 시점 기준 최대 0.5초 앞의 추정점으로 전체 경로의 종점과 다를 수 있습니다.
- 원본 motion_predictor.py, kalman_filter.py, ctrv.py와 predicted_pursuit.py, static_grid.py에서 필요한 부분을 분리했습니다. lost.py는 tracker.py의 유실 처리를 팀용으로 감싼 새 코드입니다. 짧은 미검출과 재감지 확인 중에는 HOLD를 반환합니다. 최초 검출·재감지는 0.5초 내 연속 두 관측의 거리와 속도 조건을 검사합니다. 여러 후보를 지나쳤을 때 안전하게 연결 가능한 전방 후보로 진행하도록 보완했습니다.
- 정상 추종 제어, 카메라 검출, 확장 탐색 구현, Gazebo, 팀 지도 및 주행 코드는 포함하지 않습니다.

## 독립 실행

압축을 푼 디렉터리에서 아래 명령을 실행합니다.

```bash
python3 example.py
python3 -m unittest -v test_lost
```

예제는 가상 직진 관측을 넣어 PREDICTION CV와 첫 두 후보를 출력합니다. 테스트는 합성 좌표와 격자 지도 기준이며 실물·Gazebo·팀 Nav2 통합 주행은 검증 범위에 포함되지 않습니다.
