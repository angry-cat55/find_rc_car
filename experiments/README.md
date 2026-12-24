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
