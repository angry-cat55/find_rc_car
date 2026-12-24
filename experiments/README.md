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
