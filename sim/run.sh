#!/usr/bin/env bash
# 설치된 Jazzy 환경에서 Gazebo 서버와 조종 화면을 함께 실행한다.
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION="find_rc_car_$$"  # 다른 실습 창과 명령이 섞이지 않게 한다.
python3 maze.py  # 현재 치수로 월드를 다시 만든다.
options=(-s --headless-rendering)  # 기본값은 조종 창만 보여 준다.
if [[ ${1:-} == --gui ]]; then
    options=()  # 3D 월드 창도 함께 띄운다.
fi
gz sim -r "${options[@]}" maze.sdf &
server=$!
trap 'kill -TERM "$server" 2>/dev/null || true; wait "$server" || true' EXIT
python3 drive.py  # 조종 창을 닫으면 위에서 시작한 서버도 닫는다.
