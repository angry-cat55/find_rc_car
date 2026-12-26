"""스케치의 픽셀 좌표로 Gazebo 월드와 유실 예측용 격자를 함께 만든다."""
from math import atan2, hypot, pi
from pathlib import Path
from rc_prediction import StaticGrid

SCALE = .0125  # 그림 80픽셀을 임시로 1m로 잡았다.
HEIGHT = .30  # 판지 벽 높이(m)
THICK = .05  # 판지 벽 두께(m)


def point(u, v):
    return (u - 390) * SCALE, (562 - v) * SCALE  # 그림 아래쪽을 지도 원점으로 잡는다.


RC = point(498, 294)
BOT = point(671, 294)
CAM = point(422, 459)
DUMMY = point(542, 382)  # 터틀봇 초기 접근 경로 위에 놓인 검은색 더미 블록의 시작 위치다.
# M 키를 누를 때마다 순환하며 시험할 더미 위치 후보들(마지막은 화면 밖 치우기 위치)이다.
DUMMY_SPOTS = [point(542, 382), point(505, 345), point(618, 430), (-3.0, -3.0)]
BORDER = [(397, 236), (752, 236), (752, 554), (397, 554), (397, 236)]
LINES = [
    [(67, 52), (390, 52), (390, 229), (1090, 229), (1090, 562), (67, 562), (67, 52)],
    [(582, 229), (582, 408)],  # 두 차 사이의 칸막이
    [(390, 562), (390, 428), (453, 428), (453, 489), (390, 489)],  # 웹캠 거치대
    [(862, 562), (862, 428)],
]


def segments(line, thickness):
    for a, b in zip(line, line[1:]):  # 연속된 두 꼭짓점을 벽 한 조각으로 바꾼다.
        x, y = point(*a)
        u, v = point(*b)
        yield (x+u)/2, (y+v)/2, abs(x-u)+thickness, abs(y-v)+thickness


WALLS = [wall for line in LINES for wall in segments(line, THICK)]


def grid_map():
    # 팀 구역 밖은 로봇의 경로 계획에서만 제외한다. RC카는 노란 선을 넘을 수 있다.
    ox, oy = point(397, 554)
    res = .05
    width, height = int(355*SCALE/res), int(318*SCALE/res)
    data = []
    for row in range(height):
        for col in range(width):
            x, y = ox+(col+.5)*res, oy+(row+.5)*res
            hit = any(abs(x-u)*2 <= w+res and abs(y-v)*2 <= h+res
                      for u, v, w, h in WALLS)  # 벽이 조금이라도 걸친 칸을 막는다.
            data.append(100 if hit else 0)
    # 기존 안전 여유(0.22m)를 요청에 맞춰 약 0.75배(0.17m)로 줄여 좁은 통로와 더미 옆 우회를 원활하게 한다.
    return StaticGrid(width, height, res, (ox, oy, 0.), data, clearance=.17)


def box(name, xyz, size, color, solid=False):
    # 기본은 표시용이며 실제 벽과 차체에만 충돌 모양을 넣는다.
    geom = f'<pose>{" ".join(map(str, xyz))} 0 0 0</pose><geometry><box><size>{" ".join(map(str, size))}</size></box></geometry>'
    collision = f'<collision name="{name}_collision">{geom}</collision>' if solid else ''
    return f'{collision}<visual name="{name}">{geom}<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>'


def camera(name, pose, fov):
    # 렌즈는 로컬 +X 방향을 바라보고 양의 pitch만큼 아래로 기울어진다.
    return f"""<sensor name="{name}" type="rgbd_camera"><pose>{pose}</pose>
    <topic>/{name}</topic><always_on>true</always_on><update_rate>15</update_rate>
    <camera><horizontal_fov>{fov}</horizontal_fov><image><width>400</width><height>300</height>
    <format>R8G8B8</format></image><clip><near>0.03</near><far>15</far></clip></camera></sensor>"""


def vehicle(name, pos, robot=False):
    # 두 차의 평면 이동은 Gazebo의 속도 제어 플러그인이 맡는다.
    x, y = pos
    body = box('body', (0, 0, 0), (.32, .32, .18) if robot else (.24, .15, .10),
               '.85 .07 .04' if robot else '.02 .16 1', True)
    body += box('nose', (.11 if robot else .08, 0, .10 if robot else .056),
                (.05, .12, .012), '1 1 1')
    if robot:
        body += camera('front', '.165 0 .105 0 .22 0', 1.40)
    else:
        for i, dx in enumerate((-.075, .075)):
            for j, dy in enumerate((-.083, .083)):
                # 검은색 dummy 블록과 색상이 섞이지 않도록 타이어는 짙은 회색 고무 색으로 둔다.
                body += box(f'tire{i}{j}', (dx, dy, -.018), (.07, .025, .065), '.20 .20 .22')
    return f"""<model name="{name}"><pose>{x} {y} {.095 if robot else .055} 0 0 {-pi/2}</pose>
    <link name="base">{body}</link><plugin filename="gz-sim-velocity-control-system"
    name="gz::sim::systems::VelocityControl"/></model>"""


def dummy_block(pos):
    # 주행 중 마우스 클릭이나 키보드로 위치를 옮길 수 있는 검은색 dummy 장애물 블록이다.
    x, y = pos  # 시작 평면 위치(m)
    body = box('dummy_body', (0, 0, 0), (.18, .18, .14), '.04 .04 .05', True)  # RC카와 비슷한 크기의 검은 블록
    return f"""<model name="dummy"><pose>{x} {y} .07 0 0 0</pose>
    <link name="base">{body}</link><plugin filename="gz-sim-velocity-control-system"
    name="gz::sim::systems::VelocityControl"/></model>"""


def world():
    # 평면 주행용으로 중력을 끄고 차체 높이를 고정한다.
    scene = box('floor', (2.4, 3, -.02), (15, 8, .04), '.42 .44 .46')
    for i, (x, y, w, h) in enumerate(WALLS):
        scene += box(f'wall{i}', (x, y, HEIGHT/2), (w, h, HEIGHT), '.63 .43 .23', True)
    for i, (x, y, w, h) in enumerate(segments(BORDER, .026)):
        scene += box(f'zone{i}', (x, y, .002), (w, h, .004), '1 .78 .02')
    x, y = CAM
    dx, dy = RC[0]-x, RC[1]-y
    # 고정 웹캠 기둥도 검은 dummy 블록과 구분되도록 금속 회색으로 표시한다.
    scene += box('stand', (x, y, .41), (.04, .04, .82), '.26 .28 .30')
    scene += box('webcam', (x, y, .82), (.12, .09, .06), '.02 .85 .21')
    scene += camera('fixed', f'{x+.04} {y+.09} .865 0 {atan2(.865, hypot(dx-.04,dy-.09))} {atan2(dy,dx)}', .85)
    return f"""<sdf version="1.9"><world name="maze"><gravity>0 0 0</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.8 0.8 0.8 1</ambient></scene>
    <light name="sun" type="directional"><direction>0.3 0.4 -1</direction><diffuse>.6 .6 .6 1</diffuse></light>
    <model name="maze_walls"><static>true</static><link name="walls">{scene}</link></model>
    {vehicle('rc', RC)}{vehicle('turtlebot', BOT, True)}{dummy_block(DUMMY)}
    </world></sdf>"""


if __name__ == '__main__':
    Path(__file__).with_name('maze.sdf').write_text(world())  # 실행 전에 최신 그림을 반영한다.
