#!/usr/bin/env python3
"""완전 유실 시 이동할 단일 웨이포인트와 좌우 회전 스캔 범위를 마우스로 지정해 저장한다."""

import math  # 각도와 부채꼴 좌표를 계산한다.
from pathlib import Path  # 설정 파일 저장 경로를 다룬다.
import tkinter as tk  # 지도 클릭·드래그 화면을 띄운다.
import yaml  # 선택한 웨이포인트를 YAML 파일로 읽고 저장한다.

from maze import BORDER, BOT, CAM, LINES, RC, grid_map, point  # 가제보 미로 구조와 초기 위치

CONFIG_PATH = Path(__file__).with_name('search_waypoint.yaml')  # 시뮬레이션 전용 웨이포인트 설정 파일
CAMERA_HALF_FOV_DEG = 40.0  # 전방 카메라 수평 화각(약 80도)의 절반 각도(시야 범위 표시용)


def default_waypoint(grid):
    """저장된 설정이 없을 때 칸막이 양쪽이 보이는 아래쪽 벽 앞 안전 위치를 기본값으로 돌려준다."""
    raw = (2.40, 0.35)  # 아래쪽 벽을 등지고 위쪽 두 방을 올려다보는 후보 위치
    safe_xy = nearest_safe_xy(grid, *raw)  # 벽 안전 반경 밖의 가장 가까운 칸으로 보정
    return {
        'x': round(safe_xy[0], 3),  # 지도 가로 좌표(m)
        'y': round(safe_xy[1], 3),  # 지도 세로 좌표(m)
        'yaw_deg': 90.0,  # 벽을 등지고 위쪽(+Y)을 바라보는 기준 방향(도)
        'sweep_deg': 50.0,  # 기준 방향에서 좌우로 회전할 반각(±50도 왕복)
    }


def load_waypoint(grid=None):
    """저장된 search_waypoint.yaml을 읽고, 없으면 기본 웨이포인트를 돌려준다."""
    grid = grid or grid_map()  # 안전 위치 확인용 미로 격자
    fallback = default_waypoint(grid)  # 파일이 없을 때 쓸 기본값
    if not CONFIG_PATH.is_file():  # 아직 저장한 파일이 없으면
        return fallback  # 기본값을 그대로 돌려준다.
    loaded = yaml.safe_load(CONFIG_PATH.read_text(encoding='utf-8')) or {}  # YAML 파일 읽기
    sx, sy = nearest_safe_xy(grid, float(loaded.get('x', fallback['x'])), float(loaded.get('y', fallback['y'])))
    return {
        'x': round(sx, 3),  # 안전 영역으로 보정된 가로 좌표(m)
        'y': round(sy, 3),  # 안전 영역으로 보정된 세로 좌표(m)
        'yaw_deg': round(float(loaded.get('yaw_deg', fallback['yaw_deg'])), 1),  # 기준 방향(도)
        'sweep_deg': max(10.0, min(175.0, round(float(loaded.get('sweep_deg', fallback['sweep_deg'])), 1))),  # 좌우 회전 각도
    }


def nearest_safe_xy(grid, x, y):
    """벽에 너무 바짝 찍어도 로봇 차체가 부딪히지 않는 가장 가까운 안전 좌표를 찾아 준다."""
    if grid.safe((x, y)):  # 이미 안전 여유 밖의 빈 바닥이면
        return (float(x), float(y))  # 클릭한 좌표를 그대로 사용한다.
    candidates = (
        grid.center((col, row))
        for col in range(grid.width)
        for row in range(grid.height)
        if grid.safe_cell((col, row))
    )  # 로봇이 설 수 있는 모든 안전 격자 중심점들
    return min(candidates, key=lambda p: math.hypot(p[0] - x, p[1] - y))  # 클릭 지점과 가장 가까운 안전 위치 반환


def main():
    """미로 지도를 화면에 띄우고 마우스 클릭·드래그로 웨이포인트와 스캔 범위를 저장한다."""
    grid = grid_map()  # 벽 충돌 여유가 반영된 시뮬레이션 격자
    state = load_waypoint(grid)  # 기존 저장값 또는 기본값 불러오기
    drag_origin = {'active': False}  # 마우스 드래그 중인지 기억하는 상태

    win = tk.Tk()  # 새 창 생성
    win.title('완전 유실 탐색 웨이포인트 지정 (클릭: 위치 / 드래그: 바라볼 방향)')  # 창 제목
    win.configure(bg='#142132')  # 조종 창과 통일된 어두운 남색 배경
    win.attributes('-topmost', True)  # 처음 열릴 때 다른 창 뒤에 가려지지 않게 앞으로 띄운다.
    win.after(500, lambda: win.attributes('-topmost', False))  # 0.5초 뒤 일반 창 상태로 돌려준다.

    info_label = tk.Label(
        win,
        text='마우스 왼쪽 클릭: 웨이포인트 위치 지정  |  클릭한 채 드래그: 벽을 등지고 바라볼 기준 방향 지정',
        fg='#8cdfff', bg='#142132', font=('DejaVu Sans', 11, 'bold'), pady=8,
    )  # 상단 조작 안내 문구
    info_label.pack()

    canvas = tk.Canvas(win, width=860, height=470, bg='#142132', highlightthickness=0)  # 지도 캔버스
    canvas.pack()

    def screen(x, y, *_):
        """지도 좌표(m)를 화면 픽셀 좌표로 변환한다."""
        return 430 + (x - 2.3) * 62.0, 430 - y * 62.0

    def world_from_screen(px, py):
        """화면 클릭 픽셀을 지도 좌표(m)로 변환한다."""
        return (px - 430) / 62.0 + 2.3, (430 - py) / 62.0

    # 로봇이 설 수 있는 안전 바닥 칸을 은은하게 표시해 벽과의 안전 거리를 눈으로 보게 한다.
    for row in range(grid.height):
        for col in range(grid.width):
            if grid.safe_cell((col, row)):
                cx, cy = grid.center((col, row))
                px, py = screen(cx, cy)
                half = grid.resolution * 62.0 * 0.5
                canvas.create_rectangle(px - half, py - half, px + half, py + half, fill='#1b2e45', outline='')

    # 미로 벽(흰색)과 우리 팀 구역 가상 경계(노란색)를 그린다.
    for line in LINES + [BORDER]:
        pts = [coord for vertex in line for coord in screen(*point(*vertex))]
        canvas.create_line(*pts, fill='#ffd356' if line is BORDER else '#e6ebf1', width=3 if line is not BORDER else 2)

    # 참고용 초기 위치(고정 웹캠=초록, 터틀봇 출발=빨강, RC카 출발=파랑)를 표시한다.
    for pos, color, name in [(CAM, '#50d391', '웹캠'), (BOT, '#ff665c', '터틀봇 시작'), (RC, '#299eff', 'RC카 시작')]:
        px, py = screen(*pos)
        canvas.create_oval(px - 6, py - 6, px + 6, py + 6, fill=color, outline='white', width=1)
        canvas.create_text(px, py - 14, text=name, fill=color, font=('DejaVu Sans', 9))

    # 하단 슬라이더 및 저장 버튼 영역 구성
    controls = tk.Frame(win, bg='#142132', pady=8)
    controls.pack(fill='x', padx=20)

    yaw_var = tk.DoubleVar(value=state['yaw_deg'])  # 기준 시선 각도 변수
    sweep_var = tk.DoubleVar(value=state['sweep_deg'])  # 좌우 회전 반각 변수
    status_var = tk.StringVar()  # 현재 선택된 수치 요약 문자열

    def redraw(*_):
        """선택된 웨이포인트, 좌우 몸체 회전 범위, 카메라 시야 부채꼴을 다시 그린다."""
        state['yaw_deg'] = round(float(yaw_var.get()), 1)  # 슬라이더 각도 반영
        state['sweep_deg'] = round(float(sweep_var.get()), 1)  # 슬라이더 스캔 폭 반영
        canvas.delete('wp')  # 이전 부채꼴과 화살표 지우기

        wx, wy = state['x'], state['y']  # 현재 선택된 지도 위치
        px, py = screen(wx, wy)  # 캔버스 중심 픽셀
        yaw = state['yaw_deg']  # 기준 시선 방향(도)
        sweep = state['sweep_deg']  # 좌우 회전 반각(도)

        # 1. 카메라 화각까지 합쳐 실제로 눈으로 커버되는 전체 시야 부채꼴(연한 청록색)
        cam_r = 1.85 * 62.0  # 카메라 유효 시야 반경 표시 길이
        total_half = min(180.0, sweep + CAMERA_HALF_FOV_DEG)  # 몸체 회전 + 카메라 반화각
        canvas.create_arc(
            px - cam_r, py - cam_r, px + cam_r, py + cam_r,
            start=yaw - total_half, extent=total_half * 2.0,
            fill='#1e4d5c', outline='#5edaca', dash=(4, 3), width=1, tags='wp',
        )

        # 2. 터틀봇 몸체(코)가 실제로 좌우 왕복 회전하는 각도 범위 부채꼴(주황색)
        nose_r = 0.85 * 62.0  # 몸체 회전 범위 표시 길이
        canvas.create_arc(
            px - nose_r, py - nose_r, px + nose_r, py + nose_r,
            start=yaw - sweep, extent=sweep * 2.0,
            outline='#ffb347', width=2, tags='wp',
        )

        # 3. 기준 정면 방향 화살표와 웨이포인트 중심점 표시
        rad = math.radians(yaw)
        ax, ay = px + 46 * math.cos(rad), py - 46 * math.sin(rad)
        canvas.create_line(px, py, ax, ay, fill='#ffda79', width=3, arrow=tk.LAST, tags='wp')
        canvas.create_oval(px - 7, py - 7, px + 7, py + 7, fill='#ff9f43', outline='white', width=2, tags='wp')

        status_var.set(
            f"선택 위치: ({wx:.2f}m, {wy:.2f}m)   |   기준 방향: {yaw:.1f}°   |   "
            f"좌우 회전: ±{sweep:.0f}° (총 {sweep*2:.0f}° 회전, 카메라 포함 약 {total_half*2:.0f}° 시야 커버)"
        )

    def on_press(event):
        """마우스를 누르면 가장 가까운 벽 안전 바닥으로 웨이포인트 위치를 옮긴다."""
        wx, wy = world_from_screen(event.x, event.y)
        sx, sy = nearest_safe_xy(grid, wx, wy)  # 벽 충돌 없는 안전 좌표로 자동 보정
        state['x'], state['y'] = round(sx, 3), round(sy, 3)
        drag_origin['active'] = True
        redraw()

    def on_drag(event):
        """클릭한 채 드래그하면 웨이포인트에서 마우스 쪽을 바라보도록 기준 방향을 돌린다."""
        if not drag_origin['active']:
            return
        px, py = screen(state['x'], state['y'])
        if math.hypot(event.x - px, event.y - py) >= 10:  # 너무 짧은 흔들림은 무시한다.
            deg = math.degrees(math.atan2(py - event.y, event.x - px))  # 화면 위쪽이 +Y 방향이다.
            yaw_var.set(round(deg, 1))
            redraw()

    def save_and_close(*_):
        """현재 선택한 위치와 좌우 스캔 범위를 YAML로 저장하고 창을 닫는다."""
        redraw()
        CONFIG_PATH.write_text(
            yaml.safe_dump(state, sort_keys=False, allow_unicode=True),
            encoding='utf-8',
        )
        print(f'SAVED_WAYPOINT: {CONFIG_PATH} -> {state}', flush=True)
        win.destroy()

    canvas.bind('<ButtonPress-1>', on_press)
    canvas.bind('<B1-Motion>', on_drag)
    canvas.bind('<ButtonRelease-1>', lambda _e: drag_origin.update({'active': False}))

    tk.Scale(
        controls, from_=-180, to=180, resolution=1, orient='horizontal', length=250,
        label='기준 시선 각도 (°)', variable=yaw_var, command=redraw,
        bg='#142132', fg='white', highlightthickness=0, troughcolor='#243b55',
    ).pack(side='left', padx=8)

    tk.Scale(
        controls, from_=15, to=150, resolution=5, orient='horizontal', length=250,
        label='좌우 회전 반각 (±°)', variable=sweep_var, command=redraw,
        bg='#142132', fg='white', highlightthickness=0, troughcolor='#243b55',
    ).pack(side='left', padx=8)

    tk.Button(
        controls, text='저장하고 적용 (Enter)', command=save_and_close,
        bg='#22c773', fg='black', font=('DejaVu Sans', 11, 'bold'), padx=16, pady=8,
    ).pack(side='right', padx=10)

    tk.Label(win, textvariable=status_var, fg='#68efd6', bg='#142132', font=('DejaVu Sans', 10), pady=4).pack()

    win.bind('<Return>', save_and_close)
    win.bind('<Escape>', lambda _e: win.destroy())
    redraw()
    win.mainloop()


if __name__ == '__main__':
    main()
