from rc_prediction import LostPath, StaticGrid

# 예제용 빈 지도. 실제 연결 시 팀 지도와 로봇 자세를 사용한다.
grid = StaticGrid(100, 100, .05, (-2., -2., 0.), [0]*10000, clearance=.22)
robot = (-.5, 0., 0.)
tracker = LostPath()
for i in range(11):
    result = tracker.frame(i/10, (.3*i/10, 0.), robot, grid, healthy=True)

# 마지막 관측 시각 1.0초, 이후 0.7초간 정상 영상에서 미검출
for i in range(11, 18):
    result = tracker.frame(i/10, None, robot, grid, healthy=True)
print(result.state, result.forecast.model, result.path[:2])
assert result.state == 'PREDICTION'
# 실제 통합에서는 기존 주행 담당이 이전 목표를 취소하고 후보를 검사한 후 주행한다.
