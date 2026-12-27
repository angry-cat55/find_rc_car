"""유실 시 연속 추종 후보 생성. 제어권/실제 주행 명령은 담당하지 않는다."""
import math

from .ctrv import wrap


class PredictedPursuit:
    """유실 한 번당 한 객체. map 좌표와 관측 시각만 사용."""

    def __init__(self, history, now, robot, grid, *, local_negative):
        self.history = history
        self.forecast = None
        self.poses = ()
        self.index = 0
        self.state = "HOLD"
        self.reason = "invalid_context"
        self.started = now
        self.last_stamp = history.last[0] if history.last is not None else None
        if not self._valid(now, robot, grid, local_negative):
            return

        self.forecast = history.forecast(now, grid=grid)
        f = self.forecast
        if f is None:
            return
        self.state, self.reason = "FALLBACK", "no_motion"
        if f.heading_rad is None or f.speed_mps is None or f.speed_mps <= .03:
            return

        path = f.ctrv_path if f.model == "CTRV" else f.cv_path
        omega = (f.turn_rad_s or 0.) if f.model == "CTRV" else 0.
        poses = []
        for t, x, y in path:
            p = (x, y, wrap(f.heading_rad + omega*t))
            if not grid.safe(p):
                break
            if poses and not grid.line_free(poses[-1], p, clearance=True):
                break
            poses.append(p)
        if len(poses) < 2 or (not grid.line_free(robot, poses[0], clearance=True)
                              and not math.isfinite(grid.path_distance(robot, poses[0]))):
            self.reason = "blocked_or_short_path"
            return
        self.poses = tuple(poses)
        self.state, self.reason = "PURSUIT", "following_prediction"

    @property
    def remaining(self):
        """연속 후보 (map x m, y m, yaw rad). 승인된 Nav2 목표가 아님."""
        return self.poses[self.index:] if self.state == "PURSUIT" else ()

    def _valid(self, now, robot, grid, negative):
        last = self.history.last
        return (self.history.cfg["enabled"] and negative is True
                and last is not None and last[0] == self.last_stamp and math.isfinite(now)
                and 0 <= now-last[0] <= self.history.cfg["history_max_age_sec"]
                and grid is not None and robot is not None and len(robot) == 3
                and all(math.isfinite(v) for v in robot) and grid.safe(robot))

    def check(self, now, robot, grid, *, local_negative):
        """매 주기 호출. 미검출 신선도 상실 또는 유실 이력 만료 시 HOLD."""
        if self.state == "HOLD":
            return self.state
        if now < self.started or not self._valid(now, robot, grid, local_negative):
            self.cancel("stale_or_invalid")
        elif self.state == "PURSUIT":
            points = self.remaining
            if (any(not grid.safe(p) for p in points)
                    or any(not grid.line_free(a, b, clearance=True)
                           for a, b in zip(points, points[1:]))):
                self.fail("blocked_path")
        return self.state

    def join_forward(self, robot, grid):
        """이미 지나친 시작점만 생략. 앞쪽 연결은 지도상 안전해야 한다."""
        if not self.remaining or not grid.safe(robot):
            return
        # 여러 점을 한 번에 지난 경우에도 전방에서 안전하게 합류할 첫 점을 찾는다.
        for j, (a, b) in enumerate(zip(self.remaining, self.remaining[1:]), 1):

            dx, dy = b[0]-a[0], b[1]-a[1]
            passed = (robot[0]-a[0])*dx + (robot[1]-a[1])*dy >= 0
            forward = ((b[0]-robot[0])*math.cos(robot[2])
                       + (b[1]-robot[1])*math.sin(robot[2])) >= 0
            if not passed:
                break
            if forward:
                if grid.line_free(robot, b, clearance=True):
                    self.index += j
                break

    def reached(self, robot, grid, tolerance=.03):
        """현재 후보에 실제 도달한 때만 진행. 중간 스캔/대기 없음."""
        if not self.remaining or grid is None or robot is None or not grid.safe(robot):
            return False
        p = self.remaining[0]
        if (math.dist(robot[:2], p[:2]) > tolerance
                or not grid.line_free(robot, p, clearance=True)):
            return False
        self.index += 1
        if self.index == len(self.poses):
            self.fail("path_completed")
        return True

    def fail(self, reason="navigation_failed"):
        if self.state == "PURSUIT":
            self.state, self.reason = "FALLBACK", reason

    def cancel(self, reason="reacquired_or_stop"):
        self.state, self.reason = "HOLD", reason

