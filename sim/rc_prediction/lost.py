"""tracker.py에서 유실 구간만 분리한 팀 연결용 인터페이스."""
from dataclasses import dataclass
import math
from .motion_predictor import MotionPredictor
from .predicted_pursuit import PredictedPursuit
from .ctrv import Forecast


@dataclass(frozen=True)
class Result:
    state: str
    path: tuple = ()  # (x, y, yaw) 후보, map 기준
    forecast: Forecast | None = None
    reason: str = ""


class LostPath:
    def __init__(self):
        self.motion = MotionPredictor(dict(enabled=True, max_target_speed_mps=1.,
            history_max_age_sec=8., prediction_horizon_sec=3.))
        self.reset()

    def reset(self):
        self.motion.clear()
        self.pending = self.pursuit = self.stamp = None

    def frame(self, t, xy, robot, grid, *, healthy, blocked=False):
        """새 영상 한 장당 한 번. t는 영상 시각(초), None은 정상 영상의 미검출."""
        if not healthy or not math.isfinite(t) or t < 0:
            self.reset()
            return Result('HOLD', reason='sensor_or_time')
        if self.stamp is not None and t <= self.stamp:
            return Result('HOLD', reason='out_of_order')
        self.stamp = t
        if xy is not None:
            if len(xy) != 2 or not all(map(math.isfinite, xy)):
                self.reset()
                return Result('HOLD', reason='invalid_position')
            if self.pursuit is not None or self.motion.last is None or t-self.motion.last[0] > .6:
                old, self.pending = self.pending, (t, tuple(xy))
                if not old or t-old[0] > .5 or math.dist(old[1], xy) > .2+t-old[0]:
                    return Result('HOLD', reason='confirm_detection')
                self.motion.clear()
                self.motion.add(old[0], *old[1], 'local')
                self.pursuit = None
            if not self.motion.add(t, *xy, 'local'):
                return Result('HOLD', reason='rejected_measurement')
            self.pending = None
            return Result('TRACKING')
        self.pending = None
        if not self.motion.last:
            return Result('HOLD', reason='no_history')
        age = t-self.motion.last[0]
        if age <= .6:
            return Result('HOLD', reason='short_gap')
        if age > 8.:
            self.reset()
            return Result('HOLD', reason='expired')
        if (grid is None or robot is None or len(robot) != 3
                or not all(map(math.isfinite, robot)) or not grid.safe(robot)):
            return Result('HOLD', reason='invalid_pose_or_grid')
        if self.pursuit is None:
            self.pursuit = PredictedPursuit(self.motion, t, robot, grid, local_negative=True)
        p = self.pursuit
        if blocked:
            p.fail('blocked')
        if p.check(t, robot, grid, local_negative=True) == 'PURSUIT':
            p.join_forward(robot, grid)
            p.reached(robot, grid, .12)
        if p.remaining:
            return Result('PREDICTION', p.remaining, p.forecast, p.reason)
        return Result('SEARCH' if p.state == 'FALLBACK' else 'HOLD', reason=p.reason)
