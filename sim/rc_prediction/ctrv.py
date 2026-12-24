"""Bounded CTRV hypothesis. Estimate from map observations, not camera pixel coordinates."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Forecast:
    xy: tuple
    speed_mps: float | None
    heading_rad: float | None  # 마지막 관측 순간의 이동 방향
    turn_rad_s: float | None
    model: str
    horizon_sec: float
    cv_path: tuple = ()
    ctrv_path: tuple = ()
    position_sigma_m: float | None = None


def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def position_at(xy, speed, heading, omega, t):
    x, y = xy
    if abs(omega) < 1e-3:
        return x + speed*math.cos(heading)*t, y + speed*math.sin(heading)*t
    end = heading + omega*t
    return (x + speed/omega*(math.sin(end)-math.sin(heading)),
            y + speed/omega*(math.cos(heading)-math.cos(end)))


