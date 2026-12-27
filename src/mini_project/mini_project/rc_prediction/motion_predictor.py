"""RC target motion from timestamped map positions; independent of Nav2.

위치 불확실성은 축별 선형 Kalman Filter, 속도·회전율은 CV/CTRV 최소제곱으로 추정한다(EKF 아님).
"""
import math
from collections import deque
from .ctrv import Forecast, position_at
from .kalman_filter import AxisFilter


def trajectory(xy, speed, heading, omega, horizon, step, grid=None):
    return tuple((t, *position_at(xy, speed, heading, omega, t))
                 for t in (min(i*step, horizon)
                           for i in range(math.ceil(horizon/step)+1)))


def fit(samples, omega, switch=None, old_omega=0.):
    """Least-squares constant-turn model: position = origin + velocity*g(t)."""
    end = samples[-1][0]
    ts = [s[0]-end for s in samples]
    zs = [complex(s[1], s[2]) for s in samples]
    ws = [1/s[3] for s in samples]
    W = sum(ws)
    def arc(t, w):
        return complex(math.sin(w*t),1-math.cos(w*t))/w if abs(w)>1e-6 else t
    gs = [arc(t,omega) if switch is None or t>=switch else
          arc(switch,omega)+complex(math.cos(omega*switch),math.sin(omega*switch))*arc(t-switch,old_omega)
          for t in ts]
    g = sum(w*a for w,a in zip(ws,gs))/W
    z = sum(w*a for w,a in zip(ws,zs))/W
    v = sum(w*(a-g).conjugate()*(b-z) for w,a,b in zip(ws,gs,zs))
    v /= max(1e-12, sum(w*abs(a-g)**2 for w,a in zip(ws,gs)))
    p = z-v*g
    error = sum(w*abs(b-p-v*a)**2 for w,a,b in zip(ws,gs,zs))
    return error, p, v, omega


def best_fit(samples, threshold):
    straight = fit(samples, 0.)
    if len(samples)<5:
        return straight
    # RC can turn substantially faster than TurtleBot. Search +/- 4 rad/s.
    curve = min((fit(samples, i*.5) for i in range(-8,9)), key=lambda f:f[0])
    for step in (.1, .02):
        center = curve[3]
        curve = min((fit(samples, max(-4., min(4., center+i*step)))
                     for i in range(-5,6)), key=lambda f:f[0])
    # Curvature must explain enough measured noise to justify one extra parameter.
    if abs(curve[3]) < threshold or straight[0]-curve[0] < 2*math.log(len(samples)):
        return straight
    return curve


class MotionPredictor:
    def __init__(self, cfg, *, q=1., r=.0004, step=.2, window=1.8, turn_threshold=.15):
        self.cfg, self.r, self.step, self.window = cfg, r, step, window
        self.q = q
        self.turn_threshold = turn_threshold
        if not all(math.isfinite(v) and v>0 for v in
                   (q,r,step,window,turn_threshold,cfg["max_target_speed_mps"],
                    cfg["history_max_age_sec"],cfg["prediction_horizon_sec"])):
            raise ValueError("invalid motion config")
        self.clear()

    def clear(self):
        self.last = None
        self.samples = deque(maxlen=80)
        self.count = 0
        self.axes = []
        self._fit = None

    def add(self, t, x, y, source, *, grid=None, variance=None):
        r = self.r if variance is None else variance
        if (source not in ("local","global") or t<0 or r<=0
                or not all(map(math.isfinite,(t,x,y,r)))):
            return False
        if self.last:
            old_t, ox, oy, old_source, old_r = self.last
            dt = t-old_t
            if dt<=0:
                return False
            if dt>self.cfg["history_max_age_sec"] or source!=old_source:
                self.clear()
            elif math.hypot(x-ox,y-oy)>self.cfg["max_target_speed_mps"]*dt+3*math.sqrt(r+old_r):
                return False
            elif dt>.45:
                self.clear()  # Never treat a long blind interval as measured motion.
        if not self.axes:
            self.axes = [AxisFilter(v, r, self.cfg["max_target_speed_mps"]) for v in (x,y)]
        else:
            for axis, value in zip(self.axes, (x,y)):
                axis.predict(dt, self.q)
                axis.update(value, r)
        self.last = (t,x,y,source,r)
        self.samples.append((t,x,y,r))
        self.count += 1
        self._fit = None
        return True

    def sigma(self, now):
        """마지막 관측 이후 커지는 위치 표준편차(m)."""
        dt = max(0., now-self.last[0])
        return max(math.sqrt(a.p00+2*dt*a.p01+dt**2*a.p11+self.q*dt**4/4) for a in self.axes)

    def estimate(self):
        if self._fit is not None:
            return self._fit
        t = self.last[0]
        recent = []
        for s in reversed(self.samples):
            if t-s[0]>self.window+1e-8:
                break
            if not recent or recent[-1][0]-s[0]>=.085:
                recent.append(s)
        recent.reverse()
        if len(recent)<2:
            recent=list(self.samples)[-2:]
        tail=[s for s in recent if t-s[0]<=.5+1e-8]
        if len(tail)>=5:
            stopped=fit(tail,0.)
            mean=sum(complex(s[1],s[2])/s[3] for s in tail)/sum(1/s[3] for s in tail)
            stationary=sum(abs(complex(s[1],s[2])-mean)**2/s[3] for s in tail)
            if abs(stopped[2])<.08 and stationary-stopped[0]<6 and stationary<3*len(tail):
                self._fit=stationary,mean,0j,0.
                return self._fit
        self._fit = best_fit(recent, self.turn_threshold)
        score = self._fit[0]
        if len(recent)>=10 and score>2.6*(len(recent)-2):
            # Continuous heading at the change point; estimate both turns.
            best = None
            for i in range(5,len(recent)-3):
                switch = recent[i][0]-t
                old = best_fit(recent[:i+1],self.turn_threshold)[3]
                for w in range(-8,9):
                    result = fit(recent,w*.5,switch,old)
                    if best is None or result[0]+1.5*result[3]**2<best[0][0]+1.5*best[0][3]**2:
                        best = result,switch,old
            if best:
                result,switch,old = best
                for step in (.2,.05):
                    w=result[3]
                    result=min((fit(recent,max(-4.,min(4.,w+j*step)),switch,old)
                                for j in range(-4,5)),
                               key=lambda f:f[0]+1.5*f[3]**2)
                if result[0]+1.5*result[3]**2+3*math.log(len(recent)) < score:
                    if abs(result[3])<.25:
                        result=fit(recent,0.,switch,old)
                    self._fit = result
                    score = result[0]
            # Speed changes/stops need a fresh local fit rather than a turn model.
            if score>2.8*len(recent):
                for length in (.8,.6,.4):
                    samples=[s for s in recent if t-s[0]<=length+1e-8]
                    if len(samples)<4:
                        break
                    self._fit=best_fit(samples,self.turn_threshold)
                    if self._fit[0]<=2.8*len(samples):
                        break
        return self._fit

    def forecast(self, now, *, grid=None):
        if self.last is None or not 0<=now-self.last[0]<=self.cfg["history_max_age_sec"]:
            return None
        if len(self.samples)<2:
            xy = self.last[1:3]
            path = ((0.,*xy),)
            return Forecast(xy,None,None,None,"LAST",0.,path,path,math.sqrt(self.last[4]))
        error,p,v,omega = self.estimate()
        xy = (p.real,p.imag)
        speed = min(abs(v),self.cfg["max_target_speed_mps"])
        heading = math.atan2(v.imag,v.real) if speed>.03 else None
        if heading is None:
            speed,omega = 0.,0.
        horizon = self.cfg["prediction_horizon_sec"]
        t = min(horizon, now-self.last[0]+.5)
        cv = trajectory(xy,speed,heading or 0.,0.,horizon,self.step)
        turn = trajectory(xy,speed,heading or 0.,omega,horizon,self.step)
        predicted = position_at(xy,speed,heading or 0.,omega,t)
        return Forecast(predicted,speed,heading,omega,"CTRV" if omega else "CV",
                        t,cv,turn,self.sigma(now))
