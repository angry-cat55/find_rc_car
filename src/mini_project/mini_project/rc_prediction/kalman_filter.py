"""독립적인 x/y 축의 선형 위치·속도 Kalman Filter."""


class AxisFilter:
    def __init__(self, position, variance, max_speed):
        self.position = position
        self.velocity = 0.0
        self.p00, self.p01, self.p11 = variance, 0.0, max_speed ** 2

    def predict(self, dt, q):
        # F P Fᵀ + Q (백색 가속도 모델)
        self.position += self.velocity * dt
        self.p00 += 2 * dt * self.p01 + dt**2 * self.p11 + q * dt**4 / 4
        self.p01 += dt * self.p11 + q * dt**3 / 2
        self.p11 += q * dt**2

    def update(self, measurement, r):
        # 관측: 위치만 측정. 속도는 필터에서 추정.
        error = measurement - self.position
        s = self.p00 + r
        k0, k1 = self.p00 / s, self.p01 / s
        self.position += k0 * error
        self.velocity += k1 * error
        self.p11 = max(0.0, self.p11 - k1 * self.p01)
        self.p01 *= r / s
        self.p00 *= r / s
