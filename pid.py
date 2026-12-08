def clamp(val, low, high):
    return low if val < low else (high if val > high else val)


class PID:
    def __init__(self, p, i, d, windup=0.0, d_alpha=1.0, dt_max=0.1):
        self.p = float(p)
        self.i = float(i)
        self.d = float(d)
        self.windup = float(windup)
        self.d_alpha = float(d_alpha)
        self.dt_max = float(dt_max)

        self.integral = 0.0
        self.derivative = 0.0
        self._lpf_d = None
        self._prev_err = None
        self._prev_t = None

    def update(self, error, now_sec):
        if self._prev_t is None or self._prev_err is None:
            self._prev_t = now_sec
            self._prev_err = error
            return self.p * error

        dt = now_sec - self._prev_t
        if 0.0 < dt < self.dt_max:
            self.integral += error * dt
            raw_d = (error - self._prev_err) / dt
            if self.d_alpha >= 1.0:
                self.derivative = raw_d
            else:
                if self._lpf_d is None:
                    self._lpf_d = raw_d
                else:
                    self._lpf_d = self.d_alpha * raw_d + (1.0 - self.d_alpha) * self._lpf_d
                self.derivative = self._lpf_d
        else:
            self.integral = 0.0
            self.derivative = 0.0

        self._prev_err = error
        self._prev_t = now_sec

        i_val = self.i * self.integral
        if self.windup > 0.0:
            i_val = clamp(i_val, -self.windup, self.windup)
        return self.p * error + i_val + self.d * self.derivative

    def reset(self):
        self.integral = 0.0
        self.derivative = 0.0
        self._lpf_d = None
        self._prev_err = None
        self._prev_t = None