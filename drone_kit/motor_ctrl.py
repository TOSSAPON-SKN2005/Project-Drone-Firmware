from machine import Pin, PWM
from .config import BOARD_MOTOR_PINS_RL_RR_FR_FL, PWM_FREQ, PWM_MAX_DUTY
from .pid import clamp

DEFAULT_MOTOR_PINS_FL_FR_RL_RR = [
    BOARD_MOTOR_PINS_RL_RR_FR_FL[3],
    BOARD_MOTOR_PINS_RL_RR_FR_FL[2],
    BOARD_MOTOR_PINS_RL_RR_FR_FL[0],
    BOARD_MOTOR_PINS_RL_RR_FR_FL[1],
]


class QuadMotors:
    def __init__(self, pins_fl_fr_rl_rr=DEFAULT_MOTOR_PINS_FL_FR_RL_RR, freq=PWM_FREQ, max_duty=PWM_MAX_DUTY):
        self.pins = list(pins_fl_fr_rl_rr)
        self.max_duty = int(max_duty)
        self._pwms = [PWM(Pin(p), freq=freq, duty=0) for p in self.pins]
        self.armed = False

    def arm(self):
        self.armed = True

    def disarm(self):
        self.armed = False
        self.stop()

    def stop(self):
        for pwm in self._pwms:
            pwm.duty(0)

    def set_outputs(self, vals_fl_fr_rl_rr):
        if not self.armed:
            self.stop()
            return
        for i in range(4):
            v = clamp(float(vals_fl_fr_rl_rr[i]), 0.0, 1.0)
            self._pwms[i].duty(int(v * self.max_duty))

    def deinit(self):
        self.stop()
        for pwm in self._pwms:
            pwm.deinit()