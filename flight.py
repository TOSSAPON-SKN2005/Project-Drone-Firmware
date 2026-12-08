import time
from .config import (
    PITCHRATE_P,
    PITCHRATE_I,
    PITCHRATE_D,
    PITCHRATE_I_LIM,
    YAWRATE_P,
    YAWRATE_I,
    YAWRATE_D,
    YAWRATE_I_LIM,
    RATES_D_LPF_ALPHA,
    MAX_RATE_RP,
    MAX_RATE_YAW,
    MOT_THR_MIN,
    PCB_SAFE_THRUST_MAX,
    PCB_DEFAULT_TAKEOFF_THRUST,
    PCB_DEFAULT_TAKEOFF_SEC,
)
from .pid import PID, clamp
from .control import MODE_STAB, mix_motors
from .imu import ImuSensor
from .motor_ctrl import QuadMotors


class FlightState:
    def __init__(self, pids, imu_ok=False):
        self.pids = pids
        self.armed = False
        self.mode = MODE_STAB
        self.web_rc_enabled = False
        self.last_update_ms = time.ticks_ms()
        self.thrust_target = 0.0
        self.control_roll = 0.0
        self.control_pitch = 0.0
        self.control_yaw = 0.0
        self.imu_ok = imu_ok


class DroneController:
    def __init__(self):
        self.motors = QuadMotors()
        self.imu = ImuSensor()
        self.imu.init()

        self.roll_rate_pid = PID(PITCHRATE_P, PITCHRATE_I, PITCHRATE_D, PITCHRATE_I_LIM, RATES_D_LPF_ALPHA)
        self.pitch_rate_pid = PID(PITCHRATE_P, PITCHRATE_I, PITCHRATE_D, PITCHRATE_I_LIM, RATES_D_LPF_ALPHA)
        self.yaw_rate_pid = PID(YAWRATE_P, YAWRATE_I, YAWRATE_D, YAWRATE_I_LIM, 1.0)

        self.state = FlightState(
            [self.roll_rate_pid, self.pitch_rate_pid, self.yaw_rate_pid],
            imu_ok=self.imu.ok,
        )
        self._prev_ms = time.ticks_ms()

    def step_stabilize(self, thrust):
        now_ms = time.ticks_ms()
        dt_sec = time.ticks_diff(now_ms, self._prev_ms) / 1000.0
        if dt_sec <= 0.0:
            dt_sec = 0.001
        self._prev_ms = now_ms
        now_sec = now_ms / 1000.0

        self.state.thrust_target = clamp(float(thrust), 0.0, PCB_SAFE_THRUST_MAX)
        gx, gy, gz = self.imu.read_gyro_rad()

        if self.state.armed and self.state.thrust_target >= MOT_THR_MIN:
            tx = self.roll_rate_pid.update(self.state.control_roll * MAX_RATE_RP - gx, now_sec)
            ty = self.pitch_rate_pid.update(self.state.control_pitch * MAX_RATE_RP - gy, now_sec)
            tz = self.yaw_rate_pid.update(-self.state.control_yaw * MAX_RATE_YAW - gz, now_sec)
        else:
            tx = ty = tz = 0.0

        vals = mix_motors(
            thrust=self.state.thrust_target,
            tx=tx,
            ty=ty,
            tz=tz,
            armed=self.state.armed,
            thr_min=MOT_THR_MIN,
        )
        self.motors.set_outputs(vals)

    def takeoff(self, target_thrust=PCB_DEFAULT_TAKEOFF_THRUST, duration_sec=PCB_DEFAULT_TAKEOFF_SEC, step_delay_ms=20):
        target = clamp(float(target_thrust), 0.0, PCB_SAFE_THRUST_MAX)
        self.state.armed = True
        self.motors.arm()
        cur = 0.0
        while cur < target:
            cur = min(target, cur + 0.02)
            self.step_stabilize(cur)
            time.sleep_ms(step_delay_ms)

        end_ms = time.ticks_add(time.ticks_ms(), int(duration_sec * 1000))
        while time.ticks_diff(end_ms, time.ticks_ms()) > 0:
            self.step_stabilize(target)
            time.sleep_ms(step_delay_ms)

    def takeoff_pcb(self, target_thrust=PCB_DEFAULT_TAKEOFF_THRUST, duration_sec=PCB_DEFAULT_TAKEOFF_SEC, step_delay_ms=20):
        """เรียกขึ้นบินตามค่าที่ฟิกไว้สำหรับเฟรม PCB (จำกัดเพดานความปลอดภัย)"""
        safe_target = clamp(float(target_thrust), 0.0, PCB_SAFE_THRUST_MAX)
        self.takeoff(target_thrust=safe_target, duration_sec=duration_sec, step_delay_ms=step_delay_ms)

    def land(self, step_delay_ms=30):
        cur = self.state.thrust_target
        while cur > 0.0:
            cur = max(0.0, cur - 0.02)
            self.step_stabilize(cur)
            time.sleep_ms(step_delay_ms)
        self.stop()

    def emergency_stop(self):
        """หยุดมอเตอร์ทันทีสำหรับกรณีฉุกเฉิน"""
        self.stop()

    def stop(self):
        self.state.armed = False
        self.state.thrust_target = 0.0
        for p in self.state.pids:
            p.reset()
        self.motors.disarm()

    def deinit(self):
        self.stop()
        self.motors.deinit()