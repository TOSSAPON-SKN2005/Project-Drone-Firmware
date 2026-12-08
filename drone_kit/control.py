from .config import (
    STICK_MAX_DEG,
    RAW_MAX,
    STICK_DEADZONE,
    THROTTLE_DEADZONE,
    WEB_RC_THROTTLE_SCALE,
    MOT_THR_MIN,
    MOT_THR_MAX,
)
from .pid import clamp

MODE_RAW = 0
MODE_ACRO = 1
MODE_STAB = 2
MODE_ALTHOLD = 3
MODE_AUTO = 4


def apply_deadzone(norm, deadzone):
    if abs(norm) < deadzone:
        return 0.0
    sign = 1.0 if norm > 0.0 else -1.0
    return sign * (abs(norm) - deadzone) / (1.0 - deadzone)


def process_axis_deg(raw, deadzone=STICK_DEADZONE):
    raw_c = clamp(float(raw), -RAW_MAX, RAW_MAX)
    norm = apply_deadzone(raw_c / RAW_MAX, deadzone)
    return norm * STICK_MAX_DEG


def process_throttle_pct(raw, deadzone=THROTTLE_DEADZONE, scale=WEB_RC_THROTTLE_SCALE):
    raw_c = clamp(float(raw), -RAW_MAX, RAW_MAX)
    pct = (raw_c + RAW_MAX) / (2.0 * RAW_MAX) * 100.0
    if pct < deadzone * 100.0:
        pct = 0.0
    return clamp(pct * scale, 0.0, 100.0)


def axis_deg_to_control(deg, scale):
    return clamp(deg * scale / STICK_MAX_DEG, -1.0, 1.0)


def throttle_pct_to_thrust(pct, thr_min=MOT_THR_MIN, thr_max=MOT_THR_MAX):
    norm = clamp(pct / 100.0, 0.0, 1.0)
    if norm < 0.05:
        return 0.0
    return thr_min + (norm - 0.05) / 0.95 * (thr_max - thr_min)


def desaturate(fl, fr, rl, rr):
    avg = (fl + fr + rl + rr) * 0.25
    max_v = max(fl, fr, rl, rr)
    min_v = min(fl, fr, rl, rr)

    scale = 1.0
    if max_v > 1.0 and max_v > avg:
        scale = min(scale, (1.0 - avg) / (max_v - avg))
    if min_v < 0.0 and avg > min_v:
        scale = min(scale, avg / (avg - min_v))

    if scale < 1.0:
        fl = avg + (fl - avg) * scale
        fr = avg + (fr - avg) * scale
        rl = avg + (rl - avg) * scale
        rr = avg + (rr - avg) * scale

    return [
        clamp(fl, 0.0, 1.0),
        clamp(fr, 0.0, 1.0),
        clamp(rl, 0.0, 1.0),
        clamp(rr, 0.0, 1.0),
    ]


def mix_motors(thrust, tx, ty, tz, armed, thr_min=MOT_THR_MIN):
    if not armed:
        return [0.0, 0.0, 0.0, 0.0]
    if thrust < thr_min:
        return [thr_min, thr_min, thr_min, thr_min]

    fl = thrust + tx - ty + tz
    fr = thrust - tx - ty - tz
    rl = thrust + tx + ty - tz
    rr = thrust - tx + ty + tz
    return desaturate(fl, fr, rl, rr)