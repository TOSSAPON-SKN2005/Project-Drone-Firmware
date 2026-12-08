import time
from .config import WEB_RC_LOSS_TIMEOUT_MS, DESCEND_TIME_SEC, ALTHOLD_HOVER_THRUST
from .control import MODE_AUTO


def descend_step(state, dt_sec):
    if state.mode != MODE_AUTO:
        if state.thrust_target > ALTHOLD_HOVER_THRUST:
            state.thrust_target = ALTHOLD_HOVER_THRUST
        state.mode = MODE_AUTO
        for pid_obj in state.pids:
            pid_obj.reset()

    state.thrust_target -= dt_sec / DESCEND_TIME_SEC
    if state.thrust_target <= 0.0:
        state.thrust_target = 0.0
        state.armed = False


def check_web_rc_failsafe(state, now_ms, dt_sec):
    if not state.armed or not state.web_rc_enabled:
        return False
    if time.ticks_diff(now_ms, state.last_update_ms) > WEB_RC_LOSS_TIMEOUT_MS:
        descend_step(state, dt_sec)
        if not state.armed:
            state.web_rc_enabled = False
        return True
    return False