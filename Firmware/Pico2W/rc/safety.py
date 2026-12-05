# -*- coding: utf-8 -*-
"""Safety layer: state machine, watchdog, E-stop, clamping, rate limit.

All motor access MUST go through this module.
"""
import time
from rc.config import *

try:
    from machine import Pin
except Exception:
    Pin = None

# optional IMU for heading hold
_imu = None
try:
    from rc import imu as _imu
except Exception:
    try:
        import imu as _imu
    except Exception:
        _imu = None

_state = STATE_BOOT
_last_cmd_ms = 0
_cmd_stopped = False
_last_motor_ms = 0
_estop = False
_fault_count = 0
_fault_until = 0

# registered motor backend (set by motor_backend module)
_backend = None
_prev_user_om = 0.0
_driving = False


def register_backend(b):
    global _backend
    _backend = b


def state():
    return _state


def set_state(s):
    global _state
    _state = s


def is_estop():
    return _estop


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def clamp_cmd(vx, vy, om, spd):
    vx = clamp(float(vx), -1.0, 1.0)
    vy = clamp(float(vy), -1.0, 1.0)
    om = clamp(float(om), -1.0, 1.0)
    spd = clamp(float(spd), 0.0, 1.0)
    # reject nan/inf
    import math
    for x in (vx, vy, om, spd):
        if x != x:  # nan
            return 0.0, 0.0, 0.0, 0.0
    return vx, vy, om, spd


def estop_trigger():
    global _estop, _state, _cmd_stopped
    _estop = True
    _state = STATE_ESTOP
    _cmd_stopped = True
    _safe_stop()


def estop_reset():
    global _estop, _state, _cmd_stopped, _fault_count
    _estop = False
    _cmd_stopped = False
    _fault_count = 0
    if _state == STATE_ESTOP:
        _state = STATE_IDLE


def reset_heading():
    if _imu is not None and _imu.available():
        _imu.init_target()
        print("safety: heading reference reset to", _imu.target())


def face_initial():
    if _imu is not None and _imu.available():
        _imu.face_initial()
        print("safety: facing initial heading", _imu.target())


def _safe_stop():
    try:
        if _backend is not None:
            _backend.stop()
    except Exception as e:
        print("safety: stop failed:", e)


def stop():
    _safe_stop()


def note_command():
    """Called when a valid command is received."""
    global _last_cmd_ms, _cmd_stopped
    _last_cmd_ms = time.ticks_ms()
    _cmd_stopped = False


def watchdog_tick():
    """Call from main loop. Returns True if watchdog fired."""
    global _cmd_stopped, _state
    now = time.ticks_ms()
    if _state in (STATE_ESTOP, STATE_FAULT):
        return False
    if _last_cmd_ms == 0:
        # never received a command: stay idle, motors stopped
        if _state != STATE_IDLE:
            _state = STATE_IDLE
            _safe_stop()
        return False
    if (not _cmd_stopped) and time.ticks_diff(now, _last_cmd_ms) > WATCHDOG_MS:
        _cmd_stopped = True
        _state = STATE_IDLE
        _safe_stop()
        print("watchdog: command timeout, motors stopped")
        return True
    if _cmd_stopped and time.ticks_diff(now, _last_cmd_ms) <= WATCHDOG_MS:
        _cmd_stopped = False
    return False


def fault_tick():
    """Handle fault cooldown."""
    global _state, _fault_count
    now = time.ticks_ms()
    if _state == STATE_FAULT and time.ticks_diff(now, _fault_until) >= 0:
        _state = STATE_IDLE
        _fault_count = 0


def _heading_hold_omega(om):
    """Return corrected omega applying heading hold, or om if disabled."""
    if not (HEADING_HOLD and _imu is not None and _imu.available()):
        return om
    # target management
    if _imu.target() is None:
        _imu.init_target()
    cur = _imu.yaw()
    if cur is None:
        return om
    # if user actively turning, just pass through (target updated on turn end)
    if abs(om) >= TURN_THRESHOLD:
        return om
    t = _imu.target()
    if t is None:
        return om
    err = _imu.wrap_deg(t - cur)
    if abs(err) < 3.0:
        return om
    corr = KP_YAW * err
    corr = clamp(corr, -MAX_OMEGA_CORR, MAX_OMEGA_CORR)
    out = om + corr
    out = clamp(out, -MAX_OMEGA_CORR, MAX_OMEGA_CORR)
    return out


def apply_command(vx, vy, om, spd):
    """Validate + rate-limit + apply. Returns (applied_bool, reason)."""
    global _last_motor_ms, _state, _fault_count, _fault_until, _prev_user_om, _driving
    # track command receipt for watchdog regardless of rate limit
    note_command()
    global _driving
    # heading hold: driving detection & target management
    driving = False
    if HEADING_HOLD and _imu is not None and _imu.available():
        driving = (abs(vx) > 0.01 or abs(vy) > 0.01 or abs(om) >= TURN_THRESHOLD) and spd > 0.01
        cur = _imu.yaw()
        if cur is not None:
            if _imu.target() is None:
                _imu.init_target()
            if driving:
                if abs(om) >= TURN_THRESHOLD:
                    # turning: track current yaw as target (lock at turn end naturally)
                    _imu.set_target(cur)
                elif _imu.target() is None:
                    _imu.init_target()
            else:
                # idle: track current yaw (no accumulated error, no spin)
                _imu.set_target(cur)
    _driving = driving
    _prev_user_om = om

    if _estop:
        # only zero allowed
        if (vx, vy, om, spd) != (0.0, 0.0, 0.0, 0.0):
            return False, "estop"
        # allow stop
    vx, vy, om, spd = clamp_cmd(vx, vy, om, spd)
    now = time.ticks_ms()
    # rate limit
    if time.ticks_diff(now, _last_motor_ms) < MIN_CMD_INTERVAL_MS:
        return False, "rate_limited"
    _last_motor_ms = now
    if _state in (STATE_BOOT, STATE_FAULT):
        if _state == STATE_BOOT:
            _state = STATE_IDLE
    if _state == STATE_ESTOP:
        _safe_stop()
        return False, "estop"

    # compute omega_out
    omega_out = om
    if HEADING_HOLD and _imu is not None and _imu.available() and driving:
        cur = _imu.yaw()
        t = _imu.target()
        if cur is not None and t is not None and abs(om) < TURN_THRESHOLD:
            err = _imu.wrap_deg(t - cur)
            if abs(err) >= 3.0:
                corr = KP_YAW * err
                corr = clamp(corr, -MAX_OMEGA_CORR, MAX_OMEGA_CORR)
                omega_out = om + corr
                omega_out = clamp(omega_out, -MAX_OMEGA_CORR, MAX_OMEGA_CORR)

    # decide
    if vx == 0 and vy == 0 and om == 0 and omega_out == 0:
        _safe_stop()
        if _state == STATE_RUNNING:
            _state = STATE_IDLE
        return True, "stopped"
    if spd <= 0:
        _safe_stop()
        if _state == STATE_RUNNING:
            _state = STATE_IDLE
        return True, "stopped"
    # apply
    power = int(MAX_POWER * spd)
    try:
        if _backend is not None:
            _backend.move(vx, vy, power, omega_out)
        _state = STATE_RUNNING
        _fault_count = 0
        return True, "ok"
    except Exception as e:
        _fault_count += 1
        print("motor apply error:", e)
        _safe_stop()
        if _fault_count >= 3:
            _state = STATE_FAULT
            _fault_until = time.ticks_ms() + 1000
            print("safety: entering FAULT state")
        return False, "error"


def init_physical_estop():
    if ESTOP_PIN is None or Pin is None:
        return
    try:
        p = Pin(ESTOP_PIN, Pin.IN, Pin.PULL_UP if ESTOP_ACTIVE_LOW else Pin.PULL_DOWN)
        def cb(pin):
            if ESTOP_ACTIVE_LOW:
                if pin.value() == 0:
                    estop_trigger()
            else:
                if pin.value() == 1:
                    estop_trigger()
        p.irq(trigger=Pin.IRQ_FALLING if ESTOP_ACTIVE_LOW else Pin.IRQ_RISING, handler=cb)
        print("safety: physical estop on pin", ESTOP_PIN)
    except Exception as e:
        print("safety: estop init failed:", e)


# ---- boot ----
_state = STATE_IDLE
try:
    init_physical_estop()
except Exception:
    pass