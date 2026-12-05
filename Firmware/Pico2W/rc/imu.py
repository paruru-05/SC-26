# -*- coding: utf-8 -*-
"""Optional IMU (BNO085) wrapper for heading hold. Degrades gracefully."""
import sys
for p in ("/", "/lib", "lib"):
    if p not in sys.path:
        try:
            sys.path.insert(0, p)
        except Exception:
            pass

_available = False
_bno = None
_target = None
_initial = None

try:
    from machine import I2C, Pin
    from bno08x import BNO08X, BNO_REPORT_GAME_ROTATION_VECTOR
    _i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
    _bno = BNO08X(_i2c, debug=False)
    _bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 50)
    _bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)
    _available = True
    print("imu: BNO085 ready")
    # capture initial heading
    import time
    time.sleep_ms(200)
    try:
        roll, pitch, y = _bno.euler
        _initial = y
        _target = y
        print("imu: initial yaw =", y)
    except Exception as e:
        print("imu: initial yaw read failed:", e)
except Exception as e:
    print("imu: BNO085 unavailable:", e)
    _bno = None
    _available = False


def available():
    return _available


def yaw():
    if not _available or _bno is None:
        return None
    try:
        roll, pitch, y = _bno.euler
        return y
    except Exception:
        return None


def wrap_deg(e):
    while e > 180:
        e -= 360
    while e < -180:
        e += 360
    return e


# target management
def init_target():
    global _target
    y = yaw()
    if y is not None:
        _target = y


def set_target(y):
    global _target
    _target = y


def target():
    return _target


def initial():
    return _initial


def face_initial():
    global _target
    if _initial is not None:
        _target = _initial
        print("imu: target set to initial", _target)
    else:
        # fallback to current
        init_target()