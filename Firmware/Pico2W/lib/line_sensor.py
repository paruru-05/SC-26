# -*- coding: utf-8 -*-
"""ADS1015 (I2C 0x48) line-sensor helper for Pico2W.

チャンネル割り当て:
    CH0 = FRONT
    CH1 = LEFT
    CH2 = RIGHT
    CH3 = REAR
"""

# ============================================================
# 調整用パラメータ（ここだけ見ればOK）
# ============================================================
thr = 0.1                 # ライン検出しきい値 [V]
ACTIVE_HIGH = True        # True: 値 >= thr でライン検出 / False: 値 <= thr で検出
# ============================================================

import sys
for p in ("/", "/lib", "lib"):
    if p not in sys.path:
        try:
            sys.path.insert(0, p)
        except Exception:
            pass

_NAMES = ("FRONT", "LEFT", "RIGHT", "REAR")
_ADDR = 0x48
_REG_CONV = 0x00
_REG_CFG = 0x01

# PGA ±4.096 V (gain 1), single-shot, 1600 SPS, comparator disabled
_CFG_BASE = 0x0200 | 0x0100 | 0x0080 | 0x0003
_LSB_V = 4.096 / 2048.0

_available = False
_i2c = None

try:
    from machine import I2C, Pin
    from time import ticks_ms, ticks_diff, sleep_ms
    _i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
    if _ADDR in _i2c.scan():
        _available = True
        print("line_sensor: ADS1015 ready at", hex(_ADDR))
    else:
        print("line_sensor: ADS1015 not found")
except Exception as e:
    print("line_sensor: init failed:", e)
    _available = False


def available():
    return _available


def _convert(ch):
    if not (0 <= ch <= 3):
        raise ValueError("channel must be 0..3")
    cfg = 0x8000 | (ch << 12) | _CFG_BASE
    _i2c.writeto_mem(_ADDR, _REG_CFG, bytes(((cfg >> 8) & 0xFF, cfg & 0xFF)))

    deadline = ticks_ms() + 50
    while True:
        hi, lo = _i2c.readfrom_mem(_ADDR, _REG_CFG, 2)
        if (hi & 0x80):
            break
        if ticks_diff(deadline, ticks_ms()) <= 0:
            raise TimeoutError("ADS1015 conversion timeout")
        sleep_ms(1)

    hi, lo = _i2c.readfrom_mem(_ADDR, _REG_CONV, 2)
    raw = (hi << 8) | lo
    val = raw >> 4
    if val & 0x0800:
        val -= 0x1000
    return val


def read_raw(ch=None):
    """Read raw 12-bit counts. ch=None -> list of 4."""
    if not _available:
        return None if ch is None else 0
    if ch is None:
        return [_convert(c) for c in range(4)]
    return _convert(ch)


def read(ch=None):
    """Read voltage(s) [V]. ch=None -> list of 4."""
    if not _available:
        return None if ch is None else 0.0
    if ch is None:
        return [read_raw(c) * _LSB_V for c in range(4)]
    return read_raw(ch) * _LSB_V


def read_voltage(ch=None):
    return read(ch)


def _is_line(value):
    if ACTIVE_HIGH:
        return value >= thr
    return value <= thr


def detected(ch=None):
    """Line detection flag(s) using thr."""
    if not _available:
        return False if ch is None else False
    if ch is None:
        vals = read()
        return [_is_line(v) for v in vals]
    return _is_line(read(ch))


def any_line():
    if not _available:
        return False
    return any(detected())


def mask():
    """4-bit mask: bit0=FRONT, bit1=LEFT, bit2=RIGHT, bit3=REAR."""
    if not _available:
        return 0
    m = 0
    for i, v in enumerate(detected()):
        if v:
            m |= (1 << i)
    return m


def names():
    return _NAMES
