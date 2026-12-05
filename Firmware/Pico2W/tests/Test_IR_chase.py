# -*- coding: utf-8 -*-
"""IRリングでボールを追尾するテスト (Pico 2 W).

- 直駆動/UART 両対応 (rc パッケージ非依存, 自前で初期化)
- 目標 duty 相当の速度でオムニ移動
- 外れ値 (方向の急変) を除外
- ボール未検出時は停止
"""

import sys
import gc
import math
import time

for p in ("", "/", "/lib", "lib", "/rc"):
    if p not in sys.path:
        try:
            sys.path.insert(0, p)
        except Exception:
            pass

gc.collect()

import rp2
from machine import Pin

def _wait_bootsel():
    print("Wait for BOOTSEL...")
    while True:
        if rp2.bootsel_button() == 1:
            print("BOOTSEL pressed.")
            break
        time.sleep_ms(100)

_wait_bootsel()

# --- モータバックエンド (自前初期化, rc 非依存) ---
DUTY = 10000
uart = None
motors = None
mode = "none"

# UART を優先的に試す (2 ボード構成)
try:
    from UART_2W import Pico2WUART
    uart = Pico2WUART()
    mode = "uart"
    print("motor_backend: uart mode ready")
except Exception as e:
    print("uart init failed:", e)

if mode == "none":
    try:
        from MotorConfig import *
        import omni
        motors = omni.Omni(EN_LIST, PH_LIST)
        mode = "direct"
        print("motor_backend: direct mode ready")
    except Exception as e:
        print("direct init failed:", e)

if mode == "none":
    raise RuntimeError("no motor backend available")

if mode == "uart":
    SPEED_SCALE = DUTY / 35000.0
    POWER = 35000
else:
    SPEED_SCALE = 1.0
    POWER = DUTY

def motor_move(vx, vy, om=0):
    if mode == "uart":
        ivx = int(vx * SPEED_SCALE * 1000)
        ivy = int(vy * SPEED_SCALE * 1000)
        iom = int(om * 1000)
        uart.send_command(vx=ivx, vy=ivy, omega=iom, dribbler=0,
                          kick_command=0, kick_id=0, control_mode=1,
                          host_error_status=0, command_timeout_ms=500)
    else:
        motors.move(vx * SPEED_SCALE, vy * SPEED_SCALE, POWER, om)

def motor_stop():
    if mode == "uart":
        uart.send_command(vx=0, vy=0, omega=0, dribbler=0,
                          kick_command=0, kick_id=0, control_mode=1,
                          host_error_status=0, command_timeout_ms=500)
    else:
        motors.stop()

# --- IR ---
try:
    from IR import IR_RING
except Exception as e:
    print("IR import failed:", e)
    raise

ir = IR_RING()
ir.enable()

print("Calibrating baseline (1s)...")
ir.calibrate(1000)
print("baseline:", ir._baseline)

print("Heading calibrate: place ball in FRONT, press BOOTSEL (or wait 3s to skip)")
t0 = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), t0) < 3000:
    if rp2.bootsel_button() == 1:
        off = ir.calibrate_heading()
        print("heading offset set to:", off)
        while rp2.bootsel_button() == 1:
            time.sleep_ms(50)
        break
    time.sleep_ms(50)
else:
    print("skipped. offset =", ir._heading_offset)

THRESHOLD = 2000
OUTLIER_DEG = 90.0
HISTORY_LEN = 3

def ang_dist(a, b):
    d = abs(a - b) % 360.0
    if d > 180.0:
        d = 360.0 - d
    return d

history = []

def is_outlier(d, total):
    if len(history) < 2:
        return False
    sx = sum(math.cos(math.radians(h)) for h in history)
    sy = sum(math.sin(math.radians(h)) for h in history)
    mean = math.degrees(math.atan2(sy, sx)) % 360.0
    if total >= 5000:
        return False
    return ang_dist(d, mean) > OUTLIER_DEG

try:
    while True:
        if rp2.bootsel_button() == 1:
            print("\nBOOTSEL pressed -> stop.")
            break

        res = ir.get_direction(0)
        if res is None:
            motor_stop()
            print("NO BALL -> stop")
            time.sleep_ms(100)
            continue

        direction, total = res
        if total < THRESHOLD:
            motor_stop()
            print("weak signal (%d) -> stop" % total)
            time.sleep_ms(100)
            continue

        if is_outlier(direction, total):
            print("outlier soft-rejected: %.1f" % direction)
            time.sleep_ms(50)
            continue

        history.append(direction)
        if len(history) > HISTORY_LEN:
            history.pop(0)

        rad = math.radians(direction)
        vx = math.cos(rad)
        vy = math.sin(rad)
        motor_move(vx, vy, 0)
        print("DIR: %6.1f  TOTAL: %5d  Vx: %+.2f Vy: %+.2f" % (direction, total, vx, vy))

        time.sleep_ms(50)

except KeyboardInterrupt:
    print("\nKeyboardInterrupt")

finally:
    motor_stop()
    try:
        ir.disable()
    except Exception:
        pass
    print("stopped.")