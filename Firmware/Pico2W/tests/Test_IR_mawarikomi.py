# -*- coding: utf-8 -*-
"""IRリング + BNO085 でボール回り込み (デュアルコア版).

フェーズ:
  1. 起動時に IMU の初期方位 (ゴール方向) に向く
  2. ボールを検出して接近 (chase)
  3. 接近後 (close) はボール周りを円運動してゴール側に回る
  4. 常時ヘディングホールド (ω 制御) でゴール方向を維持

閾値はダミー。
"""

import sys
import gc
import math
import time
import _thread

for p in ("", "/", "/lib", "lib", "/rc"):
    if p not in sys.path:
        try:
            sys.path.insert(0, p)
        except Exception:
            pass

gc.collect()

import rp2
from machine import Pin, I2C

def _wait_bootsel():
    print("Wait for BOOTSEL...")
    while True:
        if rp2.bootsel_button() == 1:
            print("BOOTSEL pressed.")
            break
        time.sleep_ms(100)

_wait_bootsel()

# --- モータバックエンド ---
DUTY = 10000
uart = None
motors = None
mode = "none"

try:
    from UART_2W import Pico2WUART
    uart = Pico2WUART()
    mode = "uart"
    print("motor: uart ready")
except Exception as e:
    print("uart init failed:", e)

if mode == "none":
    try:
        from MotorConfig import *
        import omni
        motors = omni.Omni(EN_LIST, PH_LIST)
        mode = "direct"
        print("motor: direct ready")
    except Exception as e:
        print("direct init failed:", e)

if mode == "none":
    raise RuntimeError("no motor backend")

if mode == "uart":
    SPEED_SCALE = DUTY / 35000.0
    POWER = 35000
else:
    SPEED_SCALE = 1.0
    POWER = DUTY

def motor_move(vx, vy, om=0):
    if mode == "uart":
        uart.send_command(vx=int(vx * SPEED_SCALE * 1000),
                          vy=int(vy * SPEED_SCALE * 1000),
                          omega=int(om * 1000),
                          dribbler=0, kick_command=0, kick_id=0,
                          control_mode=1, host_error_status=0,
                          command_timeout_ms=500)
    else:
        motors.move(vx * SPEED_SCALE, vy * SPEED_SCALE, POWER, om)

def motor_stop():
    if mode == "uart":
        uart.send_command(vx=0, vy=0, omega=0, dribbler=0,
                          kick_command=0, kick_id=0, control_mode=1,
                          host_error_status=0, command_timeout_ms=500)
    else:
        motors.stop()

# --- IMU ---
imu_ok = False
bno = None
initial_yaw = None
target_yaw = None
yaw_ema = None
try:
    from bno08x import BNO08X, BNO_REPORT_GAME_ROTATION_VECTOR
    i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
    bno = BNO08X(i2c, debug=False)
    bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 50)
    bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)
    time.sleep_ms(300)
    roll, pitch, y = bno.euler
    initial_yaw = y
    target_yaw = y
    yaw_ema = y
    imu_ok = True
    print("imu: ready, initial yaw =", y)
except Exception as e:
    print("imu: unavailable:", e)
    bno = None

def wrap_deg(e):
    while e > 180:
        e -= 360
    while e < -180:
        e += 360
    return e

def read_yaw():
    global yaw_ema
    if not imu_ok or bno is None:
        return None
    try:
        roll, pitch, y = bno.euler
        if yaw_ema is None:
            yaw_ema = y
        else:
            yaw_ema = yaw_ema * 0.7 + y * 0.3
        return yaw_ema
    except Exception:
        return yaw_ema

KP_YAW = 0.02
MAX_OMEGA = 0.3
SEARCH_OMEGA = 0.25

om_ema = 0.0

def heading_omega():
    global om_ema
    if not imu_ok or target_yaw is None:
        return 0.0
    y = yaw_val[0]
    if y is None:
        return om_ema
    err = wrap_deg(target_yaw - y)
    if abs(err) < 4.0:
        om = 0.0
    else:
        om = KP_YAW * err
        if om > MAX_OMEGA:
            om = MAX_OMEGA
        if om < -MAX_OMEGA:
            om = -MAX_OMEGA
    om_ema = om_ema * 0.6 + om * 0.4
    return om_ema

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

# 起動時: 初期方位に向く
if imu_ok and initial_yaw is not None:
    print("Facing initial heading...")
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 5000:
        y = read_yaw()
        if y is None:
            break
        err = wrap_deg(initial_yaw - y)
        if abs(err) < 5.0:
            print("faced initial (err=%.1f)" % err)
            break
        om = KP_YAW * err
        if om > MAX_OMEGA:
            om = MAX_OMEGA
        if om < -MAX_OMEGA:
            om = -MAX_OMEGA
        motor_move(0, 0, om)
        time.sleep_ms(50)
    motor_stop()
    time.sleep_ms(200)

# --- 共有状態 ---
lock = _thread.allocate_lock()
shared = {"dir": None, "total": 0}
running = True
yaw_val = [None]

def sensor_thread():
    while running:
        try:
            res = ir.get_direction(0)
            y = read_yaw()
            with lock:
                if res is None:
                    shared["dir"] = None
                    shared["total"] = 0
                else:
                    shared["dir"] = res[0]
                    shared["total"] = res[1]
            yaw_val[0] = y
        except Exception as e:
            print("sensor err:", e)
        time.sleep_ms(20)

_thread.start_new_thread(sensor_thread, ())

THRESHOLD = 2000
CLOSE_THRESHOLD = 8000
OUTLIER_DEG = 90.0
HISTORY_LEN = 3
CIRCLE_DIR = 1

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

        with lock:
            direction = shared["dir"]
            total = shared["total"]

        if direction is None or total < THRESHOLD:
            om = heading_omega() + SEARCH_OMEGA
            motor_move(0, 0, om)
            print("SEARCH (total=%d) OM: %+.2f" % (total, om))
            time.sleep_ms(50)
            continue

        if is_outlier(direction, total):
            print("outlier soft-rejected: %.1f" % direction)
            time.sleep_ms(50)
            continue

        history.append(direction)
        if len(history) > HISTORY_LEN:
            history.pop(0)

        rad = math.radians(direction)
        if total >= CLOSE_THRESHOLD:
            tangent = rad + (math.pi / 2.0) * CIRCLE_DIR
            vx = math.sin(tangent) * 0.6
            vy = math.cos(tangent) * 0.6
            phase = "CIRCLE"
        else:
            vx = math.sin(rad)
            vy = math.cos(rad)
            phase = "CHASE"

        om = heading_omega()
        motor_move(vx, vy, om)
        y = yaw_val[0]
        print("%s DIR: %6.1f  TOTAL: %5d  YAW: %s  OM: %+.2f" % (
            phase, direction, total, ("%.1f" % y) if y is not None else "NA", om))

        time.sleep_ms(50)

except KeyboardInterrupt:
    print("\nKeyboardInterrupt")

finally:
    running = False
    time.sleep_ms(100)
    motor_stop()
    try:
        ir.disable()
    except Exception:
        pass
    print("stopped.")