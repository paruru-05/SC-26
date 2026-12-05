# -*- coding: utf-8 -*-
"""SC-26 main entry: IR + BNO085(2s補正) + ADS1015 ラインセンサー (反射).

BOOTSEL 1回目で始動。校正なし。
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
from machine import Pin, I2C

# ブザー
try:
    from buzzer import *
    buzzer = BZR()
    def beep(ms=100, frq=None):
        if frq is not None:
            buzzer.set_freq(frq)
        buzzer.beep(ms)
except Exception:
    buzzer = None
    def beep(ms=100, frq=None):
        pass


def _wait_bootsel():
    print("Wait for BOOTSEL...")
    while True:
        if rp2.bootsel_button() == 1:
            print("BOOTSEL pressed.")
            beep(120, 2000)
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
try:
    from bno08x import BNO08X, BNO_REPORT_GAME_ROTATION_VECTOR
    i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
    bno = BNO08X(i2c, debug=False)
    bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 50)
    bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)
    time.sleep_ms(300)
    roll, pitch, y = bno.euler
    initial_yaw = y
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


def yaw():
    if not imu_ok or bno is None:
        return None
    try:
        roll, pitch, y = bno.euler
        return y
    except Exception:
        return None


# --- IR ---
try:
    from IR import IR_RING
except Exception as e:
    print("IR import failed:", e)
    raise

ir = IR_RING()
ir.enable()

# --- ラインセンサー (ADS1015) ---
try:
    import line_sensor
    line_ok = line_sensor.available()
    print("line_sensor: available =", line_ok)
except Exception as e:
    line_ok = False
    line_sensor = None
    print("line_sensor: import failed:", e)

THRESHOLD = 2000
CLOSE_THRESHOLD = 8000
REFLEX_MS = 400
CORRECT_INTERVAL = 2000
CORRECT_TIMEOUT = 1000

reflex_until = 0
last_correct_ms = time.ticks_ms()

# 起動時: IMU 初期方位に向く
if imu_ok and initial_yaw is not None:
    print("Facing initial heading...")
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 3000:
        y = yaw()
        if y is None:
            break
        err = wrap_deg(initial_yaw - y)
        if abs(err) < 5.0:
            print("faced initial (err=%.1f)" % err)
            break
        om = 0.05 * err
        if om > 0.4:
            om = 0.4
        if om < -0.4:
            om = -0.4
        motor_move(0, 0, om)
        time.sleep_ms(50)
    motor_stop()
    time.sleep_ms(200)
    beep(150, 3000)


def ang_dist(a, b):
    d = abs(a - b) % 360.0
    if d > 180.0:
        d = 360.0 - d
    return d


try:
    while True:
        if rp2.bootsel_button() == 1:
            beep(300, 500)
            print("\nBOOTSEL pressed -> stop.")
            break
        now = time.ticks_ms()

        # --- ラインセンサー: 踏んだら最速反射 ---
        line_hit = False
        if line_ok and line_sensor is not None:
            try:
                if line_sensor.any_line():
                    line_hit = True
            except Exception:
                pass

        if line_hit:
            if reflex_until == 0:
                reflex_until = now + REFLEX_MS
                beep(60, 3500)
                print("LINE HIT -> reflex (reverse)")
            if time.ticks_diff(reflex_until, now) > 0:
                if mode == "uart":
                    uart.send_command(vx=0, vy=int(-1.0 * SPEED_SCALE * 1000),
                                      omega=0, dribbler=0, kick_command=0,
                                      kick_id=0, control_mode=1,
                                      host_error_status=0, command_timeout_ms=500)
                else:
                    motors.move(0, -1.0 * SPEED_SCALE, DUTY, 0)
                time.sleep_ms(20)
                continue
            else:
                reflex_until = 0
                print("reflex done")

        # --- IMU 補正: 2s ごとに 0° へ ---
        if imu_ok and initial_yaw is not None:
            if time.ticks_diff(now, last_correct_ms) >= CORRECT_INTERVAL:
                last_correct_ms = now
                y = yaw()
                if y is not None:
                    err = wrap_deg(initial_yaw - y)
                    if abs(err) > 5.0:
                        beep(40, 1200)
                        print("IMU correct: err=%.1f" % err)
                        t0 = time.ticks_ms()
                        while time.ticks_diff(time.ticks_ms(), t0) < CORRECT_TIMEOUT:
                            y = yaw()
                            if y is None:
                                break
                            err = wrap_deg(initial_yaw - y)
                            if abs(err) < 5.0:
                                break
                            om = 0.05 * err
                            if om > 0.4:
                                om = 0.4
                            if om < -0.4:
                                om = -0.4
                            motor_move(0, 0, om)
                            time.sleep_ms(50)
                        motor_stop()
                        time.sleep_ms(100)

        # --- IR 追尾 ---
        res = ir.get_direction(0)
        if res is None:
            motor_stop()
            print("NO BALL -> stop")
            time.sleep_ms(80)
            continue

        direction, total = res
        if total < THRESHOLD:
            motor_stop()
            print("weak signal (%d) -> stop" % total)
            time.sleep_ms(80)
            continue

        rad = math.radians(direction)
        if total >= CLOSE_THRESHOLD:
            tangent = rad + (math.pi / 2.0)
            vx = math.sin(tangent) * 0.6
            vy = math.cos(tangent) * 0.6
            phase = "CIRCLE"
        else:
            vx = math.sin(rad)
            vy = math.cos(rad)
            phase = "CHASE"

        motor_move(vx, vy, 0)
        y = yaw()
        print("%s DIR: %6.1f  TOTAL: %5d  YAW: %s" % (
            phase, direction, total, ("%.1f" % y) if y is not None else "NA"))

        time.sleep_ms(80)

except KeyboardInterrupt:
    print("\nKeyboardInterrupt")

finally:
    beep(500, 400)
    motor_stop()
    try:
        ir.disable()
    except Exception:
        pass
    print("stopped.")