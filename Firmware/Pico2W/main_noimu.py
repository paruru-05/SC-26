# -*- coding: utf-8 -*-
"""SC-26 main entry (IMU なし版): IR + ADS1015 ラインセンサー (反射).

IMU を使わず、自分が 0° を向いていると仮定して行動する。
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
from machine import Pin

try:
    from buzzer import *
    buzzer = BZR()
    def beep(ms=100, frq=None):
        if frq is not None:
            buzzer.set_freq(frq)
        buzzer.beep(ms)
except Exception:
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

reflex_until = 0

beep(150, 3000)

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
        print("%s DIR: %6.1f  TOTAL: %5d" % (phase, direction, total))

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