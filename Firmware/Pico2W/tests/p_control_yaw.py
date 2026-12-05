# -*- coding: utf-8 -*-
"""P-control test: keep yaw at 0 degrees using BNO085 + omni motors.

Runs on Pico2W (single board). Requires lib: MotorConfig.py, omni.py, bno08x.py.
"""
import rp2
import time

def _wait_bootsel():
    print("Wait for BOOTSEL...")
    while True:
        if rp2.bootsel_button() == 1:
            print("BOOTSEL pressed.")
            break
        time.sleep(0.1)

_wait_bootsel()

from machine import I2C, Pin
from time import sleep_ms
from bno08x import *

from MotorConfig import *
import omni
o = omni.Omni(EN_LIST, PH_LIST)

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
bno = BNO08X(i2c, debug=False)
bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 50)
bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)

TARGET = 0.0
KP = 0.02            # deg -> omega factor
MAX_OMEGA = 0.6
POWER = 30000
DEADBAND = 2.0       # degrees

def wrap_deg(e):
    while e > 180:
        e -= 360
    while e < -180:
        e += 360
    return e

print("P-control yaw -> 0 ready")

try:
    while True:
        roll, pitch, yaw = bno.euler
        err = wrap_deg(TARGET - yaw)
        if abs(err) < DEADBAND:
            o.stop()
            omega = 0.0
        else:
            omega = KP * err
            if omega > MAX_OMEGA:
                omega = MAX_OMEGA
            elif omega < -MAX_OMEGA:
                omega = -MAX_OMEGA
            o.move(0.0, 0.0, POWER, omega)
        print("yaw=%7.2f err=%7.2f omega=%6.3f" % (yaw, err, omega))
        sleep_ms(20)
except Exception as e:
    print("error:", e)
    o.stop()