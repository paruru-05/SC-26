# -*- coding: utf-8 -*-
"""BNO085 test script for Pico2W (I2C on Pin0/1).

Initializes the BNO085, enables rotation/accel/gyro/mag reports, and prints
values in a loop. Run from REPL or as main.py.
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
from time import sleep_ms, ticks_ms, ticks_diff
from bno08x import *

I2C_SCL = 1
I2C_SDA = 0
I2C_FREQ = 100000

i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=I2C_FREQ)
print("I2C scan:", [hex(d) for d in i2c.scan()])

try:
    bno = BNO08X(i2c, debug=False)
except Exception as e:
    print("BNO init failed:", e)
    raise

print("BNO085 connected")

# enable reports (freq in Hz)
bno.enable_feature(BNO_REPORT_ACCELEROMETER, 20)
bno.enable_feature(BNO_REPORT_GYROSCOPE, 20)
bno.enable_feature(BNO_REPORT_MAGNETOMETER, 20)
bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 20)
bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)

print("Reports enabled. Streaming...")

last = ticks_ms()
while True:
    try:
        roll, pitch, yaw = bno.euler
        q = bno.quaternion
        ax, ay, az = bno.acc
        gx, gy, gz = bno.gyro
        mx, my, mz = bno.mag
        print("euler R/P/Y: %7.2f %7.2f %7.2f | quat: %.3f %.3f %.3f %.3f | acc: %.2f %.2f %.2f | gyro: %.3f %.3f %.3f | mag: %.2f %.2f %.2f" % (
            roll, pitch, yaw, q[0], q[1], q[2], q[3], ax, ay, az, gx, gy, gz, mx, my, mz))
    except Exception as e:
        print("read error:", e)
    sleep_ms(200)