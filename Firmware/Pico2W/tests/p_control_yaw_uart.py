# -*- coding: utf-8 -*-
"""P-control yaw -> 0 over UART (Pico2W reads BNO, Pico drives motors).

Pico2W side: read BNO085, compute P-control omega, send command via UART_2W.
Pico side: run Firmware/Pico/tests/uart_motor_test.py (drives omni from commands).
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
from bno08x import *
from UART_2W import Pico2WUART

# IMU
i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
bno = BNO08X(i2c, debug=False)
bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 50)
bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)

# UART
uart = Pico2WUART()
SCALE = 1000

TARGET = 0.0
KP = 0.01
MAX_OMEGA = 0.6
DEADBAND = 2.0

def wrap_deg(e):
    while e > 180:
        e -= 360
    while e < -180:
        e += 360
    return e

print("P-control yaw -> 0 (UART) ready")

try:
    while True:
        roll, pitch, yaw = bno.euler
        err = wrap_deg(TARGET - yaw)
        if abs(err) < DEADBAND:
            omega = 0.0
        else:
            omega = KP * err
            if omega > MAX_OMEGA:
                omega = MAX_OMEGA
            elif omega < -MAX_OMEGA:
                omega = -MAX_OMEGA

        uart.send_command(vx=0, vy=0, omega=int(omega * SCALE), dribbler=0,
                          kick_command=0, kick_id=0, control_mode=1,
                          host_error_status=0, command_timeout_ms=200)

        for m in uart.read_messages():
            pass  # telemetry available here if needed

        print("yaw=%7.2f err=%7.2f omega=%6.3f" % (yaw, err, omega))
        time.sleep_ms(20)
except Exception as e:
    print("error:", e)
    uart.send_command(vx=0, vy=0, omega=0, dribbler=0, kick_command=0, kick_id=0,
                      control_mode=1, host_error_status=0, command_timeout_ms=200)