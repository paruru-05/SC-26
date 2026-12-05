# -*- coding: utf-8 -*-
"""UART sender test for Pico2W -> Pico motor board.

Sends a simple movement sequence over UART_2W and prints received telemetry.
Run on Pico2W while Pico runs Firmware/Pico/tests/uart_motor_test.py.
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

from UART_2W import Pico2WUART
from time import sleep_ms, ticks_ms

uart = Pico2WUART()
SCALE = 1000

def send(vx, vy, om, n=10, delay=50):
    for _ in range(n):
        uart.send_command(vx=int(vx * SCALE), vy=int(vy * SCALE), omega=int(om * SCALE),
                          dribbler=0, kick_command=0, kick_id=0, control_mode=1,
                          host_error_status=0, command_timeout_ms=200)
        # read telemetry
        for m in uart.read_messages():
            print("rx:", m)
        sleep_ms(delay)

print("forward")
send(0.6, 0.0, 0.0, n=20)
print("stop")
send(0.0, 0.0, 0.0, n=5)
print("spin")
send(0.0, 0.0, 0.8, n=20)
print("stop")
send(0.0, 0.0, 0.0, n=5)
print("strafe")
send(0.0, 0.6, 0.0, n=20)
print("done")
send(0.0, 0.0, 0.0, n=5)