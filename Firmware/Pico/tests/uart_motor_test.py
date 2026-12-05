# -*- coding: utf-8 -*-
"""UART motor-only test firmware for the Pico motor board.

Listens for commands over UART (PicoUART), drives the 4-wheel omni,
and sends telemetry with dummy sensor values. Stops on command timeout.

Usage: copy to Pico as main.py (or run from REPL). Sender side: Pico2W/tests/uart_sender_test.py
"""

from MotorConfig import *
import omni
from UART_Pico import PicoUART
from time import ticks_ms, ticks_diff, sleep_ms

MAX_POWER = 35000
SCALE = 1000.0

o = omni.Omni(EN_LIST, PH_LIST)
uart = PicoUART()

last_cmd_ms = ticks_ms()
cmd_timeout_ms = 300
stopped = True

print("UART motor test ready")

while True:
    try:
        cmds = uart.read_commands()
        for c in cmds:
            last_cmd_ms = ticks_ms()
            cmd_timeout_ms = c.get("command_timeout_ms", 300) or 300
            vx = c["vx"] / SCALE
            vy = c["vy"] / SCALE
            om = c["omega"] / SCALE
            if vx == 0 and vy == 0 and om == 0:
                o.stop()
                stopped = True
            else:
                o.move(vx, vy, MAX_POWER, om)
                stopped = False
            # kick handling (ack only)
            if c.get("kick_command", 0) != 0:
                uart.send_kick_ack(c.get("kick_id", 0), 0)  # ACK_ACCEPTED

        now = ticks_ms()
        if (not stopped) and ticks_diff(now, last_cmd_ms) > cmd_timeout_ms:
            o.stop()
            stopped = True
            print("watchdog: timeout, stopped")

        # dummy telemetry
        uart.send_telemetry(
            kick_status=0,
            motor_fault=0,
            ultrasonic=(0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF),
            ultrasonic_status=0,
            error_status=0,
            system_status=0,
        )
        uart.service_kick_result()
    except Exception as e:
        print("loop error:", e)
        try:
            o.stop()
        except Exception:
            pass
        sleep_ms(50)

    sleep_ms(10)