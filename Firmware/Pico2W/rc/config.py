# -*- coding: utf-8 -*-
"""Configuration constants for the RC web server."""

# ---- Network (AP mode) ----
SSID = "Pico2W-RC"
PASSWORD = "password123"          # 8 chars minimum
IP = "192.168.4.1"
PORT = 80
AP_RETRY = 3

# ---- Watchdog / timing ----
WATCHDOG_MS = 250                 # client -> device silence timeout
CLIENT_SWEEP_MS = 5000
CLIENT_TIMEOUT_MS = 15000
MIN_CMD_INTERVAL_MS = 20          # motor update debounce
POLL_TIMEOUT_MS = 5

# ---- Limits ----
MAX_POWER = 35000                 # PWM duty (0..65535); matches bench test
MAX_CMD_LEN = 64
RX_BUF_LIMIT_WS = 2048
RX_BUF_LIMIT_HTTP = 8192

# ---- Drive backend ----
# "direct": Pico 2 W drives motors itself (Pico pinout, single board)
# "uart":   forward commands to a Pico motor board over UART
DRIVE_MODE = "direct"

# ---- E-Stop ----
ESTOP_PIN = None                  # e.g. 10; None disables physical button
ESTOP_ACTIVE_LOW = True

# ---- Heading hold (BNO085) ----
HEADING_HOLD = True
KP_YAW = 0.01
MAX_OMEGA_CORR = 0.6
TURN_THRESHOLD = 0.05            # |omega| above this => user turning, update target

# ---- States ----
STATE_BOOT = "BOOT"
STATE_IDLE = "IDLE"
STATE_RUNNING = "RUNNING"
STATE_ESTOP = "ESTOP"
STATE_FAULT = "FAULT"