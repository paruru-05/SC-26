# -*- coding: utf-8 -*-
"""ADS1015 test script for Pico2W (I2C on Pin0/1).

Reads the 4 single-ended channels of an ADS1015 (I2C address 0x48,
ADDR pin tied to GND) and prints raw ADC counts and voltages.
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

I2C_SCL = 1
I2C_SDA = 0
I2C_FREQ = 100000
ADS_ADDR = 0x48

REG_CONV = 0x00
REG_CFG = 0x01

# PGA: ±4.096 V (gain 1). LSB = 4.096 / 2048 = 0.002 V
FSR_V = 4.096
LSB_V = FSR_V / 2048.0

# Base config (single-shot, 1600 SPS, comparator disabled)
CFG_BASE = (0x0200  # PGA = ±4.096 V
            | 0x0100  # MODE = single-shot
            | 0x0080  # DR = 1600 SPS
            | 0x0003) # COMP_QUE = disable

i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=I2C_FREQ)
print("I2C scan:", [hex(d) for d in i2c.scan()])

if ADS_ADDR not in i2c.scan():
    print("ADS1015 not found at", hex(ADS_ADDR))
    raise SystemExit

def _convert(ch):
    """Start one conversion on channel ch and return raw 12-bit value."""
    cfg = 0x8000 | (ch << 12) | CFG_BASE
    i2c.writeto_mem(ADS_ADDR, REG_CFG, bytes(((cfg >> 8) & 0xFF, cfg & 0xFF)))

    # Wait for conversion complete (OS bit returns to 1)
    deadline = ticks_ms() + 50
    while True:
        hi, lo = i2c.readfrom_mem(ADS_ADDR, REG_CFG, 2)
        if (hi & 0x80):
            break
        if ticks_diff(deadline, ticks_ms()) <= 0:
            raise TimeoutError("ADS1015 conversion timeout")
        sleep_ms(1)

    hi, lo = i2c.readfrom_mem(ADS_ADDR, REG_CONV, 2)
    raw = (hi << 8) | lo
    val = raw >> 4
    if val & 0x0800:
        val -= 0x1000
    return val

def read_channel(ch):
    """Read a single-ended channel (0..3). Returns (raw_counts, voltage)."""
    if not (0 <= ch <= 3):
        raise ValueError("channel must be 0..3")

    val = _convert(ch)
    voltage = val * LSB_V
    return val, voltage

print("ADS1015 ready. Streaming 4 channels...")
while True:
    try:
        vals = []
        volts = []
        for ch in range(4):
            v, volt = read_channel(ch)
            vals.append(v)
            volts.append(volt)
        print("CH0: %5d  %6.3fV | CH1: %5d  %6.3fV | CH2: %5d  %6.3fV | CH3: %5d  %6.3fV" % (
            vals[0], volts[0], vals[1], volts[1], vals[2], volts[2], vals[3], volts[3]))
    except Exception as e:
        print("read error:", e)
    sleep_ms(200)
