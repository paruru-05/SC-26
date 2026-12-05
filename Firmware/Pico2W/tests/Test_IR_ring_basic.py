# -*- coding: utf-8 -*-
"""IRリング (IR sensor ring) テストスクリプト for Pico 2 W.

HANDOFF.md のテストスクリプト規約に従い、BOOTSEL 待ち付きで起動します。
IR リング 16 チャンネル (MUX x2 + ADC 28/27) の生値と、
IR_RING.get_direction() による方向/強度をストリーミング表示します。
"""

import sys
import gc

for p in ("", "/", "/lib", "lib", "/rc"):
    if p not in sys.path:
        try:
            sys.path.insert(0, p)
        except Exception:
            pass

gc.collect()

import rp2
import time
from machine import Pin

def _wait_bootsel():
    print("Wait for BOOTSEL...")
    while True:
        if rp2.bootsel_button() == 1:
            print("BOOTSEL pressed.")
            break
        time.sleep_ms(100)

_wait_bootsel()

try:
    from IR_fixed import IR_RING
except Exception as e:
    print("IR import failed:", e)
    raise

try:
    led = Pin("LED", Pin.OUT)
    led.off()
except Exception:
    led = None

ir = IR_RING()
print("IR_RING created.")

print("\n=== EN toggle test ===")
ir.disable()
time.sleep_ms(50)
off_vals = ir.read_all()
print("EN=off read_all:", off_vals)

ir.enable()
time.sleep_ms(50)
on_vals = ir.read_all()
print("EN=on  read_all:", on_vals)
print("max off:", max(off_vals), " max on:", max(on_vals))

print("\n=== Streaming (BOOTSEL で終了) ===")
BAR_LEN = 20
THRESHOLD = 1000

try:
    while True:
        if rp2.bootsel_button() == 1:
            print("\nBOOTSEL pressed -> stop.")
            break

        vals = ir.read_all()
        res = ir.get_direction(0)

        line = "CH: " + " ".join("%5d" % v for v in vals)
        print(line)

        for i in range(16):
            n = vals[i] * BAR_LEN // 65536
            bar = "#" * n + "." * (BAR_LEN - n)
            print("  %2d [%s] %5d" % (i, bar, vals[i]))

        if res is None:
            print("DIR: None (no signal)  TOTAL: 0")
            if led is not None:
                led.off()
        else:
            direction, total = res
            print("DIR: %6.1f deg  TOTAL: %d" % (direction, total))
            if led is not None:
                led.value(1 if total >= THRESHOLD else 0)

        print("-" * 80)
        time.sleep_ms(200)

except KeyboardInterrupt:
    print("\nKeyboardInterrupt")

finally:
    try:
        ir.disable()
    except Exception:
        pass
    if led is not None:
        try:
            led.off()
        except Exception:
            pass
    print("IR disabled. done.")