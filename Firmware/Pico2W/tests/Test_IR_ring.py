# -*- coding: utf-8 -*-
"""IRリング (IR sensor ring) テストスクリプト for Pico 2 W.

HANDOFF.md のテストスクリプト規約に従い、BOOTSEL 待ち付きで起動します。
IR リング 16 チャンネル (MUX x2 + ADC 28/27) の生値と、
IR_RING.get_direction() による方向/強度をストリーミング表示します。

使い方:
  1. Pico 2 W に書き込んで実行 (Thonny / mpremote)
  2. BOOTSEL を押して開始
  3. シリアル出力で各 CH の値と方向を確認
  4. 再度 BOOTSEL を押すと終了
"""

import sys
import gc

# lib / を import パスに追加 (main.py と同じ)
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

# IR モジュールの読み込み
try:
    from IR import IR_RING
except Exception as e:
    print("IR import failed:", e)
    raise

# オンボード LED (検出表示用)
try:
    led = Pin("LED", Pin.OUT)
    led.off()
except Exception:
    led = None

# IR リング初期化
ir = IR_RING()
print("IR_RING created.")

# --- 有効/無効切り替えテスト ---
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

# --- ベースライン較正 (ボールを遠ざけた状態で 1 秒) ---
print("\n=== Calibrating baseline (1s, keep ball away) ===")
bl = ir.calibrate(1000)
print("baseline:", bl)

# --- ヘディング較正 (ボールを正面に置き、BOOTSEL で確定。3 秒待ってスキップ可) ---
print("\n=== Heading calibrate: place ball in FRONT, press BOOTSEL (or wait 3s to skip) ===")
t0 = time.ticks_ms()
calibrated = False
while time.ticks_diff(time.ticks_ms(), t0) < 3000:
    if rp2.bootsel_button() == 1:
        off = ir.calibrate_heading()
        print("heading offset set to:", off)
        calibrated = True
        # ボタン離し待ち
        while rp2.bootsel_button() == 1:
            time.sleep_ms(50)
        break
    time.sleep_ms(50)
if not calibrated:
    print("skipped heading calibrate. offset =", ir._heading_offset)

# --- ストリーミング表示 ---
print("\n=== Streaming (BOOTSEL で終了) ===")
# 16 チャンネルの表示用スケール (0..65535 -> 0..20)
BAR_LEN = 20
THRESHOLD = 2000   # ボール検出とみなす合計強度の閾値 (調整可)
TARGET_ANGLE = 85.0  # ボール設置角度 (deg) - 誤差表示用

try:
    while True:
        if rp2.bootsel_button() == 1:
            print("\nBOOTSEL pressed -> stop.")
            break

        vals = ir.read_all()
        res = ir.get_direction(0)

        # 生値表示 (CH0..CH15)
        line = "CH: " + " ".join("%5d" % v for v in vals)
        print(line)

        # バー表示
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
            err = (direction - TARGET_ANGLE + 180.0) % 360.0 - 180.0
            print("DIR: %6.1f deg  TARGET: %5.1f  ERR: %+6.1f deg  TOTAL: %d" % (direction, TARGET_ANGLE, err, total))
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
