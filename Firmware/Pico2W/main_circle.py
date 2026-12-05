# -*- coding: utf-8 -*-
"""SC-26 main entry (ライン周回版): IR/IMU なし, ラインセンサーのみ.

- 反時計回り: 前進→左→後退→右→前進 ループ
- 右移動時は過去のラインヒット時間からランダム秒で進む
- その他はラインまで進む
- すべての場合でラインを踏んだら反転 (反射)
- duty は常に 30000
- BOOTSEL 1回目で始動
"""
import sys
import gc
import math
import time
import random
import _thread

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
DUTY = 30000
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


# --- ラインセンサー (ADS1015) ---
try:
    import line_sensor
    line_ok = line_sensor.available()
    print("line_sensor: available =", line_ok)
except Exception as e:
    line_ok = False
    line_sensor = None
    print("line_sensor: import failed:", e)

# チャンネル: 0=FRONT,1=LEFT,2=RIGHT(死),3=REAR
# RIGHT (ch2) は故障のため無視。右移動中は ch0,1,3 を監視する。
RELEVANT_CH = (0, 1, 3, 0)   # phase -> primary sensor channel (right は 0 で代用)
WORKING_CH = (0, 1, 3)       # 生きているセンサ

REFLEX_MS = 300
RIGHT_DEFAULT_MS = 1000
right_times = []   # 過去の右移動ラインヒット時間 (ms)

# フェーズ: 0=前進, 1=左, 2=後退, 3=右
phase = 0
phase_start = time.ticks_ms()
reflex_until = 0

# 起動時: 0.3s 前進してから周回開始
print("Initial push forward 0.3s")
t0 = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), t0) < 300:
    motor_move(0, 1, 0)
    time.sleep_ms(10)
motor_stop()
time.sleep_ms(100)
# 周回は左から開始 (前進は完了済み)
phase = 1
phase_start = time.ticks_ms()
print("Start circling from LEFT")

PHASE_NAME = ("FWD", "LEFT", "BACK", "RIGHT")
PHASE_VEC = ((0, 1), (-1, 0), (0, -1), (1, 0))   # (vx, vy)

def _is_line_ch(ch):
    try:
        v = line_sensor.read(ch)
        if line_sensor.ACTIVE_HIGH:
            return v >= line_sensor.thr
        else:
            return v <= line_sensor.thr
    except Exception:
        return False

def line_relevant():
    """現在の移動方向に対応するセンサを読む (右は ch2 死のため ch0,1,3 を監視)。"""
    if not line_ok or line_sensor is None:
        return False
    if phase == 3:
        # 右移動: 生きているセンサ (0,1,3) のいずれか
        for ch in WORKING_CH:
            if _is_line_ch(ch):
                return True
        return False
    ch = RELEVANT_CH[phase]
    return _is_line_ch(ch)

def any_line_fast():
    """生きているセンサ (0,1,3) のみで判定 (ch2 無視)。"""
    if not line_ok or line_sensor is None:
        return False
    try:
        for ch in WORKING_CH:
            if _is_line_ch(ch):
                return True
        return False
    except Exception:
        return False

beep(150, 3000)

# --- 音楽 (f1, t1 をメインループにインターリーブ) ---
try:
    import music_data
    _music_f1 = music_data.f1
    _music_t1 = music_data.t1
    _music_n = len(_music_f1)
    _music_idx = 0
    _music_next = time.ticks_ms()
    _music_ok = True
except Exception as e:
    print("music_data load failed:", e)
    _music_ok = False
    _music_n = 0
    _music_idx = 0
    _music_next = 0

try:
    while True:
        if rp2.bootsel_button() == 1:
            beep(300, 500)
            print("\nBOOTSEL pressed -> stop.")
            break

        now = time.ticks_ms()

        # --- 音楽インターリーブ ---
        if _music_ok:
            if time.ticks_diff(now, _music_next) >= 0:
                f = _music_f1[_music_idx]
                dt = _music_t1[_music_idx]
                if f and f > 0:
                    buzzer.set_freq(f)
                    buzzer.set_level(20000)
                else:
                    buzzer.stop()
                _music_next = now + int(dt * 1000)
                _music_idx = (_music_idx + 1) % _music_n

        # --- ライン検出: とにかく読む (移動方向優先で高速) ---
        hit = line_relevant()
        # 念のため全センサも確認 (reflex 用)
        if not hit:
            hit = any_line_fast()

        # --- 反射: 線を踏んだら反転 ---
        if hit:
            if reflex_until == 0 or time.ticks_diff(reflex_until, now) <= 0:
                reflex_until = now + REFLEX_MS
                elapsed = time.ticks_diff(now, phase_start)
                if phase == 3:
                    right_times.append(elapsed)
                    if len(right_times) > 20:
                        right_times.pop(0)
                beep(60, 3500)
                print("LINE HIT (phase=%s) -> reflex" % PHASE_NAME[phase])
            if time.ticks_diff(reflex_until, now) > 0:
                # 逆方向に移動
                rvx, rvy = PHASE_VEC[phase]
                motor_move(-rvx, -rvy, 0)
                time.sleep_ms(10)
                continue
            else:
                reflex_until = 0
                # 次フェーズへ
                phase = (phase + 1) % 4
                phase_start = now
                print("-> phase %s" % PHASE_NAME[phase])
                continue

        # --- 通常移動 ---
        if phase == 3:
            # 右移動: 過去のラインヒット時間からランダム秒で進む
            if right_times:
                base = sum(right_times) / len(right_times)
            else:
                base = RIGHT_DEFAULT_MS
            # ランダム: 0.5〜1.5 倍
            dur = int(base * (0.5 + random.random()))
            if dur < 200:
                dur = 200
            if time.ticks_diff(now, phase_start) >= dur:
                phase = 0
                phase_start = now
                print("RIGHT done (%dms) -> FWD" % dur)
                continue
            vx, vy = PHASE_VEC[3]
            motor_move(vx, vy, 0)
        else:
            vx, vy = PHASE_VEC[phase]
            motor_move(vx, vy, 0)

        time.sleep_ms(10)

except KeyboardInterrupt:
    print("\nKeyboardInterrupt")

finally:
    buzzer.stop()
    beep(500, 400)
    motor_stop()
    print("stopped.")