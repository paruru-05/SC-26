
from machine import Pin as _Pin
from machine import ADC as _ADC
import math as _math
import time as _time

IR_ADC_A_RAW = _ADC(_Pin(28))
IR_ADC_B_RAW = _ADC(_Pin(27))

# ソフトウェアゲイン (ADC生値に乗算)。感度不足時に増やす (1=等倍)。
# ハードウェア側の感度 (47kΩ 負荷抵抗) が本質なので、併せてハード改修も検討。
IR_GAIN = 10

# 1 チャンネルあたりのバーストサンプル数 (1.2 kHz 変調のピークを捕捉するため)
# 100 サンプル ≒ 1ms で 1 周期以上をカバー。読み取り時間を短縮してループを滑らかに。
IR_BURST = 100

# 指数移動平均 (EMA) の係数。0.0=平滑化なし、0.7=強め。ノイズ低減用。
# 追従性を優先してやや弱めに (0.4)。振動がひどい場合は 0.6 に戻す。
IR_SMOOTH = 0.4

# リングの取り付けオフセット (deg)。IR_1 (CH0) がロボット前方から何度ずれているか。
# ボールを正面に置いて get_direction() の値を読み、その値をここに設定すると 0° 基準が合う。
IR_HEADING_OFFSET = 0.0

IR_S0 = _Pin(4, _Pin.OUT)
IR_S1 = _Pin(5, _Pin.OUT)
IR_S2 = _Pin(6, _Pin.OUT)
IR_EN = _Pin(7, _Pin.OUT)

class IR_RING:

    _IR_COS = (
        1.0, 0.923880, 0.707107, 0.382683,
        0.0, -0.382683, -0.707107, -0.923880,
        -1.0, -0.923880, -0.707107, -0.382683,
        0.0, 0.382683, 0.707107, 0.923880
    )

    _IR_SIN = (
        0.0, 0.382683, 0.707107, 0.923880,
        1.0, 0.923880, 0.707107, 0.382683,
        0.0, -0.382683, -0.707107, -0.923880,
        -1.0, -0.923880, -0.707107, -0.382683
    )

    def __init__(self):
        IR_EN.off()

    def enable(self):
        IR_EN.off()  # INH=Low -> MUX 有効

    def disable(self):
        IR_EN.on()   # INH=High -> MUX 無効

    def select_ch(self, ch: int):
        IR_S0.value(ch & 1)
        IR_S1.value((ch >> 1) & 1)
        IR_S2.value((ch >> 2) & 1)

    def read_ch(self, ch: int):
        self.select_ch(ch)
        a = IR_ADC_A_RAW.read_u16()
        b = IR_ADC_B_RAW.read_u16()
        return (a, b)

    def read_all(self):
        results = [0] * 16

        select = self.select_ch
        adc_a = IR_ADC_A_RAW
        adc_b = IR_ADC_B_RAW

        for ch in range(8):
            select(ch)
            results[ch] = adc_a.read_u16()
            results[ch + 8] = adc_b.read_u16()

        return results

    def get_direction(self, robot_angle: float = 0):
        select = self.select_ch
        adc_a = IR_ADC_A_RAW
        adc_b = IR_ADC_B_RAW

        cos = self._IR_COS
        sin = self._IR_SIN

        x = 0.0
        y = 0.0
        total = 0

        for ch in range(8):
            select(ch)

            a = adc_a.read_u16()
            b = adc_b.read_u16()

            x += a * cos[ch] + b * cos[ch + 8]
            y += a * sin[ch] + b * sin[ch + 8]

            total += a + b

        if total == 0:
            return None

        direction = (
            robot_angle - _math.degrees(_math.atan2(y, x))
        ) % 360

        return (direction, total)
