from machine import Pin as _Pin
from machine import ADC as _ADC
import math as _math
import time as _time

IR_ADC_A_RAW = _ADC(_Pin(28))
IR_ADC_B_RAW = _ADC(_Pin(27))

IR_S0 = _Pin(4, _Pin.OUT)
IR_S1 = _Pin(5, _Pin.OUT)
IR_S2 = _Pin(6, _Pin.OUT)
IR_EN = _Pin(7, _Pin.OUT)

# ソフトウェアゲイン (ADC生値に乗算)。
IR_GAIN = 15

class IR_RING:

    _IR_COS = (1.0, 0.923880, 0.707107, 0.382683, 0.0, -0.382683, -0.707107, -0.923880, -1.0, -0.923880, -0.707107, -0.382683, 0.0, 0.382683, 0.707107, 0.923880)
    _IR_SIN = (0.0, 0.382683, 0.707107, 0.923880, 1.0, 0.923880, 0.707107, 0.382683, 0.0, -0.382683, -0.707107, -0.923880, -1.0, -0.923880, -0.707107, -0.382683)

    # CD74HC4051 の INH (pin6) はアクティブHighで「無効化」。
    def __init__(self) -> None:
        IR_EN.on()

    def enable(self):
        IR_EN.off()

    def disable(self):
        IR_EN.on()

    def select_ch(self, ch: int):
        IR_S0.value((ch >> 0) & 1)
        IR_S1.value((ch >> 1) & 1)
        IR_S2.value((ch >> 2) & 1)

    def read_ch(self, ch: int):
        self.select_ch(ch)
        _time.sleep_us(50)
        a = IR_ADC_A_RAW.read_u16()
        b = IR_ADC_B_RAW.read_u16()
        if IR_GAIN != 1:
            a = min(65535, a * IR_GAIN)
            b = min(65535, b * IR_GAIN)
        return (a, b)

    def read_all(self):
        results = [0] * 16
        for ch in range(8):
            r1, r2 = self.read_ch(ch)
            results[ch] = r1
            results[ch + 8] = r2
        return results

    def get_direction(self, robot_angle: float = 0):
        results = self.read_all()
        x = 0.0
        y = 0.0
        total = 0
        for i in range(16):
            strength = results[i]
            x += strength * self._IR_COS[i]
            y += strength * self._IR_SIN[i]
            total += strength
        if total == 0:
            return None
        direction = (robot_angle - _math.degrees(_math.atan2(y, x))) % 360
        return (direction, total)