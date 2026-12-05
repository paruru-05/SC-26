# Handoff: SC-26 Firmware (Pico / Pico2W)

> 新しいチャットで作業を続ける際は、このファイルを最初に読んでください。
> 作成日: 2026-11-15

---

## 1. プロジェクト概要

ロボカップ (RoboCup) 用ロボット "SC-26"。2ボード構成:

| ボード | 役割 | Wi-Fi |
|---|---|---|
| Pico (RP2040) | モータ駆動・超音波・キック等 | なし |
| Pico 2 W (RP2350) | メイン脳: センサ・IMU・IR・Web UI・UART で Pico を制御 | あり |

**単独構成も可能**: Pico 2 W を Pico のソケットに挿し、Pico のピン配置 (MotorConfig) でモータ直駆動 + Wi-Fi。センサ不要ならこちらが簡単。

---

## 2. ディレクトリ構成

```
Firmware/
├── Pico/
│   ├── lib/
│   │   ├── MotorConfig.py      # 4モータドライバ初期化 (PH/EN PWM, Pin0-7, FAULT=11, SLEEP=10)
│   │   ├── omni.py             # Omni.move(Vx,Vy,power,omega) / stop()
│   │   ├── PinConfig_Pico.py   # ドリブラー, KICK, 超音波×4, UART
│   │   └── UART_Pico.py        # Pico側 UART プロトコル
│   └── tests/
│       ├── uart_motor_test.py  # UART受信→モータ駆動 (Pico側)
│       └── ...
├── Pico2W/
│   ├── main.py                 # RC エントリポイント (AP + Web + モータ)
│   ├── rc/                     # Web RC パッケージ
│   │   ├── config.py           # 定数 (SSID, WATCHDOG_MS, MAX_POWER, HEADING_HOLD, KP_YAW...)
│   │   ├── safety.py           # 状態機械, ウォッチドッグ, E-Stop, クランプ, ヘディングホールド
│   │   ├── protocol.py         # コマンドパース (WS/HTTP)
│   │   ├── motor_backend.py    # direct / uart / null 抽象
│   │   ├── server.py           # ノンブロッキング HTTP+WS サーバ
│   │   ├── web_ui.py           # HTML UI
│   │   └── imu.py              # BNO085 ラッパー (graceful degradation)
│   ├── lib/                    # Pico2W libs + Pico libs (MotorConfig, omni コピー済み)
│   │   ├── PinConfig_2W.py     # スイッチ, LED, ブザー, I2C, BNO_INTN, VBAT_ADC, IR, UART
│   │   ├── UART_2W.py          # Pico2W側 UART
│   │   ├── bno08x.py           # BNO085 ドライバ
│   │   ├── IR.py, hcsr04.py, mcp3008.py, ssd1306*.py, buzzer.py
│   │   └── MotorConfig.py, omni.py  # Picoからコピー (直駆動用)
│   ├── tests/                  # 各種テストスクリプト (BOOTSEL待ち付き)
│   ├── RC_PLAN.md              # 設計計画書
│   ├── HANDOFF.md              # このファイル
│   └── free_pins.md
└── free_pins.md
```

---

## 3. ピン配置

### Pico (MotorConfig.py)
- Motor 1-4: PH = Pin0,2,4,6 / EN(PWM) = Pin1,3,5,7
- FAULT = Pin11 (PULL_UP), SLEEP = Pin10
- UART: TX=Pin8, RX=Pin9 (1Mbps)
- その他 (PinConfig_Pico): DRIBBLER=Pin12, KICK=Pin15, 超音波 TRIG=16,18,20,22 / ECHO=14,19,21,26

### Pico 2 W (PinConfig_2W.py)
- PUSH_SW=18, SLIDER=20/19, LED=13,14,16,17, BUZZER=15
- I2C: SCL=Pin1, SDA=Pin0 (400kHz)
- BNO_INTN=Pin2, VBAT_ADC=Pin26
- IR: ADC=28/27, MUX S0-2=4,5,6, EN=7
- UART: TX=Pin8, RX=Pin9 (1Mbps)

### 空きピン
- Pico 2 W: Pin10,11,12 (確定)
- Pico: Pin28 (ADC2), Pin27 (ADC1), Pin13/14 予約 (DRIBBLER)

---

## 4. モータ API

```python
from MotorConfig import *   # EN_LIST, PH_LIST, MAX_POWER 等
import omni
o = omni.Omni(EN_LIST, PH_LIST)
o.move(Vx, Vy, power, omega)   # Vx,Vy,omega in [-1,1]; power = duty (0..65535)
o.stop()
```

- `MotorConfig` は import 時に PWM 初期化 (10kHz) + SLEEP.on() を実行。print バナーあり。
- omni.move の速度合成: 4輪オムニ。

---

## 5. UART プロトコル (Pico ↔ Pico2W, 1Mbps)

フレーム: SYNC(2) + type(1) + seq(1) + payload + CRC16(2)

### フレーム型
- `TYPE_COMMAND = 0x10` (23 bytes): vx,vy,omega (int16), dribbler (uint16), kick_command (uint8), kick_id (uint16), kick_result_ack_id (uint16), control_mode (uint8), host_error_status (uint16), command_timeout_ms (uint16)
- `TYPE_TELEMETRY = 0x20` (21 bytes): kick_status, motor_fault, ultrasonic×4, ultrasonic_status, error_status, system_status
- `TYPE_KICK_ACK = 0x21`, `TYPE_KICK_RESULT = 0x22`

### クラス
- Pico側: `PicoUART` (UART_Pico.py) — `read_commands()`, `send_telemetry()`, `send_kick_ack()`, `send_kick_result()`, `service_kick_result()`
- Pico2W側: `Pico2WUART` (UART_2W.py) — `send_command()`, `read_messages()`

### MicroPython 注意点
- `bytearray` に `.clear()` / `del` は使えない → スライス代入 `self._rx[...] = b""` を使用 (修正済み)
- `from x import *` は関数内で不可 → `__import__` またはモジュール属性アクセス

---

## 6. Web RC (rc パッケージ)

### アーキテクチャ
- AP モード: SSID `Pico2W-RC`, IP 192.168.4.1
- HTTP (port 80) + WebSocket (/ws) + フォールバック (/cmd)
- ノンブロッキング `select.poll` ループ (5ms タイムアウト)

### 安全機構 (rc/safety.py)
- ウォッチドッグ: 250ms 無音 → 停止
- E-Stop: 物理ボタン (config) + /stop + UI
- 入力検証: クランプ [-1,1], NaN/Inf 拒否, レート制限 20ms
- 状態機械: BOOT→IDLE→RUNNING→ESTOP/FAULT
- ヘディングホールド: BNO085 で yaw 維持 (KP_YAW=0.1)。走行中のみ補正、アイドル時は停止+ターゲット更新

### モータバックエンド (rc/motor_backend.py)
- `DRIVE_MODE = "direct"` (Pico2W 直駆動) または `"uart"` (Pico ボード経由)
- `create_backend()` で自動選択、失敗時は NullBackend

### IMU (rc/imu.py)
- BNO085 初期化 (I2C 0, 100kHz)。利用不可なら graceful degradation
- `yaw()`, `target()`, `init_target()`, `set_target()`, `face_initial()`

### エンドポイント
- `/` : HTML UI
- `/cmd?vx=&vy=&om=&spd=` : フォールバック
- `/ws` : WebSocket
- `/stop` : 即時停止
- `/reset_estop` : E-Stop 解除
- `/reset_heading` : 現在の yaw を基準に
- `/face_initial` : 起動時の yaw を基準に (P制御で旋回)

### config.py 主要定数
```
WATCHDOG_MS=250, MAX_POWER=35000, MIN_CMD_INTERVAL_MS=20
HEADING_HOLD=True, KP_YAW=0.1, MAX_OMEGA_CORR=0.6, TURN_THRESHOLD=0.05
DRIVE_MODE="direct", ESTOP_PIN=None
```

---

## 7. BNO085 (bno08x.py)

```python
from machine import I2C, Pin
from bno08x import *
i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
bno = BNO08X(i2c, debug=False)
bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, 50)
bno.set_quaternion_euler_vector(BNO_REPORT_GAME_ROTATION_VECTOR)
roll, pitch, yaw = bno.euler   # yaw が方位
```

- I2C アドレス: 0x4A or 0x4B (自動検出)
- `enable_feature(report_id, freq)` でレポート有効化
- `euler` プロパティは `_quaternion_euler_vector` で設定したレポートを使用

---

## 8. 現在の状態・既知の問題

- **RC ヘディングホールド**: 振動/カクつきが課題。アイドル時は停止+ターゲット更新で対策済みだが、走行中の補正がまだ粗い可能性。KP_YAW の調整が必要。
- **MicroPython 互換性**: `bytearray.clear()` / `del` は未実装 → スライス代入で対応済み。`from x import *` は関数内不可。
- **Pico 2 W 直駆動**: MotorConfig.py を lib/ にコピー済み。センサ無効化前提。
- **テストスクリプト**: すべて BOOTSEL 待ち付き (bootseltest.py 方式)。

---

## 9. デプロイ方法

- **Thonny** (GUI): ファイルを Pico にドラッグ&ドロップ。main.py が自動実行。
- **mpremote** (CLI): `pip3 install mpremote` → `mpremote cp -r ...`
- Pico 2 W: main.py + rc/ + lib/
- Pico: main.py (uart_motor_test.py) + lib/ (MotorConfig, omni, UART_Pico)

---

## 10. よく使うファイルパス

| 用途 | パス |
|---|---|
| RC 計画書 | `Firmware/Pico2W/RC_PLAN.md` |
| RC エントリ | `Firmware/Pico2W/main.py` |
| RC 設定 | `Firmware/Pico2W/rc/config.py` |
| 安全層 | `Firmware/Pico2W/rc/safety.py` |
| サーバ | `Firmware/Pico2W/rc/server.py` |
| モータテスト (Pico) | `Firmware/Pico/tests/uart_motor_test.py` |
| P制御テスト | `Firmware/Pico2W/tests/p_control_yaw.py` (単独), `p_control_yaw_uart.py` (UART) |
| BNO テスト | `Firmware/Pico2W/tests/bno085_test.py` |