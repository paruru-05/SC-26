# Web RC Plan — Motors Only, Robust (Pico 2 W)

> 対象: `/Firmware/Pico2W`。モータ駆動のみ（センサ類は使わない）。
> 目的: ブラウザからラジコン操作。接続が不安定でも破損・暴走しない堅牢設計。
> 状態: 計画段階（実装未着手）。

---

## 0. ゴールとスコープ

- **ゴール**: スマホ/PCのブラウザからオムニ4輪を操作できるWeb RC。
- **スコープ内**: APモードWebサーバ、ジョイスティックUI、WebSocket + HTTPフォールバック、モータ駆動、安全機構。
- **スコープ外**: センサ（IR/BNO/超音波/OLED）、キック、ドリブラー、テレメトリ表示（将来追加可）。
- **非機能**: 接続断・再接続・例外・高負荷でもモータが安全側へ倒れること。暴走時間 ≤ 250 ms。

---

## 1. アーキテクチャ

```
[Browser (HTML/JS)]  --Wi-Fi-->  [Pico 2 W]
                                 ├── network (AP_IF)  "Pico2W-RC"
                                 ├── HTTP server (port 80)  -> HTML配信 / /cmd フォールバック
                                 ├── WebSocket /ws         -> 低遅延コマンド
                                 ├── Command parser/validator
                                 ├── Safety layer (watchdog, E-stop, clamp)
                                 └── Motor driver (PWM)  --(option)--> UART -> Pico motor board
```

- 1プロセス・単一イベントループ (`select.poll` ノンブロッキング)。
- モータ操作は必ず Safety layer を経由。UI/ネットワークコードから直接PWMを触らない。

---

## 2. ハードウェア制約と駆動モード

### 2.1 選択: Pico 2 W 単独駆動（Web + モータを1ボードで）

- Pico 2 W は Pico とピン互換。`MotorConfig.py`（Pin0-11）がそのまま動作する。
- モータテストコードが Pico 2 W 上で動作確認済み:
  ```python
  from MotorConfig import *
  import omni
  o = omni.Omni(EN_LIST, PH_LIST)
  o.move(1, 0, 35000, 0)
  ```
- センサ類（IR/BNO/OLED/ADC）を無効化すれば Pin0-11 がモータ専用になり、競合なし。
- 1ボード構成のため配線・デバッグが単純。UART経由の2ボード構成は不要（将来拡張として残す）。

### 2.2 推奨: モータ抽象レイヤで両対応

`motor_backend.py` を導入し、`DRIVE_MODE` フラグで切替:

| モード | 用途 | バックエンド |
|---|---|---|
| `direct` | ベンチ試作 | Pico 2 W のPWM (要ピン再割当) |
| `uart`   | 実機 | 既存 `UART_2W` → Pico |

- デフォルトは `direct`（単独ボード）。`uart` は将来の2ボード構成用に残す。
- Safety layer はバックエンドに依存しない（共通インターフェース `move(vx,vy,omega,power)` / `stop()`）。

---

## 3. 通信設計

### 3.1 ネットワーク
- APモード固定: SSID `Pico2W-RC`, パスワード設定可, IP `192.168.4.1`。
- DHCPはMicroPythonデフォルトを使用。
- AP起動失敗時はリトライ (3回) → 失敗したらLED点滅 + シリアル出力。

### 3.2 プロトコル
- **WebSocket `/ws`**: メイン経路。テキスト `"vx,vy,om,spd"` (例 `0.50,-0.30,0.10,0.60`)。
- **HTTP `/cmd?vx=..&vy=..&om=..&spd=..`**: フォールバック（WS切断時）。100ms間隔。
- **HTTP `/`**: HTML配信。`/stop` (POST/GET) で即時停止。
- **Ping/Pong**: WS ping (opcode 0x9) に pong 応答。クライアント側も30sで再接続。

### 3.3 フレーム/コマンド仕様
- vx, vy, om ∈ [-1.0, 1.0]
- spd ∈ [0.0, 1.0]
- 受信値は必ずクランプ。NaN/Inf/パース失敗は **無視**（前回値を維持しない、停止扱いにしないがカウント）。
- 1コマンドの最大長 64 byte。超過は切断。

---

## 4. 安全・堅牢性機構

### 4.1 ウォッチドッグ（二重）
1. **クライアント→デバイス**: 最終コマンド受信時刻 `_last_cmd_ms`。`WATCHDOG_MS = 250` 超過で `stop()` + `_cmd_stopped=True`。復帰時は `_cmd_stopped` クリア。
2. **デバイス→モータ (uartモード)**: 既存プロトコルの `command_timeout_ms=30` を利用。Pico側がタイムアウトで停止。
3. **Wi-Fiリンク断**: `link_alive` 相当。APクライアントがいなければアイドル停止。

### 4.2 入力検証
- `try/except` でパース。例外時は該当コマンド破棄、カウンタ増加。
- 範囲クランプ `min(1.0, max(-1.0, x))`。
- `spd <= 0` または全軸0 → `stop()`。
- レート制限: モータ更新は最小 20ms 間隔（PWM更新のデバウンス）。

### 4.3 E-Stop
- ハード: GPIOボタン（例 Pin10）を `Pin.IRQ_FALLING` で監視 → 即 `stop()` + `_estop=True`。解除はリセット or 明示コマンド。
- ソフト: UIの「全停止」ボタン、`/stop` エンドポイント、ウィンドウblur、ページ離脱 (`beforeunload`)。
- `_estop=True` 中はモータコマンドを無視（0のみ受け付け）。復帰は `/reset_estop` または再接続。

### 4.4 失敗時の縮退
- モータPWM例外 → `stop()` + エラーログ + 50ms待機。連続失敗3回で `direct` バックエンド無効化（`uart` へフォールバック）。
- ソケット例外 → クライアント切断扱い、`close_client`。
- メインループ例外 → `stop()` + 50ms sleep（暴走防止）。ログ出力。

### 4.5 スルーレート（任意、Phase 2）
- 加速を `MAX_ACCEL` で制限し、急発進を防止。初期は無効（シンプル優先）。

### 4.6 電源/リセット
- 起動時モータ `stop()` + PWM duty 0 を保証。
- `__del__`/`atexit` 相当で停止（MicroPythonでは `try/finally`）。

---

## 5. 状態機械

```
BOOT -> AP_UP -> IDLE (motors stopped)
IDLE --(valid cmd)--> RUNNING
RUNNING --(watchdog timeout)--> IDLE
RUNNING --(estop)--> ESTOP
ESTOP --(reset)--> IDLE
ANY --(exception)--> FAULT (motors stopped, log) -> IDLE after 1s
```

状態はグローバル `_state` で管理。UIに状態を返す（WSで `"state:IDLE"` 等、任意）。

---

## 6. ファイル構成

```
Firmware/Pico2W/
├── lib/                      (既存)
├── rc/                       (新規)
│   ├── main.py               # エントリポイント: AP起動, ループ
│   ├── server.py             # HTTP/WS サーバ, poll ループ
│   ├── protocol.py           # コマンドパース/検証
│   ├── safety.py             # watchdog, estop, clamp, state
│   ├── motor_backend.py      # direct/uart 抽象
│   ├── web_ui.py             # HTML文字列 (net.pyから移植・整理)
│   └── config.py             # 定数 (SSID, WATCHDOG_MS, MAX_POWER, ...)
└── tests/
    └── (既存 net.py は rc/ へ移行後に削除予定)
```

- `main.py` は `import rc.main` で起動できるようにする（`main.py` を root に置く案も可）。
- 1ファイル200行以内を目安に分割（MicroPythonのメモリ制約）。

---

## 7. 設定定数 (config.py)

```python
SSID = "Pico2W-RC"
PASSWORD = "password123"        # 8文字以上
IP = "192.168.4.1"
PORT = 80
WATCHDOG_MS = 250
CLIENT_SWEEP_MS = 5000
CLIENT_TIMEOUT_MS = 15000
MAX_POWER = 20000              # duty (0..65535)。初回は低め
MIN_CMD_INTERVAL_MS = 20
MAX_CMD_LEN = 64
RX_BUF_LIMIT_WS = 2048
RX_BUF_LIMIT_HTTP = 8192
DRIVE_MODE = "direct"          # "direct" | "uart" (単独構成なので direct がデフォルト)
UART_CMD_TIMEOUT_MS = 30
ESTOP_PIN = None               # 例: 10 (directモード時)
```

---

## 8. 実装フェーズ

| Phase | 内容 | 完了条件 |
|---|---|---|
| P1 | config + safety + motor_backend(uart) + 最小HTTP(/cmd) | ブラウザから停止/前進ができる |
| P2 | WebSocket + HTML UI移植 | ジョイスティックで操作可能 |
| P3 | watchdog/estop/入力検証の堅牢化 | 接続断で250ms以内に停止 |
| P4 | directモード + ピン再割当 (任意) | ベンチで直接駆動 |
| P5 | テスト/チューニング + net.py整理 | 繰り返し接続断で暴走なし |

---

## 9. ベンチテストチェックリスト

- [ ] AP起動 → スマホ接続 → ページ表示
- [ ] WS接続/切断/再接続 (5回連続) で暴走なし
- [ ] ブラウザタブを閉じる → 250ms以内停止
- [ ] Wi-Fiを機内モード → 停止
- [ ] 不正入力 (`vx=abc`, 超大値, 長大文字列) でクラッシュなし
- [ ] E-Stop ボタン → 即停止、復帰までコマンド無視
- [ ] 連続10分運転でメモリリーク/断線なし
- [ ] UART断 (uartモード) で Pico 側も停止

---

## 10. リスクと対策

| リスク | 対策 |
|---|---|
| MicroPythonメモリ不足 | HTMLを別ファイル/圧縮、モジュール分割、`gc.collect()` |
| pollブロック | 全ソケット non-blocking、recvは EAGAIN 処理 |
| WSフレーム断片化 | バッファ蓄積 + parse_ws ループ |
| PWM更新競合 | 単一ループ内で順次処理、割り込み不使用 |
| 電源ノイズによるリセット | 起動時 stop()、ウォッチドッグ有効化 |
| AP接続数超過 | listen backlog 5、クライアント上限 4 |

---

## 11. 未決事項

- ~~directモードのピン割当~~ → MotorConfig.py の Pin0-11 をそのまま使用（決定済み）。
- パスワード/SSID の最終値。
- MAX_POWER の最終値（モータ・ギア比依存）。テストコードでは 35000 を使用。
- E-Stop 物理ボタンの有無。

これらは実装フェーズで確定する。