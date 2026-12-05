# Web RC（`rc/`）だけのルール

Web RC は SC-26 のオプション構成。IRC 追従や単独走行など、RC を使わないファームウェアには適用しない。

- モータ操作は必ず `Firmware/Pico2W/rc/safety.py` を通す。UI / ネットワーク層から直接 PWM を触らない。
- `safety.py` のウォッチドッグ（250 ms）、E-Stop、入力クランプ、NaN / Inf 拒否を維持する。
- `Firmware/Pico2W/rc/motor_backend.py` は `direct` / `uart` の抽象レイヤ。バックエンド非依存の `move(vx, vy, omega, power)` / `stop()` を保つ。
- 受信コマンドは `Firmware/Pico2W/rc/protocol.py` で検証してから安全層へ渡す。
- 細かい定数・プロトコル・既知の問題は `Firmware/Pico2W/HANDOFF.md` と `Firmware/Pico2W/RC_PLAN.md` を、必要なときだけ読む。
