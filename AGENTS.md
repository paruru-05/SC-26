# SC-26 共通ガイド

ロボカップ用ロボット SC-26 のリポジトリ。MicroPython ファームウェア（Pico / Pico 2 W）と KiCad 基板データを含む。
セッションは分けてよい。このファイルだけが全セッションの共通前提として読み込まれる。

## 詳細ドキュメントは必要なときだけ読む

- `Firmware/Pico2W/HANDOFF.md` — ピン配置、UART フレーム、BNO085、既知の問題、デプロイ手順。ファームウェアを変更する前に読む。Web RC の章は RC を使うときだけ読む。
- `Firmware/Pico2W/RC_PLAN.md` — Web RC（オプション）の設計意図と安全要件。`rc/` を変更するときに読む。
- `Firmware/free_pins.md` — 空きピン。ピン割当を変えるときに読む。
- `README.md` / `README_legacy.md` — 古い可能性がある。部品の真実は `PCB_Parts/**` の現行 KiCad ファイル。

これらを常時コンテキストに入れない。作業対象が決まってから、該当ファイルだけ開く。

Web RC（`Firmware/Pico2W/rc/`）は全ファームウェアの前提ではない。IRC 追従や単独走行など RC を使わない構成もある。`rc/` を触るときだけ `Firmware/Pico2W/rc/AGENTS.md` の追加ルールが読み込まれる。

## 守るルール

- モータ出力は常に安全側へ倒す。非常停止やタイムアウトを勝手に無効化しない。
- MicroPython 制約: `bytearray.clear()` / `del` は使わずスライス代入を使う。関数内で `from x import *` を使わない。1 ファイルはおおよそ 200 行以内。
- 生成物・製造データを直接編集しない: `PCB_Parts/**/jlcpcb/**`（Gerber / CPL / BOM）、`*.kicad_pcb_bak`。基板の変更は `.kicad_sch` / `.kicad_pcb` 側で行う。
- `Firmware/Pico2W/tests/` のスクリプトは BOOTSEL 待ち付き。実行前にデバイスの状態を確認する。
- 報告では、影響するボード（Pico / Pico 2 W）と起動エントリ（例 `main.py` / `main_circle.py` / RC 利用の有無）を明示する。実機未検証ならその旨を添える。
