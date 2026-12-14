# Tab5×2 ミニカー・レース

M5Stack Tab5を2台使ったレースゲーム。平面に置いたTab5に道路を表示して
実物のミニカーを載せ、奥に立てたもう1台に前方の景色を表示する。
ミニカーは画面に対して固定で、世界（道路）の方がスクロールする。

> **状態：ファームウェアは実機未検証。** シミュレーション・描画・
> リンク・HID解析のコアはホストテスト済み（`host_test/`）。
> 表示初期化・USBホスト・タッチは実機での確認待ち
> （詳細は [docs/design.md](docs/design.md) §8）。

*A two-Tab5 minicar race game for M5Stack Tab5 (ESP32-P4): one unit lies
flat showing the scrolling road under a real minicar (car fixed, world
moves), the second stands upright showing the forward view. Road edges
match exactly at the seam between screens. Units sync game state over a
Port A Grove cable repurposed as a 2 Mbps UART link. USB HID gamepad
with analog steering. Firmware not yet verified on hardware; core logic
is host-tested.*

## 遊び方（想定）

1. 2台のTab5をPort A（Grove）ケーブルでつなぐ。
   **赤い5V線は接続しない**（3線ケーブルにするか赤線を抜く）。
   各台は自分のUSB／バッテリーで給電する。
2. 平面側の台にUSBゲームパッドをつなぐ。
3. 両台の電源を入れる。役割（平面／前面）は自動交渉される。
   平面側の画面の枠に合わせてミニカーを置く。
4. カウントダウン後スタート。3周でフィニッシュ。

相手が見つからない場合は単体モード（平面ビューのみ）で起動する。

### ゲームパッド割り当て

| 操作 | 割り当て |
|---|---|
| ステアリング | 左スティックX（アナログ） |
| アクセル | 右トリガー（軸）／右スティック上／Aボタン |
| ブレーキ・後退 | 左トリガー（軸）／右スティック下／Bボタン |
| スタート（フィニッシュ後の再走） | Start/Menuボタン |
| リセット | Back/Selectボタン |
| オートパイロット切替 | Yボタン |
| FPS表示切替 | Xボタン |

ボタン番号はパッドによって異なる場合がある。HIDレポートディスクリプタを
汎用解析するので、汎用HIDパッド／DualShock・DualSense系を想定。
Xboxコントローラの一部はUSB時にHIDでないプロトコル（GIP）を使うため
動かない可能性がある。動作確認したパッドはここに追記する。

## 必須条件（設計の核）

1. 継ぎ目で両画面の道路端が一致する（誤差0pxをホストテストで確認）。
2. ミニカーは平面側Tab5に対して完全固定。世界が動く。
3. ロールはステアリングと反対側（外側）。アクチュエーターは使わず、
   地平線の傾き等の視覚効果のみ。
4. 空間シミュレーション（レール式でない）。コース外にも走れる
   （芝生・駐車場・連絡路）。

## リポジトリ構成

```
prototype/    Web試作（ブラウザで開ける単一HTML）
firmware/     ESP-IDFプロジェクト（Tab5 / ESP32-P4）
  main/
    race_core.*    コース＋空間シミュレーション＋レース進行
    render.*       スパン描画（継ぎ目投影、HUD）
    link_proto.*   Port A UART状態同期（36Bパケット、役割交渉）
    hid_gamepad.*  HIDディスクリプタ解析＋パッドデコード
    app_main.c     役割交渉、メインループ、入力統合
    display_tab5.* 表示（BSP委譲、PPA 2倍拡大）※実機未検証
    usb_gamepad.*  USBホストHID接続 ※実機未検証
host_test/    ホストテスト（gccのみで実行可）
docs/         設計ドキュメント
```

## ビルド

### ホストテスト（実機・ESP-IDF不要）

```sh
make -C host_test run
```

シミュレーション完走、コース外走行、継ぎ目一致、リンク往復、
HID解析、描画ベンチマークを検証する。

### ファームウェア

ESP-IDF v5.4以降（v5.5.2でビルド確認済み）、ターゲット `esp32p4`。
依存コンポーネントは `firmware/main/idf_component.yml` でバージョン固定している
（未固定だと `esp_lvgl_port` 2.9系がv5.5.2でコンパイルできない）。

```sh
cd firmware
idf.py set-target esp32p4
idf.py build
idf.py -p <PORT> flash monitor
```

同じイメージを両台に書き込む。役割を固定したい場合は
`idf.py menuconfig` の「Tab5 minicar race」→役割希望、または
NVSキー `tab5race/role_pref`（1=FLAT, 2=FRONT）で指定する。

主な設定（menuconfig）：

- `TAB5_RACE_USE_BSP`：BSP経由の表示初期化（無効時はヘッドレス）
- `TAB5_RACE_USE_PPA`：PPAによる640×360→1280×720拡大
- `TAB5_RACE_USE_USB_HID`：USBホストHIDゲームパッド
- `TAB5_RACE_LINK_BAUD`：Port Aリンク速度（デフォルト2Mbps）

## リンク仕様（要約）

- Port A信号線（黄=GPIO53、白=GPIO54）をUARTに転用。
  FLATは黄TX／白RX、FRONTは白TX／黄RXと逆割り当てにすることで、
  ストレートのGroveケーブルで対向接続できる。
- 36バイト状態パケットを60Hz送信（2,160 B/s、伝送遅延0.18ms）。
  画像は送らない。各台がローカル描画する。
- 詳細とI2C比較は [docs/design.md](docs/design.md) §5。

## 現在の状態

- ✅ Web試作（空間シミュレーション、継ぎ目一致、固定ミニカー、外側ロール）
- ✅ ファームウェアのコア移植＋レース進行（カウントダウン／周回／フィニッシュ）
- ✅ ホストテスト全通過（描画ベンチマーク含む）
- ⏳ 実機検証：表示初期化（パネル3種対応はBSP委譲）、PPA拡大、
  USBゲームパッド、タッチ、UARTリンク、実機FPS
