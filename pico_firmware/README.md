# pico_firmware

Raspberry Pi Pico W のファームウェア（MicroPython）。モーター・サーボ・エンコーダ・ToF・バッテリー電圧を扱い、
USB シリアルで `pico_bridge_node`（`eair_vehicle`）とやり取りする。

| ファイル | 内容 |
|---|---|
| `src/main.py` | 本体（MicroPython 専用） |
| `src/wheel_speed_ctrl.py` | 車輪速度の閉ループ制御（W-11R）。MicroPython と CPython の両方で動く純ロジック |
| `src/bumper.py` | バンパー（接触スイッチ）の判定（W-8-4b）。MicroPython と CPython の両方で動く純ロジック |
| `test/` | `wheel_speed_ctrl.py` / `bumper.py` / サーボ角度補正（W-13-8）の pytest（CI の `pytest` ジョブの一部） |

## 書き込み

```bash
pip install --user mpremote
mpremote connect /dev/ttyACM0 cp pico_firmware/src/main.py :
mpremote connect /dev/ttyACM0 cp pico_firmware/src/wheel_speed_ctrl.py :   # W-11R を使う場合
mpremote connect /dev/ttyACM0 cp pico_firmware/src/bumper.py :             # バンパーを使う場合（W-8-4b）
mpremote connect /dev/ttyACM0 reset
```

書き込む前に `pico_bridge_node` を止めること（シリアルを掴んだままだと書き込めない）。

## シリアルコマンド（ホスト → Pico）

| コマンド | 意味 |
|---|---|
| `M,L:<-100..100>,R:<-100..100>` | モーター出力を直接指定（従来）。受けると速度制御を降りる |
| `V,L:<rps>,R:<rps>` | 車輪の目標回転数（W-11R）。`wheel_speed_ctrl.py` が無ければ断って止める（`STATUS:NO_VC`） |
| `VCFG,kp:<v>,ki:<v>,...` | 速度制御のゲインを書き込みなしで変更（キーは `SpeedControlConfig` の属性名） |
| `VC_RESET` | 速度制御のフェイルセーフ（fault）を解除 |
| `S,P:<deg>,T:<deg>` / `ENC_RESET` / `ENC_CFG,...` / `STOP` / `PING` | サーボ・エンコーダ・停止・疎通 |

モーター指令が 500ms 途絶えると止まる（ウォッチドッグ）。

## テレメトリの `VC:` 欄（W-11R）

`NA`＝`wheel_speed_ctrl.py` が無い / `OFF`＝速度指令を受けていない / `ON`＝速度制御中 /
`FAULT_L` `FAULT_R` `FAULT_LR`＝フェイルセーフ発動（出力が高いのにエンコーダが回らない状態が1秒続いた）。
fault 中は予想出力だけの開ループで動き、`pico_bridge_node` は出力直接指定へ戻して LINE 通知する。

`pico_bridge_node` の `wheel_speed_control` は既定 true。`wheel_speed_ctrl.py` を書き込めば速度制御になり、
書き込まなければ（`VC:NA` か VC 欄なし）従来の出力直接指定のまま動く。止めたいときは
`ros2 param set <ns>/pico_bridge_node wheel_speed_control false`（実行中に切り替わる）。

## バンパー（W-8-4b → W-8-4e）

4分割の角丸バンパー（`hardware/chassis/bumper/README.md`）。入力は6本で、上段・下段のタクトスイッチ（計16個）を入力ごとに**並列**につなぐ
（どれか1個でも押されたら入る。段の区別はしない。2026-12-22）。

| ビット | GPIO | 入力 | つなぐスイッチ |
|---|---|---|---|
| 0 | GP15 | 正面 | 上下段の前左・前右の4個 |
| 1 | GP14 | 前左の角 | 上下段の角の2個 |
| 2 | GP16 | 前右の角 | 上下段の角の2個 |
| 3 | GP19 | 後左の角 | 上下段の角の2個 |
| 4 | GP20 | 後右の角 | 上下段の角の2個 |
| 5 | GP21 | 真後ろ | 上下段の後左・後右の4個 |

- タクトスイッチは押すと導通する **NO 型**で、GND へつなぐ（Pico の内部プルアップ）。普段は HIGH、押されると LOW（`BUMPER_ACTIVE_LOW = True`）。
- ⚠ **NO 型なので、線が切れると押されても反応しない。** 起動時に各入力を手で押して、テレメトリの `BUMP:` の該当ビットが立つことを確かめる。
- **`USE_BUMPER` は既定 False。** 配線したスイッチの行だけ `BUMPER_SWITCHES` に残してから True にし、`bumper.py` も書き込む。
- 押された瞬間はハード割り込みで PWM を 0 にする。その後は、**押された瞬間の動きから決めた面へ押し付ける指令だけ**を止め続ける
  （例: 左旋回中に左前の角 → 左旋回だけ止まる。止まっているときに角 → 後退だけ通る）。押下は即時、解除は 50ms 連続で判定。
  規則の全文 → `docs/design_notes.md` W-8-4e。
- テレメトリ `BUMP:<マスク>`（前回送信以降に押されたビットを含む）。`NA`＝使っていない。
  `STATUS:BUMP_STOP`＝押された面へ押し付けていたので止めた / `BUMP_BLOCK`＝その向きの指令を断った。
- ホスト側: `pico_bridge_node` が `pico/bumper` を出し、同じ規則で指令を止めて GUARD の信号（`blocked_kind=bumper`）に合流させる。
  `bumper_evidence_node`（`hardware_bringup` の `bumper_evidence:=true`）が当たった場所を地図へ焼き込む。
  種類と担当点は `robot_geometry.yaml` の `bumper_contact_*`（並び＝ビット番号。`BUMPER_SWITCHES` と同じ値にする、テストが突き合わせる）。

## ROS2 からの操作（`pico_bridge_node` 経由、W-11R）

| トピック | 型 | 用途 |
|---|---|---|
| `pico/wheel_speed_state` | `std_msgs/String`（出力） | 例 `VC:ON MODE:velocity`。`MODE` はホストが速度指令を使っているか（`velocity` / `pwm`） |
| `pico/vc_reset` | `std_msgs/Bool`（入力） | `true` で fault を解除（`VC_RESET` を送る） |
| `pico/vc_cfg` | `std_msgs/String`（入力） | 例 `kp:0.10,ki:0.8`。ゲインを書き込みなしで変える（`VCFG,...` を送る。再起動で既定値に戻る） |



## サーボ角度の補正（W-13-8）

サーボは指令した角度より多く回る（2026-11-05 実機: pan は約 1.26 倍、tilt は約 1.18 倍＝暫定）。`main.py` の
`PAN_ACTUAL_PER_CMD` / `TILT_ACTUAL_PER_CMD`（実角度 ÷ 指令の比）を書くと、欲しい角度を比で割って指令する。

- **既定は 1.0（補正なし）**。0.5〜2.0 の外の値は黙って無視される（補正されない）。
- 倍率は `camera_info` の K に依存した値なので、物理的な角度測定で確かめてから書き換える（W-13-8b）。
- **書き換える順番**: ① `main.py` を Pico へ書き込む → ② そのあとで `follow_v0.yaml` の `pan_kp` を上げる
  （`turret_gains_logic.derive_gains(effective_plant_scale(測定値, 書いた係数), ...)` で計算。1.26 なら 50→63）。
  逆の順だと位相余裕が 27° まで下がり振動しうる。
- ロールバックは係数を 1.0 に戻して再書き込み（`pan_kp` は先に 50 へ戻す）。
