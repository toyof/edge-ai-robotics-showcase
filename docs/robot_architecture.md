# Robot Architecture

本ドキュメントは **Human Following Robot Car の詳細アーキテクチャ**を説明する。

対象範囲

* ROS2 ノード構成（3層アーキテクチャ）
* AI モード排他制御（Lifecycle ノード管理）
* 知覚・制御パイプライン
* MCU 通信プロトコル
* センサーフュージョン
* 安全設計

---

# 1 System Overview

ロボットは **3層アーキテクチャ + AI 頭脳層**で設計されている。

```
┌─────────────────────────────────────────────────┐
│  第3層: AI 頭脳層（ai_core_managers.launch.py）  │
│  speech_io / LLM / YOLO追従 / YOLO-World        │
└───────────────────┬─────────────────────────────┘
                    │ /state_manager/command
┌───────────────────▼─────────────────────────────┐
│  第2層: 自律移動層（autonomy.launch.py）          │
│  SLAM Toolbox / Nav2 / AMCL                     │
└───────────────────┬─────────────────────────────┘
                    │ /cmd_vel / /scan_*_filtered
┌───────────────────▼─────────────────────────────┐
│  第1層: ハードウェア層（hardware_bringup.launch.py）│
│  カメラ / LiDAR / IMU / Pico W 通信 / オドメトリ  │
└─────────────────────────────────────────────────┘
```

---

# 2 Hardware Architecture

```
Jetson Orin Nano (8GB)
      │
      │ USB Serial (UART)
      ▼
Raspberry Pi Pico W
      ├── PWM → BTS7960 Motor Driver → 4WD Motors
      ├── PWM → Pan-Tilt Servo (Turret)
      ├── I2C → VL53L0X ToF Sensor
      └── GPIO → Quadrature Encoder ×4

USB Camera (on Turret) → Jetson (UVC)
YDLIDAR Tmini-Plus      → Jetson (USB)
ICM-20948 IMU           → Jetson (I2C)
```

### Jetson 役割

* TensorRT AI 推論（人の位置・距離・見た目を 1 本で出す統合モデル。YOLOv8 / Depth Anything V2 / YOLO-World は戻し方を使うとき）
* ROS2 ノード実行
* Nav2 ナビゲーション
* LLM 推論（llama-server: Qwen2.5 1.5B）
* 聞き取り・LLM・声は `voice_one`（whisper.cpp / llama.cpp / piper-plus、既定）。従来の faster-whisper / llama-server / Open JTalk は `VOICE_ENGINE=classic`

### Pico W 役割

* PWM 生成（モーター・サーボ）
* エンコーダ読み取り
* ToF 距離測定
* UART ウォッチドッグ安全制御

---

# 3 第1層: ハードウェア層（hardware_bringup.launch.py）

```
YDLIDAR Tmini-Plus ──→ /scan ──→ scan_filter_node ──┬─→ /scan_body_filtered
                                                     │    (自車体のみ除去。cmd_vel
                                                     │     直接駆動の安全チェック用)
                                                     └─→ /scan_target_filtered
                                                          (自車体+追従対象を除去。
                                                           SLAM/AMCL/コストマップ用)

ICM-20948 ──→ imu_node ──→ /imu/data
                   │
                   ▼
           imu_filter_madgwick ──→ imu_yaw_aligner ──→ /imu/data_aligned

pico_bridge_node ──→ /pico/rev_*        (エンコーダ生値)
                 ──→ /pico/tof_m        (ToF距離 [m])
                 ──→ /pico/servo_state  (サーボ角度)
                 ←── /cmd_vel          (速度指令)
                 ←── /pico/servo_target (サーボ目標)

wheel_odom_node (/pico/rev_* + 速度依存補正) ──→ /wheel_odom

laser_odom_node (/scan_target_filtered + /imu/data_aligned + /wheel_odom、既定 true で起動、N24-68)
  ──→ /laser_odom, /laser_odom/motion_evidence  (並進限定・観測専用。EKFへは未接続)

ekf_filter_node (/wheel_odom + /imu/data_aligned) ──→ /odometry/filtered → Nav2

foxglove_bridge（既定 true で起動、N-VIZ-1。Lichtblick 単一画面UIのWebSocket出口 :8765）
  ⇄ 全トピック・サービス・パラメータ（クライアントが購読したものだけ配信）
  ⚠ 既定 foxglove_allow_control:=true は無認証で /cmd_vel 等の publish を許可する（→ docs/safety_architecture.md §3.1）

ai_perception_container（常駐 ComposableNodeContainer）
  └── v4l2_camera ──→ /image_raw + /camera_info
  └── format_converter ──→ /image (rgb8)
  └── format_converter_bgr ──→ /apriltag/image_bgr (bgr8, AprilTag向け系統)
  └── rectify_node ──→ /apriltag/image_rect + /apriltag/camera_info_rect
  └── [YOLO/Depth ノードは yolo_follow_node 起動時に動的注入]
```

`format_converter_bgr` + `rectify_node` は AprilTag自己位置推定（`todo/apriltag_localization.md`）向けに追加。
YOLO用の `format_converter`（rgb8）とは別系統にして影響を分離している。RectifyNode の入力は
`nitros_image_bgr8` を要求するため bgr8 変換が必要。`apriltag_ros` 自体はこのコンテナには含めず、
`/apriltag/image_rect` + `/apriltag/camera_info_rect` を購読する別プロセスとしてセッション単位で起動する
想定（フェーズ5 `apriltag_slam_session_node` / `apriltag_nav_session_node`）。GPU版の `isaac_ros_apriltag`
は未導入（ワークスペースには `isaac_ros_apriltag_interfaces` のみ存在）で、低頻度用途のため当面CPU版
`ros-humble-apriltag-ros`（インストール済み）を使う方針（2026-07-07）。

### C++ コンポーネント（eair_ai_vision）

- `AISpatialEstimatorNode` と `TensorToDepthImageNode` は `ComposableNode` として `ai_perception_container` に内包される
- この 2 つと `BBoxOverlayNode`（枠を描いて JPEG を出す）は NITROS で受け、使う分だけ CPU へ写す（PA-C-5m。`vision_nitros:=false` で普通の ROS の形へ戻る）
- NITROS の部品どうしは部品側で intra-process を有効にしている。コンテナに渡した `use_intra_process_comms: True` は中の部品には効かない
- 深度スケール変換: `dist_m = scale_a * raw_val + scale_b`（現在: a=0.765, b=-1.667）
- `TensorToDepthImageNode` は1秒間引き（点群生成のCPU負荷軽減）

### ai_perception_container の動的注入設計

第1層の `ai_perception_container` に v4l2_camera が常駐する。
YOLO モード起動時は `yolo_object_follow.launch.py` が `LoadComposableNodes` で
YOLO/Depth ノードをコンテナに動的注入する。`format_converter` → エンコーダ → TensorRT → デコーダは NITROS のゼロコピー
（区間ごとの実測 → `local/person_multitask/docs/experiments.md` E15）。
YOLO cleanup 時に LoadComposableNodes が SIGINT を受け、コンテナからノードを解放。
v4l2_camera は生き続けるため DDS ゴーストパブリッシャー問題が発生しない。

---

# 4 第2層: 自律移動層（autonomy.launch.py）

```
/scan_target_filtered ──→ SLAM Toolbox (Online Async) ──→ /map + TF(map→odom)
/scan_target_filtered ──→ AMCL ──→ /amcl_pose (Nav モード)

/map ──→ map_harden_node ──→ /map_hardened（N24-54/55/57/59/60。狭所の未知セルを
                                占有へ変換 or ソフトコスト付与。costmap 側は
                                map_topic: /map_hardened を参照。
                                map_harden:=false でロールバック）

/scan_target_filtered ──→ corridor_width_monitor_node ──→ 通路幅プロファイル
                                切替（NARROW/WIDE、N22-5/N24-30。Nav2パラメータを
                                動的 set_parameters）

/odometry/filtered + /scan_target_filtered + /map(_hardened)
  → Nav2 (SmacPlanner2D + RegulatedPurePursuitController) → /cmd_vel
```

| mode | 起動内容 |
|------|----------|
| `slam` | SLAM Toolbox による地図作成（+ `mapping_lifecycle_node` によるGVD/Frontier自律探索、下記） |
| `nav`  | AMCL による自己位置推定 + ナビゲーション |

**GVD/Frontier 自律探索・人追従ロストリカバリ（`mapping_lifecycle_node`, `eair_navigation`）**:
mapping モードの地図拡張、および人追従ロスト時の Tier2 探索（→ CLAUDE.md §6.3）の両方を
`GateExplorer` 共有クラスが担う。GVD（一般化ボロノイ図）の骨格からフロンティア/ゲートを検出し、
GATE_TRAVERSAL（2レグ駆動）・エリアcommit/退役・スタック脱出などの状態機械で探索を進める
（あきらめ判断＝退役/ペナルティ/再武装は7層＋補2種、N24-74）。
`mapping_lifecycle_node` は自己位置ジャンプ検知（`MapOdomJumpMonitor`、N24-83、
§8参照）・探索正常完了時の既存マップNav2(AMCL)へのtag正対ハンドオフ
（N24-79、`tag_facing_enabled`既定 **true**、N24-79d）も担う。地図確率判定の占有閾値は `mapper_params_online_async.yaml` の
`occupancy_threshold: 0.25`（N24-80、既定0.1から変更。N24-99f で 0.4 へ緩めたが壁が薄くなり戻した）。取り込みは `minimum_travel_distance`／`_heading` 0.15（N24-99f、既定0.5）。
内部ロジックの詳細（パラメータ・状態遷移・ロールバック手段）→ `docs/mode_details.md`、
CLAUDE.md §6.4/§6.5/§6.7。

### Nav2 パラメータファイル

用途に応じて複数の yaml が存在する。

| ファイル | 用途 |
|---|---|
| `nav2_params.yaml` | 現用（`autonomy.launch.py` が参照） |
| `nav2_params-standard.yaml` | `nav2_params.yaml` と同内容のバックアップ |
| `nav2_params-smooth-run.yaml` | 滑らか走行チューニング版 |
| `nav2_params_local-only.yaml` | 人追従モード用（マップ不要・`global_frame=odom`・`bt_navigator`+`planner_server`+ローリングウィンドウ global_costmap を含む） |

- ローカルコストマップは2D（`use_3d_world: false`）
- Nav2は `/odometry/filtered` を使用（生ホイールオドメトリではない）。EKFをスキップするとナビゲーション不可
- カスタム Behavior Tree: `behavior_trees/navigate_w_recovery.xml`（壁際スタック対策・T-23）。リカバリ順序は **BackUp（0.15m/0.10m/s）優先 → Spin（spin_dist=0.4）→ Wait → Clear**。`nav2_params.yaml` の `bt_navigator > default_nav_to_pose_bt_xml` で絶対パス参照（install 先の share パス）
- **N24-43（2026-08-31）: `allow_unknown` はモードごとに出し分ける。** `localization=="amcl"`（既存マップでのnavのみ）は `planner_server.GridBased.allow_unknown` を `autonomy.launch.py` が実行時に `False` へ上書きする。`slam`/`local` は従来どおり `True`（探索は未知セルへゴールを置く前提のため）。汎用の `overrides`（ドット区切りキー→値）を `robot_identity.rewrite_params_file()` に追加した実装で、今後のモード別パラメータ切替もここを再利用する想定。

---

# 5 第3層: AI 頭脳層（ai_core_managers.launch.py）

## 5.1 ノード構成

| ノード | 種別 | 役割 |
|--------|------|------|
| `ai_mode_manager_node` | 常駐（Node） | AI モード排他制御・ブラックボード管理・Nav2 移動 |
| `speech_io_node` | 常駐（Node） | 聞き取り・声（既定は `voice_one` を起動して使う。classic は faster-whisper / Open JTalk）|
| `camera_snapshot_service_node` | 常駐（Node） | `/snapshot/camera/take` サービス（VLM 用）|
| `llm_agent_node` | **非常駐（LifecycleNode）** | Qwen2.5 1.5B / llama.cpp — 対話・コマンド判定 |
| `yolo_follow_node` | **非常駐（LifecycleNode）** | YOLOv8 人追従パイプライン |
| `yoloworld_node` | **非常駐（LifecycleNode）** | YOLO-World + Depth Anything V2 ゼロショット探索 |
| `localization_session_manager_node` | 常駐（Lifecycle、**排他制御対象外**） | Nav2/AMCL 地図確立の一元管理。AIモード切替を跨いでセッションを保持（詳細 → `mode_details.md`） |

## 5.2 AI モード排他制御（ai_mode_manager_node）

Jetson Orin Nano の 8GB メモリ制約のため、LLM・YOLO・YOLO-World は同時起動できない。
`ai_mode_manager_node` が以下の順序で排他切り替えを行う。

**2026-12-26 からの既定は「載せたままの切り替え」**（PA-C-5x）: 会話（`voice_one`）と追従は一度載せたら下ろさず、
activate / deactivate だけを呼ぶ。追従の部品は `follow/permit` が true の間だけ速度・首・ゴール・発話を出す。
以下の順序は、入れ替えが必要な場合（地図作り、空き不足、`KEEP_MODELS_LOADED=false`）の動き。
現在の既定の一覧 → [`mode_details.md`](mode_details.md)。

```
deactivate(current)
  → cleanup(current)          ← ROS2 Lifecycle: モデルをメモリから解放
  → echo 3 > /proc/sys/vm/drop_caches  ← OSレベルで強制的にページキャッシュを破棄（泥臭い）
  → configure(next)           ← 次のモデルをメモリにロード
  → activate(next)
```

> **なぜ drop_caches が必要か:**  
> ROS2 の `on_cleanup` でプロセスを終了しても、Linux のページキャッシュに
> モデルデータが残り続けることがある。LLM（~3GB）と YOLO（~1GB）を切り替える際、
> キャッシュが残っていると次モデルのロードで OOM が発生する。
> そのため `echo 3 > /proc/sys/vm/drop_caches` で OS に強制的にキャッシュを捨てさせている。

- configure タイムアウト: 120s（llama-server 起動考慮）、activate タイムアウト: 60s（初回モデル初期化考慮）
- deactivate/cleanup タイムアウト: 15s
- 遷移中: TTS が「モード変更中です」を非同期発話（UX 維持）
- 失敗時: IDLE に戻り「起動に失敗しました」を TTS
- drop_caches の実施タイミングはノードごとに異なる（重いモデルロード直前）: yolo_follow は `ai_perception_container` kill+sleep 直後、yoloworld は worker `Popen` 直前、llm は llama-server 起動直前（`process_utils.drop_page_cache()`）
- yolo / yoloworld が `deactivate:X` で停止した後は `ai_mode_manager_node` が自動で `activate:llm` を発行し LLM モードへ復帰する。ノード自身が終了する場合（yolo ストップワード・yoloworld タイムアウト/発見）はノード側が直接 `activate:llm` を publish するため二重起動にはならない

切り替えコマンド: サービス `mode/request`（`eair_interfaces/srv/SwitchMode`）に `"activate:llm"` 等を送ると、受付結果（`ACCEPTED` / 遷移中なら `BUSY` …）が返る。従来の `/state_manager/command` トピックも同じ受付判定を通る（断られても送り手には返らない）。**遷移は同時に1つだけで、遷移中の命令は並べずに即拒否する**（T-55、`docs/design_notes.md`）。

| サービス | 型 | 役割 |
|---|---|---|
| `mode/request` | `eair_interfaces/srv/SwitchMode` | 遷移命令（`activate:<mode>[:<object>]` / `deactivate:<mode>` / `stop` / `mode:auto\|manual`）と、副作用の無い問い合わせ `status`（受付中の命令・制御モード） |
| `mode/stop` | `std_srvs/srv/Trigger` | いま動いているモードを停止（標準型なので独自型が解決できない環境でも届く） |

| トピック | 型 | 役割 |
|---|---|---|
| `/state_manager/command` | `std_msgs/String` | 遷移コマンド（`"activate:llm"` 等）。LLM・他ノードの経路。受付判定は `mode/request` と共通 |
| `/status/lifecycle`（旧 `/state_manager/status`） | `std_msgs/String` | 走っているか＋どのモードか（`IDLE`/`TRANSITIONING`/`"ACTIVE:<MODE>"` → T-42で新設、T-52でACTIVE時にモード名付与へ変更）。QoS は transient_local depth=1。standalone 起動時は各 LifecycleNode 自身が publish |
| `/status/activity` | `std_msgs/String` | いま何をしているか `"<MODE>:<PHASE>[:<SUB>…]"`（`YOLO:TIER1` / `MAPPING:GATE_TRAVERSAL` / `LLM:READY`）。旧 `/follow/recovery_state` を置換。語彙と照合規則は `activity_vocabulary.py`（T-42b、CLAUDE.md §3.6）。**購読側は基本この1本で判定が閉じる**——`/status/lifecycle` を併せて見る必要があるのはフェーズが存在しない状態（どのモードも走っていない／切替中）を知りたいときだけ |
| `/speech/user_text` | `std_msgs/String` | speech_io_node → llm_agent_node（STT 認識テキスト） |
| `/speech/speak_command` | `std_msgs/String` | llm_agent_node → speech_io_node（TTS 発話） |
| `/speech/interrupt` | `std_msgs/String` | speech_io_node → llm_agent_node |
| `/speech/status` | `std_msgs/String` | speech_io_node の状態 |
| `/speech/last_response` | `std_msgs/String` | llm_agent_node の最終応答 |

**CUDA メモリ断片化の注意:** Jetson Orin Nano は CPU/GPU でメモリを共有。`ai_perception_container`
（NITROS/GXF）が先に起動して CUDA メモリを断片化させると、後から起動する llama-server が
compute buffer（~300MB）用の連続ブロックを確保できず OOM で失敗することがある。
LLM を `ai_perception_container` より先に起動するか、STT（~960MB）等が多くのメモリを
保持している状態で LLM を起動しない。コンテナ起動直後（メモリクリーンな状態）で
LLM を先に起動するのが最も確実。

**GPU ウォームアップ知見（2026-06-08 実証）:** cuDNN autotuning はプロセスメモリ内のみで、
プロセス間で引き継がれない。yoloworld の初回推論は常に ~8-15s かかる（2回目以降は 0.05s）。
サブプロセス方式・実 Lifecycle 方式いずれもウォームアップ効果なし。

## 5.3 ブラックボード（/tmp/robot_context.json）

AI ノード間の状態共有に使うファイルベースのブラックボード。

```json
{
  "current_state": "LLM_ACTIVE",
  "active_node": "llm",
  "task": null,
  "task_args": {},
  "target_object": null,
  "target_room": null,
  "target_coords": null,
  "scene_description": null,
  "last_updated": "2026-06-04T..."
}
```

## 5.4 音声対話フロー

```
[マイク]
  → speech_io_node (VAD → STT) → /speech/user_text
        ↓
  llm_agent_node (ウェイクワード検出 → LLM 推論 → コマンド判定)
        ├── /speech/speak_command → speech_io_node (TTS) → [スピーカー]
        └── /state_manager/command → ai_mode_manager_node (Lifecycle 制御)
```

ウェイクワード `ヘイロボ` 検出後 20s 間はウェイクワード不要。

---

# 6 知覚・追従パイプライン（YOLO モード）

`yolo_follow_node` の `on_configure` で `yolo_object_follow.launch.py` が起動する。

```
ai_perception_container へ LoadComposableNodes で動的注入:
  /image (rgb8)
    ├──→ yolo_encoder → yolo_tensorrt → yolo_decoder → /detections_output
    └──→ depth_encoder → depth_tensorrt (depth_tensor)
                             ├──→ ai_spatial_estimator → /ai/target_spatial (Point)
                             └──→ tensor_to_depth_image_node
                                     → /camera/depth/image_raw
                                     → point_cloud_xyz → /camera/depth/points

/detections_output
  → object_tracking_info_node → /object_tracking/info (ObjectTrackingInfo)
        ├──→ follow_goal_generator_node
        │       + /ai/target_spatial (最優先)
        │       + /pico/tof_m (第2優先、use_tof 既定 false)
        │       → NavigateToPose (Nav2) → /cmd_vel
        └──→ turret_tracker_node → /pico/servo_target (PID サーボ制御)
```

### 距離推定優先順位（N19-9a）

| 優先度 | ソース | 説明 |
|--------|--------|------|
| 1位 | AI深度 (`/ai/target_spatial`) | Depth Anything V2 メトリック深度。`ai_depth_min_m` 未満の生値は信頼しない |
| 2位 | ToF (`/pico/tof_m`) | 砲塔搭載 VL53L0X（ターゲット方向のみ、`use_tof` 既定 **false**） |
| 近距離クランプ | AI深度が `ai_depth_min_m` 未満・ToF も無効 | `ai_depth_min_m` にクランプした値を返す（正確な距離は不明だが「非常に近い」ことは確実） |
| フォールバック | いずれも無効 | `None` を返し呼び出し側で安全に停止させる |

**BBox高さ推定・固定値2mフォールバックはいずれも撤去済み**（2026-07-05）。前者は
対象物体のサイズが多様で「実物の高さは一定」という前提が成立せず大幅な過大推定を
起こし（実測: 1.9m先のぬいぐるみを15.25mと誤推定）、後者は対象を認識していても
常に2m先を狙って近づかない不具合の原因だった。

### サーボ角度考慮

砲塔（Pan-Tilt）の Pan 角度を `/pico/servo_state` から取得し、
2D 回転行列でゴール座標を base_link 基準に変換してから Nav2 へ送信する。

```python
pan_rad = math.radians(current_pan_deg)
x_base = x_turret * math.cos(pan_rad) - y_turret * math.sin(pan_rad)
y_base = x_turret * math.sin(pan_rad) + y_turret * math.cos(pan_rad)
```

### カスタムメッセージ: `ObjectTrackingInfo`

| フィールド | 型 | 内容 |
|---|---|---|
| `target_visible` | bool | ターゲット検出フラグ |
| `center_error` | float32 | 画像X中心からのズレ（正=左） |
| `center_y_error` | float32 | 画像Y方向のズレ（正=上） |
| `bbox_area_norm` | float32 | バウンディングボックス面積（正規化） |
| `confidence` | float32 | YOLO信頼度 |
| `tracking_id` | string | トラッキングID（ロックオン用） |

- `object_tracking_info_node` の追従モード: `/target_id` トピックでIDロックオン、空文字で最大面積モードに戻る。追従クラスは `target_class_ids` パラメータで指定（デフォルト: `["0", "person"]`）
- `follow_goal_generator_node` は `/object_tracking/goal_pose`（PoseStamped, goal_frame=odom）を `goal_update_rate_hz` ごとに publish する。`scan_filter_node` の Object filter がこれを購読して追従対象をスキャンから除外する
- ロスト時リカバリー（`recovery_mode` パラメータ）詳細 → [`../todo/object_tracking_recovery.md`](../todo/object_tracking_recovery.md)

---

# 7 YOLO-World 物体探索パイプライン（Step 4）

`yoloworld_node` の `on_configure` で YOLO-World + Depth Anything V2 をロード。
バックグラウンドスレッドで検出ループを実行（ROS スピンスレッドをブロックしない）。

```
1. ai_mode_manager_node がコンテキストから target_object を読み取る
2. yoloworld_node が YOLO-World でゼロショット検出
3. 検出 BBox 中心の深度 → 3D カメラ座標 → TF2 で map 座標変換
4. target_coords を context に保存
5. deactivate:yoloworld を publish → ai_mode_manager が Nav2 ゴール送信
```

---

# 8 センサーフュージョン

**Issue-21 / N21-2（2026-08-08）でヨー源を車輪からジャイロへ移した（gyro-odometry）。**
`wheel_odom_node` はもう姿勢（x/y/yaw）を積分・出力しない。EKF へは
「並進＝wheel_odom の vx のみ／回転＝IMU の vyaw のみ」を測定として渡し、
フィルタ側に積分させる（大域補正は map→odom＝AMCL/SLAM の仕事、REP-105の役割分担）。

```
wheel_odom_node (N21-3, 2スカラーへ減量)
  /pico/rev_* (エンコーダ生値) → dist_scale補正 → /wheel_odom
  ※ x/y/yaw は出力しない。pose は UNKNOWN_COV=1e6 で「値が無い」と宣言する
     （0を黙って出すと下流が原点と読む＝REP-105違反）

EKF (robot_localization, ekf.yaml)
  /wheel_odom       — vx のみ使用（imu0_differential: false, pose は全 false）
  /imu/data_aligned — vyaw のみ使用
  → /odometry/filtered → Nav2

laser_odom_node（N24-68, eair_vehicle。既定 true で起動する）
  並進限定レーザーオドメトリ。回転Δθはジャイロから既知として与え、
  scan-to-scanではなく「約1秒前のスキャン」（`baseline_sec` 1.0、N24-72）と
  突き合わせて並進2自由度の格子探索へ縮退。EKFへは繋がない（N24-68cで確定・観測専用）。
  「動いたか」は推定値ではなく2仮説（車輪の主張どおり動いた／並進していない）の
  対数尤度比で答え、`laser_odom/motion_evidence`（x=尤度比 / y=車輪の主張 / z=点数、
  0点は「証拠なし」）へpublish（N24-73）。判定（しきい値・デバウンス）は
  wheel_odom_node側の`LikelihoodStuckDetector`が持つ。
  ロールバック: hardware_bringup.launch.py の laser_odom:=false
  （2026-09-05、起動していないとスリップ検知translation軸が証言者を持たず常に無効になるため
  既定falseから変更。代償はCPU 1コア約31%＝全体約5%を常時負担）
```

### wheel_odom の距離スケール補正（wheel_odom.yaml 抜粋、N21-3）

エンコーダ counts→m の系統誤差を吸収するスカラーを速度で2点blendする。
`effective_tread` はスリップ検知でジャイロと比較するためだけに使い、姿勢には使わない。
**実測値はドライブトレインごとの校正値。別のロボットにそのままコピーしないこと。**

```yaml
v_scale_low: 0.10
v_scale_high: 0.30
dist_scale_low: 0.988
dist_scale_high: 1.144
effective_tread: 0.523
cov_vx: 0.001
```

### スリップ検出・修復

車輪空転（壁ドン空転＝ホイールは回るが車体は静止）を独立した軸で検知し、
検知したらその軸の測定を棄却（EMA も更新しない）。ヨーではなく**並進(vx)を汚す**（N23-5）。
**`slip_translation_enable`（N24-68dの瞬時速度比較軸）は既定 `false` のまま退役済み**
（しきい値0.05 m/sが推定器自身の分解能より細かく、ゲート閉中の沈黙を静止の証言と
読み違えていたため）。後継は下記「拘束検知」。

| 軸 | 判定 | 対応 |
|---|---|---|
| 回転（ホイール vs IMU） | 校正済みホイール角速度が `slip_w_wheel_high`(0.40 rad/s) 超過 かつ IMU角速度が `slip_w_imu_low`(0.15) 未満 | 回転のみ `self.theta` を IMU絶対yaw差分で置換 |
| 並進（報告速度） | 報告速度が `slip_reject_speed_mps`(0.15 m/s＝指令上限の1.5倍) 超過 | vx を棄却・EMA凍結（N23-5） |

| パラメータ | デフォルト | 意味 |
|---|---|---|
| `slip_detect_enable` | `true` | スリップ検出の有効/無効 |
| `slip_cov_vx_boost` | `20.0` | スリップ時の vx 共分散膨張倍率 |
| `slip_hold_duration` | `0.5` s | スリップ判定ヒステリシス時間 |
| `slip_imu_timeout` | `0.2` s | IMU データが古いとみなすタイムアウト |
| `slip_reject_speed_mps` | `0.15` m/s | 並進棄却の閾値（`0.0` でロールバック） |
| `slip_translation_enable` | `false`（退役、N24-70） | laser_odom併用の瞬時速度比較軸（旧・現在は下記の拘束検知へ移行） |
| `slip_min_dt` | `0.08` s（既定 `0.0`＝無効、ノード側で明示有効化、N24-90） | この秒数未満のサイクルはスリップ判定自体をスキップ。Picoエンコーダ更新が短間隔で連続すると量子化ノイズで `w_wheel`/`a_wheel` が非物理的な値へ跳ね上がり誤検知するため |

### 拘束検知（N24-70/N24-73）— 「車輪は進んだのに外界が動かない」

瞬時速度ではなく窓内の変位比・尤度比で「片輪衝突」「LiDARに映らない物への引っかかり」
という秒オーダーの持続的な拘束を検知する（`TranslationStuckDetector` /
`LikelihoodStuckDetector`、`wheel_odom_node`）。`stuck_detection.method: 'likelihood_ratio'`
が既定（2026-09-08実機検証のうえ`'ratio'`から切替済み。狭い部屋の通常直進で誤発火した
ため）。材料は `wheel_odom/forward_raw`（棄却前の前進速度）と
`laser_odom/motion_evidence` の尤度比。検知時は `wheel_odom/stuck`（slipとは別トピック）
→ vx棄却 ＋ `pico_bridge_node` で前進のみ `stuck_block_hold_sec`(1.0秒) ブロック
（旋回・後退は止めない）。ロールバックは `stuck_detection.enabled: false`。

### 不感帯補償中の車輪モデル信頼度宣言（N24-84/85）

`pico_bridge_node` の不感帯補償（§6.8、KICK/STALL/HOLD）は自身が出す指令なので、
その間「車輪が車体の代理にならない」ことは推論ではなく100%既知。`pico/deadband_state`
（String、`representative_deadband_state()`で左右を1本に畳む）を新設し
`wheel_odom_node`が購読、KICK/STALL/HOLD中は vx を `UNKNOWN_COV` でpublish（0ではない
——KICKが成功して実際に進んだ場合0も嘘）。`distrusted`判定はN23-5のスリップ速度ゲート
より**先に**評価する（N24-85。KICKのバーストがスリップゲートにも該当しやすく、順序を
誤るとUNKNOWN_COV保護が上書きされていた）。トピック途絶・陳腐化時はフェイルオープン
（車輪を信じる）。ロールバックは `deadband_distrust_enable: false`。

詳細 → CLAUDE.md §6.9、`docs/design_notes.md` N21-2/N21-3/N23-5/N24-68/N24-70/N24-72/N24-73/N24-84/N24-85。

---

# 9 Pico W 通信プロトコル

`pico_bridge_node.py` ↔ `pico_firmware/src/main.py` が共有する UART プロトコル。
**プロトコル変更時は必ず両方を同時に更新すること。**

## Jetson → Pico W（コマンド）

```
L:<value>,R:<value>\n
S:<pan_deg>,<tilt_deg>\n
```

| フィールド | 範囲 | 説明 |
|-----------|------|------|
| L / R | -100 〜 100 | 左右モーター出力 |
| S pan | -90 〜 90 | パン角度 (deg) |
| S tilt | 0 〜 90 | チルト角度 (deg) |

## Pico W → Jetson（テレメトリ）

エンコーダパルス差分・ToF 距離・サーボ状態をシリアルで返送。

**注意:** UART バッファは 4095 バイト。高頻度パブリッシュでオーバーフローのリスクあり。
詳細: [`docs/serial_deadlock_analysis.md`](serial_deadlock_analysis.md)

---

# 10 安全設計

| レイヤ | ノード | メカニズム | タイムアウト |
|--------|--------|------------|------------|
| ROS2 | `pico_bridge_node` | `/cmd_vel` ウォッチドッグ | 500 ms |
| MCU | Pico W ファームウェア | UART コマンドウォッチドッグ | 500 ms |

どちらのウォッチドッグもタイムアウトで `L:0,R:0` を送信してモーターを停止する。
ROS と MCU の二重停止機構により、片方が死んでもロボットが暴走しない。

---

# 11 制御周波数

| モジュール | 周波数 |
|-----------|--------|
| v4l2_camera | 10 Hz（v4l2-ctl で強制設定）|
| YOLO 推論 | ~10 Hz |
| Depth Anything V2 推論 | ~2-3 Hz（処理遅延 300〜500ms）|
| object_tracking_info_node | カメラ検出に同期 |
| follow_goal_generator_node | 追従トピックに同期 |
| pico_bridge_node（cmd_vel → UART） | 最大 10 Hz |
| Pico W メインループ | ~100 Hz |
| TF → SLAM | リアルタイム |

---

# 12 TensorRT エンジン

| ファイル | 用途 | 備考 |
|---------|------|------|
| `models/yolov8s.engine` | YOLOv8 人検出 | デバイス固有 |
| `models/depth_anything_v2_metric_hypersim_vits.engine` | Depth Anything V2 深度推定 | デバイス固有 |

`.engine` ファイルは GPU アーキテクチャ固有のため別の Jetson では再生成が必要。
`force_engine_update: False` で既存エンジンを再利用し初回のみ自動生成する。

---

# 13 マルチエージェント連携（フリート、F-1 / F-4）

上記1〜12は単一ロボット（Jetson Orin Nano）内で完結する構成。これとは独立に、
**固定PCカメラで死角を補完するサブエージェント**（`eair_subagent_vision`、
Isaac ROS非依存・x86/WSL2で動作）が同じ map 座標系を共有する別プロセスとして存在する。

```
固定PCカメラ（x86/WSL2） → subagent_vision_node
  ├─ YOLO-World でゼロショット検出
  ├─ 較正済み外部パラメータ（AprilTagで較正）で画像座標 → map座標へ変換
  └─ /fleet/object_found を publish（agent_id・request_id 付き、F-4でrequest_id追加）
```

**F-1（常時共有、実装済み・sim E2E確認済み）**: Jetson側とはトピック直書きではなく
`map/rooms/<name_id>/objects.yaml` 経由の座標共有を基本とし、競合は timestamp 最新優先
（`query_latest_object()`）。自分の `agent_id` の publish は無視して自己ループを防ぐ。
`frame_prefix`/`ns` パラメータ化で複数ロボットへの拡張にも対応する設計。

**F-4（オンデマンド・フリート知覚、設計確定・純ロジックのみ実装、ノード結線は未着手）**:
複数カメラの常時推論をやめ、「検索要求が来たときだけ」推論する設計。

```
要求側（ロボット） ──/fleet/search_request(ブロードキャスト)──→ 各カメラ
  参加可否は各カメラが自分の name_id で自律的に決める（要求側にフリート構成表を持たせない）
  待ちは2段: ACK窓 2.0s → 結果締切 30.0s
  参加者0台なら2秒で打ち切り、従来の自力索敵へフォールバック（ロボット単独運用は不変）
```

オンデマンドの実体は**モデルの遅延ロードと画像購読の張り外し**であり、推論のスキップだけでは
帯域は空かない点に注意（WiFi帯域を消費しているのは常時稼働の画像購読そのもの）。要求側の集計
ロジックは `fleet_search_logic.py`、カメラ側の参加可否・モデル寿命判定は `on_demand_policy_logic.py`
（いずれも `eair_ai_control`/`eair_subagent_vision` の純ロジック、ROS2非依存）。
実際に止めるべき購読は `subagent_vision_node` 自身ではなく `image_republish_node`（現行の
`subagent_vision.launch.py` が挟む中継ノード）で、対処は republish を廃し `subagent_vision_node` が
`CompressedImage` を直接購読するよう変更すること（未実装）。

**⚠ フリートは RMW 混在のまま動いている**（Jetson のみ `rmw_cyclonedds_cpp`、PC/Pi3 は Humble
既定の `rmw_fastrtps_cpp`）。3ホストで `eair_interfaces` のビルドを揃えないと、メッセージ型の
変更（`ObjectFound.msg` への `request_id` 追加等）が DDS の型ハッシュ不一致として現れ、購読が
**エラーもログも無く黙って不成立**になる。

詳細（トピック衝突回避・`agent_id` 設計・実装状況・DDS設計）→
[`todo/multi_agent_fleet.md`](../todo/multi_agent_fleet.md) / `docs/fleet_on_demand_search_design.md`
（F-4全文） / `docs/fleet_dds_design.md`（RMW/ドメイン設計）。

---

# 14 参考ドキュメント

| ドキュメント | 内容 |
|-------------|------|
| [`docs/serial_deadlock_analysis.md`](serial_deadlock_analysis.md) | シリアル通信バッファ飽和によるデッドロック |
| [`docs/tof_blocking_analysis.md`](tof_blocking_analysis.md) | ToF ブロッキングによるエンコーダ精度劣化 |
| [`docs/engineering_decisions.md`](engineering_decisions.md) | LiDAR 配置・オドメトリ選択・Nav2 統合・砲塔設計 |
| [`docs/observability_detail.md`](observability_detail.md) | 可観測性設計（OTel + Prometheus + Grafana）の詳細 |
| [`docs/safety_architecture.md`](safety_architecture.md) | 安全設計の詳細 |
