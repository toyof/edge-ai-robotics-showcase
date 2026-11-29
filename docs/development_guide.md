# Development Guide

ビルド手順、**各モードの動作確認コマンド**、カスタムパッケージ一覧、リポジトリ構成。

> 内部ロジック・起動シーケンス図は [`mode_details.md`](mode_details.md) を参照。

---

## Custom ROS2 Packages

| Package | Type | Role |
|---|---|---|
| `toyof_robot_interfaces` | ament_cmake | カスタムメッセージ定義（ObjectTrackingInfo・ObjectFound・FleetSearchRequest/Status 等） |
| `toyof_robot_bringup` | ament_cmake | launch ファイル・config・URDF の一元管理 |
| `toyof_robot_vehicle` | ament_python | 車両HW制御（Pico W通信・オドメトリ・サーボ・IMU） |
| `toyof_robot_sensor` | ament_python | ICM-20948 IMUドライバ |
| `toyof_robot_ai_vision` | ament_cmake (C++/Python) | 視覚AIパイプライン（Depth推定・点群生成 C++コンポーネント + 可視化Python） |
| `toyof_robot_navigation` | ament_python | SLAM・自律探索（フロンティア/GVD探索ロジック） |
| `toyof_robot_localization` | ament_python | AprilTag 自己位置推定 |
| `toyof_robot_ai_control` | ament_python | 統合制御（追従対象選択・Nav2ゴール生成・LLMエージェント・状態管理） |
| `toyof_robot_ai_speech` | ament_python | 音声AI（STT/TTS） — `speech_io_node` |
| `toyof_robot_observability` | ament_python | 可観測性（OTel Counter/Gauge） — `work_event_node` / `metrics_node` |
| `toyof_robot_subagent_vision` | ament_python | F-3-1: 固定PCカメラでロボットの死角を補うマルチエージェント物体発見ノード（Isaac ROS非依存、x86/WSL2で動作）。F-4: オンデマンド検索要求への参加可否判定（`on_demand_policy_logic.py`、設計確定・ノード結線は未着手） |
| `toyof_robot_cloud` | ament_python | AZ-1: Azure 運用画面との橋渡し — `cloud_bridge_node`（ロボからは発信のみ。命令は Storage Queue を取りに行き、ES256署名・期限30秒・許可リストを検証してから `mode/request` 等へ流す） |

---

## Repository Structure

```
src/
├── toyof_robot_interfaces/     # カスタムメッセージ定義（ament_cmake）
│   └── msg/ObjectTrackingInfo.msg, ObjectFound.msg（agent_id・request_id付き、F-4）,
│       FleetSearchRequest.msg, FleetSearchStatus.msg（F-4）,
│       LocalizationSessionStatus.msg, LogEvent.msg, MetricEvent.msg, InferenceLatency.msg
│       srv/SwitchMode.srv（モード切替命令の受付、T-55）
│
├── toyof_robot_bringup/        # 起動・設定一元管理（ament_cmake）
│   ├── config/                 # 全パラメータ yaml
│   │   ├── follow_v0.yaml, nav2_params*.yaml, ekf.yaml
│   │   ├── wheel_odom.yaml, pico_bridge_node.yaml, scan_filter.yaml
│   │   └── imu_calibration.yaml, Tmini-Plus-SH.yaml ...
│   ├── launch/
│   │   ├── robot_full_system.launch.py     # メタ起動（3層一括）
│   │   ├── hardware_bringup.launch.py      # 第1層: センサー（camera_perception.launch.py をネスト）
│   │   ├── camera_perception.launch.py     # ai_perception_container + v4l2_camera + format_converter
│   │   ├── autonomy.launch.py              # 第2層: SLAM / Nav2
│   │   ├── ai_core_managers.launch.py      # 第3層: AI頭脳（音声・LLM・YOLO管理）
│   │   ├── yolo_object_follow.launch.py    # YOLO人追従パイプライン（LoadComposableNodes）
│   │   ├── robot_bringup.launch.py         # 後方互換（hardware+autonomy相当）
│   │   ├── observability.launch.py         # 可観測性ノード（work_event/metrics）単体起動（復旧用）
│   │   ├── sim_hardware_bringup.launch.py  # hardware_bringup の Gazebo Classic 版（x86 sim）
│   │   └── state_transition_test.launch.py # Lifecycle 排他制御テスト（ダミーノード）
│   ├── config/
│   │   ├── ai_core_params.yaml              # AI頭脳層全ノードパラメータ（STT/TTS/LLM/YOLO/Mapping等）
│   │   └── ... (nav2_params*, ekf, wheel_odom, etc.)
│   └── urdf/robot.urdf
│
├── toyof_robot_vehicle/        # 車両ハードウェア制御（ament_python）
│   └── toyof_robot_vehicle/
│       ├── pico_bridge_node.py       # Jetson↔Pico W シリアルブリッジ・cmd_velゲート(GUARD)
│       ├── cmd_vel_guard_logic.py    # GUARD判定ロジック（コリドー方式、ROS2非依存・pytest対象）
│       ├── wheel_odom_node.py        # エンコーダ→ホイールオドメトリ（vxのみ、N21-3）
│       ├── wheel_odom_logic.py       # オドメトリ・スリップ/拘束検知ロジック（ROS2非依存・pytest対象）
│       ├── laser_odom_node.py        # 並進限定レーザーオドメトリ（N24-68、既定 true で起動）
│       ├── robot_state_aggregator_node.py # 体の状態一式を obs/robot_state へ 10Hz（RF-3、既定 false）
│       ├── cmd_vel_arbiter_node.py   # 速度指令の調停（teleop > direct > cloud > policy > legacy、RF-1、`.env` の ROBOT_CMD_VEL_ARBITER で有効化）
│       ├── turret_tracker_node.py    # PIDカメラ砲塔制御
│       ├── pico_stub_node.py         # Picoスタブ（ハードウェアなし確認用）
│       ├── imu_sim_node.py           # （simのみ）IMU代替
│       ├── imu_yaw_aligner_node.py   # IMUヨー補正
│       ├── scan_filter_node.py       # LiDARフィルタ（車体除外 + 追従対象除外）
│       └── scan_filter_logic.py      # フィルタロジック（ROS2非依存・pytest対象）
│
├── toyof_robot_sensor/            # ICM-20948 IMUドライバ（ament_python）
│   └── toyof_robot_sensor/imu.py
│
├── toyof_robot_ai_vision/      # 視覚AI（ament_cmake: C++ + Python）
│   ├── src/
│   │   ├── ai_spatial_estimator.cpp       # Depth Anything→空間座標 (ComposableNode)
│   │   └── tensor_to_depth_image_node.cpp # テンソル→深度画像+点群 (ComposableNode)
│   └── toyof_robot_ai_vision/
│       ├── bbox_visualizer_node.py        # 検出可視化（デバッグ用）
│       ├── ops_camera_mux_node.py         # 運用画面カメラの出口 ops/camera/compressed（mode で中身切替、N-VIZ-24b）
│       ├── ops_camera_mux_logic.py        # 上記の切替判断（純ロジック）
│       ├── yolo_cpu_detector_node.py      # CPU YOLO（カメラあり確認用）
│       └── detection_stub_node.py         # 検出スタブ（ハードウェアなし確認用）
│
├── toyof_robot_navigation/     # SLAM・自律探索（ament_python）
│   └── toyof_robot_navigation/
│       ├── mapping_lifecycle_node.py          # SLAM + フロンティア探索自律地図作成（Step 5）
│       ├── frontier_explorer_logic.py         # フロンティア探索ロジック（ROS2非依存）
│       ├── gate_explorer_logic.py              # GVD 探索ロジック（ROS2非依存）
│       ├── gate_explorer_strategy.py           # GVD 探索戦略
│       ├── candidate_ledger.py                 # 候補の可否判定を集約する台帳（gate/waypoint/precheck/opening/open_wpの5本、N24-74c）
│       ├── explorer_profile.py                 # mapping限定パラメータのプロファイル集約（N24-74d）
│       ├── explorer_factory.py                # 探索戦略ファクトリ
│       ├── explorer_interface.py              # 探索インタフェース定義
│       ├── map_harden_node.py                 # 壁の隙間の未知セルを占有化/ソフトコスト化して再発行（N24-54/55）
│       ├── wall_gap_logic.py                  # 壁の隙間の未知を塞ぐロジック（ROS2非依存・汎用）
│       ├── corridor_width_monitor_node.py     # 通路幅推定・NARROW/WIDEプロファイル切替（N22-5/N24-30）
│       ├── corridor_width_logic.py            # 通路幅判定ロジック（ROS2非依存）
│       ├── clearance_logic.py                 # robot_safety_clearance_m からの離隔導出（N23-1）
│       ├── nudge_safety_logic.py               # GATE_TRAVERSAL/ノッジの前方安全確認（N24-54c）
│       ├── slam_jump_detect_logic.py           # map/odomフレーム変位比較による自己位置ジャンプ検知（N24-83）
│       ├── tag_facing_logic.py                 # mapping正常完了後の最寄りtag正対姿勢計算（N24-79）・GUARD中断判定（N24-103）
│       ├── room_map_save_logic.py              # room地図の保存・品質ゲート（N24-19）
│       └── exit_save_logic.py                  # 終了シグナル受信時の保存待ち（N24-100c）
│
├── toyof_robot_localization/   # AprilTag 自己位置推定（ament_python）
│   └── toyof_robot_localization/
│       ├── tag_localization_manager_node.py   # AprilTag 自己位置推定マネージャー
│       ├── tag_localization_logic.py          # AprilTag ローカライゼーションロジック（ROS2非依存）
│       ├── tag_map_recorder_node.py           # AprilTag マップ記録ノード
│       ├── apriltag_servo_node.py             # タグ追尾のための砲塔サーボ制御
│       └── apriltag_servo_logic.py            # 砲塔サーボ制御ロジック（ROS2非依存）
│
├── toyof_robot_ai_control/     # 統合制御・LLM・AI モード管理（ament_python）
│   └── toyof_robot_ai_control/
│       ├── object_tracking_info_node.py       # YOLO検出→追従対象選択・制御誤差算出
│       ├── follow_goal_generator_node.py      # Nav2ゴール生成・追従（下の follow_* 部品を組み立てる、RF-7）
│       ├── follow_tier2_search.py             # 　部品: Tier2 探索（エンジン選択・送信・GATE_TRAVERSAL・突入ノッジ）
│       ├── follow_capture.py                  # 　部品: search_object の capture 終端（接近→再測定→座標記憶）
│       ├── follow_guard_escape.py             # 　部品: GUARD 持続ブロック・車輪空転キック・ESCAPE・停止からの復帰
│       ├── follow_amcl_gate.py / follow_ekf_gate.py  # 　部品: 自己位置（AMCL）/ EKF 発散の安全停止と復帰
│       ├── follow_direct_drive.py             # 　部品: cmd_vel 直接駆動フェーズの持ち主（ROS2非依存、RF-6a）
│       ├── follow_visualizer.py               # 　部品: RViz 表示（表示専用）
│       ├── follow_common.py                   # 　部品が共有する Goal2D 等（ROS2非依存）
│       ├── recovery_policy.py                 # ロスト中の判断の差し替え口（RF-8、ROS2非依存）
│       ├── follow_recovery_logic.py           # ロストリカバリ（Tier1先回り/Tier2探索）ロジック・PersonTrail（ROS2非依存）
│       ├── fleet_search_logic.py              # F-4: オンデマンド・フリート検索要求の集計ロジック（ROS2非依存、ノード結線は未着手）
│       ├── person_follower.py                 # シンプル追従（旧実装）
│       ├── llm_agent_node.py                  # LLMエージェント（脳）
│       ├── robot_agent.py                     # ROS2コマンドディスパッチ・Gemini VLM
│       ├── ai_mode_manager_node.py            # AI モード排他制御マネージャー（旧 state_manager）
│       ├── perception_aggregator_node.py      # 外界の知覚を obs/perception へ 10Hz（RF-10a、既定 false）
│       ├── mode_admission_logic.py            # モード切替命令の受付ゲート（single-flight、ROS2非依存、T-55）
│       ├── control_mode_logic.py              # 運用モード(auto/manual)判定ロジック（ROS2非依存、T-53）
│       ├── yolo_follow_lifecycle_node.py      # YOLOv8 物体追従 Lifecycle ノード（Step 3）
│       ├── yoloworld_lifecycle_node.py        # YOLO-World + Depth Anything 物体探索（Step 4）
│       ├── yoloworld_worker_main.py           # yoloworld サブプロセスワーカー
│       ├── camera_snapshot_service_node.py    # カメラスナップショットサービス（Step 4）
│       ├── localization_session_manager_node.py # Nav2/AMCL地図確立の一元管理（常駐Lifecycle、排他制御対象外）
│       └── dummy_lifecycle_node.py            # テスト用ダミー Lifecycle ノード（Step 1）
│
├── toyof_robot_ai_speech/      # 音声AI（ament_python）
│   └── toyof_robot_ai_speech/
│       ├── speech_io_node.py             # STT/TTS（耳・口）
│       └── audio_recorder.py, stt_engine.py, tts_engine.py
│
├── toyof_robot_observability/  # 可観測性（ament_python）
│   └── toyof_robot_observability/
│       ├── work_event_node.py       # 軸1: 仕事量・トリガーイベント収集（OTel Counter）
│       ├── metrics_node.py          # 軸2: OS / ROS 2 負荷メトリクス収集（vmstat・tegrastats）
│       ├── critical_alert_node.py   # RobotLog.error()のLINE即時通知（N-OBS-7）
│       ├── process_monitor_node.py  # モード別プロセス/ノードの残存・欠落監視（T-AT-6-31）
│       ├── ash_sampler_node.py      # ASH: 1Hzで activity × 待ち事象を runs/<run_id>/ash.jsonl へ記録（ASH-1）
│       ├── bag_throttle_node.py     # 学習用 rosbag 向けに画像を 1Hz へ間引いて中継（RF-13b）
│       ├── bag_uploader_node.py     # 閉じた bag 分割を Azure Blob へ送ってローカルを消す（RF-13b、既定無効）
│       ├── conversation_log_node.py # 会話ログを Log パネル用トピックへ中継（N-VIZ-26a）
│       └── wheel_trust_trail_node.py # wheel_trust を走行軌跡の色として 3D パネルへ（N-VIZ-30）
│
├── toyof_robot_subagent_vision/  # F-3-1: 固定PCカメラの死角補完（ament_python、Isaac ROS非依存）
│   └── toyof_robot_subagent_vision/
│       ├── subagent_vision_node.py    # YOLO-World(CPU) → AprilTag較正の床面ホモグラフィでmap(x,y)投影 → /fleet/object_found
│       ├── subagent_vision_logic.py   # 較正・投影ロジック（ROS2非依存）
│       └── on_demand_policy_logic.py  # F-4: 検索要求への参加可否・モデル寿命判定ロジック（ROS2非依存、ノード結線は未着手）
│
├── toyof_robot_cloud/          # AZ-1: Azure 運用画面との橋渡し（ament_python、hardware_bringup が自動起動）
│   └── toyof_robot_cloud/
│       ├── cloud_bridge_node.py   # キュー取得・署名検証・状態/映像/地図の送信
│       ├── command_spec.py        # 許可リストの正本（標準ライブラリのみ。ops-web の app/ へ複製、RF-5c）
│       ├── command_logic.py       # 命令の検証（署名・期限・重複。許可リストは command_spec）
│       ├── motion_logic.py        # 操作キー（move/turn）の1回完結動作（ROS2非依存）
│       └── uplink_logic.py        # 送信データの整形（ROS2非依存）
│
├── image_pipeline/             # ROS2 image_pipeline（外部）
└── isaac_ros_compression/      # Isaac ROS画像圧縮（外部）
```

リポジトリ直下（`src/` 以外）:

```
isaac_ros-dev/
├── docker/
│   ├── jetson/                     # Jetson 用カスタム Dockerfile（Dockerfile.robotcar）・起動スクリプト（run_detached.sh, entrypoint_additions/）
│   ├── observability/              # OTel Collector + Prometheus + Grafana（docker-compose、dev/prod構成）
│   ├── pi3-robo/                   # Raspberry Pi 3をカメラノード（死角補完用）として使うDocker環境。README付き
│   ├── lichtblick/                 # N-VIZ-1: Lichtblick単一画面UI（docker-compose.yml、:8080）。README付き
│   └── sim/                        # x86 Gazebo シミュレーション環境
│       ├── Dockerfile / docker-compose.yml / entrypoint.sh / run_mapping_test.sh
├── models/                         # TensorRT engines / ONNX models (.gitignore 対象)
├── map/                            # SLAM maps
├── local/
│   ├── observability/              # Jetson ホスト向け OTel Collector 設定
│   ├── robot_ops/                  # N-VIZ-1〜22: 運用UI一式（レイアウトJSON生成・combined_view/fleet_view.html・Lichtblick拡張パネル extension/）
│   ├── ssh_terminal/               # N-VIZ-19: ttyd経由のWebターミナル帯セットアップ
│   ├── rviz/                       # RViz設定生成（generate_rviz.py・SLAM/NAV2/follow_human.rviz）
│   ├── showcase_publish/           # 公開用showcaseリポジトリへの同期スクリプト
│   ├── docs_update_cron/           # このドキュメント更新スキルの週次無人実行（cron）
│   └── daily_summary_cron/         # 日次作業サマリーのLINE通知（cron）
├── bringups/                       # Shell bringup scripts（robot_ns.sh: namespace解決関数、bringup_foxglove.sh 等）
├── docs/
├── tools/
├── index.html / .nojekyll          # showcase公開（GitHub Pages）用トップページ・Jekyll無効化
└── pico_firmware/
```

### AIモデルファイル

| ファイル | 用途 |
|---|---|
| `models/yolov8s.engine` | YOLOv8 TensorRTエンジン（人検出） |
| `models/yolov8s.onnx` | YOLOv8 ONNXモデル |
| `models/yolov8s-worldv2.pt` | YOLO-World PyTorch モデル（Zero-shot 物体探索） |
| `models/depth_anything_v2_metric_hypersim_vits.engine` | Depth Anything V2 TensorRTエンジン |
| `models/depth_anything_v2_metric_hypersim_vits_single.onnx` | Depth Anything V2 ONNXモデル |
| `models/camera_info.yaml` | カメラキャリブレーション情報 |

---

## Development (x86 sim 環境)

Jetson が手元にないときは `robotcar-sim:latest`（`docker/sim/`）で開発できる。
Gazebo シミュレーション・pytest・スタブノード起動をこれ一本でカバーする。

詳細な起動手順 → [`docker/sim/README.md`](../docker/sim/README.md)

---

## Testing

各機能は独立してテストできる。ハードウェアが不要なテストは `robotcar-sim` コンテナで実行可能。

### 0. ビルド確認（前提）

```bash
# コンテナ内で実行
cd /workspaces/isaac_ros-dev
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF \
  --packages-select toyof_robot_interfaces toyof_robot_sensor toyof_robot_vehicle \
    toyof_robot_ai_vision toyof_robot_ai_control toyof_robot_ai_speech toyof_robot_bringup
```

**確認:** `Summary: N packages finished` と表示され ERROR がないこと。

---

### 1. Lifecycle 状態遷移（ハードウェア不要）

ROS2 Lifecycle ノードの排他制御ロジックをダミーノードで検証する。

```bash
# ターミナル1: 起動
source install/setup.bash
ros2 launch toyof_robot_bringup state_transition_test.launch.py

# ターミナル2: A → B と切り替え
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'activate:dummy_a'}"
sleep 5
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'activate:dummy_b'}"

# 状態確認
ros2 topic echo /state_manager/status --once
cat /tmp/robot_context.json
```

**確認:** `status` が `IDLE`、`active_node` が `"dummy_b"` になっていること。

---

### 2. 音声対話 AI（マイクなし・実機またはコンテナ）

LLM コマンド判定・TTS 発話・状態遷移のエンドツーエンド確認。

```bash
# ターミナル1: システム起動（LLM が自動 activate）
source install/setup.bash
ros2 launch toyof_robot_bringup ai_core_managers.launch.py

# ターミナル2: テキストを直接注入
# 人追従（キーワード: 人追従）
ros2 topic pub --once /speech/user_text std_msgs/String "{data: 'ヘイロボ、人追従を開始して'}"

# 物体検索（キーワード: 物体検索）
ros2 topic pub --once /speech/user_text std_msgs/String "{data: 'ヘイロボ、物体検索。赤いマグカップを探して'}"

# カメラ説明（キーワード: カメラ説明 / Gemini API が必要）
ros2 topic pub --once /speech/user_text std_msgs/String "{data: 'ヘイロボ、カメラ説明をして'}"

# 停止（キーワード: ストップ）
ros2 topic pub --once /speech/user_text std_msgs/String "{data: 'ヘイロボ、ストップ'}"

# TTS 発話内容を確認
ros2 topic echo /speech/speak_command

# コンテキスト確認
cat /tmp/robot_context.json
```

**確認:**
- `/speech/speak_command` に応答テキストが publish される
- 人追従コマンドで `status` が `LLM_ACTIVE` → `YOLO_ACTIVE` に遷移する
- 「止まって」で `YOLO_ACTIVE` → `LLM_ACTIVE` に戻る

---

### 3. カメラスナップショット（カメラ接続時）

```bash
# ターミナル1: カメラ起動（640×480）
source install/setup.bash
ros2 run v4l2_camera v4l2_camera_node \
  --ros-args -p image_size:="[640,480]" -p frame_rate:=10

# ターミナル2: スナップショットサービス
ros2 run toyof_robot_ai_control camera_snapshot_service_node

# ターミナル3: テスト
ros2 service call /snapshot/camera/take std_srvs/srv/Trigger '{}'
ls -la /tmp/snapshot.jpg
```

**確認:** `success: True` が返り `/tmp/snapshot.jpg` が更新されること。

---

### 4. 物体探索 — YOLO-World + Depth Anything V2（実機）

```bash
# ai_core_managers.launch.py + カメラ起動済みの状態で
# 探索対象をカメラ前に置いてから実行
ros2 topic pub --once /speech/user_text std_msgs/String "{data: 'ヘイロボ、赤いマグカップを探して'}"

# 進捗確認（1秒間隔で更新）
watch -n 1 'cat /tmp/robot_context.json | python3 -m json.tool'
```

**確認:**
1. `target_object` が `"赤いマグカップ"` に書き込まれる
2. `status` が `YOLOWORLD_ACTIVE` に遷移する
3. 検出後 `target_coords` に `{x, y, z, frame}` が書き込まれる
4. `status` が `IDLE` に戻り TTS で「発見しました」と発話する

---

### 5. 視覚追従パイプライン（x86 スタブ）

実機なしで追従ゴール生成・ロストリカバリを確認するには、Gazebo sim の統合テストを使う
（`docker/sim/run_recovery_test.sh`、手順 → `docker/sim/README.md`）。
旧 `devenv.launch.py`（`person_follower` の P 制御デモ）は現行の `follow_goal_generator_node` を
通らないため RF-11b で撤去した。ノード単体の振る舞いは `scripts/follow_smoke/smoke_follow_node.py` で見る。

---

### 6. YOLO 人追従 — 単体起動（実機）

AI コアスタック（LLM 等）を使わず、人追従パイプラインのみを直接起動する場合。

**前提:** `hardware_bringup.launch.py` が起動済みであること（LiDAR・カメラ・Pico）

```bash
# コンテナ内で実行

# local モード（デフォルト・マップ不要）
# → Nav2 ローカルコストマップ + YOLO (goal_frame:=odom)
./bringups/bringup_humanflowing.sh

# SLAM モード（地図を作りながら追従）
# → SLAM Toolbox + YOLO (goal_frame:=map)
./bringups/bringup_humanflowing.sh slam

# global モード（既存マップで全域ナビ追従）
# → Nav2 full (AMCL) + YOLO (goal_frame:=map)
./bringups/bringup_humanflowing.sh global
./bringups/bringup_humanflowing.sh global /workspaces/isaac_ros-dev/map/myroom.yaml
```

> **Ctrl+C** で Nav2 と YOLO パイプラインが連動して終了する。

**確認:**
```bash
ros2 node list | grep -E "controller_server|yolo|follow"
ros2 topic echo /object_tracking/info  # 検出・追従状態
ros2 topic echo /cmd_vel               # 速度指令
```

---

### 7. SLAM + フロンティア探索による自律地図作成（実機）

**前提:** `hardware_bringup.launch.py` が起動済みであること（LiDAR・カメラ・Pico）

```bash
# ターミナル1: 第3層（mapping_node も登録される）
source install/setup.bash
ros2 launch toyof_robot_bringup ai_core_managers.launch.py

# ターミナル2: フロンティア探索開始
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'activate:mapping'}"

# 途中停止（ストップワードで地図保存 → LLM モードへ復帰）
ros2 topic pub --once /speech/user_text std_msgs/String "{data: '止まって'}"
```

**確認:**
```bash
ros2 topic echo /state_manager/status          # MAPPING_ACTIVE → LLM_ACTIVE に遷移
ros2 topic echo /map --no-arr                  # SLAM マップが更新されること
ls -la /workspaces/isaac_ros-dev/map/          # explored_map.pgm / .yaml / .posegraph が保存される
```

> ロジック詳細（探索ループ・フロンティア検出アルゴリズム）→ [`mode_details.md`](mode_details.md)

---

### Lifecycle 状態確認コマンド（共通）

```bash
ros2 lifecycle list /llm_agent_node
ros2 lifecycle list /yolo_follow_node
ros2 lifecycle list /yoloworld_node
ros2 lifecycle list /mapping_node

# 手動でモードを切り替える
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'activate:llm'}"
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'activate:yolo'}"
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'activate:mapping'}"
ros2 topic pub --once /state_manager/command std_msgs/String "{data: 'deactivate:yolo'}"
```


---

## 初回セットアップ（新規マシン）

> `CLAUDE.md` から移設（2026-08-29）。新しい Jetson / PC で1回だけ実行する手順。

### USBスピーカー音量設定

USB Speaker (card 0) はデフォルトで PCM ボリュームが 0% になっている。ホスト側で一度設定して永続化する。

```bash
# ボリュームを80%に設定
amixer -c 0 sset PCM 80%

# 設定を永続化（/var/lib/alsa/asound.state に保存）
sudo alsactl store 0
```

> **注意:** コンテナ内で `amixer` を実行しても再起動で消える。必ずホスト側で実行すること。

### カスタムDockerfileの検索パス設定

`docker/jetson/` にあるカスタムDockerfileを `run_dev.sh` のビルドで参照させるため、ホームディレクトリに config ファイルを作成する。

```bash
echo "CONFIG_DOCKER_SEARCH_DIRS=(\"$HOME/workspaces/isaac_ros-dev/docker/jetson\")" \
  > ~/.isaac_ros_common-config
```

これにより `run_dev.sh -i ros2_humble.robotcar` 実行時に:
- `docker/jetson/Dockerfile.robotcar` など → このリポジトリの `docker/jetson/` を優先参照
- それ以外 → `src/isaac_ros_common/docker/`（Nvidia）にフォールバック

### ローカル（ホスト側）セットアップ一括実行

`local/` 配下（現状は可観測性基盤）のホスト側セットアップは、コンテナの外・Jetson/PCホスト上で1回実行する。

```bash
bash local/setup.sh
```

OTel Collectorバイナリのダウンロード・ホスト側Python依存（`opentelemetry-sdk`等）のインストールまでを行う。
systemd自動起動（otel-collector/tegrastats-exporter/observability-watchdog）はsudoが必要な別ステップ:

```bash
bash local/observability/install_systemd.sh
```

---
