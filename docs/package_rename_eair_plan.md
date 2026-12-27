# パッケージ改名 `toyof_robot_*` → `eair_*` の段取り（RF-17）

2026-12-15 作成。**段階1・2a は 2026-12-15 に実施済み**（結果は台帳の RF-17-1・RF-17-2a）。段階3・4 とホスト展開は未実施。台帳は `todo/refactoring_plan.md` RF-17。

## 1. 決めたこと（2026-12-15、ユーザー判断）

| 項目 | 決定 | 理由 |
|---|---|---|
| 新しい接頭辞 | `eair_`（Edge AI Robotics） | リポジトリ名と対応し説明が要らない。`toyof` は個人ハンドルでプロジェクト名でない・`robot_` は全パッケージ共通で区別に効かない |
| 後ろの部分 | **変えない**（`toyof_robot_X` → `eair_X`） | 置き換えを機械的な対応表に保ち、失敗時に原因を切り分けられるようにする。`ai_control`/`ai_vision` の整理は責務の分け直しを含む別作業 |
| 独自メッセージ | **改名する**（`eair_interfaces`） | 旧名を1つ残すと目的が半端になる。代償は全ホストの再ビルドと旧 rosbag の型の読み替え |

衝突確認（2026-12-15）: GitHub の `eair ros2` 検索 0 件、PyPI に `eair` 無し。

## 2. 名前の対応表（12 パッケージ）

| 旧 | 新 | build_type |
|---|---|---|
| `toyof_robot_ai_control` | `eair_ai_control` | ament_python |
| `toyof_robot_ai_speech` | `eair_ai_speech` | ament_python |
| `toyof_robot_ai_vision` | `eair_ai_vision` | ament_cmake |
| `toyof_robot_bringup` | `eair_bringup` | ament_cmake |
| `toyof_robot_cloud` | `eair_cloud` | ament_python |
| `toyof_robot_interfaces` | `eair_interfaces` | ament_cmake |
| `toyof_robot_localization` | `eair_localization` | ament_python |
| `toyof_robot_navigation` | `eair_navigation` | ament_python |
| `toyof_robot_observability` | `eair_observability` | ament_python |
| `toyof_robot_sensor` | `eair_sensor` | ament_python |
| `toyof_robot_subagent_vision` | `eair_subagent_vision` | ament_python |
| `toyof_robot_vehicle` | `eair_vehicle` | ament_python |

対象外: `src/imu_tools`・`src/rf2o_laser_odometry`（外部）。OTel の meter 名 `toyof_robot.*` → `eair.*`（Grafana は scope で絞っていないので表示は壊れない）。

## 3. 影響範囲（2026-12-15 実測）

- `toyof_robot_` を含むファイル 587 件・約 4,500 箇所、Python の import 約 650 行。
- **トピック名・パラメータ名にはパッケージ名が入っていない** → 地図・設定値・ops-web⇔ロボの通信は無影響。
- 型名 `toyof_robot_interfaces/...` は src 外にもある: Lichtblick 拡張（`ModeControlPanel.tsx`）、スマホビュー（`messages.js`/`protocol.js`）、`bringups/mode_request.sh`・`bringup_humanflowing.sh`、`scripts/guard_eval`・`drive_smoothness`、`docker/sim/run_localization_session_test.sh`。
- ops-web（Azure）はコメントのみ（Queue で文字列を渡す設計）。`docker/azure/terraform/grafana/test_dashboards.py` は import パスあり。
- CI（`.github/workflows/ci.yml` のパッケージ一覧）。
- **ワークスペースのパス `/workspaces/isaac_ros-dev`（ホストは `~/workspaces/isaac_ros-dev`）は改名しない**（2026-12-15 判断）。Isaac ROS の `run_dev.sh` と `isaac_ros_common` の規約（`ISAAC_ROS_WS`）が前提にするパスで、139 ファイル・約 500 箇所・ホスト側のマウントと `.env` の場所に効くのに対し、外から見える名前ではないので見栄えの得が無い。overlay ワークスペースへ分ける案（`refactoring_plan.md` Step 4 / S-8）をやるときは新しい ws を `eair_ws` と名付ける。
- **書き換えないもの**: `todo/logs/`・`Done_*.md`（過去ログは凍結）、`ghcr.io/toyof/...`・`/home/toyof`・GitHub リポジトリ名・Terraform の owner（ユーザー名でありパッケージ名ではない）。

## 4. 段取り

### 段階0: 決定・片付け（どこでも）
1. 対応表（§2）の確定 — 済。
2. **開いている PR（2026-12-15 時点 7 件）を先にマージするか閉じる。** 改名 PR を開いている間は他の PR を作らない（ほぼ全部が競合する）。

### 段階1: リポジトリ内の一括改名（cloud/WSL、PR 1 本）
1. **コミットA: `git mv` によるディレクトリ移動だけ**（`src/toyof_robot_X` → `src/eair_X`、内側の Python パッケージディレクトリ・`resource/<名前>` も）。中身は変えない＝`git log --follow` を保つ。
2. **コミットB: 中身の置き換え**を冪等なスクリプト `scripts/rename_eair.py` で行う（除外リスト＝§3「書き換えないもの」）。対象: `package.xml`・`setup.py`・`setup.cfg`・`CMakeLists.txt`・import・launch の `package=`/`FindPackageShare`・型名文字列・CI・`bringups`/`docker`/`local`/`scripts`・docs のパス・CLAUDE.md。
3. `naming_map.py` に `PACKAGE_RENAMES` を追加（過去ログの旧名の読み替え、RF-16 と同じ型）。
4. 確認:
   - `grep -r toyof_robot` が除外対象（過去ログ・`Done_*`・`naming_map.py`）以外で 0 件。
   - CI 緑。
   - x86 の Docker（`robotcar-sim`）で**全パッケージ**の `colcon build` ＋ `colcon test`。
   - `scripts/follow_smoke/smoke_follow_node.py` と sim の mapping 1 本。

### 段階2: ロボ以外の成果物（同じ PR か直後）
- Lichtblick 拡張 `.foxe` を `build_extension.sh` で作り直す（Node 環境が要る、Q-FOXE-1 も同時に解消）。
- スマホビューの型名。
- ops-web: コメントのみだが §5.7 に従いイメージ +0.0.1 → Azure 反映。

### 段階3: 各ホストへの展開（同じ日にまとめて。Jetson は有線電源で足りる）

| ホスト | 作業 |
|---|---|
| Jetson | pull → **`build/` と `install/` の中の旧名 `toyof_robot_*` だけを消す**（root 所有があるのでコンテナ内の root で）→ `eair_*` を build＋test → `bringup_hardware.sh` と AI 層を起動、`ros2 node list` と `mode/request` で確認 |
| PC（subagent_vision） | 旧名 `toyof_robot_*` を `build/` `install/` から消して再ビルド。`scripts/fleet_interfaces/interfaces_fingerprint.py` で Jetson と型定義の一致を確認 |
| WSL | 新しい `.foxe` を入れ直す。`local/` ツールの import 確認 |
| Pi3 | 独自型を扱わないので作業なし |

**消さないと古い `install/toyof_robot_*` が新しいものと並んで残り、エラー無しに古いコードが起動しうる。** 段取り全体で最重要の一手。

**⚠ `install/` を丸ごと消してはいけない**（2026-12-15 に実際にやった）。Jetson の `install/` には Isaac ROS（NITROS・`gxf_isaac_*`・`isaac_ros_yolov8` 等）のビルド物も入っており、普段の `col.sh` は `eair_*` しかビルドしないため作り直されない。作り直すにはイメージに無い `ros-humble-magic-enum` が要る（`Dockerfile.robotcar` に追記済み、既存イメージではコンテナ内で `apt-get install` してから `colcon build --packages-up-to isaac_ros_yolov8 isaac_ros_tensor_rt isaac_ros_dnn_image_encoder isaac_ros_image_proc --packages-skip torchvision --cmake-clean-cache`。magic_enum 無しで一度 configure したキャッシュが残っていると、入れた後も同じエラーになる）。PR を開いてから全ホストの展開が終わるまでは実機走行をしない。

### 段階4: 後片付け
- 記録済み rosbag（`RobotState` 等）は旧型名のまま。解析側で旧型名を同じ定義で登録して読む（`rosbags` の型登録）。学習データの jsonl には型名が無いので無影響。
- showcase 同期（`toyof_robo_docs_update`）、README・`docs/development_guide.md`・`docs/component_index.md`。

## 5. ロールバック

改名コミットを revert → 各ホストで `build/` `install/` の `eair_*` を消して再ビルド（`install/` 丸ごとは消さない、段階3の注意）。

## 6. 規模

段階1・2 で 1〜2 セッション（デスク）、段階3 は Jetson セッション1回の一部。
