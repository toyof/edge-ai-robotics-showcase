#!/usr/bin/env python3
"""follow_recovery_logic.py — 追従ロスト時リカバリーのロジック（ROS2依存なし）.

検出器バックエンド（TensorRT YOLOv8 / YOLO-World）に依存しない純ロジックとして、
追従対象を見失った際の段階的リカバリー（Tier）を判定する。コンテナなしで pytest
できるよう ROS2 import は持たない。時刻はすべて呼び出し側が float 秒で渡す。

Tier1（軌跡先回り）→ Tier2（探索）→ 諦め の段階的リカバリーを判定する。Tier2 の
探索ゴール選択そのものは地図（OccupancyGrid）を要するためノード側が
frontier_explorer_logic を呼ぶ。本ロジックは「いつ Tier2 に入り・いつ諦めるか」と
探索バイアス用の進行方向のみを提供する。
"""

import math
from dataclasses import dataclass
from typing import Deque, List, Optional, Tuple

from eair_ai_control.target_trail_logic import TargetTrail, trail_heading

# リカバリー状態。先頭の ASCII 語が `status/activity` の PHASE（CHASE=旧 TIER1、EXPLORE=旧 TIER2）
STATE_FOLLOWING = 'FOLLOWING'
STATE_LOOK = 'LOOK 見渡し一時停止'
STATE_TIER1 = 'CHASE 軌道予測'
STATE_TIER2 = 'EXPLORE フロンティア探索'
STATE_GIVEUP = 'GIVEUP'
STATE_DISABLED = 'DISABLED'
STATE_PERCEPTION_LOST = 'PERCEPTION_LOST'
STATE_LOCALIZATION_LOST = 'LOCALIZATION_LOST'  # AMCL共分散発散（T-AT-6-21）
STATE_NAV_UNHEALTHY = 'NAV_UNHEALTHY'          # Nav2連続REJECT（T-AT-6-21）
STATE_ODOM_DIVERGED = 'ODOM_DIVERGED'          # EKF/wheel_odom共分散発散（N24-88）

# ノードへの指示モード
MODE_FOLLOW = 'FOLLOW'
MODE_STOP = 'STOP'
MODE_RECOVER_GOTO = 'RECOVER_GOTO'
MODE_SEARCH = 'SEARCH'
MODE_GIVEUP = 'GIVEUP'


@dataclass
class RecoveryDecision:
    """ロスト時にノードが取るべき行動の判定結果."""

    mode: str
    state: str
    goal: Optional[Tuple[float, float, float]]
    reason: str


# RViz 表示用のラベルと色。STATE_FOLLOWING だけは「実際に見えているか」で
# 意味が変わる（見えていなければロスト直後＝Tier1 へ入る前）ため visible で分ける。
_STATUS_LABELS = {
    # 2026-09-16: 日本語の説明語を挟むと矢印込みで間延びして見えるため、
    # LOST/CHASE/EXPLORE は ASCII のダッシュ区切りに揃える（ユーザー指示）.
    STATE_LOOK: ('LOST - LOOK', (1.0, 0.85, 0.2)),
    STATE_TIER1: ('LOST - CHASE', (1.0, 0.6, 0.1)),
    STATE_TIER2: ('LOST - EXPLORE', (1.0, 0.35, 0.1)),
    STATE_GIVEUP: ('GIVEUP 探索を断念', (1.0, 0.2, 0.2)),
    STATE_DISABLED: ('リカバリー無効', (0.6, 0.6, 0.6)),
    STATE_PERCEPTION_LOST: ('知覚途絶 → 安全停止', (1.0, 0.2, 0.2)),
    STATE_LOCALIZATION_LOST: ('自己位置発散 → 安全停止', (1.0, 0.2, 0.2)),
    STATE_NAV_UNHEALTHY: ('Nav2 不調 → 安全停止', (1.0, 0.2, 0.2)),
    STATE_ODOM_DIVERGED: ('オドム発散 → 安全停止', (1.0, 0.2, 0.2)),
}


def format_status_label(
    state: str,
    visible: bool,
    hold_note: Optional[str] = None,
    backend: Optional[str] = None,
    distance_m: Optional[float] = None,
) -> Tuple[str, Tuple[float, float, float]]:
    """RViz 表示用の追従状態ラベルと色(RGB)を返す.

    Args:
        state: `RecoveryDecision.state`（`STATE_*` のいずれか）.
        visible: 追従対象がいま見えているか（`target_visible`）.
        hold_note: 安全停止中に「なぜ止まっていて何を待っているか」を
            1行で説明する文字列（N24-87）。渡されたラベルの次行へ足す。
            None なら従来どおりラベルだけを返す.
        backend: Tier2 の探索バックエンド名（'patrol' / 'GVD' 等）。
            Tier2 は同じ表示でも中身が別物（既存マップ巡回か未知領域探索か）
            なので、どちらで走っているかを括弧で添える.
        distance_m: 追従対象までの推定距離[m]。追従中のみ添える.

    Returns:
        (表示テキスト, (r, g, b)) のタプル。各色成分は 0.0〜1.0.
    """
    if state == STATE_FOLLOWING:
        if visible:
            text = 'FOLLOWING 追従中'
            if distance_m is not None:
                text += f'  {distance_m:.2f}m'
            return (text, (0.2, 0.9, 0.3))
        return ('LOST 見失った', (1.0, 0.85, 0.2))
    text, color = _STATUS_LABELS.get(state, (state, (0.8, 0.8, 0.8)))
    if state == STATE_TIER2 and backend:
        # 2026-09-16: 1行に詰めると横幅が伸びて見づらい（T-46①）ため2行化.
        # 例: 'LOST - EXPLORE' / '- Patrol'.
        text = f'{text}\n- {backend}'
    if hold_note:
        # N24-87: 停止の事実だけでなく理由と待機状況まで RViz に出す。
        # 「なんで止まっているのかよくわからない」（2026-09-15 ユーザー報告）
        # を潰すのが目的なので、ここを省略形にしない。
        text = f'{text}\n{hold_note}'
    return (text, color)


def perception_heartbeat_stale(
    now_s: float,
    last_info_time_s: Optional[float],
    timeout_sec: float,
    start_time_s: Optional[float] = None,
    first_message_timeout_sec: float = 0.0,
) -> bool:
    """知覚メッセージ（可視/不可視問わず）の到着が完全に途絶したかを判定する.

    `target_visible` の真偽ではなく「メッセージ自体が来ているか」を見る点が
    通常のロスト判定（`last_visible_time` 基準）と異なる。知覚パイプライン
    （`ai_perception_container`）がクラッシュすると `target_visible=False` の
    発行すら止まるため、これを検知できるのはこの信号だけである（P8-13）。

    Args:
        now_s: 現在時刻 [s].
        last_info_time_s: 直近に知覚メッセージを受信した時刻 [s]。一度も
            受信していない（起動直後）場合は None を渡す。
        timeout_sec: この秒数を超えてメッセージが来なければ途絶とみなす.
        start_time_s: このノードの起動時刻 [s]（T-74g）。一度も受信していない
            場合の基準。None なら「一度も受信なし」は検知しない（従来動作）。
        first_message_timeout_sec: 起動から最初のメッセージが来るまでの許容秒数
            （T-74g）。0.0 以下で無効（従来動作）。

    Returns:
        True なら知覚死亡（安全停止すべき）。一度も受信していない間は、
        first_message_timeout_sec が有効なときだけ起動時刻基準で判定し、
        それ以外は False.

    T-74g: yolo 起動中に知覚コンテナが GXF_OUT_OF_MEMORY で落ちると
    メッセージが一度も来ない。None を無条件に False としていたため、
    yolo モードが知覚ゼロのまま居座った（2026-11-02 実機）。
    """
    if last_info_time_s is None:
        if start_time_s is None or first_message_timeout_sec <= 0.0:
            return False
        return (now_s - start_time_s) > first_message_timeout_sec
    return (now_s - last_info_time_s) > timeout_sec


def should_patrol_gate_push(
    is_patrol: bool,
    map_mode: str,
    nav_ok: bool,
    push_count: int,
    push_max: int,
) -> bool:
    """PatrolExplorer のウェイポイント失敗時に狭所ゲート押し込みを試すべきか判定する.

    既存マップ運用（`map_mode='existing'`）の `PatrolExplorer`（wall_follow）は
    GVD のような「くびれ検出＋ゲート通過駆動」を持たないため、狭い通路の先の
    ウェイポイントに Nav2 が失敗すると即座に諦めて次のウェイポイントへ移ってしまう
    （2026-07-21 実機で発見、隣室へ全く追従できなかった事象）。GVD 用に実装済みの
    GATE_TRAVERSAL（LiDAR で前方を確認しながら cmd_vel 直進）を、失敗したウェイポイント
    座標そのものへ向けて流用することで、狭所を物理的に押し込んでから同じウェイポイントを
    再送信できるようにする。

    Args:
        is_patrol: 現在の Tier2 エクスプローラが PatrolExplorer（wall_follow）か.
        map_mode: `follow_goal_generator_node` の `map_mode` パラメータ.
        nav_ok: 直前の Nav2 ウェイポイント結果（成功なら押し込み不要）.
        push_count: このウェイポイントに対して既に試みた押し込み回数.
        push_max: 押し込みを試みる最大回数（`patrol_gate_push_max`）.

    Returns:
        True なら GATE_TRAVERSAL による押し込みを開始すべき。壁正面等で1cmも
        進めない場合は `_check_through_safe()` 側が自然に空振りするため、
        ここでは「試す価値があるか」だけを判定する。
    """
    if nav_ok or not is_patrol or map_mode != 'existing':
        return False
    return push_count < push_max


def tier2_goal_already_reached(
    robot_x: float,
    robot_y: float,
    goal_x: float,
    goal_y: float,
    min_dist_m: float,
) -> bool:
    """Tier2 ゴールがロボットの現在位置に近すぎて Nav2 へ送る意味が無いか判定する.

    `PatrolExplorer`（P7-5 再アンカー含む）はロボットの現在位置に最も近い
    未消化ウェイポイントを無条件に選ぶため、地図確立直後（タグ検出で initialpose
    が投入された直後）や Tier1 から Tier2 へ復帰した直後は、選ばれた点がロボットの
    footprint/inflation の内側に落ちることがある。この場合 Nav2 は経路計画に
    失敗して即座に FAILED を返すのではなく、"ほぼ到達済みだが向きが合わない"
    という半端な状態で rotate_to_heading の内部リカバリーへ入り、進捗チェッカーが
    純粋な回頭を停滞と判定しないため**事実上無期限にその場旋回を続ける**
    （2026-08-07 実機で2回連続再現、`todo/logs/navigation.md#n19-12-2026-08-07`）。
    加えて `record_outcome()` は Nav2 の CANCELED を失敗として数えないため、
    外部要因（Tier1 割り込み等）でこのハングしたゴールがキャンセルされるだけでは
    リトライ上限に達せず、同じ近すぎるウェイポイントへ戻り続けてしまう。

    Args:
        robot_x: ロボットの現在 world 座標 X (m).
        robot_y: 同 Y (m).
        goal_x: Tier2 が提案したゴールの world 座標 X (m).
        goal_y: 同 Y (m).
        min_dist_m: この距離未満なら「既に到達済み」とみなす閾値 (m)。

    Returns:
        True なら Nav2 へ送らず即座に到達扱い（`record_outcome(nav_ok=True)`
        相当）にすべき。
    """
    return math.hypot(goal_x - robot_x, goal_y - robot_y) < min_dist_m


def pick_search_goal(
    frontiers,
    robot_x: float,
    robot_y: float,
    heading: Optional[Tuple[float, float]] = None,
    min_dist: float = 0.6,
    max_dist: float = 6.0,
    heading_weight: float = 1.5,
    width_weight: float = 0.2,
    dist_weight: float = 0.3,
):
    """フロンティア候補から探索ゴールを進行方向バイアス付きで1つ選ぶ（ROS2非依存）.

    最後に見た進行方向(heading)に整合し、近く、開口の広いフロンティアを優先する。
    地図（OccupancyGrid）からの frontier 検出自体は呼び出し側（ノード）が
    frontier_explorer_logic で行い、その結果（(cx, cy, width) 列）を渡す。

    Args:
        frontiers: (cx, cy, width) のイテラブル（world 座標 m, 幅 m）.
        robot_x: ロボットの world 座標 X (m).
        robot_y: ロボットの world 座標 Y (m).
        heading: ロスト直前の進行方向の単位ベクトル。None なら方向バイアス無し.
        min_dist: 候補とみなす最短距離 (m)。これ未満は除外.
        max_dist: これを超える候補はスコアにペナルティを与える（除外はしない）.
        heading_weight: 進行方向整合のスコア重み.
        width_weight: 開口幅のスコア重み.
        dist_weight: 距離ペナルティの重み.

    Returns:
        選択フロンティアの (gx, gy)。候補が無ければ None。
    """
    best = None
    best_score = -math.inf
    for cx, cy, width in frontiers:
        dx = cx - robot_x
        dy = cy - robot_y
        dist = math.hypot(dx, dy)
        if dist < min_dist:
            continue
        align = 1.0
        if heading is not None and dist > 1e-6:
            align = (dx / dist) * heading[0] + (dy / dist) * heading[1]
        penalty = 0.0 if dist <= max_dist else 5.0
        score = (heading_weight * align
                 + width_weight * width
                 - dist_weight * dist
                 - penalty)
        if score > best_score:
            best_score = score
            best = (cx, cy)
    return best


class FollowRecoveryLogic:
    """breadcrumb 記録と Tier 状態機械で追従リカバリーを判定する."""

    def __init__(
        self,
        enabled: bool,
        buffer_sec: float = 5.0,
        extrapolate_dist: float = 1.0,
        # tier1_timeout_sec: float = 8.0,
        tier1_timeout_sec: float = 15.0,  # 先回り目標が遠い場合も粘れるよう長めに設定
        min_breadcrumb_dist: float = 0.15,
        tier2_enabled: bool = False,
        search_giveup_timeout_sec: float = 60.0,
        initial_search_grace_sec: float = 0.0,
        look_pause_sec: float = 0.0,
        tier1_extend_max: int = 0,
        heading_min_consistency: float = 0.6,
        heading_min_segments: int = 3,
        trail: Optional[TargetTrail] = None,
    ) -> None:
        """パラメータを設定し内部状態を初期化する.

        Args:
            enabled: リカバリー有効フラグ（False なら常に STOP を返す）.
            buffer_sec: breadcrumb の保持秒数.
            extrapolate_dist: 進行方向への先回り距離 [m].
            tier1_timeout_sec: Tier1 で諦めるまでの秒数.
            min_breadcrumb_dist: breadcrumb を追加する最小移動距離 [m].
            tier2_enabled: Tier2（探索）有効フラグ（地図ありの場合のみ True）.
            search_giveup_timeout_sec: Tier2 探索を諦めるまでの秒数.
            initial_search_grace_sec: 一度も対象を検出していない状態（breadcrumb
                なし）で Tier2 へ即突入するまでの猶予秒数（T-22-8）。既定 0.0 は
                従来通り即座に Tier2 へ入る（人追従の背骨は無変更）。search_object
                （静止した既知物体を探すユースケース）のように、対象がその場に
                いる前提で少し待ってから検出を試したい場合に正の値を渡す。
            look_pause_sec: breadcrumb がありロストが確定した直後、Tier1 先回り
                （車体を走らせる）へ入る前にその場で停止する秒数（P4-8）。
                ロボットの直進上限（0.10 m/s、Issue-19）に対しターレットの
                サーチ掃引（22.5°/s、P4-6）は圧倒的に速く、数秒止まって
                タレットに優先窓（アンカー中心 ±search_priority_deg）を
                消化させる方が、Nav2 が走り出して視点をブラしながら探すより
                費用対効果が高い（コスト: 0.10 m/s × 数秒 ≒ 数十cmの前進を
                失うだけ）。既定 0.0 は従来通り即座に Tier1 へ入る（後方互換）。
                `step_lost()` に渡す `los_clear=False`（視線が障害物で塞がれて
                いる＝角の陰に消えた等、その場で見渡しても原理的に再捕捉
                不能）の場合はこの値によらずポーズをスキップする。
            tier1_extend_max: 予測ゴールに到達しても見つからなかったとき、
                進行方向へさらに `extrapolate_dist` だけ延長して Tier1 を
                続ける最大回数。既定 0 は従来動作（到達した時点で Tier2 へ）。
                **人は歩き続けているので、先回り地点に着いた時点で「まだ先に
                いる」方が自然**という判断で粘らせるためのもの。無限に延長すると
                壁へ突っ込み続けるので必ず有限回にする（延長のたびにゴールは
                進行方向へ単調に遠ざかるので、N19-10 の「必ず前へ進むか終わる」
                不変条件は保たれる）。
            heading_min_consistency: 進行方向を信用する最小の方向一貫性 R
                （`trail_heading()`、0.0〜1.0）。これ未満なら方向不明と
                して扱い、外挿せず最終目撃点そのものをゴールにする（T-47）。
                0.0 で従来動作（どんな軌跡でも外挿する）へロールバック。
            heading_min_segments: 方向を信用する最小セグメント数。breadcrumb
                2点＝1セグメントでは R が自明に 1.0 になり情報が無いため、
                最低数を要求する（T-47）。
            trail: 共有する人の軌跡（RF-8b）。None なら buffer_sec /
                min_breadcrumb_dist で自前の `TargetTrail` を作る。渡した場合は
                buffer_sec / min_breadcrumb_dist は使わず trail 側の値に従う.
        """
        self.enabled = enabled
        self._trail = trail if trail is not None else TargetTrail(
            buffer_sec=buffer_sec, min_breadcrumb_dist=min_breadcrumb_dist)
        self.extrapolate_dist = extrapolate_dist
        self.tier1_timeout_sec = tier1_timeout_sec
        self.tier2_enabled = tier2_enabled
        self.search_giveup_timeout_sec = search_giveup_timeout_sec
        self.initial_search_grace_sec = initial_search_grace_sec
        self.look_pause_sec = look_pause_sec
        self.tier1_extend_max = tier1_extend_max
        self.heading_min_consistency = heading_min_consistency
        self.heading_min_segments = heading_min_segments

        self._state = STATE_FOLLOWING
        self._activation_time: Optional[float] = None
        self._look_start: Optional[float] = None
        self._look_goal: Optional[Tuple[float, float, float]] = None
        self._tier1_start: Optional[float] = None
        self._tier2_start: Optional[float] = None
        self._recovery_goal: Optional[Tuple[float, float, float]] = None
        self._lost_heading: Optional[Tuple[float, float]] = None
        # Tier1 候補列（予測ゴール + breadcrumb 実測点を新→古の順で並べたもの）。
        # Tier1 突入時に breadcrumb をスナップショットして保持するため、
        # 探索中に buffer_sec で prune されて消えることはない。
        self._tier1_candidates: list = []
        self._tier1_idx: int = 0
        # 予測ゴールに到達しても見つからず、進行方向へ延長した回数（N24-88）。
        self._tier1_extends: int = 0
        # Tier2 探索アンカー（人が向かった先＝Tier1 予測ゴールの (x, y)）。
        # Tier1 経由で Tier2 に入ったときのみ設定され、Tier2 のフォーカス領域探索の
        # 中心として使う。後退した実測点ではなく常に予測の最先端を指す。
        self._search_anchor: Optional[Tuple[float, float]] = None
        # 直近の方向一貫性ゲート判定 (consistency, segments, passed)（N24-91診断用）。
        # 判定そのものには使わない。ゲートがなぜ外挿しなかったかを実機ログから
        # 見えるようにするためだけの値。
        self._last_heading_diag: Optional[Tuple[float, int, bool]] = None
        # 対象を最後に「見えている」と確認した時刻（`mark_visible()` で更新、T-79a）。
        # 進行方向の推定窓の終端に使う。breadcrumb は対象が `min_breadcrumb_dist`
        # 以上動いたときしか増えないため、最新 breadcrumb の時刻は「最後に見た時刻」
        # ではない（立ち止まって見えている間、breadcrumb は古いまま残る）。
        self._last_seen_time: Optional[float] = None

    @property
    def state(self) -> str:
        """現在のリカバリー状態を返す."""
        return self._state

    @property
    def recovery_goal(self) -> Optional[Tuple[float, float, float]]:
        """Tier1 先回りゴール座標を返す（未設定時は None）."""
        return self._recovery_goal

    @property
    def trail(self) -> TargetTrail:
        """判断が読む人の軌跡（RF-8b、ノード・他の policy と共有）."""
        return self._trail

    @property
    def _crumbs(self) -> Deque[Tuple[float, float, float]]:
        return self._trail.crumbs

    @property
    def buffer_sec(self) -> float:
        """breadcrumb の保持秒数（trail の値）."""
        return self._trail.buffer_sec

    @property
    def min_breadcrumb_dist(self) -> float:
        """breadcrumb を追加する最小移動距離 [m]（trail の値。Tier1 候補の解像度にも使う）."""
        return self._trail.min_breadcrumb_dist

    def last_heading(self) -> Optional[Tuple[float, float]]:
        """ロスト直前に推定した進行方向の単位ベクトルを返す（探索バイアス用）."""
        return self._lost_heading

    def last_heading_diagnostic(self) -> Optional[Tuple[float, int, bool]]:
        """直近の方向一貫性ゲート判定 (consistency, segments, passed) を返す（N24-91）.

        T-47 の R ゲートは何も出力せずに「方向不明→外挿しない」へ倒れるため、
        通常走行でも頻発しているのか、意図どおり往復・滞留時だけ効いているのかを
        実機ログから区別する手段が無かった。`_direction_with_confidence()` を
        呼ぶたびに更新される。一度も評価していなければ None.
        """
        return self._last_heading_diag

    def tier1_final_goal(self) -> Optional[Tuple[float, float, float]]:
        """Tier1 候補列の先頭（＝予測ゴール、後退しても変わらない最終目標）を返す（N24-92）.

        現在ポインタの `recovery_goal` は `tier1_outcome()` が Nav2 失敗のたびに
        手前の実測点（候補列の後方）へ後退させる。表示側が「最終的にどこへ
        向かっているか」と「いま実際に走っている経由点」を別マーカーで両方
        描けるよう、後退の影響を受けない候補列の先頭を独立に取得する手段
        （2026-09-18、ユーザー要望）。Tier1 中でなければ None.
        """
        if self._state != STATE_TIER1 or not self._tier1_candidates:
            return None
        return self._tier1_candidates[0]

    def search_anchor(self) -> Optional[Tuple[float, float]]:
        """Tier2 フォーカス探索の中心（人が向かった先）を返す（未設定時は None）.

        Tier1 の予測ゴール（最終目撃点＋進行方向延長）の (x, y)。Tier1 を経ずに
        入った初期探索では None。Tier2 のゲート選定をこの地点周辺に閉じるのに使う。
        """
        return self._search_anchor

    def peek_recovery_goal(self) -> Optional[Tuple[float, float, float]]:
        """現在の breadcrumb から算出される Tier1 先回りゴールを覗き見る（P4-8）.

        `step_lost()` を呼ばず、状態も一切変更しない。ロストが確定した
        時点でノード側が LOS（視線）判定を行い `step_lost(los_clear=...)`
        に渡すために、判定対象となるゴール座標を先に取得する用途で使う。
        breadcrumb が無ければ None（`step_lost()` と同じ入力で同じ結果）.
        """
        return self._compute_recovery_goal()

    def breadcrumb_count(self) -> int:
        """現在保持している breadcrumb（軌跡点）の数を返す（ログ・判定用）."""
        return self._trail.count()

    def breadcrumb_points(self) -> List[Tuple[float, float]]:
        """現在保持している breadcrumb を古→新の (x, y) 順で返す（可視化用）."""
        return self._trail.points()

    def last_seen_point(self) -> Optional[Tuple[float, float]]:
        """最後に実測した人物位置 (x, y) を返す（`TargetTrail.last_seen()`）."""
        return self._trail.last_seen()

    def trail_follow_goal(
        self, standoff: float
    ) -> Optional[Tuple[float, float, float]]:
        """軌跡上で対象から standoff [m] 手前の点を返す（`TargetTrail.goal_behind_target()`）."""
        return self._trail.goal_behind_target(standoff)

    def reset(self) -> None:
        """breadcrumb と状態をすべて初期化する."""
        self._trail.clear()
        self._state = STATE_FOLLOWING
        self._look_start = None
        self._look_goal = None
        self._tier1_start = None
        self._tier2_start = None
        self._recovery_goal = None
        self._lost_heading = None
        self._tier1_candidates = []
        self._tier1_idx = 0
        self._tier1_extends = 0
        self._search_anchor = None
        self._last_heading_diag = None
        self._last_seen_time = None

    def mark_visible(self, now: float) -> None:
        """対象が見えている間に呼び、リカバリー状態を FOLLOWING へ戻す."""
        self._last_seen_time = now
        self._state = STATE_FOLLOWING
        self._look_start = None
        self._look_goal = None
        self._tier1_start = None
        self._tier2_start = None
        self._recovery_goal = None
        self._lost_heading = None
        self._tier1_candidates = []
        self._tier1_idx = 0
        self._tier1_extends = 0
        self._search_anchor = None

    def record(self, now: float, x: float, y: float) -> None:
        """対象位置（goal_frame）を breadcrumb として記録する（共有の TargetTrail へ委ねる）."""
        self._trail.record(now, x, y)

    def step_lost(self, now: float, los_clear: bool = True) -> RecoveryDecision:
        """対象を見失っている間に毎周期呼び、取るべき行動を判定する.

        Args:
            now: 現在時刻 [s].
            los_clear: ロスト直前の推定方位への視線(LOS)が通っているか
                （`localization_safety_logic.los_clear_toward()`、P4-8）。
                `look_pause_sec > 0.0` のときのみ意味を持つ。False（角の
                陰に消えた等、見渡しても原理的に再捕捉不能）ならポーズを
                スキップして直ちに Tier1 へ入る。呼び出し側が LOS 判定を
                行わない場合は既定 True（＝ポーズを行う）のままでよい.
        """
        if not self.enabled:
            return RecoveryDecision(
                MODE_STOP, STATE_DISABLED, None, 'recovery_disabled')

        if self._activation_time is None:
            self._activation_time = now

        self._prune()

        if self._state == STATE_FOLLOWING:
            goal = self._compute_recovery_goal()
            if goal is None:
                # breadcrumb なし（起動直後・一度も追従していない）。
                # Tier2 有効なら即探索開始。無効なら停止して人が現れるのを待つ。
                if self.tier2_enabled:
                    if (self.initial_search_grace_sec > 0.0
                            and now - self._activation_time
                            < self.initial_search_grace_sec):
                        return RecoveryDecision(
                            MODE_STOP, STATE_FOLLOWING, None,
                            'initial_search_grace')
                    return self._enter_tier2(now, 'no_breadcrumb_initial_search')
                return RecoveryDecision(
                    MODE_STOP, STATE_FOLLOWING, None, 'no_breadcrumb')
            self._lost_heading = self._compute_heading()
            if self.look_pause_sec > 0.0 and los_clear:
                self._state = STATE_LOOK
                self._look_start = now
                self._look_goal = goal
                return RecoveryDecision(
                    MODE_STOP, STATE_LOOK, None, 'look_pause_start')
            return self._enter_tier1(now, goal)

        if self._state == STATE_LOOK:
            if self._look_start is not None and \
                    now - self._look_start < self.look_pause_sec:
                return RecoveryDecision(
                    MODE_STOP, STATE_LOOK, None, 'look_pause')
            goal = self._look_goal
            self._look_start = None
            self._look_goal = None
            return self._enter_tier1(now, goal)

        if self._state == STATE_TIER1:
            if self._tier1_start is None or \
                    now - self._tier1_start >= self.tier1_timeout_sec:
                return self._enter_tier2(now, 'tier1_timeout')
            return RecoveryDecision(
                MODE_RECOVER_GOTO, STATE_TIER1, self._recovery_goal, 'tier1_pursue')

        if self._state == STATE_TIER2:
            if self._tier2_start is None or \
                    now - self._tier2_start >= self.search_giveup_timeout_sec:
                self._state = STATE_GIVEUP
                return RecoveryDecision(
                    MODE_GIVEUP, STATE_GIVEUP, None, 'search_timeout')
            return RecoveryDecision(
                MODE_SEARCH, STATE_TIER2, None, 'tier2_search')

        return RecoveryDecision(MODE_GIVEUP, STATE_GIVEUP, None, 'given_up')

    def tier1_outcome(self, now: float, reached: bool) -> None:
        """Tier1 ゴールの Nav2 結果を反映し、次に試す候補を決める.

        候補列は `[予測ゴール, 実測点(新), 実測点(次に新), ..., 実測点(最古)]` の順。
        到達失敗（ABORT/REJECT）ならポインタを1つ古い実測点へ進める（先回りが遠すぎた
        ときに手前の通行実績点まで後退して粘る）。到達成功なら、たどり着いた候補より
        古い（後退方向の）候補を捨てて予測ゴールへポインタを戻し再挑戦する。これにより
        「到達したら次も予測から」を実現しつつ、既に到達した地点より後ろへは戻らない
        （振動防止・単調前進の保証）。候補を使い切って尽きたら Tier2 へ遷移する。

        予測ゴール（ポインタ 0）そのものに到達した場合は Tier1 を終了して Tier2 へ
        遷移する（N19-10）。Tier1 は「人が向かった先へ先回りする」フェーズであり、
        その先回り地点まで行って見つからなかった時点で Tier1 のモデルは尽きている
        （残る候補はすべて後退方向で、既に通過した地点）。旧実装はこの場合に
        `_recovery_goal` へ到達したばかりの予測ゴールを再設定していたため、
        呼び出し側が同じゴールを再送 → Nav2 が即 SUCCEEDED → また再設定、という
        ビジーループになり `tier1_timeout_sec` を空回りで使い切っていた。

        この分岐により Tier1 は「Nav2 の結果が返るたびに必ずポインタが進むか
        Tier1 自体が終わる」という単調性を持ち、同じゴールを再提案しなくなる。

        Args:
            now: 現在時刻 [s]（Tier2 遷移が発生した場合の起点に使う）.
            reached: Nav2 ゴールに到達できたか（SUCCEEDED なら True）.
        """
        if self._state != STATE_TIER1 or not self._tier1_candidates:
            return
        if reached:
            if self._tier1_idx == 0:
                # 予測ゴールに着いたが見つからない。人は歩き続けているはずなので、
                # 予算がある限り進行方向へさらに延長して粘る（N24-88）。延長ゴールは
                # 必ず進行方向へ遠ざかるため「同じゴールを再提案しない」という
                # N19-10 の不変条件は保たれる。
                extended = self._extend_tier1_goal()
                if extended is not None:
                    self._tier1_extends += 1
                    self._tier1_candidates[0] = extended
                    self._recovery_goal = extended
                    return
                self._enter_tier2(now, 'tier1_predicted_goal_reached')
                return
            self._tier1_candidates = self._tier1_candidates[:self._tier1_idx + 1]
            self._tier1_idx = 0
        else:
            self._tier1_idx += 1
            if self._tier1_idx >= len(self._tier1_candidates):
                self._enter_tier2(now, 'tier1_candidates_exhausted')
                return
        self._recovery_goal = self._tier1_candidates[self._tier1_idx]

    def _enter_tier1(
        self, now: float, goal: Tuple[float, float, float]
    ) -> RecoveryDecision:
        """Tier1（軌跡先回り）へ遷移する.

        `STATE_FOLLOWING`（見渡しポーズ無し）と `STATE_LOOK`（ポーズ経過後）
        の両方から呼ばれる共通の入口。ポーズの有無に関わらず、Tier1 に
        入った瞬間のゴール算出・候補列構築ロジックは同一であるべき
        （P4-8: ポーズ中は breadcrumb が増えないため、ポーズ開始時に
        覗いたゴールをそのまま使ってよい）。
        """
        self._state = STATE_TIER1
        self._tier1_start = now
        self._tier1_candidates = self._build_tier1_candidates(goal)
        self._tier1_idx = 0
        self._recovery_goal = self._tier1_candidates[0]
        return RecoveryDecision(
            MODE_RECOVER_GOTO, STATE_TIER1, self._recovery_goal, 'enter_tier1')

    def _extend_tier1_goal(self):
        """予測ゴールを進行方向へもう `extrapolate_dist` だけ延長して返す（N24-88）.

        Returns:
            延長後の (x, y, yaw)。予算切れ・進行方向不明・現在の予測ゴールが
            無い場合は None（＝Tier2 へ落ちる）.
        """
        if self._tier1_extends >= self.tier1_extend_max:
            return None
        if not self._tier1_candidates:
            return None
        heading = self._lost_heading or self._compute_heading()
        if heading is None:
            return None
        gx, gy, _ = self._tier1_candidates[0]
        ux, uy = heading
        return (gx + ux * self.extrapolate_dist,
                gy + uy * self.extrapolate_dist,
                math.atan2(uy, ux))

    def _build_tier1_candidates(self, predicted_goal):
        """予測ゴールに breadcrumb 実測点（新→古）を後続候補として連結する.

        breadcrumb は Tier1 突入時点の `self._crumbs` をこの時点でリスト化するため、
        以降 `_prune` で古い breadcrumb が消えても候補列自体は影響を受けない
        （Tier1 突入時にスナップショットされる）。

        連結後、直前に採用した候補から `min_breadcrumb_dist` 未満しか離れていない
        候補は落とす（N19-10）。対象がほぼ静止したままロストすると
        `_compute_recovery_goal()` は延長ができず最新 breadcrumb そのもの
        （`(lx, ly, 0.0)`）を返すため、予測ゴールと後続の最新実測点が同一座標に
        なる。Nav2 が失敗したのと同じ座標へ後退しても必ず同じ結果になるだけで、
        候補列と `tier1_timeout_sec` を無駄に消費する。breadcrumb 自体が
        `min_breadcrumb_dist` 間隔で記録されているので、この距離を「候補として
        別物と見なす解像度」に流用する（Nav2 の xy_goal_tolerance 0.10 より大きい）。
        """
        yaw = predicted_goal[2]
        ordered = [predicted_goal]
        ordered += [(x, y, yaw) for (_, x, y) in reversed(self._crumbs)]
        candidates: list = []
        for cand in ordered:
            if candidates:
                kx, ky = candidates[-1][0], candidates[-1][1]
                if math.hypot(cand[0] - kx, cand[1] - ky) < self.min_breadcrumb_dist:
                    continue
            candidates.append(cand)
        return candidates

    def _enter_tier2(self, now: float, reason: str) -> RecoveryDecision:
        """Tier2（探索）へ遷移する。Tier2 無効なら GIVEUP へ。

        Tier1 経由（`_tier1_candidates` が非空）で入る場合は、予測ゴール
        （候補列の先頭＝人が向かった先の最先端）を Tier2 探索アンカーとして
        引き継ぐ。これにより Tier2 は人の向かった領域に閉じて探索できる。
        """
        if not self.tier2_enabled:
            self._state = STATE_GIVEUP
            return RecoveryDecision(
                MODE_GIVEUP, STATE_GIVEUP, None, reason + '_no_tier2')
        if self._tier1_candidates:
            px, py = self._tier1_candidates[0][0], self._tier1_candidates[0][1]
            self._search_anchor = (px, py)
        self._state = STATE_TIER2
        self._tier2_start = now
        return RecoveryDecision(MODE_SEARCH, STATE_TIER2, None, 'enter_tier2')

    # ─── 内部ヘルパー ─────────────────────────────────────────

    def _prune(self) -> None:
        """古い breadcrumb を破棄する（`TargetTrail.prune()`、T-47 の凍結もそちら）."""
        self._trail.prune()

    def _direction_with_confidence(
        self,
    ) -> Optional[Tuple[float, float, float]]:
        """方向一貫性ゲートを通過した進行方向を (ux, uy, R) で返す（T-47）.

        ゲートを通らない（軌跡が往復している・至近で滞留していた・セグメントが
        少なすぎる）場合は None。呼び出し側は「方向不明」として扱い、外挿しない。

        呼ぶたびに `_last_heading_diag`（consistency, segments, passed）を更新する
        （N24-91: ゲートが「なぜ外挿しなかったか」を実機ログから見えるようにする診断用）。

        方向の推定に使うのは**最後に見た時刻から `buffer_sec` 以内**の breadcrumb
        だけ（T-79a）。`prune()` は最新 breadcrumb の時刻基準なので、対象が立ち止まって
        見えている間は数十秒前の歩行の軌跡が残り、それを使うと立ち止まったあと別の向きへ
        数歩で消えた人に**古い向きへ自信満々に外挿する**（T-47 の退行）。ロスト中は
        最後に見た時刻が止まるので、T-47 の「ロスト中はバッファを凍結」は保たれる.
        """
        crumbs = list(self._crumbs)
        if self._last_seen_time is not None:
            cutoff = self._last_seen_time - self.buffer_sec
            crumbs = [c for c in crumbs if c[0] >= cutoff]
        result = trail_heading([(x, y) for (_, x, y) in crumbs])
        if result is None:
            self._last_heading_diag = (0.0, 0, False)
            return None
        ux, uy, consistency, segments = result
        passed = (segments >= self.heading_min_segments
                  and consistency >= self.heading_min_consistency)
        self._last_heading_diag = (consistency, segments, passed)
        if not passed:
            return None
        return (ux, uy, consistency)

    def _compute_heading(self) -> Optional[Tuple[float, float]]:
        """信頼できる進行方向の単位ベクトルを返す（信頼できなければ None）.

        None は下流で「方向バイアスを掛けない」へ素直に伝播する:
        `last_heading()`（タレットのサーチ掃引バイアス、P4-6）と
        `_extend_tier1_goal()`（T-42 の延長）はどちらも None で無効化される。
        信用できない方向へ最大 `extrapolate_dist × tier1_extend_max` まで
        走り続けるのが 2026-09-18 の実機被害の増幅要因だったため、
        ここで止めるのが正しい（T-47）。
        """
        direction = self._direction_with_confidence()
        if direction is None:
            return None
        return (direction[0], direction[1])

    def _compute_recovery_goal(self) -> Optional[Tuple[float, float, float]]:
        """最終目撃点＋進行ベクトル延長で先回りゴールを算出する.

        進行方向が信用できない場合は外挿せず最終目撃点そのものを返す（T-47）。

        Returns:
            (x, y, yaw): goal_frame での先回り位置と進行方向 [m, m, rad]。
            breadcrumb が無い場合は None。
        """
        if not self._crumbs:
            return None
        _, lx, ly = self._crumbs[-1]
        direction = self._direction_with_confidence()
        if direction is None:
            return (lx, ly, 0.0)
        ux, uy, _ = direction
        gx = lx + ux * self.extrapolate_dist
        gy = ly + uy * self.extrapolate_dist
        yaw = math.atan2(uy, ux)
        return (gx, gy, yaw)


def recovery_visible_reset_reason(
    count: int,
    prev_error: float,
    cur_error: float,
    diverge_tol: float,
    prev_track_id: str,
    cur_track_id: str,
) -> Optional[str]:
    """再検出 grace カウンタをリセットすべき理由を返す（不要なら None）.

    Tier1/Tier2 中の再検出は grace 期間（連続確認）を経て確定するが、単に
    「見えた回数」だけをカウントすると、track_id の異なる複数の短命な誤検出が
    入れ替わり立ち替わり現れても連続とみなされ確定してしまう（T-33、パトロール
    走行中に壁際で発生した誤検出が2回連続で見えただけでTier2を中断していた）。
    誤差の悪化に加え、track_id が前回と異なる場合もリセット対象にすることで
    「同一物体が grace 期間ぶん見え続けた」ことを要求する。空の track_id
    （tracker 無効時等）は継続性チェックの対象外とし、従来どおり誤差のみで判定する。

    Args:
        count: リセット判定時点での現在の grace カウント（加算前）.
        prev_error: 前回の中心誤差の絶対値.
        cur_error: 今回の中心誤差の絶対値.
        diverge_tol: 誤差悪化とみなす許容差.
        prev_track_id: 前回確認時の tracking_id（空文字列は「無し」扱い）.
        cur_track_id: 今回の tracking_id.

    Returns:
        'diverge': 誤差が悪化したためリセット。
        'track_id_changed': track_id が変わったためリセット。
        None: リセット不要（count が 0 以下、または継続とみなせる）。
    """
    if count <= 0:
        return None
    if cur_error > prev_error + diverge_tol:
        return 'diverge'
    if prev_track_id and cur_track_id and prev_track_id != cur_track_id:
        return 'track_id_changed'
    return None


@dataclass
class VisibleGraceState:
    """再検出 grace の進行状態（1つの検出フレーム系列に対する連続カウント）."""

    count: int = 0
    prev_error: float = 0.0
    track_id: str = ''
    last_frame_seq: Optional[int] = None


@dataclass
class VisibleGraceResult:
    """`advance_visible_grace()` の判定結果."""

    state: VisibleGraceState
    confirmed: bool
    reset_reason: Optional[str]
    counted: bool


def advance_visible_grace(
    state: VisibleGraceState,
    frame_seq: int,
    visible: bool,
    cur_error: float,
    cur_track_id: str,
    diverge_tol: float,
    grace_count: int,
) -> VisibleGraceResult:
    """再検出 grace を1フレームぶん進め、確定したかを返す.

    数えるのは**対象が実際に写っている検出フレームだけ**である。`visible` と
    `frame_seq` の2つがこの関数の存在意義で、どちらも「呼ばれた回数」を
    「連続する検出フレーム数」へ翻訳するために要る。

    **`frame_seq` が前回と同一なら数えない**（T-33-2）。grace は「同一物体が
    連続する検出フレームで見え続けた」ことを要求する機構（T-33）だが、
    呼び出し側（`follow_goal_generator_node`）は検出メッセージ到着時
    （`info_cb`）と周期タイマー（`on_timer`）の両方からこの判定を回す。
    カウントを「呼ばれた回数」で数えると、**新しい検出が1つも来ていなくても
    タイマーが同じ最新メッセージを読み直して二重に数えてしまう**。
    実機既定値（`goal_update_rate_hz`=2.0 → 0.5秒周期、`lost_timeout_sec`=1.5、
    `recovery_visible_grace_count`=2）では、たった1フレームの誤検出でも
    「`info_cb` で1回＋タイマーで最大3回」数えられて必ず grace を満たす。

    **`visible=False` のフレームは数えない**（T-33-3）。`object_tracking_info_node`
    は対象が写っていないフレームでも `target_visible=False` / `center_error=0.0` /
    `tracking_id=''` の `ObjectTrackingInfo` を毎フレーム publish する（この定常
    publish 自体は知覚死活監視 P8-13 が依存している）。ノード側の `_info_seq` は
    可視・不可視を問わず進むため、`frame_seq` だけを見ていると
    **「誤検出1フレーム＋以後ずっと非検出」でも grace を満たしてしまう**
    （`is_lost()` は `lost_timeout_sec`=1.5 秒ぶん猶予するので、その間タイマーは
    非検出フレームを最新メッセージとして読み直し続ける）。しかも非検出フレームは
    `center_error=0.0`（誤差悪化にならない）・`tracking_id=''`（継続性チェックの
    対象外）なので、`recovery_visible_reset_reason()` の2つのチェックはどちらも
    原理的に発火しない。T-33-2 で二重カウントを塞いでも、この経路だけで
    「1フレームの誤検出が0.5秒後に再検出として確定する」という T-33 の症状が
    そのまま残る。

    非検出フレームは**カウントをリセットもしない**（状態を一切変えない）。
    YOLO は実機で検出を取りこぼす（T-35: 1フレームおきの欠落が最悪ケース）ため、
    厳密に「連続する可視フレーム」を要求すると本物の再捕捉まで確定できなくなる。
    連続性の上限はノード側が別途担保している——`is_lost()`（1.5秒）が真になった
    時点で `_recovery_visible` は初期化されるので、可視フレーム間の間隔が
    `lost_timeout_sec` を超えて開けば streak は自動的に切れる。

    Args:
        state: 直前の grace 状態.
        frame_seq: 検出メッセージごとに単調増加する通し番号（同一なら同じフレーム）.
        visible: そのフレームで対象が実際に検出されているか（`target_visible` かつ
            `confidence` が閾値以上）。False なら証拠として数えない.
        cur_error: 今回の中心誤差の絶対値.
        cur_track_id: 今回の tracking_id（空文字列は「無し」扱い）.
        diverge_tol: 誤差悪化とみなす許容差.
        grace_count: 確定に必要な連続フレーム数（0 以下なら grace 無効＝可視で即確定）.

    Returns:
        VisibleGraceResult: 更新後の状態・確定したか・リセット理由・今回数えたか.
    """
    if not visible:
        # 検出の無いフレームは再検出の証拠にならない（肯定にも否定にも使わない）。
        return VisibleGraceResult(state, False, None, False)

    if grace_count <= 0:
        return VisibleGraceResult(VisibleGraceState(), True, None, False)

    if state.last_frame_seq is not None and frame_seq == state.last_frame_seq:
        # 同一検出フレームの再評価（タイマーが info_cb と同じメッセージを読んだ）。
        # 新しい証拠が無いのでカウントは進めない。
        return VisibleGraceResult(state, state.count >= grace_count, None, False)

    reason = recovery_visible_reset_reason(
        state.count, state.prev_error, cur_error,
        diverge_tol, state.track_id, cur_track_id)
    count = (0 if reason is not None else state.count) + 1
    new_state = VisibleGraceState(
        count=count,
        prev_error=cur_error,
        track_id=cur_track_id,
        last_frame_seq=frame_seq,
    )
    return VisibleGraceResult(new_state, count >= grace_count, reason, True)
