"""cmd_vel 前進ゲート（発生源非依存の最終安全層）の純ロジック.

N13-3（2026-07-22）。`/cmd_vel` へ直接 publish しているノードは4パッケージ・9箇所
あり（follow_goal_generator / yolo_follow / yoloworld / robot_agent / person_follower /
mapping_lifecycle / apriltag_servo / tag_localization_manager ＋ Nav2 velocity_smoother
＋ teleop）、個々の呼び出し箇所に安全チェックを足す方式では「どれか1つが暴走すれば
同じ事故が再発する」構造が残る（T-AT-6-21 の AMCL 発散インシデントが実例）。

そこで **モーターへ指令を送る唯一の出口** である `pico_bridge_node` の入口で、
発生源を問わず前進成分をゲートする。ここに置くことで「安全層が起動していない
モードがある」という状態が構造的に起こり得なくなる（Nav2 を起動しないモードが
存在するため、Nav2 層に置く設計では防げない）。

**後退・その場旋回は常に通す。** 前方が塞がった状態で全成分をゼロにすると、
壁の前で後退も旋回もできず永久に脱出不能になるため。

**二段ゾーン（減速帯＋非常停止帯、N15-10・2026-08-03）**:
従来は `stop_distance_m` 単独の一段ゲート（それ未満で前進 0 かつ `blocked=True`）
だった。costmap の `inflation_radius`（実効 footprint 接触＝base_link 基準0.165m）は
`stop_distance_m` の実行不能帯（base_link 基準 0.38m）よりずっと手前まで走行可能と
みなすため、Nav2 は「実行可能」と信じたゴールへ計画し、GUARD がその手前約21.5cmで
実行を拒む、というデッドゾーンが構造的に生まれていた（詳細な階段の全体像 →
`todo/logs/navigation.md#n15-clearance-ladder-2026-08-03`）。

`slow_distance_m`（`stop_distance_m` より大きい）を境に、その外側では従来どおり
全速、内側では `stop_distance_m` に向けて線形に前進速度を絞る「減速帯」を設ける。
減速帯では `blocked=False` のまま（Nav2 ゴールはキャンセルしない）にし、
`stop_distance_m` を下回って初めて `blocked=True`（非常停止・エスカレーション対象）
にする。これにより Nav2 の計画と GUARD の実行可能領域の乖離を縮め、壁への
最終接近を「急停止→ブロック検知→キャンセル→脱出」ではなく「滑らかな減速」に
変える。デッドゾーン自体は無くならない（`stop_distance_m` は変えていない）が、
その手前に本物の減速があることで空転・持続ブロックの発生頻度が下がる想定。

**不感帯補償（N16g → N17-2/N18-0）**:
本モジュールにはゲートとは別に、モーター出力の不感帯（breakaway）を補償する
`apply_wheel_deadband()` と、その補償量 `d` を条件付きで決める
`WheelDeadbandCompensator` も置いている。前者は「与えられた `d` でリマップする」
純関数、後者は「いま `d` を掛けるべきか」を車輪ごとの状態機械で決める。
どちらも `pico_bridge_node` の同じ出口（`cb_cmd_vel()`）で使われるため
同居させている。
"""
import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

# スキャン未受信・古い場合に使う「前方に障害物がある」とみなす番人値.
BLOCKED_UNKNOWN = 0.0


@dataclass
class GuardConfig:
    """前進ゲートの設定値."""

    enabled: bool = True
    # 前方この距離[m]未満に点があれば前進を完全に止める（非常停止帯）.
    #
    # **この距離は LiDAR (`laser_frame`) 基準**である点に注意（N14f, 2026-08-03）。
    # `robot.urdf` の laser_joint は base_link から前方 0.13m にあり、footprint の
    # 前端は 0.165m。したがって停止が掛かる障害物距離は base_link 基準で
    # 0.13 + stop_distance_m、前バンパーからの実空きは stop_distance_m - 0.035m。
    #
    # 旧既定 0.30（＝base_link基準 0.43m）は、`PatrolExplorer(wall_follow)` が
    # 壁から `patrol_target_clearance_m`(旧 0.25m) の位置に置くウェイポイントより
    # 手前で前進を止めてしまい、壁際ウェイポイントが構造的に到達不能だった
    # （2026-08-03 実機で連続ブロック→全体安全停止を再現）。ウェイポイント側の
    # クリアランスを広げると同時に、こちらも 0.25 へ小幅に詰めて整合させる
    # （前バンパー空き 0.215m は確保。詳細 → todo/logs/navigation.md#n14f-2026-08-03）.
    #
    # `_check_through_safe()`（GATE_TRAVERSAL/ノッジ/patrol押し込みの前方安全確認、
    # ai_control 側）・`guard_escape_min_clear_m`（ESCAPE の脱出方位判定）は
    # この値を基準に揃えること（N15-11、単一情報源が無いためコメントでの申し合わせ）。
    # **2026-08-13時点、ai_control側は未追随**（N13-9でこちらだけ0.25→0.12へ
    # 変更したため、GATE_TRAVERSAL/ESCAPE の前方安全確認はこの値より保守的な
    # ままになっている。安全側の不整合＝実害は無いが、揃え直すのが望ましい
    # 。→ todo/navigation.md N13-9）.
    #
    # コリドー方式の `stop_clearance_m` と等価になる換算値
    # `stop_clearance_m + corridor_front_offset_m` を維持している
    # （N13-8bの不変条件「正面の障害物は2方式で同一挙動」を壊さないため）。
    stop_distance_m: float = 0.12
    # この距離[m]未満〜stop_distance_m の間は前進速度を線形に絞る（減速帯、N15-10）。
    # stop_distance_m 以下なら減速帯は無効（従来の一段ゲートと同じ挙動）.
    #
    # costmap の inflation は base_link 基準 0.165m（footprint 接触）までしか
    # 「通行不可」とみなさないため、Nav2 は stop_distance_m の非常停止帯
    # （base_link 基準 0.38m）の存在を知らずに計画する。この間（約21.5cm）は
    # 「Nav2 が実行可能と信じ、GUARD が実行を拒む」構造的デッドゾーンで、
    # 従来は急停止→持続ブロック検知→ゴールキャンセルの経路でしか抜けられな
    # かった。減速帯を設けることで、Nav2 の計画どおり前進しつつ自然に速度を
    # 落とし、そのまま非常停止帯の手前で実質停止できるようにする
    # （詳細 → todo/logs/navigation.md#n15-clearance-ladder-2026-08-03）.
    slow_distance_m: float = 0.45
    # 前方コーンの半角[rad]（既定 0.35rad ≒ ±20°、同上に合わせる）.
    half_angle_rad: float = 0.35
    # スキャンがこの秒数より古い/未受信なら前進を止める（保守的側）.
    scan_timeout_sec: float = 1.0

    # ── 以下、コリドー方式（N13-8b, 2026-08-13）─────────────────────
    #
    # **コーン方式は衝突コースの障害物を停止判定前に取りこぼす**（2026-08-13、
    # 柱への左前方接触。詳細 → todo/logs/navigation.md#guard-左前方衝突-2026-08-13）。
    # 扇形は原点で1点に収束するため、ロボットに近づくほど横方向の視野が狭くなる。
    # footprint 左前コーナー(LiDAR基準 0.035, 0.15)に当たる軌道の障害物は
    # `atan2(0.15, x) <= half_angle_rad` すなわち x >= 0.411m の間しかコーン内に
    # おらず、range 0.437m（減速帯にかすっただけ）でコーンから外れて消える。
    # `stop_distance_m`(0.25) の判定に**一度も到達しない**。
    #
    # コリドー方式は「footprint をそのまま前方へ掃いた矩形」で見る。細くならない
    # ので、ぶつかるものは最後まで視野に残る。
    #
    # **実際に発動しうる距離帯（<= slow_distance_m）での横方向カバーの比較**
    # （それより遠方は距離で弾かれるので比較しても意味がない）:
    #
    #   range 0.45m（減速帯の外縁）: コーン 0.45*sin(0.35)=0.154m / コリドー 0.15m
    #                                → ほぼ同じ
    #   range 0.25m（非常停止帯）  : コーン 0.25*sin(0.35)=0.086m / コリドー 0.15m
    #                                → コリドーは 75% 広い
    #
    # つまり差は**近傍だけ**に出る（扇形が原点で1点に収束するため）。遠方の
    # カバーは変わらないので「視野を広げると狭所で誤停止が増える」は起きない。
    # コリドーが反応するのは進路上 |py| <= corridor_half_width_m に物がある場合
    # だけ、すなわち通路幅 <= 車体幅（0.30m）＝**直進では物理的に通れない**ときのみ.
    use_corridor: bool = True
    # コリドー半幅[m]。footprint の半幅（robot.urdf / nav2_params.yaml の
    # footprint は y=±0.15）。**広げると狭所での誤停止に直結する**ので、
    # 「実際にぶつかる範囲」より大きくしないこと.
    corridor_half_width_m: float = 0.15
    # 台形コリドー（2026-12-01、ユーザー指示）。前端から `corridor_front_chamfer_m` の
    # 範囲だけ半幅を `corridor_front_half_width_m`（前端で）から `corridor_half_width_m`
    # （chamfer 先端で）へ直線的に広げる＝前の角を斜めに削った形。狭い首へ斜めに入ると、
    # 通路半幅の外側（前端の角の少し先）に壁の角が入って止められ続けたため。
    # `corridor_front_chamfer_m` 0.0（既定）＝無効（従来の長方形）。
    # 無効値のとき `corridor_front_half_width_m` は見ない.
    corridor_front_chamfer_m: float = 0.0
    corridor_front_half_width_m: float = 0.15
    # LiDAR 基準での footprint 前端[m]。base_link 基準 0.165 から laser_joint の
    # 前方オフセット 0.13 を引いた値。clearance の原点になる.
    corridor_front_offset_m: float = 0.035
    # footprint 前端からこの余白[m]を切ったら前進を完全に止める（非常停止帯）。
    # 前後は footprint が対称（前端0.165・後端0.165）なので `rear_corridor_
    # clearance()` 側の判定にも同じ値を再利用している（evaluate_rotation()）。
    #
    # 2026-08-13（N13-9、ユーザー指示によりロボット中心からの距離で直接指定）:
    # 「前後は中心から25cm」の要求を換算 = 0.25 - 0.165(前後端) = 0.085。
    # **旧値は0.215**（中心から0.38m。N14f/N13-8bで実機知見から調整された値、
    # 経緯 → todo/logs/navigation.md#n14f-2026-08-03）。この変更は Nav2 の
    # costmap inflation（footprint接触=中心から0.165mまでしか通行不可と見ない）
    # と GUARD 停止帯の間の「Nav2は実行可能と信じ GUARD が拒む」デッドゾーンを
    # 縮める効果がある一方、N14f が踏んだ問題（パトロールウェイポイントが
    # 壁際で到達不能になる等）を再び踏むリスクとは表裏一体。実機で様子を見て
    # 調整すること.
    stop_clearance_m: float = 0.085
    # 左右コリドー（side_corridor_clearance()）専用の停止余白[m]（N13-9,
    # 2026-08-13）。footprint 側端からの余白なので、`stop_clearance_m`
    # （前後端基準）とは異なる値を独立に持てる。
    #
    # ユーザー指示「横は中心から15cm」（0.0）→「あと3cm延ばして」＝中心から
    # 18cmへ変更（同日）。換算 = 0.18 - 0.15(footprint半幅) = 0.03。
    # 側面は前後よりも検知範囲・稼働シーンともに保守性を落としてよいという
    # ユーザー判断（詳細 → todo/navigation.md N13-9）.
    side_stop_clearance_m: float = 0.03
    # 同じく減速帯の開始余白[m]（0.45 - 0.035 = 0.415）.
    slow_clearance_m: float = 0.415
    # コリドー内にこの点数以上そろって初めて採用する（単発ノイズ点で急停止する
    # のを防ぐ）。コーン方式の実装（純粋な min）はこの保護を持っていなかった.
    corridor_min_points: int = 2

    # ── 以下、旋回/後退時の側面・後方ゲート（N13-9, 2026-08-13）────────
    #
    # 前方ゲート（evaluate/evaluate_corridor）は前進成分のみを扱い、
    # 「後退・その場旋回は常に通す」設計だった。これは壁の前で脱出不能に
    # ならないための配慮（後退・旋回コマンド自体は止めない）だったが、
    # 実装は前進成分以外を無条件で素通しする単一の仕組みに畳み込まれており、
    # 結果として「側面・後方の障害物を無視してよい」という意図していなかった
    # 範囲まで一緒に素通ししていた。実機で、柱を車体側面（腹部分）付近に
    # 置いた状態で旋回させると接触することが確認された（前進はコリドー方式で
    # 正しく停止する。詳細 → todo/navigation.md N13-9）。
    #
    # LiDAR基準での footprint 後端[m]（robot.urdf: footprint 後端は base_link
    # 基準 -0.165、laser_joint は base_link から前方 0.13 なので
    # -0.165 - 0.13 = -0.295。符号を持たず「後方への距離」として正で持つ）.
    corridor_rear_offset_m: float = 0.295
    # 旋回/後退ゲート（evaluate_rotation()）自体の有効/無効スイッチ（N13-9d,
    # 2026-08-13）。**既定は無効**。
    #
    # 実機で、このゲートが追従側 ESCAPE 機構（`follow_goal_generator_node`の
    # 「その場旋回で脱出」）を巻き込み、前方・後方が同時に近い板挟み状況で
    # ESCAPE の脱出旋回そのものをブロックして自力脱出不能にする事象を確認した
    # （前方7.7cm・後方7.7〜7.9cmで`Nav result: FAILED/ABORTED`を繰り返し、
    # 最終的に「GUARD前進ブロックが5回連続→安全停止」に至った）。
    # 「後退・旋回は常に通す」という元のGUARD不変条件（壁の前で脱出不能に
    # ならないため）をこのゲートが部分的に破ったのが原因で、ESCAPE側の対策
    # （N13-9d、前進ノッジへのフォールバック等）が入るまでは無効にしておく。
    # `rear_corridor_clearance()`/`side_corridor_clearance()`自体の計算は
    # 変わらず行う（軽量なため）ので `ros2 param set` で即座に有効化できる.
    rotation_guard_enabled: bool = False

    # ── 以下、円弧コリドー（N24-94, 2026-10-13）──────────────────────
    #
    # 直線コリドーは「いまの車体の向きへ真っすぐ伸ばした矩形」しか見ない。
    # RPP が角を曲がろうとして円弧を描いている途中は、車体の正面に壁が来る
    # （曲がり切れば当たらない）ため、直線コリドーでは減速→停止→持続ブロック
    # →ゴールキャンセルになっていた（ユーザー報告「GUARD 発生で Nav が
    # ゴールを諦める」）。指令の曲率 ω/v から実際に掃く円弧の帯を判定する。
    #
    # 既定 False（このクラスの既定値＝従来の直線判定）。ノード側
    # （`cmd_vel_guard_arc_enabled`）で有効化する。
    arc_enabled: bool = False
    # 旋回半径[m]がこれ未満なら円弧判定をやめ直線コリドーへ戻す。
    # 旋回中心が車体のすぐ脇に来る「ほぼその場旋回」では、掃引帯の近似
    # （車体幅の帯を円弧に沿って掃く）が成り立たないため保守側へ倒す.
    arc_min_radius_m: float = 0.25
    # 旋回半径[m]がこれを超えたら直線とみなす（数値誤差の回避）.
    arc_max_radius_m: float = 5.0
    # 円弧判定中でも、直線コリドーの余白がこれ未満なら止める安全網[m]。
    # モーターの不感帯などで車体が指令どおり曲がらず、真っすぐ進んで
    # しまった場合に正面の物へ押し当てないため。0 以下で無効.
    arc_straight_stop_clearance_m: float = 0.03
    # base_link → LiDAR の前方オフセット[m]（urdf の laser_joint）。円弧は
    # base_link 中心まわりに回るので、LiDAR 基準の点を中心基準へ戻すのに使う.
    lidar_offset_x_m: float = 0.13


# 前方余白の判定方式（`select_forward_clearance()` の戻り値、診断・ログ用）.
CLEARANCE_MODE_STRAIGHT = 'straight'
CLEARANCE_MODE_ARC = 'arc'
CLEARANCE_MODE_ARC_STRAIGHT_STOP = 'arc_straight_stop'


@dataclass
class GuardResult:
    """ゲート適用後の速度指令と判断根拠."""

    linear_x: float
    angular_z: float
    blocked: bool
    reason: str
    # 前進成分に掛けた倍率（診断用、N15-10）。1.0=無制限, 0.0=完全停止,
    # 0<x<1=減速帯で絞った. blocked=True のときは常に 0.0.
    speed_scale: float = 1.0


class StopReleaseHysteresis:
    """前進停止の解除にだけ余白の遊びを持たせる（W-14b）.

    停止線（`stop_clearance_m`）の上で余白が数 mm 揺れると、止める⇔通すが
    0.1 秒単位で繰り返される（JS-9 の bag で前進停止 64 回中 54 回が
    「指令は同じまま解除」）。一度止めたら `stop_clearance_m + release_margin_m`
    以上に戻るまで止め続ける。**止まる線は変えない**（止まる時間が伸びる側
    にだけ効く）。判定は余白だけに依存し、時間の状態を持たない。
    `release_margin_m` が 0 以下なら恒等（従来と同一）。
    """

    def __init__(self, release_margin_m: float = 0.0) -> None:
        """遊びの幅[m]を指定する（0.0 で無効）."""
        self._margin = max(0.0, float(release_margin_m))
        self._latched = False

    @property
    def latched(self) -> bool:
        """停止を保持している間 True."""
        return self._latched

    def apply(
        self,
        result: 'GuardResult',
        clearance: Optional[float],
        stop_clearance_m: float,
    ) -> 'GuardResult':
        """`evaluate_corridor()` の結果へ解除側の遊びを適用する.

        Args:
            result: `evaluate_corridor()` が返した結果.
            clearance: 判定に使った余白[m]（`evaluate_corridor` の第3引数と同じ値）.
            stop_clearance_m: 停止線（`GuardConfig.stop_clearance_m`）.
        """
        if self._margin <= 0.0:
            return result
        if clearance is None or clearance >= stop_clearance_m + self._margin:
            self._latched = False
            return result
        if result.blocked and clearance < stop_clearance_m:
            self._latched = True
            return result
        if self._latched and result.reason != 'not_forward' and not result.blocked:
            return GuardResult(
                0.0, result.angular_z, True,
                f'hold_{clearance:.3f}m', speed_scale=0.0)
        return result


def normalize_angle(angle: float) -> float:
    """角度を [-pi, pi) に正規化する."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def derive_clearance(master_m: float, delta_m: float,
                     origin_offset_m: float) -> float:
    """クリアランスのマスター値から、呼び出し側の基準における閾値を導出する.

    N23-1（2026-08-14）。`eair_navigation.clearance_logic` と同一の
    定義。**同じ関数を2箇所に持っているのは意図的**で、`eair_vehicle`
    （ハードウェア層）が `eair_navigation`（ナビゲーション層）へ依存
    するのは層の逆転になるため import できないから。式が `a + b - c` と
    自明なぶん複製の危険は小さく、値そのものは
    `config/robot_geometry.yaml` の1箇所に集約されているので、ドリフトは
    起きない（両者が食い違っていないことは
    `eair_navigation/test/test_clearance_ladder.py` が
    導出結果の期待値として押さえている）.

    Args:
        master_m: `robot_safety_clearance_m`。base_link 中心から正面障害物
            までの最小距離 [m]。
        delta_m: その機能の差分 [m]。0.0 でマスターと同一線.
        origin_offset_m: 呼び出し側の測定原点が base_link からどれだけ前に
            あるか [m]。GUARD のコリドー方式は footprint 前端からの余白で
            判定するので `robot_footprint_front_m` を渡す.

    Returns:
        呼び出し側の基準で比較に使える閾値 [m]。負にはならない（負は
        「どんな観測値も閾値を下回らない」＝ゲート常時無効を意味するため）.
    """
    return max(0.0, float(master_m) + float(delta_m) - float(origin_offset_m))


def forward_min_range(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    half_angle_rad: float,
    range_min: float = 0.0,
) -> Optional[float]:
    """前方コーン内の最小距離[m]を返す（有効点が無ければ None）.

    スキャン1件につき1回だけ呼ぶ想定（cmd_vel のたびに全点を走査しないため）。

    Args:
        ranges: スキャン距離列[m].
        angle_min: 先頭点の角度[rad].
        angle_increment: 点間の角度差[rad].
        half_angle_rad: 前方コーンの半角[rad].
        range_min: これ以下の距離は無効値として無視する[m].

    Returns:
        前方コーン内の最小距離[m]。有効点が無ければ None.
    """
    best: Optional[float] = None
    angle = angle_min
    for r in ranges:
        if abs(normalize_angle(angle)) <= half_angle_rad:
            if math.isfinite(r) and r > range_min:
                if best is None or r < best:
                    best = r
        angle += angle_increment
    return best


def corridor_half_width_at(
    clearance_m: float,
    half_width_m: float,
    front_half_width_m: float = 0.0,
    chamfer_m: float = 0.0,
) -> float:
    """前端からの余白 ``clearance_m`` の位置でのコリドー半幅[m]（台形、2026-12-01）.

    ``chamfer_m <= 0`` または ``front_half_width_m >= half_width_m`` なら一定（長方形）。
    それ以外は余白 0（前端）で ``front_half_width_m``、``chamfer_m`` 以上で
    ``half_width_m``、その間は直線補間する.
    """
    if chamfer_m <= 0.0 or front_half_width_m >= half_width_m:
        return half_width_m
    if clearance_m <= 0.0:
        return front_half_width_m
    if clearance_m >= chamfer_m:
        return half_width_m
    ratio = clearance_m / chamfer_m
    return front_half_width_m + (half_width_m - front_half_width_m) * ratio


def forward_corridor_limiting_point(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    half_width_m: float,
    front_offset_m: float,
    range_min: float = 0.0,
    front_half_width_m: float = 0.0,
    chamfer_m: float = 0.0,
) -> Optional[tuple[float, float]]:
    """前方コリドー内で余白が最小の点を ``(余白[m], 横位置[m])`` で返す（診断専用）.

    `forward_corridor_clearance()` と同じ幾何（``|py| <= half_width_m`` かつ前方）で、
    **判定には使わない**。GUARD が前進を止めたとき「どの点が止めたか」を、前方と横の
    位置でログへ出すため（2026-12-01: 狭い首で止められ、横が原因か前方かを切り分けられ
    なかった）。横位置は LiDAR フレームの y（左が +）。有効点が無ければ None.
    """
    best: Optional[tuple[float, float]] = None
    angle = angle_min
    for r in ranges:
        if math.isfinite(r) and r > range_min:
            theta = normalize_angle(angle)
            px = r * math.cos(theta)
            py = r * math.sin(theta)
            clearance = px - front_offset_m
            if px > 0.0 and abs(py) <= corridor_half_width_at(
                    clearance, half_width_m, front_half_width_m, chamfer_m):
                if best is None or clearance < best[0]:
                    best = (clearance, py)
        angle += angle_increment
    return best


def forward_corridor_clearance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    half_width_m: float,
    front_offset_m: float,
    range_min: float = 0.0,
    min_points: int = 1,
    front_half_width_m: float = 0.0,
    chamfer_m: float = 0.0,
) -> Optional[float]:
    """footprint 前方コリドー内の最小余白[m]を返す（N13-8b）.

    `forward_min_range()`（コーン方式）の置き換え。扇形ではなく **footprint を
    そのまま前方へ掃いた矩形**で見るため、ロボットに近づいても視野が細くならず、
    左右コーナーに当たる軌道の障害物を最後まで追える（コーン方式が 2026-08-13 の
    柱衝突を取りこぼした理由 → `GuardConfig` のコメント）。

    各スキャン点を LiDAR 基準の直交座標へ落とし、``|py| <= half_width_m`` かつ
    前方（``px > 0``）の点だけを対象に ``px - front_offset_m``（footprint 前端から
    見た余白）を求める。**余白は負にもなりうる**（既に footprint と重なっている
    ＝接触状態）が、そのまま返して呼び出し側の停止判定に任せる。

    スキャン1件につき1回だけ呼ぶ想定（cmd_vel のたびに全点を走査しないため）。

    Args:
        ranges: スキャン距離列[m].
        angle_min: 先頭点の角度[rad].
        angle_increment: 点間の角度差[rad].
        half_width_m: コリドーの半幅[m]（footprint 半幅）.
        front_offset_m: LiDAR 基準での footprint 前端[m].
        range_min: これ以下の距離は無効値として無視する[m].
        min_points: この点数以上そろって初めて採用する（単発ノイズ点の除去）.
        front_half_width_m: 前端での半幅[m]（台形、`corridor_half_width_at()`）.
        chamfer_m: 台形の長さ[m]。0 以下で長方形.

    Returns:
        コリドー内の最小余白[m]。有効点が ``min_points`` 未満なら None.
    """
    need = max(1, int(min_points))
    clearances = []
    angle = angle_min
    for r in ranges:
        if math.isfinite(r) and r > range_min:
            theta = normalize_angle(angle)
            px = r * math.cos(theta)
            clearance = px - front_offset_m
            if px > 0.0 and abs(r * math.sin(theta)) <= corridor_half_width_at(
                    clearance, half_width_m, front_half_width_m, chamfer_m):
                clearances.append(clearance)
        angle += angle_increment
    if len(clearances) < need:
        return None
    clearances.sort()
    return clearances[need - 1]


def rear_corridor_clearance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    half_width_m: float,
    rear_offset_m: float,
    range_min: float = 0.0,
    min_points: int = 1,
) -> Optional[float]:
    """footprint 後方コリドー内の最小余白[m]を返す（N13-9）.

    `forward_corridor_clearance()` の後方版。LiDAR基準で後方（``px < 0``）かつ
    ``|py| <= half_width_m`` の点だけを対象に、footprint 後端からの余白
    （``-px - rear_offset_m``）を求める。後退時（``linear_x < 0``）の接触を
    防ぐために使う。

    Args:
        ranges: スキャン距離列[m].
        angle_min: 先頭点の角度[rad].
        angle_increment: 点間の角度差[rad].
        half_width_m: コリドーの半幅[m]（footprint 半幅）.
        rear_offset_m: LiDAR 基準での footprint 後端までの距離[m]（正の値）.
        range_min: これ以下の距離は無効値として無視する[m].
        min_points: この点数以上そろって初めて採用する（単発ノイズ点の除去）.

    Returns:
        コリドー内の最小余白[m]。有効点が ``min_points`` 未満なら None.
    """
    need = max(1, int(min_points))
    clearances = []
    angle = angle_min
    for r in ranges:
        if math.isfinite(r) and r > range_min:
            theta = normalize_angle(angle)
            px = r * math.cos(theta)
            if px < 0.0 and abs(r * math.sin(theta)) <= half_width_m:
                clearances.append(-px - rear_offset_m)
        angle += angle_increment
    if len(clearances) < need:
        return None
    clearances.sort()
    return clearances[need - 1]


def side_corridor_clearance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    side: str,
    front_bound_m: float,
    rear_bound_m: float,
    half_width_m: float,
    range_min: float = 0.0,
    min_points: int = 1,
) -> Optional[float]:
    """footprint 側方（左右いずれか）コリドー内の最小余白[m]を返す（N13-9）.

    footprint の前後長の範囲内（LiDAR基準 ``-rear_bound_m <= px <= front_bound_m``）
    にある点のうち、指定した側（``side='left'`` は ``py>0``、``'right'`` は
    ``py<0``）だけを対象に、footprint 側端からの余白（``|py| - half_width_m``）
    を求める。その場旋回時（``angular_z != 0``）の側面接触を防ぐために使う。

    footprint は矩形（``robot.urdf``）で左右対称のため、``half_width_m`` は
    `forward_corridor_clearance()`/`rear_corridor_clearance()` と同じ値を
    共有できる。

    Args:
        ranges: スキャン距離列[m].
        angle_min: 先頭点の角度[rad].
        angle_increment: 点間の角度差[rad].
        side: ``'left'``（``py>0``側）または ``'right'``（``py<0``側）.
        front_bound_m: LiDAR 基準での footprint 前端[m]（`corridor_front_offset_m`）.
        rear_bound_m: LiDAR 基準での footprint 後端までの距離[m]（正の値、
            `corridor_rear_offset_m`）.
        half_width_m: footprint 半幅[m].
        range_min: これ以下の距離は無効値として無視する[m].
        min_points: この点数以上そろって初めて採用する（単発ノイズ点の除去）.

    Returns:
        コリドー内の最小余白[m]。有効点が ``min_points`` 未満なら None.
    """
    sign = 1.0 if side == 'left' else -1.0
    need = max(1, int(min_points))
    clearances = []
    angle = angle_min
    for r in ranges:
        if math.isfinite(r) and r > range_min:
            theta = normalize_angle(angle)
            px = r * math.cos(theta)
            py = r * math.sin(theta) * sign
            if py > 0.0 and -rear_bound_m <= px <= front_bound_m:
                clearances.append(py - half_width_m)
        angle += angle_increment
    if len(clearances) < need:
        return None
    clearances.sort()
    return clearances[need - 1]


def scan_to_points(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float = 0.0,
) -> List[Tuple[float, float]]:
    """スキャンを LiDAR 基準の直交座標の点列へ変換する（N24-94）.

    円弧コリドーは cmd_vel の曲率ごとに判定し直すため、スキャン受信時に
    1回だけ三角関数を済ませて点列を持っておく（cmd_vel 経路の負荷を下げる）.
    """
    points = []
    angle = angle_min
    for r in ranges:
        if math.isfinite(r) and r > range_min:
            theta = normalize_angle(angle)
            points.append((r * math.cos(theta), r * math.sin(theta)))
        angle += angle_increment
    return points


def arc_corridor_clearance(
    points: Sequence[Tuple[float, float]],
    radius_m: float,
    half_width_m: float,
    front_offset_m: float,
    lidar_offset_x_m: float,
    min_points: int = 1,
    front_half_width_m: float = 0.0,
    chamfer_m: float = 0.0,
) -> Optional[float]:
    """円弧に沿って footprint を掃いた帯の中の最小余白[m]を返す（N24-94）.

    `forward_corridor_clearance()`（直線の矩形）の円弧版。旋回半径
    ``radius_m``（符号付き、左旋回=正。base_link 中心から旋回中心までの
    横距離）の円弧を車体中心が通るとき、車体幅の帯に入る点だけを対象に、
    **円弧に沿った距離**で footprint 前端からの余白を求める.

    幾何（base_link 基準、旋回中心 c=(0, R)）:

    - 帯の内側半径は ``|R| - half_width``、外側半径は前端の外側コーナーが
      描く ``hypot(|R| + half_width, front)``（直線の極限で half_width に一致）。
    - 車体中心からの進行角 θ（0〜2π、進行方向へ測る）を求め、円弧長
      ``s = |R|·θ`` を「前方距離」として使う。余白は ``s - front``。
    - 直線版の ``px > 0``（LiDAR より前）に対応させて ``s > lidar_offset_x_m``
      の点だけを見る（車体の真横の点で止まらないため）。

    ``|R|`` が大きい極限で `forward_corridor_clearance()` と一致する
    （test_arc_clearance_matches_straight_for_large_radius）.

    Args:
        points: LiDAR 基準の点列 [(px, py), ...].
        radius_m: 符号付き旋回半径[m]（v/ω）.
        half_width_m: 帯の半幅[m]（直線コリドーの半幅と同じ値を使う）.
        front_offset_m: LiDAR 基準の footprint 前端[m].
        lidar_offset_x_m: base_link → LiDAR の前方オフセット[m].
        min_points: この点数以上そろって初めて採用する（単発ノイズ点の除去）.

    Returns:
        帯の中の最小余白[m]。有効点が ``min_points`` 未満なら None.
    """
    need = max(1, int(min_points))
    r_abs = abs(radius_m)
    front_base = lidar_offset_x_m + front_offset_m
    r_in = max(0.0, r_abs - half_width_m)
    r_out = math.hypot(r_abs + half_width_m, front_base)
    sign = 1.0 if radius_m > 0.0 else -1.0
    # 車体中心から見た旋回中心は (0, R)。旋回中心から見た車体中心の方位.
    phi0 = math.atan2(-radius_m, 0.0)
    two_pi = 2.0 * math.pi
    clearances = []
    for px, py in points:
        xb = px + lidar_offset_x_m
        dy = py - radius_m
        d = math.hypot(xb, dy)
        if d < r_in or d > r_out:
            continue
        # 台形: 車体正面の矩形の削った前角（前端から chamfer 内で半幅の外）にある
        # 点は対象外（直線版と同じ形を車体座標で当てる）.
        if (chamfer_m > 0.0 and 0.0 < xb - front_base < chamfer_m
                and abs(py) > corridor_half_width_at(
                    xb - front_base, half_width_m, front_half_width_m,
                    chamfer_m)):
            continue
        theta = (sign * (math.atan2(dy, xb) - phi0)) % two_pi
        s = r_abs * theta
        if s <= lidar_offset_x_m:
            continue
        clearances.append(s - front_base)
    if len(clearances) < need:
        return None
    clearances.sort()
    return clearances[need - 1]


def select_forward_clearance(
    linear_x: float,
    angular_z: float,
    straight_clearance: Optional[float],
    points: Optional[Sequence[Tuple[float, float]]],
    cfg: GuardConfig,
) -> Tuple[Optional[float], str]:
    """前進ゲートに渡す余白と判定方式を決める（N24-94）.

    円弧判定が使えないとき（無効・点列なし・後退・ほぼ直進・旋回半径が
    小さすぎる）は直線コリドーの余白をそのまま返す＝従来どおり.

    円弧判定中でも、直線コリドーの余白が ``arc_straight_stop_clearance_m``
    を下回れば直線側を返す（指令どおり曲がらなかったときの安全網）.

    Returns:
        (余白[m] または None, CLEARANCE_MODE_*).
    """
    if (not cfg.arc_enabled or points is None or linear_x <= 0.0
            or abs(angular_z) < 1e-6):
        return straight_clearance, CLEARANCE_MODE_STRAIGHT
    radius = linear_x / angular_z
    if abs(radius) < cfg.arc_min_radius_m or abs(radius) > cfg.arc_max_radius_m:
        return straight_clearance, CLEARANCE_MODE_STRAIGHT
    if (cfg.arc_straight_stop_clearance_m > 0.0
            and straight_clearance is not None
            and straight_clearance < cfg.arc_straight_stop_clearance_m):
        return straight_clearance, CLEARANCE_MODE_ARC_STRAIGHT_STOP
    arc = arc_corridor_clearance(
        points, radius, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, cfg.lidar_offset_x_m,
        min_points=cfg.corridor_min_points,
        front_half_width_m=cfg.corridor_front_half_width_m,
        chamfer_m=cfg.corridor_front_chamfer_m)
    return arc, CLEARANCE_MODE_ARC


def evidence_speed_scale(result: 'GuardResult') -> float:
    """`cmd_vel_guard/speed_scale` に出す値（N24-99d-e / N24-111b）.

    前進ゲートが前進成分を判定しなかった指令（`linear.x <= 0`＝その場旋回・後退・
    停止、reason `not_forward`）では倍率は定義されないので NaN を返す。
    それ以外は `result.speed_scale`（1.0＝通した、0.0＝止めた）。

    旧実装は `not_forward` でも 1.0（＝止めていない）を出していたため、止められている
    最中にその場旋回が挟まると、購読側（`guard_evidence_node`）が「開いた」と読んで
    停止の連続を切っていた（2026-12-01 実機: GUARD 停止 49 回で焼き込み 0 回）.
    """
    if result.reason == 'not_forward':
        return float('nan')
    return float(result.speed_scale)


def preserve_arc_curvature(result: 'GuardResult', mode: str) -> 'GuardResult':
    """円弧判定で減速したとき、角速度も同じ倍率で絞って円弧を保つ（N24-94）.

    減速帯は前進速度だけを絞るため、角速度がそのままだと実際の曲率
    ω/v が大きくなり、**判定した円弧より内側へ切れ込む**（判定と実走が
    食い違う）。円弧で判定したときに限り ω にも同じ倍率を掛ける。
    非常停止（blocked）は従来どおり角速度を残す（その場旋回での脱出を殺さない）.
    """
    if mode != CLEARANCE_MODE_ARC or result.blocked:
        return result
    if not (0.0 < result.speed_scale < 1.0):
        return result
    return GuardResult(
        result.linear_x, result.angular_z * result.speed_scale,
        result.blocked, result.reason, speed_scale=result.speed_scale)


def _apply_bands(
    linear_x: float,
    angular_z: float,
    measure: float,
    stop_threshold: float,
    slow_threshold: float,
    label: str,
) -> GuardResult:
    """非常停止帯・減速帯の共通判定（`evaluate` / `evaluate_corridor` の実体）.

    `measure` はコーン方式なら LiDAR からの range、コリドー方式なら footprint
    前端からの余白。どちらも「小さいほど危険」という向きは同じなので、帯の
    判定自体は共通化できる（**基準の違いは呼び出し側が閾値で表す**）.
    """
    if measure < stop_threshold:
        return GuardResult(
            0.0, angular_z, True, f'{label}_{measure:.3f}m', speed_scale=0.0)

    # N15-10: 減速帯。stop 〜 slow の間で前進速度を線形に絞る（stop で 0、
    # slow 以上で 1.0）。blocked=False のまま（Nav2 ゴールはキャンセルしない）
    # にすることで、急停止ではなく滑らかな減速として現れる。
    if slow_threshold > stop_threshold and measure < slow_threshold:
        span = slow_threshold - stop_threshold
        scale = (measure - stop_threshold) / span
        scale = min(max(scale, 0.0), 1.0)
        return GuardResult(
            linear_x * scale, angular_z, False,
            f'slow_{measure:.3f}m_x{scale:.2f}', speed_scale=scale)

    return GuardResult(linear_x, angular_z, False, 'clear')


def evaluate_corridor(
    linear_x: float,
    angular_z: float,
    corridor_clearance: Optional[float],
    scan_age_sec: Optional[float],
    cfg: GuardConfig,
) -> GuardResult:
    """コリドー方式で速度指令に前進ゲートを適用する（N13-8b）.

    `evaluate()`（コーン方式）と**引数の意味が違う**点に注意。こちらは
    `forward_corridor_clearance()` が返す「footprint 前端からの余白[m]」を
    受け取り、`cfg.stop_clearance_m` / `cfg.slow_clearance_m` と比べる。
    `evaluate()` は「LiDAR からの range[m]」を `stop_distance_m` /
    `slow_distance_m` と比べる。**取り違えると静かに誤動作する**ため、
    関数を分けて引数名で意図を固定してある（N19-15a と同じ理由:
    呼び出し側の引数取り違えは純ロジックの pytest では検出できない）。

    後退・旋回を常に通す点、スキャン未受信・陳腐化で前進を止める点は
    `evaluate()` と同じ。

    Args:
        linear_x: 要求された前後速度[m/s]（正が前進）.
        angular_z: 要求された旋回速度[rad/s].
        corridor_clearance: コリドー内の最小余白[m]。有効点が無ければ None.
        scan_age_sec: 最新スキャンの経過秒数。未受信なら None.
        cfg: ゲート設定.

    Returns:
        ゲート適用後の GuardResult.
    """
    if not cfg.enabled:
        return GuardResult(linear_x, angular_z, False, 'disabled')

    if linear_x <= 0.0:
        return GuardResult(linear_x, angular_z, False, 'not_forward')

    if scan_age_sec is None:
        return GuardResult(0.0, angular_z, True, 'no_scan', speed_scale=0.0)
    if scan_age_sec > cfg.scan_timeout_sec:
        return GuardResult(0.0, angular_z, True, 'stale_scan', speed_scale=0.0)

    # コリドー内に有効点が無い＝進路上に何も無いので通す.
    if corridor_clearance is None:
        return GuardResult(linear_x, angular_z, False, 'clear_no_return')

    return _apply_bands(
        linear_x, angular_z, corridor_clearance,
        cfg.stop_clearance_m, cfg.slow_clearance_m, 'corridor')


def evaluate_rotation(
    linear_x: float,
    angular_z: float,
    rear_clearance: Optional[float],
    left_clearance: Optional[float],
    right_clearance: Optional[float],
    scan_age_sec: Optional[float],
    cfg: GuardConfig,
) -> GuardResult:
    """その場旋回・後退時の側面・後方接触を防ぐ（N13-9）.

    `evaluate()`/`evaluate_corridor()`（前方ゲート）は前進成分のみを扱い、
    旋回・後退は常に通していた。これは壁の前で脱出不能にならないための配慮
    だったが、側面・後方の障害物まで無視してよいという意図ではなかった
    （実機で柱に側面が接触する事故を確認）。

    旋回中（``angular_z != 0``）または後退中（``linear_x < 0``）に限り、
    footprint の後方の余白が ``cfg.stop_clearance_m``、左右いずれかの余白が
    ``cfg.side_stop_clearance_m`` を下回れば ``angular_z`` と ``linear_x`` を
    両方 0 にする。**前進成分（``linear_x > 0`` の直進）は対象外**
    （前方ゲートの担当）。後方は前方と footprint 上対称のため
    `stop_clearance_m` を共有し、左右は独立の閾値を持つ（2026-08-13、
    ユーザー指示により前後と左右で異なる余白を指定できるようにした）。

    このゲートは前方ゲートの結果に対して**さらに**適用する想定（呼び出し側は
    `evaluate()`/`evaluate_corridor()` の出力を ``linear_x``/``angular_z``
    として渡す）。前方ゲートで既に前進が絞られていても、旋回成分が別途
    危険であれば追加で止める。

    Args:
        linear_x: （前方ゲート適用後の）前後速度[m/s].
        angular_z: （前方ゲート適用後の）旋回速度[rad/s].
        rear_clearance: 後方コリドー内の最小余白[m]。有効点が無ければ None.
        left_clearance: 左側コリドー内の最小余白[m]。有効点が無ければ None.
        right_clearance: 右側コリドー内の最小余白[m]。有効点が無ければ None.
        scan_age_sec: 最新スキャンの経過秒数。未受信なら None.
        cfg: ゲート設定.

    Returns:
        ゲート適用後の GuardResult.
    """
    if not cfg.enabled:
        return GuardResult(linear_x, angular_z, False, 'disabled')

    # N13-9d: ESCAPE の脱出旋回を巻き込んで板挟み脱出不能を起こす事象が
    # 実機で確認されたため、既定では無効（旧来の「後退・旋回は常に通す」）.
    if not cfg.rotation_guard_enabled:
        return GuardResult(linear_x, angular_z, False, 'rotation_guard_disabled')

    # 前進主体（旋回なし・後退でもない）は前方ゲートの担当なので対象外.
    if angular_z == 0.0 and linear_x >= 0.0:
        return GuardResult(linear_x, angular_z, False, 'not_applicable')

    if scan_age_sec is None:
        return GuardResult(0.0, 0.0, True, 'no_scan_rot', speed_scale=0.0)
    if scan_age_sec > cfg.scan_timeout_sec:
        return GuardResult(0.0, 0.0, True, 'stale_scan_rot', speed_scale=0.0)

    hits = []
    if rear_clearance is not None and rear_clearance < cfg.stop_clearance_m:
        hits.append(('rear', rear_clearance))
    if left_clearance is not None and left_clearance < cfg.side_stop_clearance_m:
        hits.append(('left', left_clearance))
    if right_clearance is not None and right_clearance < cfg.side_stop_clearance_m:
        hits.append(('right', right_clearance))

    # どの方向も閾値を下回っていない＝通す（有効点が無い場合も含む）.
    if not hits:
        return GuardResult(linear_x, angular_z, False, 'clear_rot')

    label, worst = min(hits, key=lambda h: h[1])
    return GuardResult(
        0.0, 0.0, True, f'rot_{label}_{worst:.3f}m', speed_scale=0.0)


def evaluate(
    linear_x: float,
    angular_z: float,
    fwd_min_range: Optional[float],
    scan_age_sec: Optional[float],
    cfg: GuardConfig,
) -> GuardResult:
    """速度指令に前進ゲートを適用する.

    後退（linear_x <= 0）と旋回（angular_z）は常にそのまま通す。前進成分のみ、
    前方が塞がっていると判断した場合に 0 へ落とす。

    Args:
        linear_x: 要求された前後速度[m/s]（正が前進）.
        angular_z: 要求された旋回速度[rad/s].
        fwd_min_range: 前方コーン内の最小距離[m]。有効点が無ければ None.
        scan_age_sec: 最新スキャンの経過秒数。未受信なら None.
        cfg: ゲート設定.

    Returns:
        ゲート適用後の GuardResult.
    """
    if not cfg.enabled:
        return GuardResult(linear_x, angular_z, False, 'disabled')

    # 前進要求でなければ何も触らない（後退・その場旋回は常に許可）.
    if linear_x <= 0.0:
        return GuardResult(linear_x, angular_z, False, 'not_forward')

    # スキャンが無い/古い場合は前進を止める（保守的側）。
    # 後退・旋回は通るため、この状態でも脱出はできる.
    if scan_age_sec is None:
        return GuardResult(0.0, angular_z, True, 'no_scan', speed_scale=0.0)
    if scan_age_sec > cfg.scan_timeout_sec:
        return GuardResult(0.0, angular_z, True, 'stale_scan', speed_scale=0.0)

    # 有効点が無い（全点 inf 等）＝前方に何も無いので通す.
    if fwd_min_range is None:
        return GuardResult(linear_x, angular_z, False, 'clear_no_return')

    return _apply_bands(
        linear_x, angular_z, fwd_min_range,
        cfg.stop_distance_m, cfg.slow_distance_m, 'obstacle')


def forward_obstacle_close(
    fwd_min_range: Optional[float],
    scan_age_sec: Optional[float],
    stop_distance_m: float,
    scan_timeout_sec: float,
) -> bool:
    """前方 `stop_distance_m` 未満に障害物があるかを返す（N17-4）.

    `WheelDeadbandCompensator` の前進側補償を許してよいかの前提条件として使う
    （壁への押し付け防止）。`evaluate()`（GUARD本体）と同じ距離基準を使うが、
    **`cfg.enabled` に関係なく判定する独立の安全層**である点が異なる。
    `cmd_vel_guard_enabled=False` で GUARD が無効化されていても、不感帯補償
    だけが単独で壁へ押し付けないようにするための二重化（詳細 →
    `todo/navigation.md` N17-4）。

    スキャン未受信・陳腐化は保守的側（＝障害物が近いとみなす）に倒す。

    Args:
        fwd_min_range: 前方コーン内の最小距離[m]。有効点が無ければ None.
        scan_age_sec: 最新スキャンの経過秒数。未受信なら None.
        stop_distance_m: 非常停止帯の距離[m]（`GuardConfig.stop_distance_m`）.
        scan_timeout_sec: スキャンの陳腐化判定秒数.

    Returns:
        True なら前進側の不感帯補償を止めるべき.
    """
    if scan_age_sec is None or scan_age_sec > scan_timeout_sec:
        return True
    if fwd_min_range is None:
        return False
    return fwd_min_range < stop_distance_m


def slip_prohibits_compensation(
    slip_active: Optional[bool],
    slip_age_sec: Optional[float],
    stale_sec: float,
    rps: Optional[float],
    stall_rps_threshold: float,
) -> bool:
    """車輪空転検知中は不感帯補償を禁止する（N17-4 → N24-5 で場合分け追加）.

    `/wheel_odom/slip`（`wheel_odom_node` の回転・直進スリップ検知、N16/Issue-18）
    を流用する。空転中に補償で出力を底上げすると空転を助長しかねないため。

    **N24-5（2026-08-21実機で発見）**: `/wheel_odom/slip` は車体1本のフラグ
    （左右差・前後加速度から判定、`evaluate_slip_axes()`）で、個々の車輪が
    「実際に回っているか」を見ていない。旧実装は slip が立っている間
    無条件に両輪の補償を禁止していたため、
    `車輪が回り出せない(stall) → slip=True → KICK禁止 → ますます回り出せない`
    という正のフィードバックループを作っていた（`fad0627` で `/wheel_odom/slip`
    が namespace 運用下で死んでいたため長らく到達不能だった経路。詳細 →
    `todo/logs/navigation.md#n24-2-2026-08-20` 内 N24-5 起票箇所）。

    空転（helping it spin more）と失速（stall、単に回り出せていないだけ）は
    正反対の状態で、禁止すべきなのは前者だけ。この車輪自身の実測 `rps` が
    `stall_rps_threshold` 未満（＝回っていない＝stall）なら、body-level の
    slip フラグが他方の車輪由来で立っていても、この車輪の KICK/STALL 補償
    まで道連れに止める理由がない——回り出そうとしている最中の車輪を止めれば
    むしろ stall を長引かせるだけ。禁止するのは、この車輪自身が
    `stall_rps_threshold` 以上で既に回っている（＝本物の空転の当事者）場合のみ.

    トピック未受信・陳腐化・rps 未受信は**禁止しない**（フェイルセーフの向き。
    `slip`/`rps` が来ない構成・古い構成でも補償自体は働くべき、`_fresh_rps()`
    とは逆向きである点に注意）。

    Args:
        slip_active: 直近の `/wheel_odom/slip` の値。未受信なら None.
        slip_age_sec: 直近受信からの経過秒数。未受信なら None.
        stale_sec: この秒数より古ければ「未受信」扱いにする.
        rps: この車輪自身の実測回転数[rps]（符号は問わない）。
            テレメトリ未受信・陳腐化なら None（`_fresh_rps()` と同じ運用）.
        stall_rps_threshold: この値未満なら「回っていない(stall)」とみなす
            （`DeadbandConfig.stall_rps_threshold` と同じ値を渡すこと）.

    Returns:
        True なら補償を禁止すべき（この車輪自身が本物の空転中と確認できた
        場合のみ）.
    """
    if slip_active is None or slip_age_sec is None:
        return False
    if slip_age_sec > stale_sec:
        return False
    if not slip_active:
        return False
    if rps is None:
        return False
    return abs(rps) >= stall_rps_threshold


def apply_min_effective_speed(linear_x: float, min_effective_speed: float) -> float:
    """物理的に有効な最小前進速度を下回る指令を底上げする（N16, 2026-08-04）.

    `controller_server`（RegulatedPurePursuitController）のコスト連動減速
    （`use_cost_regulated_linear_velocity_scaling`、下限なし）とカーブ減速
    （`regulated_linear_scaling_min_speed`）、`velocity_smoother` の加速度制限、
    本モジュールの減速帯（`slow_distance_m`〜`stop_distance_m`）が掛け算で
    重なると、車輪が実際に回り出せるトルクを下回る極小の cmd_vel
    （実機で 0.003〜0.05 m/s 程度）が送られることがある。この場合ロボットは
    物理的に前進できず車輪だけが空転する（2026-08-04実機、狭所パトロール中に
    確認。詳細 → todo/logs/navigation.md#n16-2026-08-04）。

    0 より大きく `min_effective_speed` 未満の指令だけを底上げする。0（GUARD の
    非常停止・`not_forward` を含む）はそのまま返し、停止の意図を上書きしない。

    Args:
        linear_x: GUARD適用後の前後速度指令[m/s]（正が前進）.
        min_effective_speed: モーターが実際に動き出せる最小速度[m/s].

    Returns:
        底上げ後の前後速度指令[m/s].
    """
    if linear_x <= 0.0:
        return linear_x
    if linear_x < min_effective_speed:
        return min_effective_speed
    return linear_x


def apply_min_effective_angular_speed(
    linear_x: float, angular_z: float, min_effective_angular_speed: float
) -> float:
    """純旋回時、物理的に有効な最小旋回速度を下回る指令を底上げする（N16e, 2026-08-04）.

    `apply_min_effective_speed` と同じ動機（上流の減速・加速度制限の重ね掛けで
    モーターが実際に動き出せるトルクを下回る指令が出ることがある）だが対象は
    旋回成分。GUARD の `evaluate()` は旋回を常にそのまま通す設計のため、上流
    （`velocity_smoother` の角加速度制限で 0 から立ち上がる区間等）が絞った
    極小 `angular_z` はここでしか底上げできない。

    直進中の微小な進路補正（`linear_x != 0` での小さな `angular_z`）まで
    底上げすると常時ジグザグ走行になるため、**`linear_x == 0`（純旋回）の
    場合に限定**する（`apply_min_effective_speed` が前進成分側で既にカバー
    する曲進中の減速はそちらに任せる）。

    2026-08-04実機で観測した GATE_TRAVERSAL pivot 中の空転（`w_wheel` はほぼ
    指令値どおりで `w_imu` がほぼ0＝壁等に挟まって物理的に回転できない状態）
    はこのフロアでは解決しない（指令自体は十分な大きさで出ていたため）。
    本フロアが対象とするのは、指令そのものが上流の重ね掛けで閾値未満まで
    絞られてしまうケース（詳細 → todo/logs/navigation.md#n16-2026-08-04）。

    **単発メッセージ基準では実機で回帰を起こした（N16f, 2026-08-04）**:
    `goal_mode=continuous` は毎周期ゴールを再計算・再送するため、Nav2 の
    回頭初動（`velocity_smoother` の角加速度制限で 0 から立ち上がる区間）は
    完遂前に必ず新しいゴールへ差し替わり打ち切られる。この関数を単発の
    cmd_vel メッセージごとに無条件で適用すると、「どうせ打ち切られる初動」
    まで拾って毎周期タイヤを実際に動かしてしまう（ユーザー報告「微妙に
    タイヤが動いていた」）。呼び出し側は `AngularFloorGate` で「同じ向きの
    非ゼロ純旋回が一定時間途切れず続いた」場合にのみこの関数を呼ぶこと
    （詳細 → todo/logs/navigation.md#n16f-2026-08-04）。

    Args:
        linear_x: GUARD適用後の前後速度指令[m/s].
        angular_z: GUARD適用後の旋回速度指令[rad/s]（符号が向き）.
        min_effective_angular_speed: モーターが実際に回り出せる最小旋回速度[rad/s].

    Returns:
        底上げ後の旋回速度指令[rad/s].
    """
    if linear_x != 0.0:
        return angular_z
    if angular_z == 0.0:
        return angular_z
    if abs(angular_z) < min_effective_angular_speed:
        return math.copysign(min_effective_angular_speed, angular_z)
    return angular_z


def apply_wheel_deadband(out: float, deadband: float) -> float:
    """正規化モーター出力の不感帯（breakaway）を補償する（N16g, 2026-08-04）.

    速度フロア（`apply_min_effective_speed`/`apply_min_effective_angular_speed`）の
    上位互換。フロアは *速度指令そのものを書き換える* ため Nav2 の制御意図と
    乖離し、「Nav2 が完遂を期待していない初動まで底上げして勝手に動く」
    （N16f）という副作用を生んだ。こちらは **指令された速度を実現するために
    必要なモーター出力を出すだけ** なので、制御的に正しく副作用が無い。

    |out| in (0, 1] を [deadband, 1] へ線形リマップする（連続・単調で、
    比例関係も保たれる）。out == 0 は 0 のまま返し、停止の意図を上書きしない。

    2026-08-04 実機のその場旋回スイープで、指令 0.175rad/s 以下は両輪とも
    まったく回らず、0.20rad/s では右輪のみ、0.225rad/s で初めて両輪が回る
    ことを2回の再現試験で確認した。モーター出力（100段階）に換算すると
    breakaway は 左≈16 / 右≈14 で左右非対称のため、`deadband` は左右別に
    与える（詳細 → todo/logs/navigation.md#n16g-2026-08-04）。

    なお GUARD の減速帯（N15-10）が breakaway 未満まで絞った前進も、ここで
    breakaway まで引き上げられる。これは減速帯を無効化するものではなく、
    「breakaway 未満の速度はそもそも物理的に出せない（絞っても失速するだけ）」
    という事実を明示化したもの。非常停止帯（`blocked`）は linear_x を 0 に
    するため、こちらは 0 のまま通り抜けて完全停止する。

    Args:
        out: 正規化モーター出力（-1.0〜1.0、符号が回転方向）.
        deadband: その車輪が回り出す最小の正規化出力（0.0 で補償無効）.

    Returns:
        補償後の正規化モーター出力.
    """
    if out == 0.0 or deadband <= 0.0:
        return out
    d = min(max(deadband, 0.0), 0.95)
    return math.copysign(d + (1.0 - d) * min(abs(out), 1.0), out)


class AngularFloorGate:
    """`apply_min_effective_angular_speed` を適用してよいかを持続時間で判定する（N16f, 2026-08-04）.

    `GuardBlockMonitor`/`slip_hold_duration` と同型の考え方: 単発の
    cmd_vel メッセージだけを見て「純旋回か」を判定すると、`goal_mode=
    continuous` のように毎周期ゴールが差し替わる場面で、Nav2 の回頭初動
    （完遂前に必ず打ち切られる）まで拾ってしまう（実機回帰、詳細 →
    todo/logs/navigation.md#n16f-2026-08-04）。同じ向き・非ゼロの純旋回
    （`linear_x == 0`）が `min_sustain_sec` 秒以上途切れず続いた場合のみ
    「底上げしてよい」と判定することで、GATE_TRAVERSAL pivot・ESCAPE の
    脱出旋回のような完遂を期待する意図的な旋回だけを対象にする。
    """

    def __init__(self, min_sustain_sec: float) -> None:
        self._min_sustain_sec = max(0.0, float(min_sustain_sec))
        self._sign = 0.0
        self._start_time: Optional[float] = None

    def should_floor(self, linear_x: float, angular_z: float, now: float) -> bool:
        """このサンプルにフロアを適用してよいかを返す（状態を更新する）.

        Args:
            linear_x: GUARD適用後の前後速度指令[m/s].
            angular_z: GUARD適用後の旋回速度指令[rad/s]（符号が向き）.
            now: 現在時刻[s]（単調増加であれば起点は問わない）.

        Returns:
            True なら `apply_min_effective_angular_speed` を適用してよい.
        """
        if linear_x != 0.0 or angular_z == 0.0:
            self._sign = 0.0
            self._start_time = None
            return False
        sign = math.copysign(1.0, angular_z)
        if sign != self._sign:
            self._sign = sign
            self._start_time = now
        sustained_sec = now - self._start_time if self._start_time is not None else 0.0
        return sustained_sec >= self._min_sustain_sec

    def reset(self) -> None:
        """状態をクリアして再武装する."""
        self._sign = 0.0
        self._start_time = None


# WheelDeadbandCompensator の状態（診断ログ用の識別子を兼ねる）.
DEADBAND_PASS = 'PASS'
DEADBAND_KICK = 'KICK'
DEADBAND_STALL = 'STALL'
DEADBAND_HOLD = 'HOLD'
DEADBAND_GIVEUP = 'GIVEUP'


def representative_deadband_state(left: str, right: str) -> str:
    """左右2輪の不感帯状態を1本の代表値へ畳む（N24-84）.

    左右を別々に数える／publish すると同じ1つの事象が2重に見える。PASS でない
    方を代表にするのは、**片輪でも補償が動いていればその区間の車輪回転は
    車体の移動の代理として成立しない**ため（両輪 PASS のときだけ PASS）.
    """
    return left if left != DEADBAND_PASS else right


class AsymmetricGiveupDetector:
    """左右どちらかが持続的に GIVEUP で、他方は GIVEUP でない状態を検知する.

    N-OBS-7c（W-9、2026-09-18）: 左エンコーダが0固着し、左だけが GIVEUP へ落ちて
    右は正常に PASS/HOLD/KICK を繰り返していた。`representative_deadband_state()`
    は非 PASS の方を代表値として1本に畳むため、この非対称性はそこでは失われる
    （代表値だけでは「片輪だけ壊れている」のか「両輪とも段差で GIVEUP した」のか
    区別できない）。ログ・topic echo は「仕様どおり動作している」ようにしか
    見えず、目視でしか気付けなかった実例への対策.

    両輪とも GIVEUP（段差等、共通の物理障害の可能性）は対象外とする——
    非対称のときだけ「センサ側の故障」を疑う根拠になる.
    """

    def __init__(self, persist_sec: float = 3.0) -> None:
        """`persist_sec` 秒以上、片側だけが GIVEUP を継続したら検知する."""
        self._persist_sec = persist_sec
        self._giveup_since = {'left': None, 'right': None}
        self._fired = False

    def update(self, left_state: str, right_state: str, now: float) -> str:
        """今回のサイクルの状態を反映し、新規検知した側（'left'/'right'）を返す.

        検知しなければ空文字列。**プロセス生存中1回だけ**検知する
        （呼び出し側で毎周期 RobotLog.error() を叩き続けないためのガード）.
        """
        states = {'left': left_state, 'right': right_state}
        for side, state in states.items():
            if state == DEADBAND_GIVEUP:
                if self._giveup_since[side] is None:
                    self._giveup_since[side] = now
            else:
                self._giveup_since[side] = None

        if self._fired:
            return ''

        for side, other in (('left', 'right'), ('right', 'left')):
            since = self._giveup_since[side]
            if since is None or (now - since) < self._persist_sec:
                continue
            if self._giveup_since[other] is not None:
                continue  # 両輪とも GIVEUP＝非対称ではない
            self._fired = True
            return side
        return ''


@dataclass
class DeadbandConfig:
    """車輪ごとの不感帯補償の設定値（N17-2 / N18-0, 2026-08-04）."""

    # 静摩擦（breakaway）側の不感帯。N16g の上げ掃引で実測した値
    # （左 0.16 / 右 0.14）。STALL 段階の定常補償に使う.
    d_static: float = 0.16
    # 動摩擦（kinetic）側の不感帯。回り続けるのに必要な出力で、物理的に必ず
    # `d_static` より小さい。HOLD の解放ランプの起点に使う。**N17-1（実機での
    # 下げ掃引）が未実施のため既定値は暫定**（静摩擦の約半分を当てている）.
    d_kinetic: float = 0.08
    # N18-0: 段差越え用のキック出力。`d_static` より明確に大きく取る。
    # 数ミリの段差は「じわじわ加速では越えられず、勢い（運動量）が要る」ため、
    # 定常補償である `d_static` では不足しうる（N16 の真因）。短いバースト
    # なので上限は `stall_kick_sec` と最大試行時間で担保する.
    kick_output: float = 0.35
    # この値[rps]未満なら「回っていない」とみなす（絶対値で判定）.
    stall_rps_threshold: float = 0.15
    # 「指令があるのに回っていない」がこの秒数続いたら STALL と判定する.
    stall_detect_sec: float = 0.3
    # KICK バーストの持続時間[s]。これを過ぎたら STALL（d_static の定常補償）へ落とす.
    stall_kick_sec: float = 0.25
    # STALL 段階（KICK + 定常補償）の総予算[s]。これを超えても回り出さなければ
    # 物理的に無理と判断して GIVEUP する.
    stall_kick_max_sec: float = 1.0
    # 回り出した後 `d_static` を保持する秒数（即座に落とすと再 stall して
    # チャタリングするため）.
    stall_hold_sec: float = 0.3
    # 保持後、`d_kinetic` から 0 へ線形に戻すのにかける秒数.
    stall_release_sec: float = 0.5


class WheelDeadbandCompensator:
    """車輪1輪ぶんの不感帯補償量 `d` を状態機械で決める（N17-2 / N18-0, 2026-08-04）.

    N16g の `apply_wheel_deadband()` は **mixing 後の左右出力それぞれに無条件で**
    オフセットを足していた。両輪の符号が逆になる領域（その場旋回・急旋回）では
    オフセットが旋回成分として丸ごと加算されるため、出力空間の等価指令が
    `ω_eq = 0.207 + 0.82·ω_cmd` になる（指令 0.05rad/s に対して約5倍）。一方
    両輪同符号の領域（前進主体）ではオフセットが相殺され旋回ゲインは 0.82倍に
    下がる。同じ RPP コントローラが両領域を使うため、場面依存の非線形プラントを
    制御していることになり、回頭の行き過ぎ→逆向き→また行き過ぎのリミット
    サイクルを生んだ（ユーザー報告「左右に旋回するだけで全然進まない」の正体。
    詳細 → todo/logs/navigation.md#n17-2026-08-04）。

    加えて N16g が実測したのは静止からの上げ掃引＝**静摩擦(breakaway)** であって、
    回り続けるのに必要な動摩擦(kinetic)ではない。物理的に必ず
    `d_kinetic < d_static` なので、静摩擦値での定常補償は動き出した後に
    構造的な過剰駆動になる。

    そこで補償を**無条件から条件付きへ**変える。起動条件をエンコーダ基準
    （指令が非ゼロなのに車輪が回っていない）にすると、通常走行中は補償が一切
    かからず上記の非線形性が構造的に消える。つまり「過剰旋回の是正」と
    「補償の条件付き化」が同一の対策で同時に片付く。

    状態遷移（1輪ごとに独立、指令の符号＝回転方向には依存しない）::

        PASS ──指令≠0 かつ |rps|<閾値 が stall_detect_sec 継続──> KICK
        KICK ──stall_kick_sec 経過──> STALL ──総予算超過──> GIVEUP
        KICK/STALL ──回り出した──> HOLD ──解放ランプ完了──> PASS
        いずれの状態も ──指令が 0──> PASS（再武装）

    - ``PASS``: 補償なし（``d=0``）。通常走行はここに入り、Nav2 の指令は
      一切書き換えられない。
    - ``KICK``: N18-0。``kick_output`` の短いバースト。段差越えに要る運動量を
      出す段階で、``d_static`` の定常補償では足りないケースを受け持つ。
    - ``STALL``: キックで駄目だった後の定常補償（``d_static``）。
    - ``HOLD``: 回り出した直後。``stall_hold_sec`` は ``d_static`` を保持し、
      その後 ``d_kinetic`` を起点に ``stall_release_sec`` かけて 0 へ線形に戻す。
      即座に 0 へ落とすと再 stall してチャタリングするため。
    - ``GIVEUP``: ``d_static`` でも回らない＝壁・段差で物理的に無理と判断し、
      補償を諦めて ``d=0`` にする。この事象は上位（N16b の ``WheelSlipMonitor`` →
      キック → ESCAPE 経路）が既に扱うため、ここでは補償を止めるだけにする。

    補償量を決めるだけで、実際のリマップは既存の純関数 `apply_wheel_deadband()`
    に委ねる（責務分離）。呼び出し側は左右それぞれに1インスタンスを持つこと。
    """

    def __init__(self, cfg: DeadbandConfig) -> None:
        self._cfg = cfg
        self._state = DEADBAND_PASS
        # 「指令≠0 なのに回っていない」が始まった時刻（PASS/HOLD での検知用）.
        self._stall_since: Optional[float] = None
        # 現在の状態に入った時刻.
        self._entered_at: float = 0.0
        # STALL 段階（KICK 突入時）の起点。総予算 stall_kick_max_sec の基準.
        self._stall_started_at: float = 0.0

    @property
    def state(self) -> str:
        """現在の状態（診断ログ用）."""
        return self._state

    def compensation(
        self, out_cmd: float, rps: Optional[float], now: float
    ) -> float:
        """この車輪に適用すべき補償量 `d` を返す（状態を更新する）.

        Args:
            out_cmd: mixing 後・補償前の正規化モーター出力（-1.0〜1.0）.
            rps: 実測の車輪回転数[rps]。符号は問わず絶対値で判定する。
                テレメトリ未受信・古い場合は None を渡すこと（補償しない側に倒す）.
            now: 現在時刻[s]（単調増加であれば起点は問わない）.

        Returns:
            `apply_wheel_deadband()` に渡す補償量（0.0 なら補償なし）.
        """
        cfg = self._cfg

        # 指令 0 は「止めたい」意思。どの状態からでも PASS へ戻して再武装する.
        if out_cmd == 0.0:
            self._to_pass(now)
            return 0.0

        # rps が無い（テレメトリ未受信・古い）と stall 判定ができない。
        # 補償こそが過剰旋回の原因だったので、判定不能なら補償しない側に倒す.
        if rps is None:
            self._to_pass(now)
            return 0.0

        rotating = abs(rps) >= cfg.stall_rps_threshold

        if self._state == DEADBAND_PASS:
            return self._tick_pass(rotating, now)
        if self._state == DEADBAND_KICK:
            return self._tick_kick(rotating, now)
        if self._state == DEADBAND_STALL:
            return self._tick_stall(rotating, now)
        if self._state == DEADBAND_HOLD:
            return self._tick_hold(rotating, now)
        return self._tick_giveup(rotating, now)

    def reset(self) -> None:
        """状態をクリアして再武装する."""
        self._state = DEADBAND_PASS
        self._stall_since = None
        self._entered_at = 0.0
        self._stall_started_at = 0.0

    def update_config(self, cfg: DeadbandConfig) -> None:
        """次回 `compensation()` から使う設定を差し替える（N17-3）.

        `wheel_kick_output`/`stall_*` は実測未検証の暫定値で次回実機セッションでの
        再チューニングを想定しているため、呼び出し側（`pico_bridge_node`）が
        `ros2 param set` の変更を都度反映できるようにする。インスタンスを作り
        直すと状態機械の進行（KICK/STALL/HOLD 等）が失われるため、設定だけを
        差し替えられるようにした.
        """
        self._cfg = cfg

    def _enter(self, state: str, now: float) -> None:
        self._state = state
        self._entered_at = now
        self._stall_since = None

    def _to_pass(self, now: float) -> None:
        if self._state != DEADBAND_PASS:
            self._enter(DEADBAND_PASS, now)
        else:
            self._stall_since = None

    def _detect_stall(self, rotating: bool, now: float) -> bool:
        """「指令≠0 なのに回っていない」の継続時間を積算し、閾値超えで True."""
        if rotating:
            self._stall_since = None
            return False
        if self._stall_since is None:
            self._stall_since = now
        return (now - self._stall_since) >= self._cfg.stall_detect_sec

    def _begin_stall(self, now: float) -> None:
        self._enter(DEADBAND_KICK, now)
        self._stall_started_at = now

    def _tick_pass(self, rotating: bool, now: float) -> float:
        if self._detect_stall(rotating, now):
            self._begin_stall(now)
            return self._cfg.kick_output
        return 0.0

    def _tick_kick(self, rotating: bool, now: float) -> float:
        cfg = self._cfg
        if rotating:
            self._enter(DEADBAND_HOLD, now)
            return cfg.d_static
        if (now - self._stall_started_at) >= cfg.stall_kick_max_sec:
            self._enter(DEADBAND_GIVEUP, now)
            return 0.0
        if (now - self._entered_at) >= cfg.stall_kick_sec:
            self._enter(DEADBAND_STALL, now)
            return cfg.d_static
        return cfg.kick_output

    def _tick_stall(self, rotating: bool, now: float) -> float:
        cfg = self._cfg
        if rotating:
            self._enter(DEADBAND_HOLD, now)
            return cfg.d_static
        if (now - self._stall_started_at) >= cfg.stall_kick_max_sec:
            self._enter(DEADBAND_GIVEUP, now)
            return 0.0
        return cfg.d_static

    def _tick_hold(self, rotating: bool, now: float) -> float:
        cfg = self._cfg
        # 保持中に再び止まったら、通常と同じ検知時間を経て KICK からやり直す.
        if self._detect_stall(rotating, now):
            self._begin_stall(now)
            return cfg.kick_output

        elapsed = now - self._entered_at
        if elapsed < cfg.stall_hold_sec:
            return cfg.d_static

        if cfg.stall_release_sec <= 0.0:
            self._to_pass(now)
            return 0.0

        ratio = (elapsed - cfg.stall_hold_sec) / cfg.stall_release_sec
        if ratio >= 1.0:
            self._to_pass(now)
            return 0.0
        return cfg.d_kinetic * (1.0 - ratio)

    def _tick_giveup(self, rotating: bool, now: float) -> float:
        # 補償なしで回り出したなら自力で回れている＝通常走行へ戻してよい.
        if rotating:
            self._to_pass(now)
        return 0.0


def summarize(results: Iterable[GuardResult]) -> Tuple[int, int]:
    """GuardResult 列から (総数, ブロック数) を返す（ログ・統計用）."""
    total = 0
    blocked = 0
    for r in results:
        total += 1
        if r.blocked:
            blocked += 1
    return total, blocked
