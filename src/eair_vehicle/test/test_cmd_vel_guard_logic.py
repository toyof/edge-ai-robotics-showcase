# Copyright 2026 toyof
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for the cmd_vel forward guard (N13-3).

この安全層の要件は2つある:
  1. 前方が塞がっているとき、発生源を問わず前進を止める
  2. **後退と旋回は絶対に止めない**（止めると壁の前で脱出不能になる）
2 を落とすと「安全のために動けなくなって復帰不能」という別の危険を作るため、
回帰ガードとして明示的に固定する.
"""
import math

import pytest

from eair_vehicle.cmd_vel_guard_logic import (
    CLEARANCE_MODE_ARC,
    CLEARANCE_MODE_ARC_STRAIGHT_STOP,
    CLEARANCE_MODE_STRAIGHT,
    AngularFloorGate,
    AsymmetricGiveupDetector,
    DEADBAND_GIVEUP,
    DEADBAND_HOLD,
    DEADBAND_KICK,
    DEADBAND_PASS,
    DEADBAND_STALL,
    DeadbandConfig,
    GuardConfig,
    WheelDeadbandCompensator,
    apply_min_effective_angular_speed,
    apply_min_effective_speed,
    apply_wheel_deadband,
    arc_corridor_clearance,
    evaluate,
    evaluate_corridor,
    evaluate_rotation,
    forward_corridor_clearance,
    forward_min_range,
    forward_obstacle_close,
    normalize_angle,
    preserve_arc_curvature,
    rear_corridor_clearance,
    representative_deadband_state,
    scan_to_points,
    select_forward_clearance,
    side_corridor_clearance,
    slip_prohibits_compensation,
    summarize,
)

CFG = GuardConfig()


def _scan(n: int = 360, value: float = 3.0):
    """全点 value[m] の等間隔スキャン（ranges, angle_min, angle_increment）を作る."""
    angle_min = -math.pi
    angle_increment = 2.0 * math.pi / n
    return [value] * n, angle_min, angle_increment


def _set_at(ranges, angle_min, angle_increment, angle_rad, value):
    """指定角度に最も近い点へ value を書き込む."""
    idx = int(round((angle_rad - angle_min) / angle_increment)) % len(ranges)
    ranges[idx] = value
    return ranges


# ── forward_min_range ────────────────────────────────────────────────

def test_forward_min_range_picks_nearest_point_in_cone():
    ranges, amin, ainc = _scan()
    _set_at(ranges, amin, ainc, 0.0, 0.25)
    assert forward_min_range(ranges, amin, ainc, CFG.half_angle_rad) == pytest.approx(0.25)


def test_forward_min_range_ignores_points_outside_cone():
    """コーン外（真横）の近接点は拾わない."""
    ranges, amin, ainc = _scan()
    _set_at(ranges, amin, ainc, math.pi / 2.0, 0.05)
    assert forward_min_range(
        ranges, amin, ainc, CFG.half_angle_rad) == pytest.approx(3.0)


def test_forward_min_range_ignores_non_finite():
    ranges, amin, ainc = _scan(value=float('inf'))
    assert forward_min_range(ranges, amin, ainc, CFG.half_angle_rad) is None


def test_forward_min_range_ignores_below_range_min():
    """range_min 以下（0.0 等の無効値）は障害物として扱わない."""
    ranges, amin, ainc = _scan()
    _set_at(ranges, amin, ainc, 0.0, 0.0)
    got = forward_min_range(ranges, amin, ainc, CFG.half_angle_rad, range_min=0.03)
    assert got == pytest.approx(3.0)


def test_normalize_angle_wraps():
    assert normalize_angle(3.0 * math.pi) == pytest.approx(-math.pi)


# ── evaluate: 前進のゲート ────────────────────────────────────────────

def test_forward_blocked_by_close_obstacle():
    r = evaluate(0.2, 0.0, fwd_min_range=0.10, scan_age_sec=0.0, cfg=CFG)
    assert r.blocked
    assert r.linear_x == 0.0


def test_forward_allowed_when_clear():
    r = evaluate(0.2, 0.0, fwd_min_range=1.5, scan_age_sec=0.0, cfg=CFG)
    assert not r.blocked
    assert r.linear_x == pytest.approx(0.2)


def test_forward_allowed_exactly_at_threshold():
    """閾値ちょうどは通す（< 判定であることを固定）."""
    r = evaluate(0.2, 0.0, fwd_min_range=CFG.stop_distance_m,
                 scan_age_sec=0.0, cfg=CFG)
    assert not r.blocked


def test_forward_allowed_when_no_valid_return():
    """前方が全て inf（＝何も無い）なら通す."""
    r = evaluate(0.2, 0.0, fwd_min_range=None, scan_age_sec=0.0, cfg=CFG)
    assert not r.blocked


# ── evaluate: 後退・旋回は止めない（最重要の回帰ガード）────────────────

def test_reverse_is_never_blocked():
    """壁が目前でも後退は通す（通さないと脱出不能になる）."""
    r = evaluate(-0.2, 0.0, fwd_min_range=0.01, scan_age_sec=0.0, cfg=CFG)
    assert not r.blocked
    assert r.linear_x == pytest.approx(-0.2)


def test_rotation_is_preserved_while_forward_is_blocked():
    """前進を止めても角速度はそのまま通す（その場旋回で脱出できる）."""
    r = evaluate(0.2, 0.8, fwd_min_range=0.05, scan_age_sec=0.0, cfg=CFG)
    assert r.blocked
    assert r.linear_x == 0.0
    assert r.angular_z == pytest.approx(0.8)


def test_pure_rotation_is_untouched():
    r = evaluate(0.0, -0.5, fwd_min_range=0.01, scan_age_sec=0.0, cfg=CFG)
    assert not r.blocked
    assert r.angular_z == pytest.approx(-0.5)


# ── evaluate: スキャン欠落・陳腐化は保守的側 ──────────────────────────

def test_no_scan_blocks_forward_but_keeps_rotation():
    r = evaluate(0.2, 0.4, fwd_min_range=None, scan_age_sec=None, cfg=CFG)
    assert r.blocked
    assert r.linear_x == 0.0
    assert r.angular_z == pytest.approx(0.4)
    assert r.reason == 'no_scan'


def test_stale_scan_blocks_forward():
    r = evaluate(0.2, 0.0, fwd_min_range=5.0,
                 scan_age_sec=CFG.scan_timeout_sec + 0.1, cfg=CFG)
    assert r.blocked
    assert r.reason == 'stale_scan'


def test_fresh_scan_just_under_timeout_is_used():
    r = evaluate(0.2, 0.0, fwd_min_range=5.0,
                 scan_age_sec=CFG.scan_timeout_sec - 0.01, cfg=CFG)
    assert not r.blocked


# ── evaluate: 無効化 ─────────────────────────────────────────────────

def test_disabled_passes_everything_through():
    cfg = GuardConfig(enabled=False)
    r = evaluate(0.5, 0.3, fwd_min_range=0.01, scan_age_sec=None, cfg=cfg)
    assert not r.blocked
    assert r.linear_x == pytest.approx(0.5)
    assert r.angular_z == pytest.approx(0.3)


# ── evaluate: 減速帯（N15-10）────────────────────────────────────────

def test_slow_zone_scales_forward_speed_without_blocking():
    """stop_distance_m と slow_distance_m の中間では速度を絞るが blocked にはしない."""
    cfg = GuardConfig(stop_distance_m=0.25, slow_distance_m=0.45)
    mid = (0.25 + 0.45) / 2.0  # 0.35 -> scale 0.5
    r = evaluate(0.3, 0.0, fwd_min_range=mid, scan_age_sec=0.0, cfg=cfg)
    assert not r.blocked
    assert r.linear_x == pytest.approx(0.15)
    assert r.speed_scale == pytest.approx(0.5)


def test_slow_zone_scale_approaches_zero_at_stop_boundary():
    cfg = GuardConfig(stop_distance_m=0.25, slow_distance_m=0.45)
    r = evaluate(0.3, 0.0, fwd_min_range=0.25, scan_age_sec=0.0, cfg=cfg)
    assert not r.blocked
    assert r.speed_scale == pytest.approx(0.0)
    assert r.linear_x == pytest.approx(0.0)


def test_slow_zone_full_speed_at_slow_boundary_and_beyond():
    cfg = GuardConfig(stop_distance_m=0.25, slow_distance_m=0.45)
    r = evaluate(0.3, 0.0, fwd_min_range=0.45, scan_age_sec=0.0, cfg=cfg)
    assert not r.blocked
    assert r.speed_scale == pytest.approx(1.0)
    assert r.linear_x == pytest.approx(0.3)


def test_slow_zone_does_not_touch_angular_or_reverse():
    cfg = GuardConfig(stop_distance_m=0.25, slow_distance_m=0.45)
    r = evaluate(0.3, 0.7, fwd_min_range=0.35, scan_age_sec=0.0, cfg=cfg)
    assert r.angular_z == pytest.approx(0.7)
    r_rev = evaluate(-0.3, 0.0, fwd_min_range=0.35, scan_age_sec=0.0, cfg=cfg)
    assert r_rev.linear_x == pytest.approx(-0.3)
    assert r_rev.speed_scale == pytest.approx(1.0)


def test_slow_zone_disabled_when_slow_distance_not_greater_than_stop():
    """slow_distance_m <= stop_distance_m なら従来の一段ゲートに戻る."""
    cfg = GuardConfig(stop_distance_m=0.25, slow_distance_m=0.25)
    r = evaluate(0.3, 0.0, fwd_min_range=0.35, scan_age_sec=0.0, cfg=cfg)
    assert not r.blocked
    assert r.linear_x == pytest.approx(0.3)
    assert r.speed_scale == pytest.approx(1.0)


def test_hard_stop_zone_reports_zero_speed_scale():
    cfg = GuardConfig(stop_distance_m=0.25, slow_distance_m=0.45)
    r = evaluate(0.3, 0.0, fwd_min_range=0.10, scan_age_sec=0.0, cfg=cfg)
    assert r.blocked
    assert r.speed_scale == pytest.approx(0.0)


def test_summarize_counts_blocked():
    results = [
        evaluate(0.2, 0.0, 0.05, 0.0, CFG),
        evaluate(0.2, 0.0, 5.0, 0.0, CFG),
        evaluate(-0.2, 0.0, 0.05, 0.0, CFG),
    ]
    assert summarize(results) == (3, 1)


# ── 最小有効速度フロア（N16, 2026-08-04）────────────────────────────────


def test_apply_min_effective_speed_boosts_tiny_forward_command():
    assert apply_min_effective_speed(0.02, min_effective_speed=0.08) == pytest.approx(0.08)


def test_apply_min_effective_speed_leaves_zero_unchanged():
    """0（GUARD の非常停止・not_forward 等）は底上げしない."""
    assert apply_min_effective_speed(0.0, min_effective_speed=0.08) == pytest.approx(0.0)


def test_apply_min_effective_speed_leaves_reverse_unchanged():
    """後退（負値）は対象外（GUARD が常に通す成分に手を入れない）."""
    assert apply_min_effective_speed(-0.1, min_effective_speed=0.08) == pytest.approx(-0.1)


def test_apply_min_effective_speed_leaves_sufficient_speed_unchanged():
    assert apply_min_effective_speed(0.2, min_effective_speed=0.08) == pytest.approx(0.2)


# ── 最小有効旋回速度フロア（N16e, 2026-08-04）────────────────────────────


def test_apply_min_effective_angular_speed_boosts_tiny_pivot_command():
    """純旋回（linear_x==0）で角速度が閾値未満なら底上げする（符号は保持）."""
    assert apply_min_effective_angular_speed(
        0.0, 0.02, min_effective_angular_speed=0.15) == pytest.approx(0.15)
    assert apply_min_effective_angular_speed(
        0.0, -0.02, min_effective_angular_speed=0.15) == pytest.approx(-0.15)


def test_apply_min_effective_angular_speed_leaves_zero_unchanged():
    assert apply_min_effective_angular_speed(
        0.0, 0.0, min_effective_angular_speed=0.15) == pytest.approx(0.0)


def test_apply_min_effective_angular_speed_leaves_sufficient_speed_unchanged():
    assert apply_min_effective_angular_speed(
        0.0, 0.5, min_effective_angular_speed=0.15) == pytest.approx(0.5)


def test_apply_min_effective_angular_speed_ignored_while_translating():
    """linear_x!=0（直進中の微小な進路補正）は対象外（常時ジグザグ化を防ぐ）."""
    assert apply_min_effective_angular_speed(
        0.2, 0.02, min_effective_angular_speed=0.15) == pytest.approx(0.02)
    assert apply_min_effective_angular_speed(
        -0.1, 0.02, min_effective_angular_speed=0.15) == pytest.approx(0.02)


# ── AngularFloorGate（N16f, 2026-08-04）────────────────────────────────
#
# 実機回帰の再現ガード: goal_mode=continuous で毎周期ゴールが差し替わる場面
# では、Nav2 の回頭初動（完遂前に必ず打ち切られる）まで単発メッセージ基準で
# 底上げすると、毎周期タイヤを実際に動かしてしまう（2026-08-04実機で確認）。


def test_gate_rejects_single_sample_burst_shorter_than_sustain():
    """1サンプルだけの純旋回（continuousの毎周期差し替えを模擬）は許可しない."""
    gate = AngularFloorGate(min_sustain_sec=0.3)
    assert not gate.should_floor(0.0, 0.02, now=0.0)
    # 次のゴールに差し替わり linear_x!=0 に戻る（=打ち切り）→ リセットされる
    assert not gate.should_floor(0.2, 0.0, now=0.05)
    assert not gate.should_floor(0.0, 0.02, now=0.10)


def test_gate_allows_after_sustained_same_direction_rotation():
    """同じ向きの純旋回が閾値以上途切れず続けば許可する（GATE_TRAVERSAL pivot等）."""
    gate = AngularFloorGate(min_sustain_sec=0.3)
    assert not gate.should_floor(0.0, 0.5, now=0.0)
    assert not gate.should_floor(0.0, 0.5, now=0.2)
    assert gate.should_floor(0.0, 0.5, now=0.31)


def test_gate_resets_on_direction_change():
    """旋回方向が反転したら継続時間はリセットされる."""
    gate = AngularFloorGate(min_sustain_sec=0.3)
    assert not gate.should_floor(0.0, 0.5, now=0.0)
    assert not gate.should_floor(0.0, 0.5, now=0.25)
    # 反転（本来無いはずだが念のため防御）
    assert not gate.should_floor(0.0, -0.5, now=0.26)
    assert not gate.should_floor(0.0, -0.5, now=0.40)
    assert gate.should_floor(0.0, -0.5, now=0.57)


def test_gate_resets_when_translating_or_zero():
    gate = AngularFloorGate(min_sustain_sec=0.3)
    assert not gate.should_floor(0.0, 0.5, now=0.0)
    assert not gate.should_floor(0.0, 0.5, now=0.29)
    assert not gate.should_floor(0.0, 0.0, now=0.30)  # ゼロで打ち切り→リセット
    assert not gate.should_floor(0.0, 0.5, now=0.31)


def test_gate_reset_method_rearms():
    gate = AngularFloorGate(min_sustain_sec=0.3)
    assert not gate.should_floor(0.0, 0.5, now=0.0)
    gate.reset()
    assert not gate.should_floor(0.0, 0.5, now=0.05)


# ── apply_wheel_deadband（N16g, 2026-08-04）──────────────────────────────
#
# 2026-08-04実機のその場旋回スイープ（2回再現）: 指令0.175rad/s以下は両輪とも
# 無反応、0.20rad/sでは右輪のみ反応、0.225rad/sで両輪反応。モーター出力換算で
# 左≈0.16・右≈0.14が実測breakaway。


def test_deadband_leaves_zero_unchanged():
    """0（完全停止の意図）は補償しない."""
    assert apply_wheel_deadband(0.0, deadband=0.16) == pytest.approx(0.0)


def test_deadband_remaps_tiny_command_up_to_breakaway():
    """非ゼロの極小出力はbreakawayまで底上げされる（符号保持）."""
    assert apply_wheel_deadband(0.01, deadband=0.16) > 0.16
    assert apply_wheel_deadband(-0.01, deadband=0.16) < -0.16


def test_deadband_full_scale_maps_to_full_scale():
    """|out|=1.0 は補償後も1.0のまま（上限を超えない）."""
    assert apply_wheel_deadband(1.0, deadband=0.16) == pytest.approx(1.0)
    assert apply_wheel_deadband(-1.0, deadband=0.16) == pytest.approx(-1.0)


def test_deadband_is_monotonic_and_preserves_proportionality():
    """大きい指令ほど補償後も大きい（単調）：順序が入れ替わらない."""
    lo = apply_wheel_deadband(0.2, deadband=0.16)
    hi = apply_wheel_deadband(0.6, deadband=0.16)
    assert lo < hi


def test_deadband_zero_disables_compensation():
    """deadband=0.0 は無効化（入力をそのまま返す）."""
    assert apply_wheel_deadband(0.3, deadband=0.0) == pytest.approx(0.3)
    assert apply_wheel_deadband(0.0, deadband=0.0) == pytest.approx(0.0)


def test_deadband_left_right_asymmetric_defaults():
    """左右非対称のbreakaway（左0.16/右0.14）を独立に扱える."""
    left = apply_wheel_deadband(0.05, deadband=0.16)
    right = apply_wheel_deadband(0.05, deadband=0.14)
    assert left != right
    assert left > 0.16
    assert right > 0.14


# --- WheelDeadbandCompensator（N17-2 / N18-0, 2026-08-04）-------------------
#
# N16g の無条件補償は、両輪の符号が逆になる領域（その場旋回）でオフセットが
# 旋回成分として丸ごと加算され、出力空間の等価指令が ω_eq = 0.207 + 0.82·ω_cmd
# になっていた（指令 0.05rad/s に対して約5倍）。この状態機械の存在意義は
# 「通常走行中は補償を一切かけない」ことなので、それを最優先の回帰ガードとして
# 固定する.


def _cfg() -> DeadbandConfig:
    """テスト用の既定設定（実機既定値と同じ）を返す."""
    return DeadbandConfig()


def _drive(comp, out_cmd, rps, start, duration, step=0.05):
    """指令とrpsを一定に保ったまま時間を進め、(最後のd, 出した全d) を返す."""
    values = []
    t = start
    end = start + duration
    while t <= end + 1e-9:
        values.append(comp.compensation(out_cmd, rps, t))
        t += step
    return values[-1], values


def test_deadband_compensator_passes_while_wheel_is_rotating():
    """**本丸の回帰ガード**: 車輪が回っている間は補償が一切かからない.

    これが崩れると Issue-17 の非線形プラント（場面依存で旋回ゲインが5倍/0.82倍に
    振れる）が復活し、回頭の行き過ぎ→逆向きのリミットサイクルに戻る.
    """
    comp = WheelDeadbandCompensator(_cfg())
    last, values = _drive(comp, out_cmd=0.3, rps=1.2, start=0.0, duration=5.0)
    assert all(v == 0.0 for v in values)
    assert last == 0.0
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_no_compensation_when_command_is_zero():
    """指令0（止めたい意思）は補償しない."""
    comp = WheelDeadbandCompensator(_cfg())
    _, values = _drive(comp, out_cmd=0.0, rps=0.0, start=0.0, duration=3.0)
    assert all(v == 0.0 for v in values)
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_no_compensation_when_rps_unknown():
    """rps未受信（None）なら stall 判定不能。補償しない側に倒す."""
    comp = WheelDeadbandCompensator(_cfg())
    _, values = _drive(comp, out_cmd=0.3, rps=None, start=0.0, duration=3.0)
    assert all(v == 0.0 for v in values)
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_requires_sustained_stall_before_kicking():
    """stall_detect_sec 未満の一瞬の停止では補償しない（チャタリング防止）."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    # 検知時間の手前まで止まったまま進める.
    _, values = _drive(
        comp, out_cmd=0.3, rps=0.0, start=0.0,
        duration=cfg.stall_detect_sec - 0.06, step=0.05)
    assert all(v == 0.0 for v in values)
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_kicks_after_stall_detected():
    """指令があるのに回らない状態が続いたら KICK（N18-0）へ入る."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    last, _ = _drive(
        comp, out_cmd=0.3, rps=0.0, start=0.0, duration=cfg.stall_detect_sec)
    assert comp.state == DEADBAND_KICK
    assert last == pytest.approx(cfg.kick_output)


def test_deadband_compensator_kick_is_stronger_than_static():
    """N18-0の要件: キックは静摩擦補償より明確に大きい（段差越えの運動量）."""
    cfg = _cfg()
    assert cfg.kick_output > cfg.d_static


def test_deadband_compensator_falls_back_to_static_after_kick_burst():
    """KICKバーストが尽きたら定常補償（d_static）へ落とす."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=cfg.stall_detect_sec)
    assert comp.state == DEADBAND_KICK
    d = comp.compensation(0.3, 0.0, cfg.stall_detect_sec + cfg.stall_kick_sec)
    assert comp.state == DEADBAND_STALL
    assert d == pytest.approx(cfg.d_static)


def test_deadband_compensator_gives_up_after_budget_exhausted():
    """静摩擦補償でも回り出さないなら物理的に無理と判断し補償を諦める."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    last, _ = _drive(
        comp, out_cmd=0.3, rps=0.0, start=0.0,
        duration=cfg.stall_detect_sec + cfg.stall_kick_max_sec + 0.2)
    assert comp.state == DEADBAND_GIVEUP
    assert last == 0.0


def test_deadband_compensator_giveup_returns_to_pass_when_wheel_spins():
    """GIVEUP中に自力で回り出したら通常走行（PASS）へ戻す."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    t = cfg.stall_detect_sec + cfg.stall_kick_max_sec + 0.2
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=t)
    assert comp.state == DEADBAND_GIVEUP
    assert comp.compensation(0.3, 1.0, t + 0.1) == 0.0
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_rearms_when_command_returns_to_zero():
    """GIVEUPで固着せず、指令0でいつでも再武装できる."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    t = cfg.stall_detect_sec + cfg.stall_kick_max_sec + 0.2
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=t)
    assert comp.state == DEADBAND_GIVEUP
    comp.compensation(0.0, 0.0, t + 0.1)
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_holds_then_releases_after_wheel_starts():
    """回り出したら d_static 保持 → d_kinetic → 0 へ線形に戻し、PASSへ復帰する."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    t = cfg.stall_detect_sec
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=t)

    # 回り出した瞬間 → HOLD、まだ d_static を保持している.
    d = comp.compensation(0.3, 1.0, t + 0.05)
    assert comp.state == DEADBAND_HOLD
    assert d == pytest.approx(cfg.d_static)
    hold_start = t + 0.05

    # 保持中は d_static のまま.
    d = comp.compensation(0.3, 1.0, hold_start + cfg.stall_hold_sec - 0.05)
    assert d == pytest.approx(cfg.d_static)

    # 保持を抜けた直後は d_kinetic 起点（静摩擦より小さい）.
    d = comp.compensation(0.3, 1.0, hold_start + cfg.stall_hold_sec + 1e-6)
    assert d == pytest.approx(cfg.d_kinetic, rel=1e-3)
    assert d < cfg.d_static

    # 解放ランプの途中は 0 < d < d_kinetic.
    mid = hold_start + cfg.stall_hold_sec + cfg.stall_release_sec / 2.0
    d = comp.compensation(0.3, 1.0, mid)
    assert 0.0 < d < cfg.d_kinetic

    # ランプ完了で PASS（補償なし）へ復帰.
    done = hold_start + cfg.stall_hold_sec + cfg.stall_release_sec + 0.01
    assert comp.compensation(0.3, 1.0, done) == 0.0
    assert comp.state == DEADBAND_PASS


def test_deadband_compensator_release_ramp_is_monotonic():
    """解放ランプは単調減少（途中で持ち上がらない）."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    t = cfg.stall_detect_sec
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=t)
    comp.compensation(0.3, 1.0, t + 0.05)
    hold_start = t + 0.05

    samples = []
    step = cfg.stall_release_sec / 10.0
    for i in range(11):
        now = hold_start + cfg.stall_hold_sec + step * i
        samples.append(comp.compensation(0.3, 1.0, now))
    assert samples == sorted(samples, reverse=True)


def test_deadband_compensator_re_kicks_if_wheel_stalls_during_hold():
    """HOLD中に再び止まったら、検知時間を経てKICKからやり直す."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    t = cfg.stall_detect_sec
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=t)
    comp.compensation(0.3, 1.0, t + 0.05)
    assert comp.state == DEADBAND_HOLD

    last, _ = _drive(
        comp, out_cmd=0.3, rps=0.0, start=t + 0.1,
        duration=cfg.stall_detect_sec + 0.05)
    assert comp.state == DEADBAND_KICK
    assert last == pytest.approx(cfg.kick_output)


def test_deadband_compensator_is_direction_agnostic():
    """指令の符号に依存しない（旋回時の段差詰まりも追加実装なしでカバー）."""
    cfg = _cfg()
    fwd = WheelDeadbandCompensator(cfg)
    rev = WheelDeadbandCompensator(cfg)
    t = cfg.stall_detect_sec
    last_fwd, _ = _drive(fwd, out_cmd=0.3, rps=0.0, start=0.0, duration=t)
    last_rev, _ = _drive(rev, out_cmd=-0.3, rps=0.0, start=0.0, duration=t)
    assert fwd.state == rev.state == DEADBAND_KICK
    assert last_fwd == pytest.approx(last_rev)


def test_pure_rotation_is_not_amplified_while_wheels_turn():
    """Issue-17の回帰ガード: その場旋回中、左右とも補償0＝出力が素通しになる.

    N16g の無条件補償では、両輪逆符号のこの領域でオフセットが旋回成分として
    加算され ω_eq = 0.207 + 0.82·ω_cmd（指令0.05rad/sで約5倍）になっていた.
    """
    cfg = _cfg()
    left = WheelDeadbandCompensator(cfg)
    right = WheelDeadbandCompensator(cfg)
    out_l, out_r = 0.05, -0.05

    t = 0.0
    while t <= 3.0:
        d_l = left.compensation(out_l, 0.8, t)
        d_r = right.compensation(out_r, -0.8, t)
        assert d_l == 0.0 and d_r == 0.0
        # 補償0なら apply_wheel_deadband は恒等写像。旋回成分も増幅されない.
        assert apply_wheel_deadband(out_l, d_l) == pytest.approx(out_l)
        assert apply_wheel_deadband(out_r, d_r) == pytest.approx(out_r)
        t += 0.05


def test_deadband_compensator_reset_rearms_state():
    """reset() でどの状態からでも PASS へ戻る."""
    cfg = _cfg()
    comp = WheelDeadbandCompensator(cfg)
    _drive(comp, out_cmd=0.3, rps=0.0, start=0.0, duration=cfg.stall_detect_sec)
    assert comp.state == DEADBAND_KICK
    comp.reset()
    assert comp.state == DEADBAND_PASS


# --- forward_obstacle_close（N17-4）------------------------------------
#
# 前提条件（前進側補償のみ・壁への押し付け防止）。evaluate() と同じ距離基準
# だが cfg.enabled に関係なく判定する独立の安全層である点が異なる。


def test_forward_obstacle_close_true_within_stop_distance():
    assert forward_obstacle_close(0.10, 0.0, stop_distance_m=0.25, scan_timeout_sec=1.0)


def test_forward_obstacle_close_false_beyond_stop_distance():
    assert not forward_obstacle_close(
        0.30, 0.0, stop_distance_m=0.25, scan_timeout_sec=1.0)


def test_forward_obstacle_close_false_exactly_at_threshold():
    """閾値ちょうどは通す（evaluate() の < 判定と一致させる）."""
    assert not forward_obstacle_close(
        0.25, 0.0, stop_distance_m=0.25, scan_timeout_sec=1.0)


def test_forward_obstacle_close_false_when_no_valid_return():
    """前方が全て inf（＝何も無い）なら近くない."""
    assert not forward_obstacle_close(
        None, 0.0, stop_distance_m=0.25, scan_timeout_sec=1.0)


def test_forward_obstacle_close_true_when_scan_missing_or_stale():
    """スキャン未受信・陳腐化は保守的側（＝近いとみなす）."""
    assert forward_obstacle_close(3.0, None, stop_distance_m=0.25, scan_timeout_sec=1.0)
    assert forward_obstacle_close(3.0, 1.5, stop_distance_m=0.25, scan_timeout_sec=1.0)


# --- slip_prohibits_compensation（N17-4 → N24-5 で場合分け追加）---------
#
# 禁止条件（空転中は補償しない）。フェイルセーフの向きが _fresh_rps() と逆
# （未受信・古い＝禁止しない＝補償は働く）である点を回帰ガードとして固定する。
#
# N24-5: `/wheel_odom/slip` は車体1本のフラグで個々の車輪の状態を見ていない。
# 「この車輪自身が既に回っている(spin, rps>=閾値)」場合だけ禁止し、
# 「この車輪自身が回っていない(stall, rps<閾値)」場合は禁止しない
# （stall した車輪を KICK で救う機会まで、他方の車輪由来の slip で
# 道連れに奪うと `stall→slip=True→KICK禁止→ますますstall` の正の
# フィードバックループになるため）。


def test_slip_prohibits_compensation_true_when_this_wheel_is_spinning():
    """この車輪自身が rps>=閾値（本物の空転の当事者）なら禁止する."""
    assert slip_prohibits_compensation(
        True, 0.1, stale_sec=0.5, rps=0.5, stall_rps_threshold=0.15)


def test_slip_prohibits_compensation_false_when_this_wheel_is_stalled():
    """この車輪自身が stall なら slip でも補償を禁止しない.

    N24-5: この車輪自身が rps<閾値（stall）なら、body-level の slip が
    立っていても KICK まで道連れに禁止しない.
    """
    assert not slip_prohibits_compensation(
        True, 0.1, stale_sec=0.5, rps=0.02, stall_rps_threshold=0.15)


def test_slip_prohibits_compensation_false_when_not_slipping():
    assert not slip_prohibits_compensation(
        False, 0.1, stale_sec=0.5, rps=0.5, stall_rps_threshold=0.15)


def test_slip_prohibits_compensation_false_when_stale():
    """陳腐化した空転情報は禁止に使わない（フェイルセーフ：働く側に倒す）."""
    assert not slip_prohibits_compensation(
        True, 0.6, stale_sec=0.5, rps=0.5, stall_rps_threshold=0.15)


def test_slip_prohibits_compensation_false_when_never_received():
    assert not slip_prohibits_compensation(
        None, None, stale_sec=0.5, rps=0.5, stall_rps_threshold=0.15)


def test_slip_prohibits_compensation_false_when_rps_unknown():
    """rps 未受信・陳腐化（None）は判定不能としてフェイルセーフ側（禁止しない）."""
    assert not slip_prohibits_compensation(
        True, 0.1, stale_sec=0.5, rps=None, stall_rps_threshold=0.15)


# ─── N13-8b: コリドー方式（footprint 前方の矩形で見る）───────────────
#
# 2026-08-13、柱への左前方接触を GUARD が一度も検知できなかった事象への対策。
# コーン方式（扇形）は原点で1点に収束するため、ロボットに近づくほど横方向の
# 視野が狭くなり、**衝突コースの障害物が停止判定を受ける前にコーンから抜ける**。
# ここでは実機で起きた幾何をそのまま再現し、コーンが取りこぼしコリドーが
# 捕まえることを回帰ガードとして固定する.


def _scan_from_points(points, n=720):
    """LiDAR 基準の点群 [(px, py), ...] から合成スキャンを作る."""
    angle_min = -math.pi
    inc = 2.0 * math.pi / n
    ranges = [math.inf] * n
    for px, py in points:
        r = math.hypot(px, py)
        idx = int(round((math.atan2(py, px) - angle_min) / inc)) % n
        ranges[idx] = min(ranges[idx], r)
    return ranges, angle_min, inc


def _corridor(ranges, angle_min, inc, cfg, min_points=1):
    return forward_corridor_clearance(
        ranges, angle_min, inc,
        cfg.corridor_half_width_m, cfg.corridor_front_offset_m,
        min_points=min_points)


def test_cone_misses_corner_collision_but_corridor_catches_it():
    """2026-08-13 の柱衝突の再現。**この2つの assert が本対策の核心**.

    footprint 左前コーナー(LiDAR基準 0.035, 0.15)に当たる軌道の柱を、接触
    直前に置く。コーン方式では bearing が half_angle_rad(0.35) を超えるため
    **そもそも視野に入らず**、前進が素通りする.

    2026-08-13（N13-9）、`stop_clearance_m` が 0.215→0.085 へ変更されたため
    柱の px を 0.20→0.10 に詰め直した（clearance = px - front_offset_m が
    新しい stop_clearance_m を下回るように。事故そのものの再現距離ではなく
    「コーンは見えず・コリドーは止まる」という性質の固定が目的なので、
    しきい値の変更にあわせて距離を調整してよい）.
    """
    cfg = GuardConfig()
    # py=0.14 は footprint 半幅 0.15 の内側＝**確実にぶつかる**位置。
    # 境界ちょうど(0.15)にしないのは、合成スキャンのビーム量子化で再構成後の
    # py がわずかに 0.15 を超え、テストが幾何ではなく丸めを見てしまうため.
    pillar = [(0.10, 0.14), (0.10, 0.13)]
    ranges, angle_min, inc = _scan_from_points(pillar)

    # コーン方式: bearing=atan2(0.14,0.10)=0.95rad > half_angle_rad(0.35) なので
    # 視野の外＝有効点なし＝「前方に何も無い」と判断して素通りする.
    cone = forward_min_range(ranges, angle_min, inc, cfg.half_angle_rad)
    assert cone is None
    passed = evaluate(0.10, 0.0, cone, 0.05, cfg)
    assert not passed.blocked
    assert passed.linear_x == pytest.approx(0.10)

    # コリドー方式: |py| <= 0.15 なので最後まで見えており、非常停止帯で止まる.
    clearance = _corridor(ranges, angle_min, inc, cfg, min_points=2)
    assert clearance == pytest.approx(
        0.10 - cfg.corridor_front_offset_m, abs=2e-3)
    assert clearance < cfg.stop_clearance_m
    stopped = evaluate_corridor(0.10, 0.0, clearance, 0.05, cfg)
    assert stopped.blocked
    assert stopped.linear_x == 0.0
    assert stopped.angular_z == pytest.approx(0.0)


def test_corridor_matches_cone_for_head_on_obstacle():
    """正面の障害物では現行コーン方式と**同一挙動**であること.

    既定値は stop 0.25/0.45（range 基準）と 0.215/0.415（余白基準）で、
    front_offset 0.035 のぶんだけずらした等価な値。**真正面（px 軸上）では
    range と px が一致する**ので2方式は厳密に同じ結果になる。今回の変更が
    「既存の正面挙動を触っていない」ことを固定する。

    ここだけ min_points=1 にしているのは、真正面の点を1つだけ置くため
    （2点置くと必ず軸から外れ、range > px のぶんだけ厳密一致が崩れる）.
    """
    cfg = GuardConfig()
    for px in (0.24, 0.30, 0.40, 0.44, 0.50):
        ranges, angle_min, inc = _scan_from_points([(px, 0.0)])
        cone = forward_min_range(ranges, angle_min, inc, cfg.half_angle_rad)
        clearance = _corridor(ranges, angle_min, inc, cfg, min_points=1)
        by_cone = evaluate(0.10, 0.0, cone, 0.05, cfg)
        by_corridor = evaluate_corridor(0.10, 0.0, clearance, 0.05, cfg)
        assert by_cone.blocked == by_corridor.blocked, f'px={px}'
        assert by_cone.speed_scale == pytest.approx(
            by_corridor.speed_scale, abs=1e-6), f'px={px}'
        assert by_cone.linear_x == pytest.approx(
            by_corridor.linear_x, abs=1e-6), f'px={px}'


def test_corridor_ignores_walls_the_robot_would_not_hit():
    """車体幅より広い通路の壁では発動しないこと（誤停止の回帰ガード）.

    「視野を広げたら狭所で止まりっぱなしになる」という懸念に対する固定。
    通路幅 0.40m（壁が |py|=0.20）はロボット幅 0.30m より広く直進で通れるので、
    コリドーは一切反応してはならない.
    """
    cfg = GuardConfig()
    walls = [(px / 100.0, sign * 0.20)
             for px in range(5, 100, 2) for sign in (1, -1)]
    ranges, angle_min, inc = _scan_from_points(walls)
    clearance = _corridor(ranges, angle_min, inc, cfg, min_points=2)
    assert clearance is None
    result = evaluate_corridor(0.10, 0.0, clearance, 0.05, cfg)
    assert not result.blocked
    assert result.linear_x == pytest.approx(0.10)


def test_corridor_blocks_when_corridor_is_narrower_than_the_robot():
    """車体幅以下の通路では止まること（通れないので止まるのが正しい）."""
    cfg = GuardConfig()
    walls = [(px / 100.0, sign * 0.12)
             for px in range(5, 100, 2) for sign in (1, -1)]
    ranges, angle_min, inc = _scan_from_points(walls)
    clearance = _corridor(ranges, angle_min, inc, cfg, min_points=2)
    assert clearance is not None
    assert evaluate_corridor(0.10, 0.0, clearance, 0.05, cfg).blocked


def test_corridor_min_points_rejects_a_single_noise_point():
    """単発のノイズ点では発動しない（コーン方式の純粋 min には無かった保護）."""
    cfg = GuardConfig()
    ranges, angle_min, inc = _scan_from_points([(0.10, 0.0)])
    assert _corridor(ranges, angle_min, inc, cfg, min_points=2) is None
    # 同じ点が2つそろえば採用される.
    ranges, angle_min, inc = _scan_from_points([(0.10, 0.0), (0.10, 0.01)])
    assert _corridor(ranges, angle_min, inc, cfg, min_points=2) is not None


def test_corridor_clearance_is_negative_when_already_overlapping():
    """footprint と重なっている（接触済み）点は負の余白として返り、停止する."""
    cfg = GuardConfig()
    ranges, angle_min, inc = _scan_from_points([(0.02, 0.0), (0.02, 0.005)])
    clearance = _corridor(ranges, angle_min, inc, cfg, min_points=2)
    assert clearance < 0.0
    assert evaluate_corridor(0.10, 0.0, clearance, 0.05, cfg).blocked


def test_corridor_ignores_points_behind_the_robot():
    """後方の点は前進の妨げにならない."""
    cfg = GuardConfig()
    ranges, angle_min, inc = _scan_from_points([(-0.30, 0.0), (-0.30, 0.01)])
    assert _corridor(ranges, angle_min, inc, cfg, min_points=2) is None


def test_evaluate_corridor_never_blocks_reverse_or_rotation():
    """**後退・旋回は絶対に止めない**（コーン方式と同じ最重要の不変条件）."""
    cfg = GuardConfig()
    blocked_clearance = 0.0
    back = evaluate_corridor(-0.10, 0.5, blocked_clearance, 0.05, cfg)
    assert not back.blocked
    assert back.linear_x == pytest.approx(-0.10)
    assert back.angular_z == pytest.approx(0.5)
    spin = evaluate_corridor(0.0, 0.5, blocked_clearance, 0.05, cfg)
    assert not spin.blocked
    assert spin.angular_z == pytest.approx(0.5)
    # 前進が止められる場合でも旋回成分は維持される.
    fwd = evaluate_corridor(0.10, 0.5, blocked_clearance, 0.05, cfg)
    assert fwd.blocked
    assert fwd.angular_z == pytest.approx(0.5)


def test_evaluate_corridor_stops_on_missing_or_stale_scan():
    """スキャン未受信・陳腐化では前進を止める（保守的側、コーン方式と同じ）."""
    cfg = GuardConfig()
    assert evaluate_corridor(0.10, 0.0, 1.0, None, cfg).blocked
    assert evaluate_corridor(0.10, 0.0, 1.0, 2.0, cfg).blocked
    # ただし後退・旋回は通るので脱出できる.
    assert not evaluate_corridor(-0.10, 0.5, 1.0, None, cfg).blocked


def test_evaluate_corridor_respects_disabled_flag():
    """無効化時は素通し（ロールバック経路の固定）."""
    cfg = GuardConfig(enabled=False)
    result = evaluate_corridor(0.10, 0.0, 0.0, 0.05, cfg)
    assert not result.blocked
    assert result.linear_x == pytest.approx(0.10)


# ─── N13-9: 旋回・後退時の側面・後方ゲート ──────────────────────────
#
# 2026-08-13、柱を車体側面（腹部分）付近に置いた状態で旋回させると接触する
# ことを実機で確認した。前方ゲート（evaluate/evaluate_corridor）は前進成分
# のみを扱い旋回・後退は常に通す設計だったため、この抜けが生じていた。


def _rear(ranges, angle_min, inc, cfg, min_points=1):
    return rear_corridor_clearance(
        ranges, angle_min, inc,
        cfg.corridor_half_width_m, cfg.corridor_rear_offset_m,
        min_points=min_points)


def _side(ranges, angle_min, inc, side, cfg, min_points=1):
    return side_corridor_clearance(
        ranges, angle_min, inc, side,
        cfg.corridor_front_offset_m, cfg.corridor_rear_offset_m,
        cfg.corridor_half_width_m, min_points=min_points)


def test_rear_corridor_clearance_detects_pillar_behind():
    cfg = GuardConfig()
    ranges, angle_min, inc = _scan_from_points([(-0.40, 0.10), (-0.40, 0.09)])
    clearance = _rear(ranges, angle_min, inc, cfg, min_points=2)
    assert clearance == pytest.approx(0.40 - cfg.corridor_rear_offset_m, abs=2e-3)


def test_rear_corridor_clearance_ignores_points_in_front():
    cfg = GuardConfig()
    ranges, angle_min, inc = _scan_from_points([(0.40, 0.10), (0.40, 0.09)])
    assert _rear(ranges, angle_min, inc, cfg, min_points=2) is None


def test_side_corridor_clearance_reproduces_the_belly_collision():
    """2026-08-13 の実機事故そのものの再現.

    柱を車体側面（腹部分＝ base_link 原点付近、LiDAR基準 px=0.0）に、
    footprint 半幅 0.15 のすぐ内側 py=0.14 に置く。前方ゲートは
    `linear_x<=0`（純粋な旋回）で `not_forward` に落ちるため一切関与しない
    ——これが実機で前進ゲートだけでは検知できなかった理由.
    """
    cfg = GuardConfig()
    pillar = [(0.0, 0.14), (0.01, 0.14)]
    ranges, angle_min, inc = _scan_from_points(pillar)
    left = _side(ranges, angle_min, inc, 'left', cfg, min_points=2)
    assert left is not None
    assert left < 0.0  # 既に半幅の内側＝接触.
    right = _side(ranges, angle_min, inc, 'right', cfg, min_points=2)
    assert right is None  # 反対側には何も無い.


def test_side_corridor_clearance_ignores_points_beyond_body_length():
    """footprint の前後長を外れた側方の点は無視する（誤停止防止）."""
    cfg = GuardConfig()
    # px=0.5 は front_bound(0.035)・rear_bound(0.295) のどちらより遠い.
    ranges, angle_min, inc = _scan_from_points([(0.5, 0.14), (0.5, 0.13)])
    assert _side(ranges, angle_min, inc, 'left', cfg, min_points=2) is None


def test_evaluate_rotation_disabled_by_default():
    """N13-9d（2026-08-13）: 旋回/後退ゲートは既定で無効（旧来の常時通過）.

    実機で、このゲートが追従側 ESCAPE の脱出旋回を巻き込み、前方・後方が
    同時に近い板挟み状況で自力脱出不能にする事象が確認されたため、対策が
    入るまで既定を無効にした（`GuardConfig()` のデフォルトをそのまま使う）。
    明らかに接触している状況（clearance=0.0）でも通ることを固定する.
    """
    cfg = GuardConfig()
    assert cfg.rotation_guard_enabled is False
    result = evaluate_rotation(0.0, 0.3, 0.0, 0.0, 0.0, 0.05, cfg)
    assert not result.blocked
    assert result.reason == 'rotation_guard_disabled'
    assert result.angular_z == pytest.approx(0.3)
    back = evaluate_rotation(-0.10, 0.0, 0.0, 0.0, 0.0, 0.05, cfg)
    assert not back.blocked
    assert back.linear_x == pytest.approx(-0.10)


def test_evaluate_rotation_ignores_pure_forward_driving():
    """直進（旋回なし・後退でもない）は前方ゲートの担当であり対象外."""
    cfg = GuardConfig(rotation_guard_enabled=True)
    result = evaluate_rotation(0.10, 0.0, 0.0, 0.0, 0.0, 0.05, cfg)
    assert not result.blocked
    assert result.reason == 'not_applicable'
    assert result.linear_x == pytest.approx(0.10)


def test_evaluate_rotation_blocks_spin_when_side_clearance_is_tight():
    """その場旋回中に側面クリアランスが side_stop_clearance_m を下回れば止める."""
    cfg = GuardConfig(rotation_guard_enabled=True)
    tight = cfg.side_stop_clearance_m - 0.01
    result = evaluate_rotation(0.0, 0.3, None, tight, None, 0.05, cfg)
    assert result.blocked
    assert result.linear_x == 0.0
    assert result.angular_z == 0.0
    assert result.reason == f'rot_left_{tight:.3f}m'


def test_evaluate_rotation_blocks_reverse_when_rear_clearance_is_tight():
    """後退中に後方クリアランスが stop_clearance_m（前方と共有）を下回れば止める."""
    cfg = GuardConfig(rotation_guard_enabled=True)
    tight = cfg.stop_clearance_m - 0.01
    result = evaluate_rotation(-0.10, 0.0, tight, None, None, 0.05, cfg)
    assert result.blocked
    assert result.linear_x == 0.0
    assert result.angular_z == 0.0
    assert result.reason == f'rot_rear_{tight:.3f}m'


def test_evaluate_rotation_passes_when_nothing_detected():
    cfg = GuardConfig(rotation_guard_enabled=True)
    result = evaluate_rotation(0.0, 0.3, None, None, None, 0.05, cfg)
    assert not result.blocked
    assert result.angular_z == pytest.approx(0.3)


def test_evaluate_rotation_passes_when_clearance_is_ample():
    cfg = GuardConfig(rotation_guard_enabled=True)
    ample = max(cfg.stop_clearance_m, cfg.side_stop_clearance_m) + 0.20
    result = evaluate_rotation(0.0, 0.3, ample, ample, ample, 0.05, cfg)
    assert not result.blocked
    assert result.angular_z == pytest.approx(0.3)


def test_evaluate_rotation_side_and_rear_thresholds_are_independent():
    """前後(stop_clearance_m)と左右(side_stop_clearance_m)は別々に効く.

    2026-08-13、ユーザー指示（「前後は中心から25cm、横は中心から15cm」）で
    2つの閾値が別の値になった（既定では側方0.0 < 前後0.085）。中間の値
    （側方は塞ぐが前後はまだ余裕がある）で両者が独立に判定されることを固定する.
    """
    cfg = GuardConfig(rotation_guard_enabled=True)
    mid = (cfg.stop_clearance_m + cfg.side_stop_clearance_m) / 2.0
    # rear のみ mid（stop_clearance_m 未満だが side_stop_clearance_m 以上）.
    rear_only = evaluate_rotation(-0.10, 0.0, mid, None, None, 0.05, cfg)
    assert rear_only.blocked == (mid < cfg.stop_clearance_m)
    # left のみ mid（side_stop_clearance_m 以上なら通る）.
    left_only = evaluate_rotation(0.0, 0.3, None, mid, None, 0.05, cfg)
    assert left_only.blocked == (mid < cfg.side_stop_clearance_m)


def test_evaluate_rotation_stops_on_missing_or_stale_scan():
    cfg = GuardConfig(rotation_guard_enabled=True)
    assert evaluate_rotation(0.0, 0.3, None, None, None, None, cfg).blocked
    assert evaluate_rotation(0.0, 0.3, None, None, None, 2.0, cfg).blocked


def test_evaluate_rotation_respects_disabled_flag():
    """`enabled=False`（GUARD全体の無効化）は `rotation_guard_enabled` より優先する."""
    cfg = GuardConfig(enabled=False, rotation_guard_enabled=True)
    result = evaluate_rotation(0.0, 0.3, 0.0, 0.0, 0.0, 0.05, cfg)
    assert not result.blocked
    assert result.reason == 'disabled'
    assert result.angular_z == pytest.approx(0.3)


# ── representative_deadband_state（N24-84）────────────────────────────────


def test_representative_state_is_pass_only_when_both_wheels_pass():
    assert representative_deadband_state(
        DEADBAND_PASS, DEADBAND_PASS) == DEADBAND_PASS


def test_representative_state_prefers_the_non_pass_wheel():
    """片輪でも補償中なら、その車輪の回転は車体移動の代理にならない."""
    assert representative_deadband_state(
        DEADBAND_KICK, DEADBAND_PASS) == DEADBAND_KICK
    assert representative_deadband_state(
        DEADBAND_PASS, DEADBAND_STALL) == DEADBAND_STALL
    # 両輪とも非 PASS なら左を代表にする（1事象を2重に数えないため）。
    assert representative_deadband_state(
        DEADBAND_HOLD, DEADBAND_GIVEUP) == DEADBAND_HOLD


# ── AsymmetricGiveupDetector（N-OBS-7c、W-9の再発防止）─────────────────────


def test_asymmetric_giveup_fires_after_persist_sec():
    det = AsymmetricGiveupDetector(persist_sec=3.0)
    # W-9 実機を模した系列: 左が持続的にGIVEUP、右はPASSのまま。
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=0.0) == ''
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=1.0) == ''
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=2.9) == ''
    # 退行確認: しきい値未満で誤検知しないこと（ここまでは空文字列のはず）。
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=3.0) == 'left'


def test_asymmetric_giveup_does_not_fire_when_both_sides_giveup():
    """両輪ともGIVEUP（段差等の共通障害の可能性）は非対称ではないので発火しない."""
    det = AsymmetricGiveupDetector(persist_sec=3.0)
    for t in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0):
        assert det.update(DEADBAND_GIVEUP, DEADBAND_GIVEUP, now=t) == ''


def test_asymmetric_giveup_resets_on_recovery_before_threshold():
    """しきい値に届く前にPASSへ戻れば継続時間はリセットされる."""
    det = AsymmetricGiveupDetector(persist_sec=3.0)
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=0.0) == ''
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=2.0) == ''
    assert det.update(DEADBAND_PASS, DEADBAND_PASS, now=2.5) == ''  # 回復
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=3.0) == ''  # まだ0.5秒
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=5.9) == ''  # まだ2.9秒
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=6.0) == 'left'  # 3.0秒経過


def test_asymmetric_giveup_fires_once_only():
    det = AsymmetricGiveupDetector(persist_sec=1.0)
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=0.0) == ''
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=1.0) == 'left'
    # 検知後も状態が継続していれば毎周期空文字列を返す（呼び出し側の連打防止）。
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=2.0) == ''
    assert det.update(DEADBAND_GIVEUP, DEADBAND_PASS, now=10.0) == ''


def test_asymmetric_giveup_identifies_right_side():
    det = AsymmetricGiveupDetector(persist_sec=1.0)
    assert det.update(DEADBAND_PASS, DEADBAND_GIVEUP, now=0.0) == ''
    assert det.update(DEADBAND_PASS, DEADBAND_GIVEUP, now=1.0) == 'right'


# ─── N24-94: 円弧コリドー ─────────────────────────────────────────────
#
# 直線コリドーは車体の正面へ真っすぐ伸ばした矩形しか見ないため、角を
# 曲がる途中で正面に来た壁（曲がり切れば当たらない）で減速・停止し、
# 持続ブロック→ゴールキャンセルになっていた。指令の曲率で掃く帯を見る.

def _arc_cfg(**kw) -> GuardConfig:
    """実機（pico_bridge_node.yaml / robot_geometry.yaml）相当の設定."""
    base = {
        'arc_enabled': True,
        'corridor_half_width_m': 0.19,
        'corridor_front_offset_m': 0.035,
        'lidar_offset_x_m': 0.13,
        'stop_clearance_m': 0.125,
        'slow_clearance_m': 0.225,
        'corridor_min_points': 1,
    }
    base.update(kw)
    return GuardConfig(**base)


def _base_to_lidar(points, lidar_offset=0.13):
    """base_link 基準の点列を LiDAR 基準へ変換する."""
    return [(x - lidar_offset, y) for x, y in points]


def _wall(x_base, y_from, y_to, step=0.01):
    """base_link 基準 x=x_base に y_from〜y_to の壁（点列）を作る."""
    n = int(round((y_to - y_from) / step)) + 1
    return _base_to_lidar([(x_base, y_from + i * step) for i in range(n)])


def _straight(points, cfg):
    ranges, angle_min, inc = _scan_from_points(points)
    return forward_corridor_clearance(
        ranges, angle_min, inc, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, min_points=cfg.corridor_min_points)


def test_arc_lets_the_robot_turn_away_from_a_wall_it_will_not_hit():
    """角を左へ曲がる途中、正面右寄りの壁で止まらないこと（本対策の核心）.

    左前が開いた角（壁は y<=-0.15 だけ）を、半径0.5m で左へ曲がる.
    直線コリドー（半幅0.19）は正面右寄りの壁を見て減速帯に入るが、
    円弧の帯（外側の右前コーナーが描く半径 0.709m まで）には入らない.
    """
    cfg = _arc_cfg()
    wall = _wall(0.38, -1.0, -0.15)
    straight = _straight(wall, cfg)
    assert straight is not None and straight < cfg.slow_clearance_m

    v, w = 0.10, 0.20   # R = 0.5m 左旋回
    clearance, mode = select_forward_clearance(v, w, straight, wall, cfg)
    assert mode == CLEARANCE_MODE_ARC
    assert clearance is None or clearance >= cfg.slow_clearance_m
    result = evaluate_corridor(v, w, clearance, 0.05, cfg)
    assert not result.blocked
    assert result.linear_x == pytest.approx(v)

    # 直線判定のままなら減速していた（＝円弧判定を外すと落ちる）.
    old = evaluate_corridor(v, w, straight, 0.05, cfg)
    assert old.speed_scale < 1.0


def test_arc_sees_an_obstacle_on_the_inside_of_the_turn():
    """円弧の内側の柱は直線コリドーの外でも見えること（取りこぼし防止）."""
    cfg = _arc_cfg()
    pillar = _base_to_lidar([(0.22, 0.25), (0.22, 0.26)])
    straight = _straight(pillar, cfg)
    assert straight is None   # |y|>=0.25 > 半幅 0.19

    clearance, mode = select_forward_clearance(0.10, 0.20, straight, pillar, cfg)
    assert mode == CLEARANCE_MODE_ARC
    assert clearance is not None and clearance < cfg.slow_clearance_m
    assert evaluate_corridor(0.10, 0.20, clearance, 0.05, cfg).speed_scale < 1.0


def test_arc_still_stops_for_a_wall_it_cannot_turn_away_from():
    """曲がっても避けられない近さの壁では止まること（安全側を壊さない）."""
    cfg = _arc_cfg()
    wall = _wall(0.24, -1.0, -0.05)
    straight = _straight(wall, cfg)
    clearance, mode = select_forward_clearance(0.10, 0.20, straight, wall, cfg)
    assert mode == CLEARANCE_MODE_ARC
    assert evaluate_corridor(0.10, 0.20, clearance, 0.05, cfg).blocked


@pytest.mark.parametrize('sign', [1.0, -1.0])
def test_arc_clearance_matches_straight_for_large_radius(sign):
    """旋回半径が大きい極限で直線コリドーと一致すること（左右とも）.

    半径 4.9m でも、旋回の内側へ 5cm ずれた点は円弧に沿うとわずかに
    早く到達する（約 9mm）。直線との差がこの程度に収まることを見る.
    """
    cfg = _arc_cfg()
    obstacle = _base_to_lidar([(0.60, 0.0), (0.60, 0.05)])
    straight = _straight(obstacle, cfg)
    arc = arc_corridor_clearance(
        obstacle, sign * 4.9, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, cfg.lidar_offset_x_m)
    assert arc == pytest.approx(straight, abs=1.5e-2)


def test_arc_mirrors_for_right_turns():
    """右旋回は左旋回の鏡像になること（符号の取り違え防止）."""
    cfg = _arc_cfg()
    pillar_left = _base_to_lidar([(0.25, 0.25)])
    pillar_right = _base_to_lidar([(0.25, -0.25)])
    left = arc_corridor_clearance(
        pillar_left, 0.5, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, cfg.lidar_offset_x_m)
    right = arc_corridor_clearance(
        pillar_right, -0.5, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, cfg.lidar_offset_x_m)
    assert left is not None
    assert right == pytest.approx(left)
    # 逆向きに曲がるなら帯に入らない.
    assert arc_corridor_clearance(
        pillar_left, -0.5, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, cfg.lidar_offset_x_m) is None


def test_arc_ignores_points_beside_the_body():
    """車体の真横の点で止まらないこと（直線版の px>0 と同じ扱い）."""
    cfg = _arc_cfg()
    beside = _base_to_lidar([(0.0, 0.17), (0.05, 0.17)])
    assert arc_corridor_clearance(
        beside, 0.5, cfg.corridor_half_width_m,
        cfg.corridor_front_offset_m, cfg.lidar_offset_x_m) is None


def test_select_falls_back_to_straight_when_arc_does_not_apply():
    """無効・後退・直進・急旋回・点列なしでは従来の直線判定のまま."""
    cfg = _arc_cfg()
    pts = _wall(0.45, -1.0, -0.05)
    cases = [
        (_arc_cfg(arc_enabled=False), 0.10, 0.20, pts),
        (cfg, -0.10, 0.20, pts),    # 後退
        (cfg, 0.10, 0.0, pts),      # 直進
        (cfg, 0.10, 0.01, pts),     # R=10m > arc_max_radius_m
        (cfg, 0.10, 0.50, pts),     # R=0.2m < arc_min_radius_m
        (cfg, 0.10, 0.20, None),    # 点列未受信
    ]
    for c, v, w, p in cases:
        clearance, mode = select_forward_clearance(v, w, 0.123, p, c)
        assert mode == CLEARANCE_MODE_STRAIGHT
        assert clearance == 0.123


def test_straight_stop_net_overrides_arc():
    """円弧判定中でも、直線で接触寸前なら止めること（曲がらなかった時の安全網）."""
    cfg = _arc_cfg()
    clearance, mode = select_forward_clearance(0.10, 0.20, 0.01, [], cfg)
    assert mode == CLEARANCE_MODE_ARC_STRAIGHT_STOP
    assert evaluate_corridor(0.10, 0.20, clearance, 0.05, cfg).blocked
    # 安全網を無効にすれば円弧判定（点なし＝通す）に戻る.
    off = _arc_cfg(arc_straight_stop_clearance_m=0.0)
    clearance, mode = select_forward_clearance(0.10, 0.20, 0.01, [], off)
    assert mode == CLEARANCE_MODE_ARC
    assert clearance is None


def test_preserve_arc_curvature_scales_angular_only_in_arc_slow_band():
    """円弧判定の減速帯でだけ ω も同じ倍率で絞ること."""
    cfg = _arc_cfg()
    slowed = evaluate_corridor(0.10, 0.20, 0.175, 0.05, cfg)
    assert 0.0 < slowed.speed_scale < 1.0
    kept = preserve_arc_curvature(slowed, CLEARANCE_MODE_ARC)
    assert kept.angular_z == pytest.approx(0.20 * slowed.speed_scale)
    assert kept.angular_z / kept.linear_x == pytest.approx(0.20 / 0.10)
    # 直線判定・非常停止では従来どおり ω を残す.
    assert preserve_arc_curvature(
        slowed, CLEARANCE_MODE_STRAIGHT).angular_z == pytest.approx(0.20)
    stopped = evaluate_corridor(0.10, 0.20, 0.05, 0.05, cfg)
    assert preserve_arc_curvature(
        stopped, CLEARANCE_MODE_ARC).angular_z == pytest.approx(0.20)


def test_scan_to_points_skips_invalid_ranges():
    """無効値（inf・range_min 以下）を点列に入れないこと."""
    pts = scan_to_points([1.0, math.inf, 0.01, 2.0], 0.0, math.pi / 2,
                         range_min=0.05)
    assert len(pts) == 2
    assert pts[0] == pytest.approx((1.0, 0.0))
    assert pts[1] == pytest.approx((0.0, -2.0), abs=1e-9)


# ── W-14b: 停止解除のヒステリシス ──────────────────────────────

def _hyst_step(h, clearance, cfg, linear=0.1):
    from eair_vehicle.cmd_vel_guard_logic import evaluate_corridor
    r = evaluate_corridor(linear, 0.0, clearance, 0.05, cfg)
    return h.apply(r, clearance, cfg.stop_clearance_m)


def test_hysteresis_holds_stop_until_margin_recovered():
    from eair_vehicle.cmd_vel_guard_logic import (
        GuardConfig, StopReleaseHysteresis)
    cfg = GuardConfig()
    stop = cfg.stop_clearance_m
    h = StopReleaseHysteresis(0.02)
    assert _hyst_step(h, stop - 0.005, cfg).blocked
    # 停止線を超えても遊びの中は止め続ける（揺れで通さない）.
    for c in (stop + 0.002, stop + 0.010, stop + 0.019):
        assert _hyst_step(h, c, cfg).blocked, c
    # 遊びを超えたら解除（減速帯の低速から）.
    r = _hyst_step(h, stop + 0.021, cfg)
    assert not r.blocked and 0.0 < r.linear_x < 0.1 * 0.1
    # 解除後に遊びの中へ戻っても、止めていないなら通す（止まる線は変えない）.
    assert not _hyst_step(h, stop + 0.010, cfg).blocked


def test_hysteresis_zero_margin_is_identity():
    from eair_vehicle.cmd_vel_guard_logic import (
        GuardConfig, StopReleaseHysteresis, evaluate_corridor)
    cfg = GuardConfig()
    h = StopReleaseHysteresis(0.0)
    for c in (0.0, cfg.stop_clearance_m - 0.001, cfg.stop_clearance_m + 0.001, 0.3):
        base = evaluate_corridor(0.1, 0.0, c, 0.05, cfg)
        assert h.apply(base, c, cfg.stop_clearance_m) == base


def test_hysteresis_never_changes_the_stop_line():
    from eair_vehicle.cmd_vel_guard_logic import (
        GuardConfig, StopReleaseHysteresis, evaluate_corridor)
    cfg = GuardConfig()
    h = StopReleaseHysteresis(0.02)
    c = cfg.stop_clearance_m + 0.01   # 一度も止めていない遊びの中
    base = evaluate_corridor(0.1, 0.0, c, 0.05, cfg)
    assert h.apply(base, c, cfg.stop_clearance_m) == base


def test_hysteresis_does_not_block_reverse_or_rotation():
    from eair_vehicle.cmd_vel_guard_logic import (
        GuardConfig, StopReleaseHysteresis)
    cfg = GuardConfig()
    h = StopReleaseHysteresis(0.02)
    _hyst_step(h, cfg.stop_clearance_m - 0.005, cfg)
    r = _hyst_step(h, cfg.stop_clearance_m + 0.005, cfg, linear=-0.05)
    assert not r.blocked and r.linear_x == -0.05
    r = _hyst_step(h, cfg.stop_clearance_m + 0.005, cfg, linear=0.0)
    assert not r.blocked


# ─── N24-111b: speed_scale は前進でない指令で NaN ─────────────────────────

def test_evidence_speed_scale_is_nan_when_not_forward():
    """その場旋回（linear.x=0）では倍率を判定しないので NaN（1.0 ではない）."""
    from eair_vehicle.cmd_vel_guard_logic import (
        GuardConfig, evaluate_corridor, evidence_speed_scale)
    import math as _math
    cfg = GuardConfig()
    rot = evaluate_corridor(0.0, 0.3, 0.01, 0.0, cfg)
    assert rot.reason == 'not_forward'
    assert _math.isnan(evidence_speed_scale(rot))


def test_evidence_speed_scale_passes_through_forward_results():
    from eair_vehicle.cmd_vel_guard_logic import (
        GuardConfig, evaluate_corridor, evidence_speed_scale)
    cfg = GuardConfig()
    stopped = evaluate_corridor(0.1, 0.0, 0.0, 0.0, cfg)
    assert stopped.blocked
    assert evidence_speed_scale(stopped) == 0.0
    clear = evaluate_corridor(0.1, 0.0, 5.0, 0.0, cfg)
    assert evidence_speed_scale(clear) == 1.0


# ─── 診断: 止めた点（forward_corridor_limiting_point）───────────────────────

def test_limiting_point_reports_the_closest_point_in_the_corridor():
    """通路内で余白最小の点の前方余白と横位置を返す（判定には使わない診断）."""
    import math as _m
    from eair_vehicle.cmd_vel_guard_logic import forward_corridor_limiting_point
    # 前方 0.5m（横 0）と、前方 0.4m・横 +0.15m の点（通路 ±0.19 内）、横 +0.30 の点（外）
    pts = [(0.5, 0.0), (0.4, 0.15), (0.2, 0.30)]
    rs = [_m.hypot(x, y) for x, y in pts]
    angs = [_m.atan2(y, x) for x, y in pts]
    # 角度が昇順になるよう並べ、angle_increment を使わず 1 点ずつ測るため個別に呼ぶ
    got = []
    for r, a in zip(rs, angs):
        got.append(forward_corridor_limiting_point([r], a, 0.0, 0.19, 0.0))
    assert got[0] == (pytest.approx(0.5), pytest.approx(0.0, abs=1e-9))
    assert got[1] == (pytest.approx(0.4), pytest.approx(0.15))
    assert got[2] is None            # 通路の外（|y| 0.30 > 0.19）


def test_limiting_point_is_none_without_valid_points():
    from eair_vehicle.cmd_vel_guard_logic import forward_corridor_limiting_point
    nothing = [float('inf'), float('nan')]
    assert forward_corridor_limiting_point(nothing, 0.0, 0.1, 0.19, 0.0) is None
    assert forward_corridor_limiting_point([], 0.0, 0.1, 0.19, 0.0) is None


def test_limiting_point_matches_forward_corridor_clearance():
    """診断は本体と同じ幾何（余白の値が forward_corridor_clearance と一致）."""
    import math as _m
    from eair_vehicle.cmd_vel_guard_logic import (
        forward_corridor_clearance, forward_corridor_limiting_point)
    ranges = [1.0 + 0.01 * i for i in range(40)]
    amin, ainc = -_m.radians(20), _m.radians(1)
    c = forward_corridor_clearance(ranges, amin, ainc, 0.19, 0.13, range_min=0.05)
    p = forward_corridor_limiting_point(ranges, amin, ainc, 0.19, 0.13, range_min=0.05)
    assert p is not None and p[0] == pytest.approx(c)


# ---- 台形コリドー（2026-12-01） ------------------------------------------
def _scan_with_point(px, py):
    """LiDAR 基準の1点だけを持つスキャン（angle_min/増分/ranges）を返す."""
    import math as _m
    r = _m.hypot(px, py)
    return [r], _m.atan2(py, px), 0.01


def test_chamfer_half_width_interpolates():
    from eair_vehicle.cmd_vel_guard_logic import corridor_half_width_at
    assert corridor_half_width_at(0.0, 0.17, 0.15, 0.10) == 0.15
    assert abs(corridor_half_width_at(0.05, 0.17, 0.15, 0.10) - 0.16) < 1e-9
    assert corridor_half_width_at(0.10, 0.17, 0.15, 0.10) == 0.17
    assert corridor_half_width_at(0.50, 0.17, 0.15, 0.10) == 0.17
    # 無効（chamfer 0）は常に長方形
    assert corridor_half_width_at(0.0, 0.17, 0.15, 0.0) == 0.17


def test_chamfer_ignores_front_corner_point_only():
    from eair_vehicle.cmd_vel_guard_logic import (
        forward_corridor_clearance)
    # 前端 0.035（LiDAR 基準）の 2cm 先、横 0.165: 長方形(0.17)なら止める、台形は無視
    rs, a0, da = _scan_with_point(0.055, 0.165)
    rect = forward_corridor_clearance(rs, a0, da, 0.17, 0.035)
    trap = forward_corridor_clearance(
        rs, a0, da, 0.17, 0.035, front_half_width_m=0.15, chamfer_m=0.10)
    assert rect is not None and trap is None
    # 横 0.12（車体幅の内側）は台形でも止める
    rs, a0, da = _scan_with_point(0.055, 0.12)
    assert forward_corridor_clearance(
        rs, a0, da, 0.17, 0.035, front_half_width_m=0.15,
        chamfer_m=0.10) is not None
    # chamfer より遠い点（前端の 15cm 先、横 0.165）は台形でも止める
    rs, a0, da = _scan_with_point(0.185, 0.165)
    assert forward_corridor_clearance(
        rs, a0, da, 0.17, 0.035, front_half_width_m=0.15,
        chamfer_m=0.10) is not None


def test_chamfer_arc_and_disabled_default():
    from eair_vehicle.cmd_vel_guard_logic import (
        arc_corridor_clearance)
    pts = [(0.055, 0.165)]
    args = (pts, 2.0, 0.17, 0.035, 0.13)
    assert arc_corridor_clearance(*args) is not None
    assert arc_corridor_clearance(
        *args, front_half_width_m=0.15, chamfer_m=0.10) is None
