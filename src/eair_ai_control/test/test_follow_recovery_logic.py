#!/usr/bin/env python3
"""test_follow_recovery_logic.py — follow_recovery_logic モジュールの単体テスト.

ROS2非依存の純粋ロジックなのでコンテナなしで pytest 実行できる。
"""

import math

import pytest

from eair_ai_control.follow_recovery_logic import (
    MODE_GIVEUP,
    MODE_RECOVER_GOTO,
    MODE_SEARCH,
    MODE_STOP,
    STATE_DISABLED,
    STATE_FOLLOWING,
    STATE_GIVEUP,
    STATE_LOOK,
    STATE_TIER1,
    STATE_TIER2,
    FollowRecoveryLogic,
    VisibleGraceState,
    advance_visible_grace,
    format_status_label,
    perception_heartbeat_stale,
    pick_search_goal,
    recovery_visible_reset_reason,
    should_patrol_gate_push,
    tier2_goal_already_reached,
)
from eair_ai_control.target_trail_logic import (
    retreat_goal_to_free,
    trail_heading,
)


def _mechanics_logic(**kwargs):
    """T-47 の方向一貫性ゲートを切った Tier1 “機構” 検証用インスタンス.

    候補列・後退・探索アンカー等の Tier1 機構を見るテストは breadcrumb 2点
    （＝1セグメント）の最小フィクスチャで書かれている。T-47 以降その入力は
    「方向の情報が無い」として外挿されないため、機構の検証には方向ゲートを
    明示的に無効化して旧挙動で回す。**方向推定そのものの検証は既定値のまま
    別テスト（T-47 節）で行う。**
    """
    kwargs.setdefault('heading_min_segments', 1)
    kwargs.setdefault('heading_min_consistency', 0.0)
    return FollowRecoveryLogic(**kwargs)


# ── disabled ──────────────────────────────────────────────────────────────
def test_disabled_always_stops():
    """Enabled=False ならロスト時に常に STOP/DISABLED を返す."""
    rec = FollowRecoveryLogic(enabled=False)
    rec.record(0.0, 1.0, 0.0)
    rec.record(0.5, 2.0, 0.0)
    d = rec.step_lost(1.0)
    assert d.mode == MODE_STOP
    assert d.state == STATE_DISABLED


# ── no breadcrumb ─────────────────────────────────────────────────────────

def test_no_breadcrumb_stops():
    """Breadcrumb が無く tier2 無効なら STOP を返す."""
    rec = FollowRecoveryLogic(enabled=True, tier2_enabled=False)
    d = rec.step_lost(1.0)
    assert d.mode == MODE_STOP
    assert d.state == STATE_FOLLOWING


def test_no_breadcrumb_enters_tier2_when_enabled():
    """Breadcrumb が無くても tier2_enabled=True なら即 Tier2 探索へ入る（起動時探索）."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0)
    d = rec.step_lost(1.0)
    assert d.mode == MODE_SEARCH
    assert d.state == STATE_TIER2


# ── T-22-8: initial_search_grace_sec ────────────────────────────────────────

def test_initial_search_grace_default_zero_preserves_immediate_tier2():
    """既定 0.0 は従来通り即 Tier2（人追従の背骨は無変更）."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0)
    d = rec.step_lost(100.0)
    assert d.mode == MODE_SEARCH
    assert d.state == STATE_TIER2


def test_initial_search_grace_holds_during_grace_period():
    """猶予中は STOP のまま Tier2 に入らない."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0,
        initial_search_grace_sec=15.0)
    d = rec.step_lost(100.0)  # 活性化時刻を100.0として記録
    assert d.mode == MODE_STOP
    assert d.state == STATE_FOLLOWING
    assert d.reason == 'initial_search_grace'
    d = rec.step_lost(114.9)  # 猶予終了直前
    assert d.mode == MODE_STOP
    assert d.state == STATE_FOLLOWING


def test_initial_search_grace_enters_tier2_after_expiry():
    """猶予経過後は従来通り Tier2 へ入る."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0,
        initial_search_grace_sec=15.0)
    rec.step_lost(100.0)  # 活性化時刻を記録
    d = rec.step_lost(115.0)  # 猶予ちょうど経過
    assert d.mode == MODE_SEARCH
    assert d.state == STATE_TIER2


def test_initial_search_grace_does_not_delay_tier1_after_detection():
    """一度検出済み（breadcrumbあり）なら猶予は無関係、Tier1 が即座に働く."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0,
        initial_search_grace_sec=15.0)
    rec.mark_visible(0.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(1.0, 1.0, 0.0)
    d = rec.step_lost(2.0)
    assert d.state == STATE_TIER1


# ── tier1 enter / pursue ──────────────────────────────────────────────────

def test_enter_tier1_extrapolates_forward():
    """ロスト初回に最終目撃点＋進行方向延長の先回りゴールを返す."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)  # +x 方向へ移動
    d = rec.step_lost(1.0)
    assert d.mode == MODE_RECOVER_GOTO
    assert d.state == STATE_TIER1
    gx, gy, yaw = d.goal
    # 最終点(1,0) から +x へ 1.0 延長 → (2,0)
    assert math.isclose(gx, 2.0, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)


def test_tier1_pursue_keeps_goal():
    """Tier1 継続中はタイムアウト前まで同じ先回りゴールを返す."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=8.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 0.0, 1.0)  # +y 方向へ移動
    first = rec.step_lost(1.0)
    again = rec.step_lost(3.0)
    assert again.mode == MODE_RECOVER_GOTO
    assert again.state == STATE_TIER1
    assert again.goal == first.goal
    gx, gy, yaw = again.goal
    assert math.isclose(gx, 0.0, abs_tol=1e-6)
    assert math.isclose(gy, 2.0, abs_tol=1e-6)
    assert math.isclose(yaw, math.pi / 2.0, abs_tol=1e-6)


# ── LOOK 見渡し一時停止（P4-8） ─────────────────────────────────────────────

def test_look_pause_default_zero_enters_tier1_immediately():
    """look_pause_sec の既定値は 0.0 で、従来通り即座に Tier1 へ入る（後方互換）."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0)
    assert rec.look_pause_sec == 0.0
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    d = rec.step_lost(1.0)
    assert d.mode == MODE_RECOVER_GOTO
    assert d.state == STATE_TIER1


def test_look_pause_holds_before_tier1_when_los_clear():
    """look_pause_sec>0 かつ視線が通っていれば、まず STOP/LOOK で止まる."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    d = rec.step_lost(1.0, los_clear=True)
    assert d.mode == MODE_STOP
    assert d.state == STATE_LOOK
    assert d.goal is None


def test_look_pause_continues_stopping_within_window():
    """ポーズ時間内は毎周期 STOP/LOOK を返し続ける."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0, los_clear=True)
    d = rec.step_lost(3.5, los_clear=True)  # 2.5秒経過、まだ3.0秒未満
    assert d.mode == MODE_STOP
    assert d.state == STATE_LOOK


def test_look_pause_enters_tier1_after_elapsed_with_same_goal():
    """ポーズ経過後、ポーズ無しの場合と同一の先回りゴールで Tier1 へ入る."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0, los_clear=True)
    d = rec.step_lost(4.0, los_clear=True)  # 3.0秒経過 → Tier1 へ
    assert d.mode == MODE_RECOVER_GOTO
    assert d.state == STATE_TIER1
    gx, gy, yaw = d.goal
    assert math.isclose(gx, 2.0, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)


def test_look_pause_skipped_when_los_blocked():
    """視線が塞がれている（los_clear=False）場合はポーズをスキップし即座に Tier1 へ."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    d = rec.step_lost(1.0, los_clear=False)
    assert d.mode == MODE_RECOVER_GOTO
    assert d.state == STATE_TIER1


def test_look_pause_mark_visible_during_pause_returns_to_following():
    """ポーズ中に対象が再検出されたら（mark_visible）FOLLOWING へ戻り再武装される."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0, los_clear=True)
    assert rec.state == STATE_LOOK
    rec.mark_visible(1.2)
    assert rec.state == STATE_FOLLOWING
    # 再度ロストしても前回のポーズ状態を引きずらない.
    rec.record(1.2, 1.0, 0.0)
    rec.record(1.7, 2.0, 0.0)
    d = rec.step_lost(2.2, los_clear=True)
    assert d.mode == MODE_STOP
    assert d.state == STATE_LOOK


def test_look_pause_reset_clears_state():
    """reset() はポーズ中の状態も含めて FOLLOWING へ戻す."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0, los_clear=True)
    assert rec.state == STATE_LOOK
    rec.reset()
    assert rec.state == STATE_FOLLOWING


def test_peek_recovery_goal_matches_step_lost_without_side_effect():
    """peek_recovery_goal() は step_lost() と同じゴールを返し、状態を変えない."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, look_pause_sec=3.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    peeked = rec.peek_recovery_goal()
    assert rec.state == STATE_FOLLOWING  # 状態は変化しない
    rec.step_lost(1.0, los_clear=True)
    # ポーズ経過後に Tier1 へ入るゴールと peek の結果が一致する.
    d2 = rec.step_lost(4.0, los_clear=True)
    assert d2.goal == peeked


def test_peek_recovery_goal_none_without_breadcrumb():
    """breadcrumb が無ければ peek_recovery_goal() も None を返す."""
    rec = FollowRecoveryLogic(enabled=True, tier2_enabled=False)
    assert rec.peek_recovery_goal() is None


# ── tier1 candidate fallback（実測点まで粘って再挑戦） ─────────────────────

def test_tier1_fail_advances_to_newest_breadcrumb():
    """予測ゴールが ABORT したら、直前の実測点（最新 breadcrumb）へ後退する."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)  # 最新 breadcrumb = (1, 0)
    first = rec.step_lost(1.0)
    gx, gy, _ = first.goal
    assert math.isclose(gx, 2.0, abs_tol=1e-6)  # 予測ゴール

    rec.tier1_outcome(2.0, reached=False)
    gx, gy, _ = rec.recovery_goal
    assert math.isclose(gx, 1.0, abs_tol=1e-6)  # 最新実測点へ後退
    assert math.isclose(gy, 0.0, abs_tol=1e-6)


def test_tier1_reach_resets_pointer_to_predicted():
    """実測点に到達したら候補列を刈り込み、予測ゴールへポインタを戻して再挑戦する."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)               # 予測ゴール (2,0) を試す
    rec.tier1_outcome(2.0, reached=False)  # 予測失敗 → 実測点 (1,0) へ後退
    rec.tier1_outcome(3.0, reached=True)   # 実測点に到達

    gx, gy, _ = rec.recovery_goal
    assert math.isclose(gx, 2.0, abs_tol=1e-6)  # 予測ゴールへ復帰し再挑戦


def test_tier1_final_goal_stays_constant_while_pointer_retreats():
    """N24-92: `tier1_final_goal()` は候補列の先頭（予測ゴール）を返し続け、

    `recovery_goal`（現在ポインタ）が Nav2 失敗で手前の実測点へ後退しても
    変わらない。表示側が「最終目標」と「いま向かっている経由点」を
    別マーカーで描き分けるための土台."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0)
    assert rec.tier1_final_goal() is None, 'Tier1突入前はNoneのはず'
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)  # 予測ゴール (2,0)
    fx, fy, _ = rec.tier1_final_goal()
    assert math.isclose(fx, 2.0, abs_tol=1e-6)

    rec.tier1_outcome(2.0, reached=False)  # 現在ポインタは (1,0) へ後退
    gx, gy, _ = rec.recovery_goal
    assert math.isclose(gx, 1.0, abs_tol=1e-6)
    # 後退しても最終目標は (2,0) のまま変わらない
    fx, fy, _ = rec.tier1_final_goal()
    assert math.isclose(fx, 2.0, abs_tol=1e-6)

    rec.mark_visible(3.0)
    assert rec.tier1_final_goal() is None, '再検出後はNoneに戻るはず'


def test_tier1_reached_point_never_retreats_further():
    """振動防止: 到達済み実測点より古い候補には二度と戻らない（単調前進）."""
    rec = _mechanics_logic(enabled=True, extrapolate_dist=1.0)
    rec.record(0.0, 0.0, 0.0)   # 最古 breadcrumb (0,0)
    rec.record(0.5, 1.0, 0.0)   # 最新 breadcrumb (1,0)
    rec.step_lost(1.0)                     # 予測ゴール (2,0)
    rec.tier1_outcome(2.0, reached=False)  # → (1,0)
    rec.tier1_outcome(3.0, reached=True)   # 到達 → 候補列 [(2,0), (1,0)] に刈り込み
    # 以降どれだけ失敗を繰り返しても (0,0) には二度と戻らない
    rec.tier1_outcome(4.0, reached=False)  # 予測(2,0)失敗 → (1,0)
    gx, gy, _ = rec.recovery_goal
    assert math.isclose(gx, 1.0, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)


def test_tier1_predicted_goal_reached_enters_tier2():
    """N19-10: 予測ゴールに到達したら Tier1 は尽きたとみなし Tier2 へ遷移する.

    旧実装は到達した予測ゴールを `_recovery_goal` に再設定していたため、
    呼び出し側が同一座標を再送 → Nav2 が即 SUCCEEDED → また再設定、という
    ビジーループになっていた。
    """
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    first = rec.step_lost(1.0)
    assert first.state == STATE_TIER1
    assert math.isclose(first.goal[0], 2.0, abs_tol=1e-6)   # 予測ゴール

    rec.tier1_outcome(2.0, reached=True)                    # 予測ゴールに到達
    assert rec.state == STATE_TIER2
    d = rec.step_lost(3.0)
    assert d.mode == MODE_SEARCH
    assert d.state == STATE_TIER2


def test_tier1_extend_continues_beyond_predicted_goal():
    """N24-88: 延長予算がある間は予測ゴール到達で Tier2 へ落ちず先へ延ばす."""
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0,
        tier1_extend_max=2)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    first = rec.step_lost(1.0)
    assert math.isclose(first.goal[0], 2.0, abs_tol=1e-6)

    rec.tier1_outcome(2.0, reached=True)
    assert rec.state == STATE_TIER1
    d = rec.step_lost(2.1)
    assert math.isclose(d.goal[0], 3.0, abs_tol=1e-6)   # +1.0m 延長

    rec.tier1_outcome(3.0, reached=True)
    assert rec.state == STATE_TIER1
    d = rec.step_lost(3.1)
    assert math.isclose(d.goal[0], 4.0, abs_tol=1e-6)   # さらに +1.0m


def test_tier1_extend_budget_is_finite():
    """N24-88: 延長予算を使い切ったら従来どおり Tier2 へ落ちる（無限延長しない）."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0,
        tier1_extend_max=2)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)

    rec.tier1_outcome(2.0, reached=True)   # 延長1
    rec.step_lost(2.1)
    rec.tier1_outcome(3.0, reached=True)   # 延長2
    rec.step_lost(3.1)
    rec.tier1_outcome(4.0, reached=True)   # 予算切れ
    assert rec.state == STATE_TIER2


def test_tier1_extend_disabled_by_default():
    """N24-88: 既定（0）では従来どおり予測ゴール到達で即 Tier2 へ落ちる."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.tier1_outcome(2.0, reached=True)
    assert rec.state == STATE_TIER2


def test_tier1_extend_resets_when_target_seen_again():
    """N24-88: 再捕捉したら延長予算は満タンに戻る（次のロストで使えること）."""
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0,
        tier1_extend_max=1)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.tier1_outcome(2.0, reached=True)   # 予算を1回使う
    assert rec.state == STATE_TIER1

    rec.mark_visible(3.0)                  # 再捕捉
    rec.record(3.0, 2.0, 0.0)
    rec.record(3.5, 3.0, 0.0)
    rec.step_lost(4.0)
    rec.tier1_outcome(5.0, reached=True)   # 予算が戻っていれば延長できる
    assert rec.state == STATE_TIER1


def test_tier1_predicted_goal_reached_keeps_search_anchor():
    """予測ゴール到達で Tier2 へ入るとき、その予測ゴールが探索アンカーになる."""
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.tier1_outcome(2.0, reached=True)

    anchor = rec.search_anchor()
    assert anchor is not None
    assert math.isclose(anchor[0], 2.0, abs_tol=1e-6)
    assert math.isclose(anchor[1], 0.0, abs_tol=1e-6)


def test_tier1_predicted_goal_reached_gives_up_without_tier2():
    """Tier2 無効なら予測ゴール到達で GIVEUP（タイムアウト空回りを待たない）."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=False)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.tier1_outcome(2.0, reached=True)
    assert rec.state == STATE_GIVEUP


def test_tier1_never_reproposes_the_goal_just_finished():
    """単調性: Nav2 結果を反映しても直前に処理したゴールは再提案されない.

    到達・失敗のどちらを何回繰り返しても、`tier1_outcome()` 直後の
    `recovery_goal` が直前のゴールと同一座標になることはない（同一なら
    呼び出し側の再送 → 即同一結果、のビジーループになる）。
    """
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.record(1.0, 2.0, 0.0)
    d = rec.step_lost(1.5)
    prev = d.goal

    now = 2.0
    for reached in (False, True, False, False, True, False):
        rec.tier1_outcome(now, reached=reached)
        now += 1.0
        if rec.state != STATE_TIER1:
            break
        cur = rec.recovery_goal
        assert cur is not None
        assert math.hypot(cur[0] - prev[0], cur[1] - prev[1]) > 1e-6, \
            f'同一ゴールを再提案した: {cur}'
        prev = cur


def test_tier1_candidates_dedupe_stationary_target():
    """N19-10: 対象がほぼ静止したままロストしたら予測ゴールと最新実測点が重複する.

    `_compute_recovery_goal()` は変位が取れないと最新 breadcrumb そのものを返すため、
    重複を落とさないと「Nav2 が失敗したのと同じ座標へ後退する」候補が生まれる。
    """
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, min_breadcrumb_dist=0.15,
        tier1_timeout_sec=60.0, tier2_enabled=True,
        search_giveup_timeout_sec=30.0)
    # 対象がその場に留まったので breadcrumb は1点だけ。進行方向が取れず
    # 予測ゴール = 最新 breadcrumb そのものになる。
    rec.record(0.0, 5.0, 5.0)
    rec.record(0.5, 5.01, 5.0)    # min_breadcrumb_dist 未満なので記録されない
    assert rec.breadcrumb_count() == 1
    first = rec.step_lost(1.0)
    assert math.isclose(first.goal[0], 5.0, abs_tol=1e-6)
    assert math.isclose(first.goal[1], 5.0, abs_tol=1e-6)

    # 重複が落ちているので、1回失敗しただけで候補を使い切り Tier2 へ入る。
    rec.tier1_outcome(2.0, reached=False)
    assert rec.state == STATE_TIER2


def test_breadcrumb_points_returns_oldest_to_newest():
    """breadcrumb_points() は RViz可視化用に (x, y) を古→新の順で返す."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, min_breadcrumb_dist=0.15,
        tier1_timeout_sec=60.0)
    assert rec.breadcrumb_points() == []
    rec.record(0.0, 1.0, 2.0)
    rec.record(0.5, 1.5, 2.0)
    assert rec.breadcrumb_points() == [(1.0, 2.0), (1.5, 2.0)]


def test_tier1_candidates_keep_distinct_breadcrumbs():
    """重複除去は min_breadcrumb_dist 以上離れた実測点を落とさない."""
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, min_breadcrumb_dist=0.15,
        tier1_timeout_sec=60.0, tier2_enabled=True,
        search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)                      # [(2,0), (1,0), (0,0)]
    rec.tier1_outcome(2.0, reached=False)
    assert math.isclose(rec.recovery_goal[0], 1.0, abs_tol=1e-6)
    rec.tier1_outcome(3.0, reached=False)
    assert math.isclose(rec.recovery_goal[0], 0.0, abs_tol=1e-6)
    assert rec.state == STATE_TIER1


def test_tier1_candidates_exhausted_enters_tier2():
    """全候補が ABORT し尽くしたら（タイムアウト前でも）即 Tier2 へ遷移する."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)                      # candidates = [predicted, (1,0), (0,0)]
    rec.tier1_outcome(2.0, reached=False)   # → (1,0)
    rec.tier1_outcome(3.0, reached=False)   # → (0,0)
    rec.tier1_outcome(4.0, reached=False)   # 尽きた → Tier2
    assert rec.state == STATE_TIER2
    d = rec.step_lost(5.0)
    assert d.mode == MODE_SEARCH
    assert d.state == STATE_TIER2


def test_tier1_candidates_exhausted_gives_up_without_tier2():
    """Tier2 無効時に全候補を使い切ったら GIVEUP へ遷移する."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=False)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.tier1_outcome(2.0, reached=False)
    rec.tier1_outcome(3.0, reached=False)
    rec.tier1_outcome(4.0, reached=False)
    assert rec.state == STATE_GIVEUP


def test_tier1_candidate_trail_survives_breadcrumb_pruning():
    """Tier1 突入時に breadcrumb をスナップショットするため、その後 prune で
    self._crumbs から実測点が消えても Tier1 候補列は影響を受けない.

    T-47 でバッファはロスト中に凍結する（現在時刻では prune されない）ため、
    prune は「新しい breadcrumb が入って古い点が押し出される」形で起こす。
    候補列がスナップショットである以上、結果は変わってはいけない。
    """
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, buffer_sec=1.0, tier1_timeout_sec=60.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)  # Tier1 突入 → 候補列をスナップショット

    # 新しい breadcrumb を入れて、スナップショット済みの実測点を押し出す。
    rec.record(10.0, 9.0, 9.0)
    assert (0.0, 0.0, 0.0) not in rec._crumbs  # 生の breadcrumb は押し出された
    assert (0.5, 1.0, 0.0) not in rec._crumbs

    # それでも Tier1 候補列（実測点）はまだ使える
    rec.tier1_outcome(10.5, reached=False)
    gx, gy, _ = rec.recovery_goal
    assert math.isclose(gx, 1.0, abs_tol=1e-6)  # スナップショットされた実測点


# ── tier1 timeout → giveup ────────────────────────────────────────────────

def test_tier1_timeout_gives_up_without_tier2():
    """Tier2 無効時は Tier1 タイムアウトで GIVEUP に遷移する."""
    rec = FollowRecoveryLogic(enabled=True, tier1_timeout_sec=5.0, tier2_enabled=False)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    d = rec.step_lost(6.5)  # 1.0 から 5.5s 経過 > 5.0
    assert d.mode == MODE_GIVEUP
    assert d.state == STATE_GIVEUP


# ── tier2 search ──────────────────────────────────────────────────────────

def test_tier1_timeout_enters_tier2_when_enabled():
    """Tier2 有効時は Tier1 タイムアウトで TIER2（探索）へ遷移する."""
    rec = FollowRecoveryLogic(
        enabled=True, tier1_timeout_sec=5.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)          # Tier1 開始
    d = rec.step_lost(6.5)      # Tier1 タイムアウト → Tier2
    assert d.mode == MODE_SEARCH
    assert d.state == STATE_TIER2
    # 探索継続
    d2 = rec.step_lost(10.0)
    assert d2.mode == MODE_SEARCH
    assert d2.state == STATE_TIER2


def test_tier2_search_timeout_gives_up():
    """Tier2 探索が search_giveup_timeout 経過で GIVEUP に遷移する."""
    rec = FollowRecoveryLogic(
        enabled=True, tier1_timeout_sec=2.0,
        tier2_enabled=True, search_giveup_timeout_sec=10.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)          # Tier1
    rec.step_lost(3.5)          # Tier2 開始（t=3.5）
    d = rec.step_lost(14.0)     # 3.5 から 10.5s 経過 > 10.0
    assert d.mode == MODE_GIVEUP
    assert d.state == STATE_GIVEUP


# ── tier2 探索アンカー (search_anchor) ──────────────────────────────────────

def test_search_anchor_set_on_tier1_timeout_entry():
    """Tier1 タイムアウトで Tier2 に入ると、予測ゴールが search_anchor になる."""
    rec = _mechanics_logic(
        enabled=True, tier1_timeout_sec=5.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)   # +x 方向へ移動、予測ゴール (2,0)
    assert rec.search_anchor() is None  # Tier1 中はまだ未設定
    rec.step_lost(1.0)
    rec.step_lost(6.5)          # Tier1 タイムアウト → Tier2
    ax, ay = rec.search_anchor()
    assert math.isclose(ax, 2.0, abs_tol=1e-6)
    assert math.isclose(ay, 0.0, abs_tol=1e-6)


def test_search_anchor_stays_at_predicted_goal_despite_retreat():
    """Tier1 が実測点まで後退を繰り返しても search_anchor が元の予測ゴールのまま変わらないこと.

    人が向かった先の最先端を指したままとなり、後退した手前の点にはならない。
    """
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)                      # candidates = [predicted(2,0), (1,0), (0,0)]
    rec.tier1_outcome(2.0, reached=False)   # → (1,0) へ後退
    rec.tier1_outcome(3.0, reached=False)   # → (0,0) へ後退
    rec.tier1_outcome(4.0, reached=False)   # 尽きた → Tier2
    assert rec.state == STATE_TIER2
    ax, ay = rec.search_anchor()
    assert math.isclose(ax, 2.0, abs_tol=1e-6), \
        'search_anchor が後退先の手前の点になってしまっている'
    assert math.isclose(ay, 0.0, abs_tol=1e-6)


def test_search_anchor_none_for_initial_search_without_tier1():
    """Breadcrumb なしで直接 Tier2 に入る（起動時探索）場合は search_anchor が None."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.step_lost(1.0)
    assert rec.state == STATE_TIER2
    assert rec.search_anchor() is None


def test_pick_search_goal_empty_returns_none():
    """候補が無ければ None を返す."""
    assert pick_search_goal([], 0.0, 0.0) is None


def test_pick_search_goal_filters_too_near():
    """Min_dist 未満の候補のみなら None を返す."""
    frontiers = [(0.2, 0.0, 1.0)]
    assert pick_search_goal(frontiers, 0.0, 0.0, min_dist=0.6) is None


def test_pick_search_goal_prefers_heading_alignment():
    """進行方向に整合するフロンティアを優先する."""
    # +x 方向の遠い候補 vs -x 方向の近い候補。heading=+x なら +x 側を選ぶ。
    frontiers = [(3.0, 0.0, 1.0), (-1.5, 0.0, 1.0)]
    goal = pick_search_goal(
        frontiers, 0.0, 0.0, heading=(1.0, 0.0),
        min_dist=0.6, heading_weight=3.0)
    assert goal == (3.0, 0.0)


def test_pick_search_goal_no_heading_prefers_near_wide():
    """Heading 無しなら近く幅広のフロンティアを優先する."""
    frontiers = [(2.0, 0.0, 0.5), (2.2, 0.0, 3.0)]
    goal = pick_search_goal(frontiers, 0.0, 0.0, heading=None)
    assert goal == (2.2, 0.0)


def test_last_heading_available_in_recovery():
    """ロスト時に進行方向（単位ベクトル）が推定される."""
    rec = _mechanics_logic(enabled=True, tier2_enabled=True)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 2.0, 0.0)   # +x 方向
    rec.step_lost(1.0)
    heading = rec.last_heading()
    assert heading is not None
    assert math.isclose(heading[0], 1.0, abs_tol=1e-6)
    assert math.isclose(heading[1], 0.0, abs_tol=1e-6)


# ── tier2 search anchor（人が向かった先の引き継ぎ） ────────────────────────

def test_search_anchor_set_on_tier1_timeout_enters_tier2():
    """Tier1 タイムアウトで Tier2 へ入ると、予測ゴール（最先端）がアンカーになる."""
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=5.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)   # +x 方向、予測ゴール (2,0)
    rec.step_lost(1.0)
    assert rec.search_anchor() is None  # まだ Tier1
    rec.step_lost(6.5)                  # Tier1 タイムアウト → Tier2
    assert rec.state == STATE_TIER2
    ax, ay = rec.search_anchor()
    assert math.isclose(ax, 2.0, abs_tol=1e-6)
    assert math.isclose(ay, 0.0, abs_tol=1e-6)


def test_search_anchor_set_on_candidates_exhausted():
    """Tier1 候補が尽きて Tier2 へ入っても、アンカーは予測ゴール（最先端）のまま
    （後退した実測点ではない）."""
    rec = _mechanics_logic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=60.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)                      # candidates = [(2,0)予測, (1,0), (0,0)]
    rec.tier1_outcome(2.0, reached=False)   # → (1,0)
    rec.tier1_outcome(3.0, reached=False)   # → (0,0)
    rec.tier1_outcome(4.0, reached=False)   # 尽きた → Tier2
    assert rec.state == STATE_TIER2
    ax, ay = rec.search_anchor()
    assert math.isclose(ax, 2.0, abs_tol=1e-6)  # 予測ゴール（最先端）を維持
    assert math.isclose(ay, 0.0, abs_tol=1e-6)


def test_search_anchor_none_without_tier1():
    """Breadcrumb 無しで即 Tier2（起動時探索）に入った場合、アンカーは None."""
    rec = FollowRecoveryLogic(
        enabled=True, tier2_enabled=True, search_giveup_timeout_sec=30.0)
    d = rec.step_lost(1.0)
    assert d.state == STATE_TIER2
    assert rec.search_anchor() is None


def test_search_anchor_cleared_on_mark_visible():
    """再検出（mark_visible）でアンカーがクリアされる."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=5.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.step_lost(6.5)  # Tier2 に入りアンカー設定
    assert rec.search_anchor() is not None
    rec.mark_visible(7.0)
    assert rec.search_anchor() is None


def test_search_anchor_cleared_on_reset():
    """reset() でアンカーがクリアされる."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, tier1_timeout_sec=5.0,
        tier2_enabled=True, search_giveup_timeout_sec=30.0)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    rec.step_lost(6.5)
    assert rec.search_anchor() is not None
    rec.reset()
    assert rec.search_anchor() is None


# ── recovery on re-detect ─────────────────────────────────────────────────

def test_mark_visible_resets_to_following():
    """再検出（mark_visible）で FOLLOWING に復帰し再度リカバリーできる."""
    rec = FollowRecoveryLogic(enabled=True)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.step_lost(1.0)
    assert rec.state == STATE_TIER1
    rec.mark_visible(2.0)
    assert rec.state == STATE_FOLLOWING
    # 再ロストで再び Tier1 へ入れる
    rec.record(2.0, 2.0, 0.0)
    d = rec.step_lost(3.0)
    assert d.mode == MODE_RECOVER_GOTO
    assert d.state == STATE_TIER1


# ── breadcrumb pruning / dedup ────────────────────────────────────────────

def test_record_skips_near_duplicate():
    """Min_breadcrumb_dist 未満の移動は breadcrumb に追加しない."""
    rec = FollowRecoveryLogic(enabled=True, min_breadcrumb_dist=0.5)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.1, 0.1, 0.0)  # 0.1m のみ → 無視
    # breadcrumb が1点だけなら最終点をそのまま返す
    d = rec.step_lost(1.0)
    gx, gy, _ = d.goal
    assert math.isclose(gx, 0.0, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)


def test_old_breadcrumbs_pruned():
    """最新 breadcrumb から buffer_sec より古い breadcrumb は破棄される."""
    rec = FollowRecoveryLogic(enabled=True, buffer_sec=2.0, extrapolate_dist=1.0)
    rec.record(0.0, -9.0, 9.0)  # 古い（破棄対象。残ると方向が壊れる位置に置く）
    rec.record(4.5, 4.0, 0.0)   # 最新(6.0)から2.0秒以内に入る4点が残る
    rec.record(5.0, 5.0, 0.0)
    rec.record(5.5, 6.0, 0.0)
    rec.record(6.0, 7.0, 0.0)
    assert rec.breadcrumb_count() == 4
    d = rec.step_lost(6.0)
    gx, gy, yaw = d.goal
    # 残る breadcrumb は +x 方向へ直進、最新(7,0)から延長 1.0 → (8,0)
    assert math.isclose(gx, 8.0, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)


# ── T-47: 進行方向の一貫性（mean resultant length）─────────────────────

def test_trajectory_direction_straight_line_is_fully_consistent():
    """まっすぐ歩いた軌跡は R=1.0 で、方向は進行方向と一致する."""
    result = trail_heading([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)])
    assert result is not None
    ux, uy, consistency, segments = result
    assert math.isclose(ux, 1.0, abs_tol=1e-9)
    assert math.isclose(uy, 0.0, abs_tol=1e-9)
    assert math.isclose(consistency, 1.0, abs_tol=1e-9)
    assert segments == 3


def test_trajectory_direction_uturn_has_zero_consistency():
    """往復（Uターン）は正味変位が残っても R が 0 近くまで落ちる.

    **距離しきい値では防げないケース**。往路3m・復路3mで正味変位は 0 だが、
    復路が1点短いだけで正味変位は残り、距離だけ見ると「十分動いた」に見える。
    """
    # 往路 +x に3m、復路 -x に2m（正味 +1m、経路長 5m）
    pts = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (2.0, 0.0), (1.0, 0.0)]
    result = trail_heading(pts)
    assert result is not None
    _, _, consistency, _ = result
    assert consistency < 0.3, f'往復なのに一貫性が高い: {consistency}'


def test_uturn_does_not_extrapolate_goal():
    """往復した軌跡では外挿せず最終目撃点をゴールにする（T-47 の中核）.

    2026-09-18 実機の「予測が人の進行方向と真逆」の再現。旧実装（最古→最新の
    割線）だと最古(0,0)→最新(1,0)で +x 方向と判定し、実際には -x へ戻って
    いる人を追って +x へ 1.0m 外挿していた。
    """
    rec = FollowRecoveryLogic(
        enabled=True, buffer_sec=100.0, extrapolate_dist=1.0,
        min_breadcrumb_dist=0.15)
    for t, x in enumerate([0.0, 1.0, 2.0, 3.0, 2.0, 1.0]):
        rec.record(float(t), x, 0.0)
    d = rec.step_lost(10.0)
    gx, gy, _ = d.goal
    # 最終目撃点 (1,0) そのもの。外挿していたら (2,0) になる。
    assert math.isclose(gx, 1.0, abs_tol=1e-6), f'往復軌跡で外挿した: {gx}'
    assert math.isclose(gy, 0.0, abs_tol=1e-6)
    assert rec.last_heading() is None, '信用できない方向を探索バイアスへ流した'


def test_heading_diagnostic_reports_low_consistency_on_uturn():
    """N24-91: 往復で外挿しなかったとき、診断値に低いRと不合格が残ること."""
    rec = FollowRecoveryLogic(
        enabled=True, buffer_sec=100.0, extrapolate_dist=1.0,
        min_breadcrumb_dist=0.15, heading_min_consistency=0.6,
        heading_min_segments=3)
    assert rec.last_heading_diagnostic() is None, '評価前はNoneのはず'
    for t, x in enumerate([0.0, 1.0, 2.0, 3.0, 2.0, 1.0]):
        rec.record(float(t), x, 0.0)
    rec.step_lost(10.0)
    diag = rec.last_heading_diagnostic()
    assert diag is not None
    consistency, segments, passed = diag
    assert consistency < 0.6
    assert segments >= 3
    assert passed is False


def test_heading_diagnostic_reports_high_consistency_on_straight_walk():
    """N24-91: 直進で外挿したとき、診断値に高いRと合格が残ること."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, min_breadcrumb_dist=0.15,
        heading_min_consistency=0.6, heading_min_segments=3)
    for t, y in enumerate([0.0, 1.0, 2.0, 3.0]):
        rec.record(float(t), 0.0, y)
    rec.step_lost(5.0)
    diag = rec.last_heading_diagnostic()
    assert diag is not None
    consistency, segments, passed = diag
    assert consistency == pytest.approx(1.0)
    assert segments == 3
    assert passed is True


def test_single_segment_is_not_trusted():
    """breadcrumb 2点（=1セグメント）は R が自明に 1.0 なので信用しない."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, min_breadcrumb_dist=0.15)
    rec.record(0.0, 0.0, 0.0)
    rec.record(1.0, 1.0, 0.0)
    d = rec.step_lost(2.0)
    gx, _, _ = d.goal
    assert math.isclose(gx, 1.0, abs_tol=1e-6), f'1セグメントで外挿した: {gx}'


def test_straight_walk_still_extrapolates():
    """まっすぐ歩いていれば従来どおり進行方向へ外挿する（退行防止）."""
    rec = FollowRecoveryLogic(
        enabled=True, extrapolate_dist=1.0, min_breadcrumb_dist=0.15)
    for t, y in enumerate([0.0, 1.0, 2.0, 3.0]):
        rec.record(float(t), 0.0, y)
    d = rec.step_lost(5.0)
    gx, gy, _ = d.goal
    assert math.isclose(gx, 0.0, abs_tol=1e-6)
    assert math.isclose(gy, 4.0, abs_tol=1e-6)


def test_buffer_freezes_while_lost():
    """ロスト中は breadcrumb が現在時刻で prune されない（T-47）.

    旧実装は現在時刻基準で切っていたため、ロスト確定＋見渡しポーズで
    Tier1 へ入る頃には軌跡がほぼ残っていなかった。
    """
    rec = FollowRecoveryLogic(
        enabled=True, buffer_sec=5.0, extrapolate_dist=1.0,
        min_breadcrumb_dist=0.15)
    for t, y in enumerate([0.0, 1.0, 2.0, 3.0]):
        rec.record(float(t), 0.0, y)
    assert rec.breadcrumb_count() == 4
    # 最終目撃から 4.5 秒後に Tier1 へ入る（lost_timeout + look_pause 相当）。
    d = rec.step_lost(7.5)
    assert rec.breadcrumb_count() == 4, 'ロスト中に軌跡が捨てられた'
    gx, gy, _ = d.goal
    assert math.isclose(gy, 4.0, abs_tol=1e-6), f'方向が壊れた: ({gx},{gy})'


# ── T-48: 予測ゴールの到達可能性クランプ ──────────────────────────────

def test_clamp_keeps_goal_when_free():
    """自由空間のゴールはそのまま返す（clamped=False）."""
    goal, clamped = retreat_goal_to_free(
        (2.0, 0.0, 0.0), (0.0, 0.0), lambda x, y: True)
    assert clamped is False
    assert math.isclose(goal[0], 2.0, abs_tol=1e-9)


def test_clamp_retreats_along_segment_to_free_space():
    """占有セル上のゴールは最終目撃点へ向かって線分上を後退する."""
    # x > 1.0 は占有。予測ゴール (2,0)、最終目撃点 (0,0)。
    goal, clamped = retreat_goal_to_free(
        (2.0, 0.0, 0.5), (0.0, 0.0), lambda x, y: x <= 1.0, step=0.1)
    assert clamped is True
    assert goal[0] <= 1.0 + 1e-9, f'占有側に留まった: {goal}'
    assert goal[0] > 0.0, f'最終目撃点まで下がりすぎ: {goal}'
    # 後退しても「人が向かった方向」の線分から外れない。
    assert math.isclose(goal[1], 0.0, abs_tol=1e-9)
    assert math.isclose(goal[2], 0.5, abs_tol=1e-9), 'yaw を書き換えた'


def test_clamp_falls_back_to_last_seen_when_nothing_free():
    """線分上に自由空間が無ければ最終目撃点へ倒す."""
    goal, clamped = retreat_goal_to_free(
        (2.0, 0.0, 0.0), (0.0, 0.0), lambda x, y: False)
    assert clamped is True
    assert math.isclose(goal[0], 0.0, abs_tol=1e-9)
    assert math.isclose(goal[1], 0.0, abs_tol=1e-9)


# ── T-27: トレイル追従（軌跡なぞり） ─────────────────────────────────────

def test_trail_follow_none_when_too_few_crumbs():
    """breadcrumb が2点未満なら None（呼び出し側は直接追従へフォールバック）."""
    rec = FollowRecoveryLogic(enabled=True)
    assert rec.trail_follow_goal(0.5) is None
    rec.record(0.0, 0.0, 0.0)
    assert rec.trail_follow_goal(0.5) is None


def test_trail_follow_none_when_trail_shorter_than_standoff():
    """軌跡の総長が standoff に満たなければ None を返す."""
    rec = FollowRecoveryLogic(enabled=True, min_breadcrumb_dist=0.1)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 0.3, 0.0)  # 総長 0.3m
    assert rec.trail_follow_goal(0.5) is None


def test_trail_follow_none_for_nonpositive_standoff():
    """standoff <= 0 は None."""
    rec = FollowRecoveryLogic(enabled=True)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    assert rec.trail_follow_goal(0.0) is None


def test_trail_follow_point_standoff_behind_target_straight_line():
    """直線軌跡上で、最新点から standoff 手前の点を進行方向 yaw 付きで返す."""
    rec = FollowRecoveryLogic(enabled=True, min_breadcrumb_dist=0.1)
    # +x 方向へ 0,1,2,3 と歩いた軌跡（最新=(3,0)）
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.record(1.0, 2.0, 0.0)
    rec.record(1.5, 3.0, 0.0)
    goal = rec.trail_follow_goal(0.8)
    assert goal is not None
    gx, gy, yaw = goal
    # 最新(3,0)からパス距離0.8手前 → (2.2, 0)
    assert math.isclose(gx, 2.2, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)
    # 進行方向は +x（対象が向かう向き）
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)


def test_trail_follow_interpolates_across_segment_and_turn():
    """曲がった軌跡でもセグメントをまたいでパス距離で線形補間する."""
    rec = FollowRecoveryLogic(enabled=True, min_breadcrumb_dist=0.1)
    # (0,0)->(1,0)->(1,1)  総長 2.0、最新=(1,1)
    rec.record(0.0, 0.0, 0.0)
    rec.record(0.5, 1.0, 0.0)
    rec.record(1.0, 1.0, 1.0)
    # standoff=1.5 → 最新から 1.0 は (1,0)、さらに 0.5 手前は (0.5, 0)
    gx, gy, _yaw = rec.trail_follow_goal(1.5)
    assert math.isclose(gx, 0.5, abs_tol=1e-6)
    assert math.isclose(gy, 0.0, abs_tol=1e-6)


# ── perception_heartbeat_stale (P8-13) ──────────────────────────────────────

def test_perception_heartbeat_none_is_not_stale():
    """起動直後（1度もメッセージを受けていない）は途絶扱いにしない."""
    assert perception_heartbeat_stale(10.0, None, 2.0) is False


def test_perception_heartbeat_within_timeout_is_not_stale():
    """タイムアウト以内のメッセージ到着は途絶扱いにしない."""
    assert perception_heartbeat_stale(10.0, 9.0, 2.0) is False


def test_perception_heartbeat_at_exact_timeout_is_not_stale():
    """ちょうどタイムアウト秒数の経過は境界として途絶扱いにしない（>のみ途絶）."""
    assert perception_heartbeat_stale(10.0, 8.0, 2.0) is False


def test_perception_heartbeat_exceeds_timeout_is_stale():
    """タイムアウトを超えて途絶していれば True を返す."""
    assert perception_heartbeat_stale(10.0, 7.9, 2.0) is True


def test_perception_never_received_default_is_not_stale():
    """T-74g: 起動時刻を渡さない（従来呼び出し）なら一度も受信なしでも途絶扱いにしない."""
    assert perception_heartbeat_stale(1000.0, None, 2.0) is False


def test_perception_never_received_within_grace_is_not_stale():
    """T-74g: 起動から猶予以内なら、まだ一度も来ていなくても途絶扱いにしない."""
    assert perception_heartbeat_stale(
        50.0, None, 2.0, start_time_s=0.0, first_message_timeout_sec=60.0) is False


def test_perception_never_received_beyond_grace_is_stale():
    """T-74g: 猶予を超えて一度も来なければ途絶（知覚コンテナが起動中に死んだ場合）."""
    assert perception_heartbeat_stale(
        60.1, None, 2.0, start_time_s=0.0, first_message_timeout_sec=60.0) is True


def test_perception_first_message_timeout_zero_disables():
    """T-74g: first_message_timeout_sec が 0.0 なら無効（ロールバック）."""
    assert perception_heartbeat_stale(
        1000.0, None, 2.0, start_time_s=0.0, first_message_timeout_sec=0.0) is False


def test_perception_received_ignores_first_message_timeout():
    """T-74g: 一度でも受信していれば従来の timeout_sec だけで判定する."""
    assert perception_heartbeat_stale(
        100.0, 99.0, 2.0, start_time_s=0.0, first_message_timeout_sec=60.0) is False


# ── should_patrol_gate_push（狭所ゲート押し込み, 2026-07-21）──────────────

def test_patrol_gate_push_on_failure_within_limit():
    """PatrolExplorer・existing・失敗・回数未満なら押し込みを試みる."""
    assert should_patrol_gate_push(
        is_patrol=True, map_mode='existing', nav_ok=False,
        push_count=0, push_max=3) is True


def test_patrol_gate_push_skipped_when_nav_ok():
    """Nav2 が成功していれば押し込み不要."""
    assert should_patrol_gate_push(
        is_patrol=True, map_mode='existing', nav_ok=True,
        push_count=0, push_max=3) is False


def test_patrol_gate_push_skipped_when_not_patrol():
    """PatrolExplorer 以外（GVD/RoomPatrol等）では発火しない（GVD は自前でゲート通過を持つ）."""
    assert should_patrol_gate_push(
        is_patrol=False, map_mode='existing', nav_ok=False,
        push_count=0, push_max=3) is False


def test_patrol_gate_push_skipped_when_map_mode_slam():
    """map_mode='slam' では GVD が別途 GATE_TRAVERSAL を持つため対象外."""
    assert should_patrol_gate_push(
        is_patrol=True, map_mode='slam', nav_ok=False,
        push_count=0, push_max=3) is False


def test_patrol_gate_push_stops_at_max():
    """押し込み回数が上限に達したら諦めて通常の record_outcome へ流す."""
    assert should_patrol_gate_push(
        is_patrol=True, map_mode='existing', nav_ok=False,
        push_count=3, push_max=3) is False


def test_patrol_gate_push_allows_last_attempt_before_max():
    """push_count が push_max 未満の最後の1回はまだ許可する（境界値）."""
    assert should_patrol_gate_push(
        is_patrol=True, map_mode='existing', nav_ok=False,
        push_count=2, push_max=3) is True


# ── tier2_goal_already_reached（近すぎるTier2ゴールの即到達扱い, N19-12）──

def test_tier2_goal_already_reached_within_threshold():
    """閾値未満の距離なら到達済み扱い(True)."""
    assert tier2_goal_already_reached(
        robot_x=0.48, robot_y=-0.20, goal_x=0.13, goal_y=-0.17,
        min_dist_m=0.4) is True


def test_tier2_goal_already_reached_matches_2026_08_07_incident():
    """N19-12実機再現ログの座標(2回目セッション)で実際に発火することを確認."""
    assert tier2_goal_already_reached(
        robot_x=-0.09, robot_y=0.01, goal_x=-0.07, goal_y=0.23,
        min_dist_m=0.4) is True


def test_tier2_goal_already_reached_outside_threshold_is_false():
    """閾値以上離れていれば通常どおり Nav2 へ送るべき(False)."""
    assert tier2_goal_already_reached(
        robot_x=0.0, robot_y=0.0, goal_x=1.0, goal_y=0.0,
        min_dist_m=0.4) is False


def test_tier2_goal_already_reached_boundary_is_false():
    """距離がちょうど閾値なら境界(未満のみ True)なので False."""
    assert tier2_goal_already_reached(
        robot_x=0.0, robot_y=0.0, goal_x=0.4, goal_y=0.0,
        min_dist_m=0.4) is False


# ── recovery_visible_reset_reason（再検出grace、track_id継続性チェック, T-33）──

def test_recovery_visible_reset_none_when_count_zero():
    """カウントが0（初回）ならリセット判定自体を行わない."""
    assert recovery_visible_reset_reason(
        count=0, prev_error=0.1, cur_error=0.1, diverge_tol=0.05,
        prev_track_id='', cur_track_id='7') is None


def test_recovery_visible_reset_none_when_same_track_and_error_stable():
    """同一 track_id で誤差が横ばい〜改善なら継続とみなしリセットしない."""
    assert recovery_visible_reset_reason(
        count=1, prev_error=0.20, cur_error=0.15, diverge_tol=0.05,
        prev_track_id='7', cur_track_id='7') is None


def test_recovery_visible_reset_diverge_when_error_worsens():
    """誤差が許容差を超えて悪化したら 'diverge' を返す（同一track_idでも）."""
    assert recovery_visible_reset_reason(
        count=1, prev_error=0.10, cur_error=0.20, diverge_tol=0.05,
        prev_track_id='7', cur_track_id='7') == 'diverge'


def test_recovery_visible_reset_track_id_changed():
    """誤差は横ばいでも track_id が変わったら 'track_id_changed' を返す

    （T-33の再現ケース: 別々の誤検出が連続で見えても確定しないようにする）.
    """
    assert recovery_visible_reset_reason(
        count=1, prev_error=0.10, cur_error=0.10, diverge_tol=0.05,
        prev_track_id='1263', cur_track_id='1323') == 'track_id_changed'


def test_recovery_visible_reset_ignores_empty_track_id():
    """track_id が空（tracker無効等）なら継続性チェックをスキップし従来どおり誤差のみで判定."""
    assert recovery_visible_reset_reason(
        count=1, prev_error=0.10, cur_error=0.10, diverge_tol=0.05,
        prev_track_id='', cur_track_id='') is None


def test_recovery_visible_reset_diverge_takes_priority_over_track_id():
    """誤差悪化と track_id 変化が同時に起きた場合は 'diverge' を優先して返す."""
    assert recovery_visible_reset_reason(
        count=1, prev_error=0.10, cur_error=0.30, diverge_tol=0.05,
        prev_track_id='1263', cur_track_id='1323') == 'diverge'


# ── advance_visible_grace（同一検出フレームの二重カウント防止, T-33-2）──

def _grace_sequence(frames, grace_count=2, diverge_tol=0.05):
    """(frame_seq, error, track_id[, visible]) の列を流し、確定した添字を返す.

    ノードが `info_cb`（検出到着ごと）と `on_timer`（周期）の両方から
    `advance_visible_grace()` を呼ぶ実際の流れを、frame_seq の重複込みで再現する。
    4要素目を省略した場合は「対象が写っている検出フレーム」として扱う。
    """
    state = VisibleGraceState()
    confirmed_at = []
    for i, frame in enumerate(frames):
        seq, err, tid = frame[0], frame[1], frame[2]
        visible = frame[3] if len(frame) > 3 else True
        result = advance_visible_grace(
            state, seq, visible, err, tid, diverge_tol, grace_count)
        state = result.state
        if result.confirmed:
            confirmed_at.append(i)
            state = VisibleGraceState()
    return confirmed_at


def test_visible_grace_single_frame_polled_by_timer_does_not_confirm():
    """1フレームの誤検出をタイマーが何度読み直しても確定しない（T-33-2 の回帰）.

    実機既定値（0.5秒周期・lost_timeout 1.5秒・grace 2）では、検出1件に対して
    info_cb で1回・タイマーで最大3回 `_interrupt_recovery_if_confirmed()` が
    走る。旧実装は呼ばれた回数で数えていたため、この列だけで grace を満たして
    Tier1/Tier2 を中断していた。
    """
    frames = [(1, 0.10, '1263')] * 4  # 同一メッセージを4回評価
    assert _grace_sequence(frames) == []


def test_visible_grace_confirms_on_two_distinct_frames():
    """同一 track_id の新しい検出フレームが grace 回続けば確定する."""
    frames = [(1, 0.10, '7'), (2, 0.09, '7')]
    assert _grace_sequence(frames) == [1]


def test_visible_grace_timer_repoll_between_real_frames_does_not_shortcut():
    """本物の検出の合間にタイマーの読み直しが挟まっても、確定は2フレーム目のまま."""
    frames = [
        (1, 0.10, '7'),   # info_cb: 1フレーム目
        (1, 0.10, '7'),   # on_timer: 同じメッセージ → 数えない
        (1, 0.10, '7'),   # on_timer: 同上
        (2, 0.09, '7'),   # info_cb: 2フレーム目 → ここで確定
    ]
    assert _grace_sequence(frames) == [3]


def test_visible_grace_track_id_change_still_resets_across_real_frames():
    """別々の短命な誤検出（track_id が毎回変わる）は何フレーム来ても確定しない（T-33）."""
    frames = [(1, 0.10, '1263'), (2, 0.10, '1323'), (3, 0.10, '1466')]
    assert _grace_sequence(frames) == []


def test_visible_grace_diverging_error_still_resets_across_real_frames():
    """誤差がサーチ方向へ悪化し続ける（タレットが乗り移り中）なら確定しない."""
    frames = [(1, 0.10, '7'), (2, 0.20, '7'), (3, 0.30, '7')]
    assert _grace_sequence(frames) == []


def test_visible_grace_duplicate_frame_reports_not_counted():
    """同一フレームの再評価は counted=False・reset_reason=None を返す（状態も不変）."""
    state = advance_visible_grace(
        VisibleGraceState(), 5, True, 0.10, '7', 0.05, 3).state
    again = advance_visible_grace(state, 5, True, 0.10, '7', 0.05, 3)
    assert again.counted is False
    assert again.reset_reason is None
    assert again.confirmed is False
    assert again.state == state


def test_visible_grace_disabled_confirms_immediately():
    """grace_count が 0 以下なら grace 機構そのものが無効＝即確定（従来動作）."""
    result = advance_visible_grace(VisibleGraceState(), 1, True, 0.9, '7', 0.05, 0)
    assert result.confirmed is True
    assert result.counted is False


def test_visible_grace_first_frame_confirms_when_grace_is_one():
    """grace_count=1 なら最初の検出フレームで確定する."""
    assert _grace_sequence([(1, 0.10, '7')], grace_count=1) == [0]


def test_visible_grace_empty_track_id_falls_back_to_error_only():
    """tracker 無効（track_id 空）でも新フレームなら数え、誤差のみで判定する."""
    frames = [(1, 0.10, ''), (2, 0.10, '')]
    assert _grace_sequence(frames) == [1]


# ── advance_visible_grace（非検出フレームを数えない, T-33-3）────────────

# 非検出フレームは object_tracking_info_node が
# target_visible=False / center_error=0.0 / tracking_id='' で publish する。
_INVISIBLE = (0.0, '', False)


def test_visible_grace_invisible_frames_after_one_false_positive_never_confirm():
    """誤検出1フレーム＋以後ずっと非検出、では確定しない（T-33-3 の回帰）.

    実機既定値（0.5秒周期・lost_timeout 1.5秒・grace 2）では、誤検出が1フレーム
    乗った直後の 0.5 秒後に on_timer が「新しいが中身は非検出」のフレームを
    読む。`_info_seq` は可視・不可視を問わず進むため、T-33-2 の同一フレーム
    ガードはこれを止められず、旧実装はこの列だけで grace を満たして
    Tier1/Tier2 を中断していた（＝T-33 の症状がそのまま残っていた）。
    """
    frames = [(1, 0.10, '1263')] + [(seq, *_INVISIBLE) for seq in range(2, 16)]
    assert _grace_sequence(frames) == []


def test_visible_grace_invisible_frame_leaves_state_untouched():
    """非検出フレームは肯定にも否定にも使わない（状態不変・counted=False）."""
    state = advance_visible_grace(
        VisibleGraceState(), 1, True, 0.10, '7', 0.05, 3).state
    blank = advance_visible_grace(state, 2, False, 0.0, '', 0.05, 3)
    assert blank.counted is False
    assert blank.confirmed is False
    assert blank.reset_reason is None
    assert blank.state == state


def test_visible_grace_invisible_frame_does_not_break_streak():
    """検出の取りこぼし（T-35）を挟んでも、可視フレームが grace 回来れば確定する.

    非検出フレームで streak をリセットすると、YOLO が1フレームおきに検出を
    落とす状況で本物の再捕捉が永久に確定しなくなる。連続性の上限はノード側の
    `is_lost()`（lost_timeout_sec）が別途担保している。
    """
    frames = [(1, 0.10, '7'), (2, *_INVISIBLE), (3, 0.09, '7')]
    assert _grace_sequence(frames) == [2]


def test_visible_grace_track_id_check_survives_invisible_gap():
    """非検出フレームを挟んでも track_id の継続性判定は可視フレーム間で行う.

    非検出フレームは track_id が空なので、これを1フレームとして数えてしまうと
    「別々の短命な誤検出」の間に空 id が挟まり T-33 の継続性チェックが
    素通りする（旧実装はこの経路で無効化されていた）。
    """
    frames = [
        (1, 0.10, '1263'),
        (2, *_INVISIBLE),
        (3, 0.10, '1323'),
        (4, *_INVISIBLE),
        (5, 0.10, '1466'),
    ]
    assert _grace_sequence(frames) == []


def test_visible_grace_disabled_does_not_confirm_on_invisible_frame():
    """grace 無効（grace_count<=0）でも、非検出フレームでは確定しない."""
    result = advance_visible_grace(VisibleGraceState(), 1, False, 0.0, '', 0.05, 0)
    assert result.confirmed is False
    assert result.counted is False


# ── RViz 状態表示ラベル（follow/status_marker） ──────────────────────────────

def test_status_label_following_distinguishes_visible_and_lost():
    """FOLLOWING は「見えているか」で表示と色が変わる（同じ state でも意味が違う）."""
    visible_text, visible_color = format_status_label(STATE_FOLLOWING, True)
    lost_text, lost_color = format_status_label(STATE_FOLLOWING, False)
    assert 'FOLLOWING' in visible_text
    assert 'LOST' in lost_text
    assert visible_color != lost_color


def test_status_label_tier_states_ignore_visible_flag():
    """Tier1/Tier2 は visible に依らず同じ表示になる（state 自体が意味を持つ）."""
    for state in (STATE_TIER1, STATE_TIER2):
        assert format_status_label(state, True) == format_status_label(state, False)


def test_status_label_covers_all_states():
    """全 STATE_* が既定のフォールバックに落ちず固有のラベルを持つ."""
    states = [
        STATE_FOLLOWING, STATE_LOOK, STATE_TIER1, STATE_TIER2,
        STATE_GIVEUP, STATE_DISABLED,
    ]
    texts = {format_status_label(s, False)[0] for s in states}
    assert len(texts) == len(states)


def test_status_label_tier_states_say_lost():
    """Tier1/Tier2/LOOK は「見失っている」ことが一目で分かる（LOST を含む）."""
    for state in (STATE_LOOK, STATE_TIER1, STATE_TIER2):
        assert 'LOST' in format_status_label(state, False)[0]


def test_status_label_tier2_shows_backend():
    """Tier2 はどの探索バックエンドで走っているかを併記する（patrol/GVD は別物）."""
    text, _ = format_status_label(STATE_TIER2, False, backend='patrol')
    assert 'EXPLORE' in text and 'patrol' in text


def test_status_label_backend_only_applies_to_tier2():
    """バックエンド名は Tier2 以外には付かない（Tier1 は探索していない）."""
    text, _ = format_status_label(STATE_TIER1, False, backend='patrol')
    assert 'patrol' not in text


def test_status_label_following_shows_distance():
    """追従中は対象までの距離を併記する（見えている時のみ）."""
    text, _ = format_status_label(STATE_FOLLOWING, True, distance_m=2.34)
    assert '2.34m' in text
    lost_text, _ = format_status_label(STATE_FOLLOWING, False, distance_m=2.34)
    assert '2.34m' not in lost_text


def test_status_label_unknown_state_falls_back_to_raw_name():
    """未知の state でも例外にせず、その名前をそのまま表示する（フェイルオープン）."""
    text, color = format_status_label('SOMETHING_NEW', True)
    assert text == 'SOMETHING_NEW'
    assert len(color) == 3


# ─── T-79a: 立ち止まって見えていた間の古い軌跡で方向を決めない ─────────


def _walk_east_then_stand(rec, stand_until):
    """5秒かけて東へ歩き（breadcrumb 0.25m 間隔）、そのあと見えたまま立ち止まる."""
    for i in range(11):
        rec.record(i * 0.5, i * 0.25, 0.0)
        rec.mark_visible(i * 0.5)
    t = 5.5
    while t <= stand_until:
        # 近すぎ停止・距離推定なし等で record() されず、見えているだけの tick.
        rec.mark_visible(t)
        t += 0.5


def test_stale_walk_is_not_extrapolated_after_standing_visible():
    """30秒立ち止まって見えていた人が消えたら、古い歩行方向へ外挿しない."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, buffer_sec=5.0,
                              heading_min_consistency=0.6, heading_min_segments=3)
    _walk_east_then_stand(rec, stand_until=35.0)
    decision = rec.step_lost(37.0)
    assert decision.state == STATE_TIER1
    gx, gy, _ = decision.goal
    assert (gx, gy) == pytest.approx((2.5, 0.0)), '最終目撃点そのものへ行くべき'
    assert rec.last_heading() is None


def test_walking_without_pause_still_extrapolates():
    """T-47 の凍結は保たれる: 歩き続けて消えた人は従来どおり進行方向へ外挿する."""
    rec = FollowRecoveryLogic(enabled=True, extrapolate_dist=1.0, buffer_sec=5.0,
                              heading_min_consistency=0.6, heading_min_segments=3)
    for i in range(11):
        rec.record(i * 0.5, i * 0.25, 0.0)
        rec.mark_visible(i * 0.5)
    decision = rec.step_lost(5.0 + 1.5 + 3.0)  # ロスト確定＋見渡しぶん経過しても凍結
    gx, gy, _ = decision.goal
    assert (gx, gy) == pytest.approx((3.5, 0.0))
