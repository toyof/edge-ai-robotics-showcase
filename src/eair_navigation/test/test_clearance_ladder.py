#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_clearance_ladder.py — クリアランス階段の不変条件を機械的に固定する.

2026-08-14 新設（Issue-23 / N23-1）。

**この失敗はログにもエラーにも出ない。** 各ノードは指令どおりに動き、
GUARD も設計どおり発火し、どこにも例外は出ない。にもかかわらず
「GUARD が通す場所でリカバリが自ら諦める」帯ができ、体感でしか分からない
（実際 N15-11 の整合は 2026-08-03 から 08-14 まで壊れたまま気付かれなかった）。
だから数値の関係そのものをテストで守る（N22-4 の回帰テスト4件と同じ考え方）。

読むのは `src/eair_bringup/config/robot_geometry.yaml` 一枚だけ。
マスターと全機能の差分がそこに集約されているので、このテストが落ちたときは
その1ファイルを直せばよい.
"""

import os

import pytest
import yaml

from eair_navigation.clearance_logic import derive_clearance

# このファイル → test/ → eair_navigation/ → src/ → リポジトリルート
_REPO_ROOT = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
_BRINGUP_CONFIG = os.path.join(
    _REPO_ROOT, 'src', 'eair_bringup', 'config')
_GEOMETRY_YAML = os.path.join(_BRINGUP_CONFIG, 'robot_geometry.yaml')
_NAV2_YAML = os.path.join(_BRINGUP_CONFIG, 'nav2_params.yaml')
_URDF = os.path.join(
    _REPO_ROOT, 'src', 'eair_bringup', 'urdf', 'robot.urdf')

# Nav2 の general_goal_checker.xy_goal_tolerance（到達判定の侵食ぶん）。
# nav2_params.yaml から読むのが理想だが、同名キーが複数の goal_checker に
# あり一意に取れないため、ここでは既知の値を定数として置き、下の
# test_xy_goal_tolerance_constant_is_still_present で実ファイルとの
# 突き合わせを行う。
_XY_GOAL_TOLERANCE = 0.10


def _load_geometry() -> dict:
    """robot_geometry.yaml の ros__parameters を読む."""
    with open(_GEOMETRY_YAML) as fh:
        doc = yaml.safe_load(fh)
    return doc['/**']['ros__parameters']


@pytest.fixture(scope='module')
def geo() -> dict:
    """robot_geometry.yaml の内容."""
    return _load_geometry()


# ─── 幾何値が実体（urdf / nav2_params.yaml）と一致していること ────────────

def test_lidar_offset_matches_urdf(geo):
    """robot_lidar_offset_x_m が urdf の laser_joint と一致する.

    ここがズレると LiDAR 基準の閾値が全て静かに間違う（LiDAR は中心より
    前にあるので、生レンジと中心からの距離は別物）.
    """
    with open(_URDF) as fh:
        urdf = fh.read()
    idx = urdf.index('laser_joint')
    origin_line = urdf[idx:urdf.index('/joint', idx)]
    assert 'xyz="0.13' in origin_line, (
        'urdf の laser_joint が動いている。robot_geometry.yaml の '
        'robot_lidar_offset_x_m も追随させること'
    )
    assert geo['robot_lidar_offset_x_m'] == pytest.approx(0.13)


def test_footprint_matches_nav2_params(geo):
    """robot_footprint_front_m / half_width_m が nav2_params.yaml と一致する."""
    with open(_NAV2_YAML) as fh:
        nav2 = fh.read()
    front = geo['robot_footprint_front_m']
    half = geo['robot_footprint_half_width_m']
    expected = f'[ [{front}, {half}], [{front}, -{half}], ' \
               f'[-{front}, -{half}], [-{front}, {half}] ]'
    assert expected in nav2, (
        f'nav2_params.yaml の footprint が robot_geometry.yaml と不一致。'
        f'期待={expected}'
    )


def test_xy_goal_tolerance_constant_is_still_present():
    """本テストが仮定している xy_goal_tolerance が nav2_params.yaml に実在する."""
    with open(_NAV2_YAML) as fh:
        nav2 = fh.read()
    assert f'xy_goal_tolerance: {_XY_GOAL_TOLERANCE}' in nav2, (
        'general_goal_checker.xy_goal_tolerance が変わった。'
        'test_clearance_ladder.py の _XY_GOAL_TOLERANCE も追随させること'
    )


# ─── 不変条件（階段の順序）────────────────────────────────────────────────

def _guard_stop_center(geo: dict) -> float:
    """GUARD 停止線を base_link 中心基準へ戻した値."""
    return geo['robot_safety_clearance_m'] + geo['cmd_vel_guard_stop_delta_m']


def test_recovery_layer_is_not_stricter_than_guard(geo):
    """リカバリ層が実行安全層(GUARD)より厳しくないこと（今回壊れていた条件）.

    厳しいと「GUARD は前進を許すのに GATE_TRAVERSAL / ESCAPE / ナッジが
    自ら諦める」帯ができ、狭所で一歩も踏み出せなくなる。途中で止まっても
    GUARD が安全に止めるので、開始判定を GUARD より厳しくする理由は無い.
    """
    guard = _guard_stop_center(geo)
    master = geo['robot_safety_clearance_m']
    for key in ('through_safe_clearance_delta_m',
                'guard_escape_clear_delta_m',
                'nudge_safe_clearance_delta_m'):
        recovery = master + geo[key]
        assert recovery <= guard + 1e-9, (
            f'{key} により リカバリ層 {recovery:.3f}m が '
            f'GUARD 停止 {guard:.3f}m より厳しい（中心基準）。'
            f'GUARD が通す場所でリカバリが諦める帯ができる'
        )


def test_patrol_waypoint_stays_outside_guard_even_after_tolerance(geo):
    """巡回ウェイポイントが到達許容の侵食を含めても GUARD の内側に入らないこと.

    ウェイポイント自体は公称クリアランスを満たしていても、Nav2 は
    xy_goal_tolerance だけ手前で「到達」と判定しうる。その最悪ケースで
    GUARD の停止帯に入っていると、到達した瞬間に前進できなくなる
    （N15 失敗連鎖 C）.
    """
    master = geo['robot_safety_clearance_m']
    patrol = master + geo['patrol_target_clearance_delta_m']
    worst = patrol - _XY_GOAL_TOLERANCE
    guard = _guard_stop_center(geo)
    assert worst >= guard, (
        f'巡回ウェイポイント {patrol:.3f}m は到達許容 {_XY_GOAL_TOLERANCE}m の'
        f'侵食で最悪 {worst:.3f}m まで詰まり、GUARD 停止 {guard:.3f}m の'
        f'内側に入る'
    )


def test_guard_slow_zone_is_outside_stop_zone(geo):
    """GUARD の減速帯が停止線より外側にあること（内外が逆転していないこと）."""
    assert geo['cmd_vel_guard_slow_delta_m'] > geo['cmd_vel_guard_stop_delta_m']


# ─── 導出結果が現行の実装値と一致すること ────────────────────────────────
#
# 導出へ切り替えても実挙動が変わらないことを固定する。ここが落ちたら
# 「マスターを動かした」か「ノード側の原点換算を間違えた」かのどちらか。

def test_derived_guard_thresholds_match_current_behaviour(geo):
    """GUARD の停止/減速が現行値（0.125 / 0.225、footprint前端基準）になる.

    2026-08-20（狭所対応）: マスター0.25→B案0.18→A案0.20→暫定0.22 いずれも
    実機で旋回時接触。前後クリアランスでは旋回接触を防げない
    （`cmd_vel_guard_rotation_enabled=False`が根本原因）。
    **同日夜、マスター0.24／減速帯 0.05→0.10 へ復帰**（0.22 でも接触が再発し、
    原因調査で「停止線だけ戻して減速帯を戻していなかった」と判明したため。
    減速帯が半分だと停止線に達する前に減速しきれず慣性で食い込むので、
    停止線と減速帯は常にセットで動かす）。
    **2026-09-09（N23-1b、安全のため+2cm）: マスター0.24→0.26 に伴い
    0.075/0.175 → 0.095/0.195 へ更新.**
    **2026-09-11（mapping再実施前、ユーザー指示でさらに+2cm）: マスター
    0.26→0.28 に伴い 0.095/0.195 → 0.115/0.215 へ更新.**
    **2026-09-14（ユーザー指示でさらに+2cm）: マスター0.28→0.30 に伴い
    0.115/0.215 → 0.135/0.235 へ更新.**
    **2026-09-14（同日、実機で細い通路が通行不能になったため+1cmへ縮小）:
    マスター0.30→0.29 に伴い 0.135/0.235 → 0.125/0.225 へ更新.**
    """
    master = geo['robot_safety_clearance_m']
    front = geo['robot_footprint_front_m']
    stop = derive_clearance(master, geo['cmd_vel_guard_stop_delta_m'], front)
    slow = derive_clearance(master, geo['cmd_vel_guard_slow_delta_m'], front)
    assert stop == pytest.approx(0.125)
    assert slow == pytest.approx(0.225)


def test_derived_recovery_thresholds_are_lidar_based(geo):
    """リカバリ層が LiDAR 基準で 0.16 になる（旧 0.25 からの是正）.

    旧値 0.25（LiDAR基準）は中心換算 0.38m で、GUARD の 0.25m より
    13cm も厳しかった。これが N15-11 の意図に反して復活していた欠陥。
    2026-08-20（狭所対応）: マスター0.25→暫定0.22 に伴い 0.12→0.09 へ更新、
    同日夜のマスター0.24 復帰に伴い 0.11 へ。
    **2026-09-09（N23-1b、安全のため+2cm）: マスター0.24→0.26 に伴い
    0.11 → 0.13 へ更新.**
    **2026-09-11（mapping再実施前、ユーザー指示でさらに+2cm）: マスター
    0.26→0.28 に伴い 0.13 → 0.15 へ更新.**
    **2026-09-14（ユーザー指示でさらに+2cm）: マスター0.28→0.30 に伴い
    0.15 → 0.17 へ更新.**
    **2026-09-14（同日、実機で細い通路が通行不能になったため+1cmへ縮小）:
    マスター0.30→0.29 に伴い 0.17 → 0.16 へ更新.**
    """
    master = geo['robot_safety_clearance_m']
    lidar = geo['robot_lidar_offset_x_m']
    for key in ('through_safe_clearance_delta_m',
                'guard_escape_clear_delta_m',
                'nudge_safe_clearance_delta_m'):
        assert derive_clearance(master, geo[key], lidar) == pytest.approx(0.16)


def test_derived_patrol_clearance_matches_current_value(geo):
    """巡回ウェイポイントのクリアランスが現行値 0.59（中心基準）になる.

    2026-08-20（狭所対応）: マスター0.25→暫定0.22 に伴い 0.55→0.52 へ更新、
    同日夜のマスター0.24 復帰に伴い 0.54 へ。
    **2026-09-09（N23-1b、安全のため+2cm）: マスター0.24→0.26 に伴い
    0.54 → 0.56 へ更新.**
    **2026-09-11（mapping再実施前、ユーザー指示でさらに+2cm）: マスター
    0.26→0.28 に伴い 0.56 → 0.58 へ更新.**
    **2026-09-14（ユーザー指示でさらに+2cm）: マスター0.28→0.30 に伴い
    0.58 → 0.60 へ更新.**
    **2026-09-14（同日、実機で細い通路が通行不能になったため+1cmへ縮小）:
    マスター0.30→0.29 に伴い 0.60 → 0.59 へ更新.**
    """
    master = geo['robot_safety_clearance_m']
    patrol = derive_clearance(master, geo['patrol_target_clearance_delta_m'], 0.0)
    assert patrol == pytest.approx(0.59)


# ─── derive_clearance 自体の単体テスト ───────────────────────────────────

def test_derive_clearance_basic():
    """マスター + 差分 - 原点オフセット を返す."""
    assert derive_clearance(0.25, 0.0, 0.165) == pytest.approx(0.085)
    assert derive_clearance(0.25, 0.10, 0.165) == pytest.approx(0.185)
    assert derive_clearance(0.25, 0.0, 0.13) == pytest.approx(0.12)
    assert derive_clearance(0.25, 0.30, 0.0) == pytest.approx(0.55)


def test_derive_clearance_clamps_negative_to_zero():
    """原点が閾値より前でも負を返さない（負はゲート常時無効を意味するため）."""
    assert derive_clearance(0.10, 0.0, 0.165) == 0.0
