"""bumper.py（W-8-4b、Pico 側のバンパー判定）の単体テスト.

Pico に書き込むファイルそのものを CPython で import して検証する。
main.py への組み込み（割り込み・テレメトリ）は MicroPython 専用なので AST で検査する。
"""

import ast
import os
import sys

import pytest

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src')
sys.path.insert(0, SRC)

from bumper import (  # noqa: E402
    BumperDebouncer,
    BumperMotionLatch,
    candidate_normals,
    push_rate,
    vw_to_wheels,
    wheels_to_vw,
)

TRACK = 0.20
FRONT = ('face', 0.150, 0.0)
CORNER_FL = ('corner', 0.132, 0.092)
CORNER_FR = ('corner', 0.132, -0.092)
REAR = ('face', -0.150, 0.0)
FORWARD, BACKWARD = (0.1, 0.0), (-0.1, 0.0)
TURN_LEFT, TURN_RIGHT = (0.0, 0.5), (0.0, -0.5)


def test_press_is_immediate():
    d = BumperDebouncer(5, release_ms=50)
    assert d.update(0b00010, 0) == 0b00010


def test_release_waits_for_stable_period():
    d = BumperDebouncer(5, release_ms=50)
    d.update(0b00010, 0)
    assert d.update(0, 10) == 0b00010      # 離れて間もない
    assert d.update(0, 59) == 0b00010
    assert d.update(0, 60) == 0             # 50ms 連続で離れた


def test_chatter_during_release_restarts_the_wait():
    d = BumperDebouncer(5, release_ms=50)
    d.update(0b00001, 0)
    d.update(0, 10)
    d.update(0b00001, 30)                   # 跳ね返りでまた押された
    assert d.update(0, 70) == 0b00001       # 10ms からではなく 70ms から数え直す
    assert d.update(0, 119) == 0b00001
    assert d.update(0, 120) == 0


def test_ticks_diff_is_used_for_wraparound():
    d = BumperDebouncer(1, release_ms=50)
    d.update(1, 1000)
    calls = []

    def diff(a, b):
        calls.append((a, b))
        return 100
    assert d.update(0, 5, diff) == 1        # 最初の離れは時刻を記録するだけ
    assert d.update(0, 6, diff) == 0
    assert calls == [(6, 5)]


# --- 法線と押し付けの速さ ---

def test_candidate_normals():
    assert candidate_normals('face', 0.15, 0.0) == [(1.0, 0.0)]
    assert candidate_normals('face', -0.15, 0.0) == [(-1.0, 0.0)]
    assert candidate_normals('corner', 0.13, 0.09) == [(1.0, 0.0), (0.0, 1.0)]
    assert candidate_normals('corner', -0.13, -0.09) == [(-1.0, 0.0), (0.0, -1.0)]
    with pytest.raises(ValueError):
        candidate_normals('side', 0.1, 0.0)


def test_push_rate_signs_for_front_left_corner():
    x, y = CORNER_FL[1:]
    front, side = (1.0, 0.0), (0.0, 1.0)
    assert push_rate(x, y, front, *FORWARD) > 0          # 前進は前の面へ押し付ける
    assert push_rate(x, y, side, *FORWARD) == 0          # 前進は横の面へは押し付けない
    assert push_rate(x, y, side, *TURN_LEFT) > 0         # 左旋回で左前の角は左へ振れる
    assert push_rate(x, y, front, *TURN_LEFT) < 0
    assert push_rate(x, y, front, *TURN_RIGHT) > 0       # 右旋回で左前の角は前へ振れる


def test_wheels_roundtrip():
    v, w = wheels_to_vw(20, 40, TRACK)
    assert (v, w) == pytest.approx((30.0, 100.0))       # 右輪が速い＝左旋回で正
    assert vw_to_wheels(v, w, TRACK) == pytest.approx((20.0, 40.0))


# --- 押された瞬間の動きで止める向きを決める ---

def _latch(*contacts):
    return BumperMotionLatch(list(contacts))


def test_front_face_blocks_forward_only():
    m = _latch(FRONT)
    m.update(0b1, *FORWARD)
    assert m.blocks(*FORWARD)
    assert not m.blocks(*BACKWARD)                       # 離れる動きは通す
    assert not m.blocks(*TURN_LEFT) and not m.blocks(*TURN_RIGHT)
    assert m.gate(0.1, 0.5) == (0.0, 0.5)                # 前進＋旋回は旋回だけ残す


def test_corner_hit_while_turning_left_blocks_left_turn_only():
    m = _latch(CORNER_FL)
    m.update(0b1, *TURN_LEFT)                            # 旋回中＝横の面に当たった
    assert m.blocks(*TURN_LEFT)
    assert not m.blocks(*TURN_RIGHT)
    assert not m.blocks(*FORWARD)                        # 前進は横の面へ押し付けない
    assert not m.blocks(*BACKWARD)


def test_corner_hit_while_moving_forward_blocks_into_front():
    m = _latch(CORNER_FL)
    m.update(0b1, *FORWARD)                              # 前進中＝前の面に当たった
    assert m.blocks(*FORWARD)
    assert m.blocks(*TURN_RIGHT)                         # 右旋回は左前の角を前へ振る
    assert not m.blocks(*TURN_LEFT)
    assert not m.blocks(*BACKWARD)


def test_corner_hit_while_standing_still_blocks_all_candidates():
    m = _latch(CORNER_FL)
    m.update(0b1, 0.0, 0.0)                              # 外から当てられた＝向きが分からない
    assert m.blocks(*FORWARD) and m.blocks(*TURN_LEFT) and m.blocks(*TURN_RIGHT)
    assert not m.blocks(*BACKWARD)                       # 後退だけは通す


def test_active_normals_are_fixed_at_the_rising_edge():
    m = _latch(CORNER_FL)
    m.update(0b1, *TURN_LEFT)
    m.update(0b1, *FORWARD)                              # 押されたままの間は決め直さない
    assert m.blocks(*TURN_LEFT) and not m.blocks(*FORWARD)


def test_release_clears_and_next_hit_decides_again():
    m = _latch(CORNER_FL)
    m.update(0b1, *TURN_LEFT)
    m.update(0b0, *TURN_LEFT)
    assert not m.blocks(*TURN_LEFT)
    m.update(0b1, *FORWARD)
    assert m.blocks(*FORWARD) and not m.blocks(*TURN_LEFT)


def test_only_pressed_bits_block():
    m = _latch(FRONT, CORNER_FR, REAR)
    m.update(0b100, *BACKWARD)                           # 真後ろだけ
    assert m.blocks(*BACKWARD) and not m.blocks(*FORWARD)


def test_gate_wheels_keeps_int_for_percent_and_float_for_rps():
    m = _latch(FRONT)
    m.update(0b1, *FORWARD)
    assert m.gate_wheels(30, 30, TRACK) == (0, 0)        # 前進 → 止める
    assert m.gate_wheels(30, -30, TRACK) == (30, -30)    # その場旋回 → 通す
    assert m.gate_wheels(-30, -30, TRACK) == (-30, -30)  # 後退 → 通す
    left, right = m.gate_wheels(30, 50, TRACK)           # 前進＋左旋回 → 旋回だけ残す
    assert (left, right) == (-10, 10) and isinstance(left, int)
    fl, fr = m.gate_wheels(0.5, 0.5, TRACK)
    assert (fl, fr) == (0.0, 0.0) and isinstance(fl, float)


def test_blocks_wheels():
    m = _latch(CORNER_FL)
    m.update(0b1, *wheels_to_vw(-20, 20, TRACK))         # 左旋回中に当たった
    assert m.blocks_wheels(-20, 20, TRACK)
    assert not m.blocks_wheels(20, -20, TRACK)


# --- main.py への組み込み（AST）---

@pytest.fixture(scope='module')
def main_src():
    with open(os.path.join(SRC, 'main.py'), encoding='utf-8') as f:
        return f.read()


def _module_assign(tree, name):
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == name:
                    return node.value
    raise AssertionError(f'{name} が main.py のモジュール直下に無い')


def test_bumper_is_disabled_by_default(main_src):
    # 配線前に有効だと未接続ピンが HIGH＝押されっぱなしになり、前進も後退もできない.
    value = _module_assign(ast.parse(main_src), 'USE_BUMPER')
    assert isinstance(value, ast.Constant) and value.value is False


def test_bumper_switch_table_is_consistent(main_src):
    table = ast.literal_eval(_module_assign(ast.parse(main_src), 'BUMPER_SWITCHES'))
    bits = [b for b, _, _, _, _ in table]
    pins = [p for _, p, _, _, _ in table]
    assert sorted(bits) == list(range(len(bits))), 'ビット番号は 0 から連続'
    assert len(set(pins)) == len(pins), 'GPIO の重複'
    assert all(kind in ('face', 'corner') for _, _, kind, _, _ in table)
    used = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 26}   # UART/モーター/サーボ/I2C/エンコーダ/電池
    reserved_for_tof = {17, 18}
    assert not (set(pins) & (used | reserved_for_tof))


def test_bumper_switches_are_active_low_tact(main_src):
    # タクトスイッチ（NO 型）は押すと GND へ導通＝LOW.
    value = _module_assign(ast.parse(main_src), 'BUMPER_ACTIVE_LOW')
    assert isinstance(value, ast.Constant) and value.value is True
    assert 'Pin.IRQ_FALLING if BUMPER_ACTIVE_LOW else Pin.IRQ_RISING' in main_src


def test_motion_at_contact_uses_requested_command(main_src):
    # 割り込みで PWM は 0 になるので、押された瞬間の動きはホストが求めた指令から取る.
    body = main_src[main_src.index('def bumper_service('):]
    body = body[:body.index('\ndef ')]
    assert 'bp.wheels_to_vw(bumper_req_l, bumper_req_r, BUMPER_TRACK_M)' in body
    assert 'bumper_motion.update(bumper_mask, req_v, req_w)' in body


def test_hard_irq_handler_does_not_call_python_helpers(main_src):
    # ハード割り込みの中でヒープを使う処理（set_motors の int()/max() 等）を呼ばない.
    tree = ast.parse(main_src)
    handler = next(n for n in tree.body
                   if isinstance(n, ast.FunctionDef) and n.name == '_bumper_irq')
    called = {n.func.attr if isinstance(n.func, ast.Attribute) else n.func.id
              for n in ast.walk(handler) if isinstance(n, ast.Call)}
    assert called <= {'duty_u16'}


def test_telemetry_carries_bump_field_before_status(main_src):
    assert "BUMP:{},STATUS:{}" in main_src
