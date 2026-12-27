"""サーボ角度の補正（W-13-8）の単体テスト.

main.py は MicroPython 専用で import できないため、``compensate_angle`` の定義だけを AST で
取り出して実行し、``set_pan_tilt`` への配線は AST で検査する。

守りたいこと:
  1. 補正係数が 1.0（既定）のとき、サーボへ出す角度は従来と同じ（挙動不変）
  2. 係数があるとき、欲しい角度を比で割って指令する（サーボが指令の k 倍回るなら 1/k にする）
  3. 範囲外・非数の係数は補正しない（止まる側ではなく従来どおりに倒す）
  4. pan の係数は pan に、tilt の係数は tilt に掛かる（取り違えない）
  5. 補正は原点の補正（OFFSET）より前に掛かる
"""

import ast
import os

import pytest

MAIN_PY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       '..', 'src', 'main.py')


@pytest.fixture(scope='module')
def tree():
    with open(MAIN_PY, encoding='utf-8') as f:
        return ast.parse(f.read())


@pytest.fixture(scope='module')
def compensate_angle(tree):
    fn = next(n for n in tree.body
              if isinstance(n, ast.FunctionDef) and n.name == 'compensate_angle')
    namespace = {}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), MAIN_PY, 'exec'), namespace)
    return namespace['compensate_angle']


def _module_float(tree, name):
    for n in tree.body:
        if isinstance(n, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in n.targets):
            return ast.literal_eval(n.value)
    raise AssertionError(f'{name} が main.py に無い')


def _set_pan_tilt(tree):
    return next(n for n in ast.walk(tree)
                if isinstance(n, ast.FunctionDef) and n.name == 'set_pan_tilt')


# ── 1〜3: 関数の振る舞い ─────────────────────────────────────────────────

def test_unity_scale_is_identity(compensate_angle):
    """係数 1.0 は恒等（挙動不変）."""
    for angle in (-80.0, -12.5, 0.0, 30.0, 80.0):
        assert compensate_angle(angle, 1.0) == angle


def test_scale_divides_the_commanded_angle(compensate_angle):
    """サーボが指令の 1.26 倍回るなら、実際に 30° 欲しいときは 30/1.26 を指令する."""
    assert compensate_angle(30.0, 1.26) == pytest.approx(30.0 / 1.26)
    assert compensate_angle(-30.0, 1.26) == pytest.approx(-30.0 / 1.26)


def test_compensated_command_lands_on_the_wanted_angle(compensate_angle):
    """指令したあとサーボが k 倍回ると、欲しい角度に戻る（往復で恒等）."""
    k = 1.26
    for wanted in (-45.0, 10.0, 60.0):
        assert compensate_angle(wanted, k) * k == pytest.approx(wanted)


@pytest.mark.parametrize('bad', [0.0, -1.26, 0.49, 2.01, 1e9, float('nan'), float('inf')])
def test_out_of_range_scale_is_ignored(compensate_angle, bad):
    """0.5〜2.0 の外・非数の係数は補正しない（0 割りや極端な指令を出さない）."""
    assert compensate_angle(30.0, bad) == 30.0


# ── 4〜5: set_pan_tilt への配線 ─────────────────────────────────────────

def _compensate_calls(tree):
    return [n for n in ast.walk(_set_pan_tilt(tree))
            if isinstance(n, ast.Call)
            and getattr(n.func, 'id', '') == 'compensate_angle']


def _names_in(node):
    return {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}


def test_pan_and_tilt_use_their_own_scale(tree):
    """pan の指令には PAN の係数、tilt の指令には TILT の係数を掛ける（取り違えない）."""
    calls = _compensate_calls(tree)
    assert len(calls) == 2, 'pan と tilt で1回ずつ'
    pairs = {}
    for call in calls:
        first, second = call.args
        axis = 'pan' if 'pan_logical' in _names_in(first) else 'tilt'
        pairs[axis] = second.id
    assert pairs == {'pan': 'PAN_ACTUAL_PER_CMD', 'tilt': 'TILT_ACTUAL_PER_CMD'}


def test_compensation_is_applied_before_offset(tree):
    """補正した指令に OFFSET を足す（OFFSET は指令側の角度の補正で、補正の対象ではない）."""
    src = ast.unparse(_set_pan_tilt(tree))
    assert 'pan_cmd + PAN_OFFSET' in src
    assert 'tilt_cmd + TILT_OFFSET' in src


def test_scales_are_numbers_in_the_valid_range(tree):
    """書き込む係数は、補正が有効になる範囲（0.5〜2.0）に入っている.

    範囲外を書くと補正が黙って無視される（W-13-8c で 1.26 などに書き換えるときの打ち間違い対策）。
    """
    for name in ('PAN_ACTUAL_PER_CMD', 'TILT_ACTUAL_PER_CMD'):
        value = _module_float(tree, name)
        assert 0.5 <= value <= 2.0, f'{name}={value} は無視される範囲'
