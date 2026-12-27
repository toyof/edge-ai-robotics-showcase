"""main.py の core1 スレッド安全性の不変条件（W-11R-5）.

rp2 の MicroPython は GIL なしで2コアを動かす。core1（エンコーダ吸い上げ）の
起動後に core0 がモジュールのグローバルへ新しい名前を足すと、辞書の作り直しと
core1 の名前参照がぶつかり、定義済みの名前でも NameError になる。
2026-10-14 実機では core1 が ENC_R_SIGN の NameError で即死し、core0 の
肩代わりでエンコーダのカウントを約9割取りこぼしていた。

main.py は MicroPython 専用で CPython では import できないため、AST で検査する。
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


def _thread_start_line(tree):
    lines = [n.lineno for n in ast.walk(tree)
             if isinstance(n, ast.Call)
             and getattr(n.func, 'attr', '') == 'start_new_thread']
    assert len(lines) == 1, 'start_new_thread の呼び出しは1か所の前提'
    return lines[0]


def _module_level_names(nodes):
    """モジュール直下で作られる名前（関数・クラスの中は除く）."""
    names = set()
    for node in nodes:
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            names.add(node.name)
            continue
        stack = [node]
        while stack:
            sub = stack.pop()
            if isinstance(sub, (ast.FunctionDef, ast.ClassDef, ast.Lambda)):
                continue
            if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Store):
                names.add(sub.id)
            if isinstance(sub, (ast.Import, ast.ImportFrom)):
                for alias in sub.names:
                    names.add((alias.asname or alias.name).split('.')[0])
            stack.extend(ast.iter_child_nodes(sub))
    return names


def test_no_new_module_global_after_core1_start(tree):
    start = _thread_start_line(tree)
    before = _module_level_names([n for n in tree.body if n.lineno < start])
    after = _module_level_names([n for n in tree.body if n.lineno >= start])
    created_late = sorted(after - before)
    assert not created_late, (
        'core1 起動後に新しいグローバルを作っている（起動前に作っておくこと）: '
        f'{created_late}')


def test_global_declarations_exist_before_core1_start(tree):
    start = _thread_start_line(tree)
    before = _module_level_names([n for n in tree.body if n.lineno < start])
    missing = set()
    for func in ast.walk(tree):
        if isinstance(func, ast.FunctionDef):
            for sub in ast.walk(func):
                if isinstance(sub, ast.Global):
                    missing.update(n for n in sub.names if n not in before)
    assert not missing, (
        '関数の global 宣言が、core1 起動時点でまだ存在しない名前を指している: '
        f'{sorted(missing)}')


def test_core1_task_survives_exceptions(tree):
    """core1 のループ本体は例外でスレッドを終わらせない."""
    task = [n for n in tree.body
            if isinstance(n, ast.FunctionDef) and n.name == 'encoder_core1_task']
    assert len(task) == 1
    loops = [n for n in ast.walk(task[0]) if isinstance(n, ast.While)]
    assert loops, 'encoder_core1_task は無限ループを持つ前提'
    guarded = [
        t for t in ast.walk(loops[0]) if isinstance(t, ast.Try)
        and any(isinstance(c, ast.Call) and getattr(c.func, 'id', '') == 'service_encoders'
                for c in ast.walk(t))
        and t.handlers]
    assert guarded, 'service_encoders() の呼び出しが try/except で守られていない'
