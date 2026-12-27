"""wheel_speed_ctrl.py（W-11R、Pico 側の車輪速度制御）の単体テスト.

Pico に書き込むファイルそのものを CPython で import して検証する。
モーターは「静摩擦 0.16 を越えるまで回らず、回り出したら動摩擦 0.08 を
引いた出力に比例して回る、一次遅れ付き」の簡易モデルで模擬する
（N16g / N17-2 の実測値: 静摩擦 左0.16・右0.14、動摩擦 左0.08・右0.07）。
"""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'src'))

from wheel_speed_ctrl import (  # noqa: E402
    STATE_FAULT,
    STATE_IDLE,
    RpsEstimator,
    SpeedControlConfig,
    WheelSpeedController,
    parse_config_command,
    parse_velocity_command,
    telemetry_state,
)

DT = 0.02          # Pico 側ループ 50Hz
RPS_PER_MPS = 1.0 / (2.0 * math.pi * 0.033)   # 車輪半径 0.033m


class MotorModel:
    """静摩擦・動摩擦・一次遅れを持つ車輪1輪の簡易モデル."""

    def __init__(self, d_static=0.16, d_kinetic=0.08, gain=2.857, tau=0.10):
        # gain: 動摩擦を越えた出力 1.0 あたりの定常回転数[rps]。
        # 出力 0.25 で 0.10 m/s（0.48 rps）付近になる値.
        self.d_static = d_static
        self.d_kinetic = d_kinetic
        self.gain = gain
        self.tau = tau
        self.rps = 0.0

    def step(self, u, dt):
        """出力 u を dt 秒かけたあとの回転数を返す."""
        moving = abs(self.rps) > 1e-3
        threshold = self.d_kinetic if moving else self.d_static
        if abs(u) <= threshold:
            target = 0.0
        else:
            target = math.copysign((abs(u) - self.d_kinetic) * self.gain, u)
        self.rps += (target - self.rps) * min(1.0, dt / self.tau)
        if not moving and abs(u) <= self.d_static:
            self.rps = 0.0
        return self.rps


def _run(ctrl, motor, target_fn, seconds, measured_fn=None):
    """閉ループを seconds 秒回し、(時刻, 目標, 実測, 出力) の列を返す."""
    log = []
    measured = 0.0
    for k in range(int(round(seconds / DT))):
        t = k * DT
        target = target_fn(t)
        meas = measured if measured_fn is None else measured_fn(measured)
        u = ctrl.update(target, meas, DT)
        measured = motor.step(u, DT)
        log.append((t, target, measured, u))
    return log


def _ramp(target, ramp_sec):
    """velocity_smoother のように目標を直線的に立ち上げる."""
    def fn(t):
        return target * min(1.0, t / ramp_sec) if ramp_sec > 0 else target
    return fn


def test_tracks_cruise_speed_from_standstill():
    """静止から巡航（0.10 m/s）まで立ち上げ、定常で目標に乗ること."""
    target = 0.10 * RPS_PER_MPS
    ctrl = WheelSpeedController()
    log = _run(ctrl, MotorModel(), _ramp(target, 0.33), 3.0)
    tail = [m for (t, _, m, _) in log if t >= 2.0]
    assert sum(tail) / len(tail) == pytest.approx(target, rel=0.05)


def test_start_has_no_kick_like_jump():
    """発進時に旧 KICK のような急な出力の跳ね上がりが無いこと.

    出力の1周期あたりの増分を見る。旧 KICK は 0.3 秒で 0→0.35 へ一発で
    跳んでいた（ユーザー報告「ガクッとなる」）.

    最初の1周期だけは動摩擦ぶんの予想出力（d_kinetic 0.08）が一度に乗るが、
    静摩擦（0.16）より小さいので車輪は動かない＝体感される段差ではない.
    """
    target = 0.10 * RPS_PER_MPS
    ctrl = WheelSpeedController()
    motor = MotorModel()
    log = _run(ctrl, motor, _ramp(target, 0.33), 2.0)
    first = next(i for i, row in enumerate(log) if row[3] != 0.0)
    assert log[first][3] < motor.d_static
    steps = [abs(log[i][3] - log[i - 1][3])
             for i in range(first + 1, len(log))]
    assert max(steps) < 0.03
    assert max(u for (_, _, _, u) in log) <= ctrl.cfg.out_max


def test_holds_low_speed_below_the_breakaway_speed():
    """静摩擦では動き出せない低速（0.03 m/s）を回り続けられること.

    開ループでは 0.069 m/s 未満は止まってしまう帯（N19-4）。閉ループなら
    一度回り出せば動摩擦ぶんの出力で回り続けられる＝使える速度帯が広がる.
    """
    target = 0.03 * RPS_PER_MPS
    ctrl = WheelSpeedController()
    log = _run(ctrl, MotorModel(), _ramp(target, 0.33), 4.0)
    tail = [m for (t, _, m, _) in log if t >= 3.0]
    assert min(tail) > 0.0
    assert sum(tail) / len(tail) == pytest.approx(target, rel=0.15)


def test_open_loop_would_stall_at_the_same_low_speed():
    """比較: 予想出力だけ（開ループ）では同じ低速で動き出せないこと.

    上のテストの効果が制御器によるものであることを確かめる対照.
    """
    target = 0.03 * RPS_PER_MPS
    ctrl = WheelSpeedController()
    motor = MotorModel()
    for _ in range(200):
        motor.step(ctrl.feedforward(target), DT)
    assert motor.rps == 0.0


def test_zero_target_stops_immediately_and_drops_the_integral():
    """目標 0 で即 0 を出し、積分を捨てること."""
    ctrl = WheelSpeedController()
    _run(ctrl, MotorModel(), _ramp(0.48, 0.0), 1.0)
    assert ctrl.update(0.0, 0.3, DT) == 0.0
    assert ctrl.integral == 0.0
    assert ctrl.state == STATE_IDLE


def test_never_outputs_against_the_commanded_direction():
    """目標を急に下げても逆向きの出力（逆転ブレーキ）を出さないこと."""
    ctrl = WheelSpeedController()
    motor = MotorModel()
    _run(ctrl, motor, _ramp(0.48, 0.0), 1.0)
    for _ in range(50):
        u = ctrl.update(0.05, motor.rps, DT)
        assert u >= 0.0
        motor.step(u, DT)


def test_integral_is_bounded_when_pushing_against_a_wall():
    """回れない状態（壁に押し当て）で積分が上限で頭打ちになること."""
    cfg = SpeedControlConfig(fault_sec=1e9)   # fault を切って積分だけ見る
    ctrl = WheelSpeedController(cfg)
    for _ in range(500):
        u = ctrl.update(0.48, 0.0, DT)
    assert abs(ctrl.integral) <= cfg.i_max + 1e-9
    assert u <= cfg.out_max


def test_stuck_encoder_trips_fault_and_falls_back_to_open_loop():
    """エンコーダが 0 固着（W-9）したら fault して予想出力だけに戻ること.

    PI のままだと「回っていない」と見て出力を上限まで上げ続ける（暴走）.
    """
    ctrl = WheelSpeedController()
    target = 0.48
    outputs = []
    for _ in range(int(3.0 / DT)):
        outputs.append(ctrl.update(target, 0.0, DT))
    assert ctrl.state == STATE_FAULT
    assert outputs[-1] == pytest.approx(ctrl.feedforward(target))
    # fault はラッチ（目標 0 を挟んでも解除しない）.
    ctrl.update(0.0, 0.0, DT)
    assert ctrl.state == STATE_FAULT
    ctrl.clear_fault()
    assert ctrl.state == STATE_IDLE


def test_fault_does_not_trip_during_a_normal_start():
    """通常の発進（静摩擦を越えるまでの待ち）で fault しないこと."""
    ctrl = WheelSpeedController()
    _run(ctrl, MotorModel(), _ramp(0.10 * RPS_PER_MPS, 0.33), 3.0)
    assert ctrl.state != STATE_FAULT


def test_missing_measurement_falls_back_to_feedforward():
    """実測が無いときは予想出力だけを出すこと."""
    ctrl = WheelSpeedController()
    assert ctrl.update(0.48, None, DT) == pytest.approx(ctrl.feedforward(0.48))


def test_reverse_mirrors_forward():
    """後退は前進の鏡像になること."""
    fwd = _run(WheelSpeedController(), MotorModel(), _ramp(0.3, 0.3), 2.0)
    rev = _run(WheelSpeedController(), MotorModel(), _ramp(-0.3, 0.3), 2.0)
    for a, b in zip(fwd, rev):
        assert b[3] == pytest.approx(-a[3])


def test_rps_estimator_averages_over_the_window():
    """推定器が窓（60ms）ぶん前との差で回転数を出すこと."""
    est = RpsEstimator(988.0, window_ms=60)
    rps = None
    for k in range(10):
        rps = est.add(k * 20, int(round(k * 20 * 477 / 1000.0)))
    assert rps == pytest.approx(477 / 988.0, rel=0.05)
    assert RpsEstimator(988.0).add(0, 0) is None


def test_parse_velocity_command():
    """速度指令の解析と不正入力の拒否."""
    assert parse_velocity_command('V,L:0.48,R:-0.12') == (0.48, -0.12)
    for bad in ('M,L:10,R:10', 'V,L:abc,R:0', 'V,R:0,L:0', 'V,L:nan,R:0'):
        assert parse_velocity_command(bad) is None


def test_parse_config_command_and_update():
    """VCFG の解析と設定の差し替え（未知キーは名前を返す）."""
    kv = parse_config_command('VCFG,kp:0.2,ki:0.5,bogus:1')
    assert kv == {'kp': 0.2, 'ki': 0.5, 'bogus': 1.0}
    cfg = SpeedControlConfig()
    assert cfg.update(**kv) == ['bogus']
    assert cfg.kp == 0.2 and cfg.ki == 0.5
    assert parse_config_command('VCFG,kp') is None


def test_telemetry_state():
    """テレメトリの VC 欄の状態文字列."""
    left, right = WheelSpeedController(), WheelSpeedController()
    assert telemetry_state(False, True, left, right) == 'NA'
    assert telemetry_state(True, False, left, right) == 'OFF'
    assert telemetry_state(True, True, left, right) == 'ON'
    right.state = STATE_FAULT
    assert telemetry_state(True, True, left, right) == 'FAULT_R'
    left.state = STATE_FAULT
    assert telemetry_state(True, True, left, right) == 'FAULT_LR'
