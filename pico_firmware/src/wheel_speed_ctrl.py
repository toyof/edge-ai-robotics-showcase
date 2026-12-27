"""wheel_speed_ctrl.py — 車輪速度の閉ループ制御（W-11R、2026-10-13）.

Pico の main.py から import して使う純ロジック。MicroPython と CPython の
両方で動くよう、標準の算術だけで書く（dataclass / typing / numpy を使わない）。
ホストの pytest（`pico_firmware/test/`）でこのファイルをそのまま検証する。

なぜ Pico 側に置くか: ホストは 100ms 周期のテレメトリでしか回転数を知らず、
シリアルの往復も加わるため、ホスト側でループを閉じると遅すぎて滑らかにならない。
Pico ならエンコーダを 2ms ごとに吸い上げており、50Hz でループを回せる。

制御則（車輪1輪ぶん、出力は正規化モーター出力 -1.0〜1.0）::

    u = ff(target) + kp * e + i        e = target - measured
    ff(target) = sign(target) * (d_kinetic + kv * |target|)

- ``ff`` は「この回転数を保つのに要るはずの出力」の予想（フィードフォワード）。
  動摩擦ぶんの ``d_kinetic`` を先に足しておくので、PI は残差だけを埋めればよい。
- 静止からの動き出し（静摩擦）は、回らないあいだ積分 ``i`` が溜まって出力が
  じわじわ上がることで越える。旧 KICK（一定時間後に 0.35 を一発）の置き換え。
- 積分には上限 ``i_max`` を付け、出力が飽和しているあいだは飽和方向へ積まない
  （anti-windup）。壁に押し当てたまま積分が膨らむのを防ぐ。
- 指令と逆向きの出力は出さない（減速は 0 までで止める）。逆転ブレーキは
  ガクッとした動きの原因になるため。
- 目標 0 は「止めたい」意思。積分を捨てて即 0 を返す。

フェイルセーフ（W-9 の片側エンコーダ 0 固着への備え）:
出力が ``fault_out`` 以上なのに ``|measured| < rps_zero`` が ``fault_sec`` 続いたら
``fault`` を立てる（ラッチ）。fault 中は PI を外して ``ff`` だけを出す
＝エンコーダを見ない従来の開ループ相当に戻る。解除は ``clear_fault()`` のみ。
"""

STATE_IDLE = 'IDLE'
STATE_RUN = 'RUN'
STATE_FAULT = 'FAULT'


def _sign(x):
    if x > 0.0:
        return 1.0
    if x < 0.0:
        return -1.0
    return 0.0


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class SpeedControlConfig:
    """車輪速度制御の設定値（実機未調整の暫定値。W-11R-4 で調整する）."""

    def __init__(self, d_kinetic=0.08, kv=0.35, kp=0.15, ki=1.0,
                 i_max=0.20, out_max=0.50, fault_out=0.30,
                 rps_zero=0.05, fault_sec=1.0):
        # 動摩擦ぶんの出力（回り続けるのに要る最小出力。N17-2 の d_kinetic）.
        self.d_kinetic = d_kinetic
        # 1 rps あたりの出力。0.10 m/s（0.48 rps）で ff≈0.25 になる値
        # （従来の開ループ写像 lin=v/v_max=0.25 と同じ出力に合わせた）.
        self.kv = kv
        self.kp = kp
        self.ki = ki
        # 積分項の上限（出力単位）。静摩擦（左0.16/右0.14）を越えるには足りるが、
        # 壁へ押し当て続けても旧 KICK（0.35）程度で頭打ちになる大きさ.
        self.i_max = i_max
        # 出力の上限（安全上のキャップ）.
        self.out_max = out_max
        # フェイルセーフ: この出力以上で回っていない状態が fault_sec 続いたら fault.
        self.fault_out = fault_out
        self.rps_zero = rps_zero
        self.fault_sec = fault_sec

    def update(self, **kw):
        """指定されたキーだけ差し替える（未知のキーは無視して名前を返す）."""
        unknown = []
        for k, v in kw.items():
            if hasattr(self, k):
                setattr(self, k, float(v))
            else:
                unknown.append(k)
        return unknown


class WheelSpeedController:
    """車輪1輪ぶんの速度制御器."""

    def __init__(self, cfg=None):
        self.cfg = cfg if cfg is not None else SpeedControlConfig()
        self.integral = 0.0
        self.state = STATE_IDLE
        self._last_sign = 0.0
        self._stuck_sec = 0.0

    def reset(self):
        """積分を捨てる（fault は解除しない）."""
        self.integral = 0.0
        self._last_sign = 0.0
        self._stuck_sec = 0.0
        if self.state != STATE_FAULT:
            self.state = STATE_IDLE

    def clear_fault(self):
        """Fault を解除して初期状態へ戻す."""
        self.state = STATE_IDLE
        self.reset()

    def feedforward(self, target):
        """目標回転数を保つのに要るはずの出力（予想）を返す."""
        if target == 0.0:
            return 0.0
        return _sign(target) * (self.cfg.d_kinetic + self.cfg.kv * abs(target))

    def update(self, target, measured, dt):
        """1周期ぶん制御して出力（-1.0〜1.0）を返す.

        Args:
            target: 目標回転数[rps]（符号付き）.
            measured: 実測回転数[rps]（符号付き）。測れないときは None.
            dt: 前回呼び出しからの経過秒.
        """
        cfg = self.cfg
        if target == 0.0:
            self.reset()
            return 0.0
        ff = self.feedforward(target)
        if self.state == STATE_FAULT or measured is None or dt <= 0.0:
            # 実測が無い・fault 中は開ループ（予想出力だけ）に倒す.
            return _clamp(ff, -cfg.out_max, cfg.out_max)

        sign = _sign(target)
        if sign != self._last_sign:
            # 向きが変わったら前の向きの積分は意味を持たない.
            self.integral = 0.0
            self._stuck_sec = 0.0
            self._last_sign = sign
        self.state = STATE_RUN

        err = target - measured
        u_unsat = ff + cfg.kp * err + self.integral
        saturated = abs(u_unsat) >= cfg.out_max
        # anti-windup: 飽和しているときは飽和を深める向きへは積まない.
        if not (saturated and _sign(err) == _sign(u_unsat)):
            self.integral = _clamp(self.integral + cfg.ki * err * dt,
                                   -cfg.i_max, cfg.i_max)
        u = ff + cfg.kp * err + self.integral
        # 指令と逆向きの出力は出さない（減速は 0 まで）.
        if _sign(u) != sign:
            u = 0.0
        u = _clamp(u, -cfg.out_max, cfg.out_max)

        if abs(u) >= cfg.fault_out and abs(measured) < cfg.rps_zero:
            self._stuck_sec += dt
            if self._stuck_sec >= cfg.fault_sec:
                self.state = STATE_FAULT
                self.integral = 0.0
                return _clamp(ff, -cfg.out_max, cfg.out_max)
        else:
            self._stuck_sec = 0.0
        return u


class RpsEstimator:
    """累積カウントの履歴から一定窓の平均回転数[rps]を出す.

    1周期（20ms）の差分だけだと ±1 カウントで ±10% 揺れるため、
    ``window_ms`` ぶん前のサンプルとの差で割る（50ms 窓で 0.10 m/s 時 ±4%）.
    """

    def __init__(self, counts_per_rev, window_ms=60, max_samples=16):
        self.cpr = float(counts_per_rev)
        self.window_ms = window_ms
        self.max_samples = max_samples
        self._samples = []

    def reset(self):
        """履歴を捨てる（エンコーダのリセット時に呼ぶ）."""
        self._samples = []

    def add(self, t_ms, count):
        """サンプルを追加して現在の推定値を返す（履歴不足なら None）."""
        self._samples.append((t_ms, count))
        if len(self._samples) > self.max_samples:
            self._samples.pop(0)
        # 窓より古いサンプルのうち最も新しいものを基準にする.
        base = None
        for s in self._samples:
            if t_ms - s[0] >= self.window_ms:
                base = s
            else:
                break
        if base is None:
            return None
        while self._samples and self._samples[0] is not base:
            self._samples.pop(0)
        dt_ms = t_ms - base[0]
        if dt_ms <= 0:
            return None
        return (count - base[1]) * 1000.0 / dt_ms / self.cpr


def parse_velocity_command(cmd):
    """``V,L:<rps>,R:<rps>`` を (left, right) に解析する。不正なら None."""
    if not cmd.startswith('V,'):
        return None
    body = cmd[2:]
    if not (body.startswith('L:') and ',R:' in body):
        return None
    try:
        parts = body.split(',')
        left = float(parts[0][2:])
        right = float(parts[1][2:])
    except (ValueError, IndexError):
        return None
    if left != left or right != right:   # NaN
        return None
    return left, right


def parse_config_command(cmd):
    """``VCFG,kp:0.2,ki:1.0`` をキーと値の辞書に解析する。不正なら None."""
    if not cmd.startswith('VCFG,'):
        return None
    out = {}
    for p in cmd[5:].split(','):
        if ':' not in p:
            return None
        k, v = p.split(':', 1)
        try:
            out[k.strip()] = float(v)
        except ValueError:
            return None
    return out


def telemetry_state(available, active, left, right):
    """テレメトリの ``VC:`` 欄に載せる状態文字列を返す.

    ``NA``＝モジュールが無い / ``OFF``＝速度指令を受けていない /
    ``ON``＝制御中 / ``FAULT_L`` ``FAULT_R`` ``FAULT_LR``＝フェイルセーフ発動.
    """
    if not available:
        return 'NA'
    fl = left.state == STATE_FAULT
    fr = right.state == STATE_FAULT
    if fl and fr:
        return 'FAULT_LR'
    if fl:
        return 'FAULT_L'
    if fr:
        return 'FAULT_R'
    return 'ON' if active else 'OFF'
