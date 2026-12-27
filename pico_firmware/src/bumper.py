"""bumper.py — バンパー（接触スイッチ）の純ロジック（W-8-4b → W-8-4e、2026-11-13）.

Pico の main.py から import して使う。MicroPython と CPython の両方で動くよう、
標準の算術だけで書く（dataclass / typing を使わない）。ホストの pytest
（`pico_firmware/test/test_bumper.py`）でこのファイルをそのまま検証する。

入力は 6 本（W-8-4e。4 分割の角丸バンパー、hardware/chassis/bumper/README.md）:

    ビット  名前                 種類     スイッチ
    0       front                face     正面の 2 個（並列）
    1       corner_front_left    corner   前角＋横角（並列）
    2       corner_front_right   corner   同上
    3       corner_rear_left     corner   後角＋横角（並列）
    4       corner_rear_right    corner   同上
    5       rear                 face     真後ろの 2 個（並列）

配線（タクトスイッチ＝押すと導通する NO 型）:
    3.3V ─[プルアップ]─┬─ GPIO
                       └─ スイッチ（NO）─ GND

    普段は開いていて GPIO は HIGH。押されると LOW（``active_low``）。
    **NO 型なので、線が切れると押されても反応しない**（当面は起動時に手で押して確かめる）。

止める規則（どの入力も同じ。ホストの bumper_logic.py と同じ考え方）:

- 入力ごとに「当たりうる面の法線（外向き）」の候補を持つ。面（face）は前後の 1 つ、
  角（corner）は前後の向きと横の向きの 2 つ（どちらに当たったかスイッチでは分からない）。
- 押された瞬間の動き（並進 v と旋回 w）で、どの法線へ押し付けていたかを決める。
  法線 n への押し付けの速さは ``v*n_x + w*(x*n_y - y*n_x)``（x, y は担当点）。
  押し付けていた法線だけを「有効」にする。どれも押し付けていなければ（止まっていた
  ＝外から当てられた）候補を全部有効にする（安全側）。
- 押されている間は、有効な法線へ押し付ける指令を止める。旋回だけ・並進だけを残して
  通るなら残す（離れる動きを殺さない）。離れたら有効な法線を忘れる.

押下は即時（安全側は速く）、解除は ``release_ms`` 連続で戻ってから（チャタリング対策）。
"""

DEFAULT_RELEASE_MS = 50

KIND_FACE = 'face'
KIND_CORNER = 'corner'

# 押し付けの速さがこれ以下なら「押し付けていない」とみなす（指令の丸め誤差を吸収）.
PUSH_EPS = 1e-6


class BumperDebouncer:
    """スイッチ群の生の読み値（マスク）から、安定したマスクを作る.

    - 立ち上がり（押された）は即座に反映する。
    - 立ち下がり（離れた）は ``release_ms`` 連続で離れていたら反映する。
    """

    def __init__(self, n_bits, release_ms=DEFAULT_RELEASE_MS):
        self._n = int(n_bits)
        self._release_ms = int(release_ms)
        self._stable = 0
        # ビットごとに「離れたのを最初に見た時刻」。None は離れていない.
        self._release_since = [None] * self._n

    @property
    def stable(self):
        return self._stable

    def update(self, raw_mask, now_ms, ticks_diff=None):
        """生のマスクを1回分取り込み、安定マスクを返す.

        ``ticks_diff`` は時刻の差を取る関数（MicroPython の ``time.ticks_diff``
        はラップアラウンドを考慮する）。省略時は単純な引き算.
        """
        diff = ticks_diff if ticks_diff is not None else _plain_diff
        raw = int(raw_mask)
        for i in range(self._n):
            bit = 1 << i
            if raw & bit:
                self._stable |= bit
                self._release_since[i] = None
            elif self._stable & bit:
                since = self._release_since[i]
                if since is None:
                    self._release_since[i] = now_ms
                elif diff(now_ms, since) >= self._release_ms:
                    self._stable &= ~bit
                    self._release_since[i] = None
        return self._stable


def _plain_diff(a, b):
    return a - b


def _sign(value):
    return 1.0 if value > 0 else -1.0


def candidate_normals(kind, x, y):
    """担当点で当たりうる面の外向き法線（単位ベクトル）の候補.

    面（face）は前後の 1 つ。角（corner）は前後と横の 2 つ.
    """
    axis = (_sign(x), 0.0)
    if kind == KIND_CORNER:
        return [axis, (0.0, _sign(y))]
    if kind == KIND_FACE:
        return [axis]
    raise ValueError('bumper kind は face か corner: {}'.format(kind))


def push_rate(x, y, normal, v, w):
    """担当点 (x, y) が法線 ``normal`` の向きへ押し付ける速さ（正＝押し付けている）."""
    nx, ny = normal
    return v * nx + w * (x * ny - y * nx)


def wheels_to_vw(left, right, track):
    """左右の車輪指令から (並進, 旋回)。左旋回（右輪が速い）で旋回が正."""
    return (left + right) * 0.5, (right - left) / track


def vw_to_wheels(v, w, track):
    """(並進, 旋回) から左右の車輪指令."""
    half = w * track * 0.5
    return v - half, v + half


class BumperMotionLatch:
    """押された瞬間の動きから止める向きを決め、押されている間それを守る.

    ``contacts`` はビット順の ``(kind, x, y)`` の並び（main.py の ``BUMPER_SWITCHES``
    から作る）.
    """

    def __init__(self, contacts):
        self._contacts = [(str(k), float(x), float(y)) for k, x, y in contacts]
        self._active = [None] * len(self._contacts)   # ビットごとの有効な法線の並び
        self._prev_mask = 0

    def update(self, mask, v, w):
        """安定マスクを取り込む。立ち上がったビットは、いまの動き (v, w) で有効な法線を決める."""
        mask = int(mask)
        for i, (kind, x, y) in enumerate(self._contacts):
            bit = 1 << i
            if mask & bit:
                if not (self._prev_mask & bit):
                    cands = candidate_normals(kind, x, y)
                    pushed = [n for n in cands if push_rate(x, y, n, v, w) > PUSH_EPS]
                    self._active[i] = pushed if pushed else cands
            else:
                self._active[i] = None
        self._prev_mask = mask

    def blocks(self, v, w):
        """指令 (v, w) が、押されている入力の有効な法線へ押し付けるか."""
        for i, (_, x, y) in enumerate(self._contacts):
            normals = self._active[i]
            if not normals:
                continue
            for n in normals:
                if push_rate(x, y, n, v, w) > PUSH_EPS:
                    return True
        return False

    def gate(self, v, w):
        """押し付ける指令を止める。並進だけ・旋回だけを落として通るならそれを返す.

        旋回を残す方（並進を 0）を先に試す——その場旋回で離れられることが多いため.
        """
        if not self.blocks(v, w):
            return v, w
        if not self.blocks(v * 0, w):
            return v * 0, w
        if not self.blocks(v, w * 0):
            return v, w * 0
        return v * 0, w * 0

    def gate_wheels(self, left, right, track):
        """左右の車輪指令に ``gate`` を当てる。整数の指令は整数で返す（出力 % 用）."""
        v, w = wheels_to_vw(left, right, track)
        gv, gw = self.gate(v, w)
        if (gv, gw) == (v, w):
            return left, right
        gl, gr = vw_to_wheels(gv, gw, track)
        if isinstance(left, int) and isinstance(right, int):
            return int(round(gl)), int(round(gr))
        return gl, gr

    def blocks_wheels(self, left, right, track):
        """いま出している車輪指令が、押されている入力へ押し付けるか."""
        v, w = wheels_to_vw(left, right, track)
        return self.blocks(v, w)
