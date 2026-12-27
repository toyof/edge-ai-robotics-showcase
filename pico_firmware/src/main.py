"""
Pico bridge firmware
- PIO encoder (FIFO event mode, stable version)
- Motor / Servo / Optional ToF (Robust & ROS2 Friendly)
- Telemetry with ENC_L/ENC_R/DL/DR/CPS/RPS/REV
- Wheel speed control (V,L:<rps>,R:<rps>) when wheel_speed_ctrl.py is present (W-11R)
"""

import sys
import uselect
import time
import math
import rp2
import _thread
from machine import Pin, PWM, UART, I2C, ADC

# W-11R（2026-10-13）: 車輪速度の閉ループ制御。別ファイルで書き込む
# （`mpremote cp pico_firmware/src/wheel_speed_ctrl.py :`）。無ければ速度指令
# （V,...）だけを断り、従来の出力直接指定（M,...）はそのまま動く。
try:
    import wheel_speed_ctrl as wsc
    VC_AVAILABLE = True
except ImportError:
    wsc = None
    VC_AVAILABLE = False

# W-8-4b（2026-11-02）: バンパー（接触スイッチ）の純ロジック。別ファイルで書き込む
# （`mpremote cp pico_firmware/src/bumper.py :`）。無ければバンパーは使わない（BUMP:NA）.
try:
    import bumper as bp
    BUMPER_AVAILABLE = True
except ImportError:
    bp = None
    BUMPER_AVAILABLE = False

# =========================================================
# Configuration
# =========================================================

PIN_R_F = 2
PIN_R_B = 3
PIN_L_F = 4
PIN_L_B = 5

PIN_SERVO_PAN = 6
PIN_SERVO_TILT = 7

PIN_I2C_SDA = 8
PIN_I2C_SCL = 9
I2C_ID = 0
I2C_FREQ = 400_000

# --- Encoder pins ---
PIN_ENC_L_A = 10
PIN_ENC_L_B = 11
PIN_ENC_R_A = 12
PIN_ENC_R_B = 13

LSIGN = -1
RSIGN = 1

# --- Bumper (W-8-4b → W-8-4e) ---
# 4 分割の角丸バンパー。入力は 6 本（正面・角 4 つ・真後ろ）。1 入力に 2 個のタクトスイッチを
# 並列につなぐ（どちらか 1 個でも押されたら入る）。
# タクトスイッチは押すと導通する NO 型で GND へ。押されると LOW（BUMPER_ACTIVE_LOW）。
# ⚠ NO 型なので線が切れると押されても反応しない。起動時に手で押して入力を確かめること。
# ⚠ 配線したスイッチの行だけ残してから True にすること.
USE_BUMPER = False
BUMPER_ACTIVE_LOW = True
# (ビット番号, GPIO, 種類 'face'/'corner', 担当点 x[m], 担当点 y[m]、base_link 基準・左が +y)。
# ビット番号・種類・担当点はホストの robot_geometry.yaml の bumper_contact_* と同じ順・同じ値にする
# （test_bumper_logic.py が突き合わせる）.
BUMPER_SWITCHES = (
    (0, 15, 'face', 0.150, 0.0),        # 正面（2 個並列）
    (1, 14, 'corner', 0.132, 0.092),    # 前左の角（前角＋横角を並列）
    (2, 16, 'corner', 0.132, -0.092),   # 前右の角
    (3, 19, 'corner', -0.132, 0.092),   # 後左の角
    (4, 20, 'corner', -0.132, -0.092),  # 後右の角
    (5, 21, 'face', -0.150, 0.0),       # 真後ろ（2 個並列）
    # 上部バンパー（W-8-4d、形状確定後に追加）: GP22 / GP27 / GP28 が空き
)
# 左右の車輪指令を (並進, 旋回) に直すときの車輪間隔 [m]（仮）。止める向きの判定は符号だけを
# 見るので、厳密な値でなくてよい.
BUMPER_TRACK_M = 0.20
BUMPER_RELEASE_MS = 50
# GP17 / GP18 は ToF 2個のアドレス振り分け（XSHUT）用に予約（W-8-3、保留中）.

# ここは実機に合わせて後で調整
COUNTS_PER_REV_L = 988.0
COUNTS_PER_REV_R = 988.0

USE_UART = False
UART_ID = 0
UART_BAUD = 115200
PIN_UART_TX = 0
PIN_UART_RX = 1

USE_USB_STDIO = True
USE_TOF = True

WD_MS = 500

# FIFO取りこぼしを避けるため、メインループは少し短め推奨
MAIN_LOOP_SLEEP_MS = 2

BLINK_INTERVAL_MS = 500

# デバッグ時に利用
TELEMETRY_INTERVAL_MS = 100
# TELEMETRY_INTERVAL_MS = 5000

# ToF I2C read はブロッキングのため毎ループ実行せず間引く（T-22-11対策）。
# 間引かないとブロック中にサーボコマンドがバッファに溜まり、解除時にまとめて
# 適用されタレットがカクつく原因になる。
TOF_READ_INTERVAL_MS = 50

# W-5-1: バッテリー電圧はToFのような通信ブロッキングは無いが、変化が緩やかで
# 高頻度に読む理由が無いため同じ間引きパターンを流用する（1Hzで十分）。
BATTERY_READ_INTERVAL_MS = 1000

# W-11R: 速度制御ループの周期。エンコーダは core1 が 2ms ごとに吸い上げている.
VC_LOOP_MS = 20

MOTOR_PWM_FREQ = 20000
SERVO_PWM_FREQ = 50

# =========================================================
# Servo Configuration (Logical & Physical)
# =========================================================
PAN_MIN_DEG  = -80.0
PAN_MAX_DEG  =  80.0
TILT_MIN_DEG = -10.0
TILT_MAX_DEG =  40.0

PAN_INVERT  = True
TILT_INVERT = True 

PAN_OFFSET  = 2.0  
TILT_OFFSET = 0.0

CENTER_PULSE_US = 1500.0
PULSE_PER_DEG = 1000.0 / 90.0

# W-13-8: サーボは「指令した角度」より多く回る（2026-11-05 実機: pan は指令の約 1.26 倍、
# tilt は約 1.18 倍＝暫定）。実角度 ÷ 指令の比をここに書くと、欲しい角度を比で割って
# 指令し、指令＝実際の角度にそろう。**1.0 のとき補正なし（従来どおり）**。
# 実測値は camera_info の K に依存するため、物理的な角度測定で確かめてから書き換える
# （W-13-8b）。書き換えたら pan_kp も計算し直す（W-13-8c）。pan と tilt は別の値.
PAN_ACTUAL_PER_CMD = 1.0
TILT_ACTUAL_PER_CMD = 1.0

# =========================================================
# Other Configuration (ToF settings updated to meters)
# =========================================================
TOF_MIN_M = 0.1  # 10cm
TOF_MAX_M = 4.0   # 4m

ENC_PULLUP = True
ENC_L_SIGN = LSIGN
ENC_R_SIGN = RSIGN

ENC_SM_FREQ = 2_000_000

# =========================================================
# Helpers
# =========================================================

def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v

def now_ms():
    return time.ticks_ms()

# =========================================================
# Simulation mode (Issue-20 N20-2)
# =========================================================
# モーター電源が使えない状況でも、実シリアル経路・pico_bridge_node の実コード
# （デッドバンド補償・GUARD）を通したまま全スタックを検証するためのモード。
#
# 【安全設計】
#  - マーカーファイルの有無を **起動時に1回だけ読んでラッチ** する。実行時の
#    シリアルコマンドでは切り替えられない（通信化けで実モーターが回る事故を
#    構造的に排除するため）。
#  - フェイル方向は **REAL**。通常運用がファイルの存在に依存すると、ファイルが
#    消えた瞬間にロボットが動かなくなる。代わりにテレメトリへ MODE: を載せ、
#    ホスト側で「SIM と報告されていること」を確認してから実験を始める運用にする。
#  - SIM 中は set_motor() が早期 return し PWM に一切書かない。
SIM_MARKER_FILE = 'sim_mode.txt'

def _read_sim_mode():
    try:
        with open(SIM_MARKER_FILE, 'r'):
            return True
    except Exception:
        return False

SIM_MODE = _read_sim_mode()

# duty[%] → 車輪回転数[rps] の変換。実測のデッドバンド（左0.16/右0.14＝
# 正規化モーター出力、N16g）を流用する。SIM_RPS_GAIN は「デッドバンドを
# 超えた分の duty 比 1.0 あたり何 rps 回るか」で、実機データが無いため暫定値。
# モーター電源復帰後に実測して較正すること（N20-5）。
SIM_DEADBAND_L = 0.16
SIM_DEADBAND_R = 0.14
SIM_RPS_GAIN = 2.0
# 真のヨーレート計算用の車体寸法（ホスト側 wheel_odom.yaml と同値。
# 変更する場合は両方を揃えること）。
SIM_WHEEL_RADIUS = 0.033
SIM_TREAD_WIDTH = 0.270
# 観測エンコーダを真値からわざとずらす係数（1.0 = 不一致なし）。
# N19-14（車輪が真の回転の一部しか報告しない）の再現・修正検証に使う。
SIM_SLIP_FACTOR = 1.0

# 直近のモーター指令[%]（シム時の車輪回転合成に使う）
sim_last_left_pct = 0
sim_last_right_pct = 0
# シムが積み上げる「観測される」車輪回転[rev]（実カウンタの代わり）
sim_rev_l = 0.0
sim_rev_r = 0.0
sim_last_tick_ms = now_ms()
# 理想運動学から求めた真のヨーレート[rad/s]（テレメトリ WZ: で送る）
sim_true_wz = 0.0

def _sim_duty_to_rps(pct, deadband):
    """モーター指令[%]を車輪回転数[rps]へ変換する（デッドバンド付き線形）."""
    duty = abs(pct) / 100.0
    if duty <= deadband:
        return 0.0
    rps = (duty - deadband) * SIM_RPS_GAIN
    return rps if pct >= 0 else -rps

# =========================================================
# Motor setup
# =========================================================

R_F = PWM(Pin(PIN_R_F))
R_B = PWM(Pin(PIN_R_B))
L_F = PWM(Pin(PIN_L_F))
L_B = PWM(Pin(PIN_L_B))

for p in (R_F, R_B, L_F, L_B):
    p.freq(MOTOR_PWM_FREQ)
    p.duty_u16(0)

def set_motor(pwm_f, pwm_b, val_pct):
    # SIM: PWM へは一切書かない（duty_u16(0) すら書かず「触っていない」を明確に）。
    if SIM_MODE:
        return
    v = max(-100, min(100, int(val_pct)))
    duty = int(abs(v) * 65535 // 100)
    if v > 0:
        pwm_f.duty_u16(duty)
        pwm_b.duty_u16(0)
    elif v < 0:
        pwm_f.duty_u16(0)
        pwm_b.duty_u16(duty)
    else:
        pwm_f.duty_u16(0)
        pwm_b.duty_u16(0)

def set_motors(left_pct, right_pct):
    # SIM: 実際には回さないが、指令だけは記録して車輪回転の合成に使う。
    global sim_last_left_pct, sim_last_right_pct
    if SIM_MODE:
        sim_last_left_pct = max(-100, min(100, int(left_pct)))
        sim_last_right_pct = max(-100, min(100, int(right_pct)))
    set_motor(L_F, L_B, left_pct)
    set_motor(R_F, R_B, right_pct)

def stop_all_motors():
    set_motors(0, 0)

# =========================================================
# Bumper setup (W-8-4b)
# =========================================================
# 押された瞬間はハード割り込みで PWM を 0 にする（メインループは ToF の I2C 読み取りで
# 詰まることがあり、ループで見るだけだとその間は反応できない）。そのあと
# メインループの bumper_service() が、押された瞬間の動きから決めた向きの指令だけを止め続ける
# （bumper.BumperMotionLatch）.
bumper_pins = []
bumper_mask = 0          # 安定した押下マスク（押下は即時、解除は BUMPER_RELEASE_MS 後）
bumper_latched = 0       # 前回テレメトリ以降に一度でも押されたビット（短い接触の取りこぼし防止）
bumper_irq_pending = 0
bumper_debouncer = None
bumper_motion = None
# いま出している車輪指令（止める判定に使う。出力直接指定でも速度指令でも向きだけ使う）
motor_cmd_l = 0
motor_cmd_r = 0
# ホストが求めた車輪指令（バンパーで止める前）。押された瞬間の動きとして使う
bumper_req_l = 0
bumper_req_r = 0

def _bumper_irq(pin):
    # ハード割り込み: ヒープを使わないよう、フラグと PWM 書き込みだけにする.
    global bumper_irq_pending
    bumper_irq_pending = 1
    if not SIM_MODE:
        R_F.duty_u16(0)
        R_B.duty_u16(0)
        L_F.duty_u16(0)
        L_B.duty_u16(0)

BUMPER_ACTIVE = USE_BUMPER and BUMPER_AVAILABLE
if BUMPER_ACTIVE:
    try:
        import micropython
        micropython.alloc_emergency_exception_buf(100)
    except Exception:
        pass
    bumper_trigger = Pin.IRQ_FALLING if BUMPER_ACTIVE_LOW else Pin.IRQ_RISING
    for bumper_bit, bumper_pin_no, _, _, _ in BUMPER_SWITCHES:
        bumper_pin = Pin(bumper_pin_no, Pin.IN, Pin.PULL_UP)
        bumper_pin.irq(trigger=bumper_trigger, handler=_bumper_irq, hard=True)
        bumper_pins.append((bumper_bit, bumper_pin))
    bumper_n_bits = max(b for b, _, _, _, _ in BUMPER_SWITCHES) + 1
    bumper_debouncer = bp.BumperDebouncer(bumper_n_bits, BUMPER_RELEASE_MS)
    bumper_contacts = [('face', 1.0, 0.0)] * bumper_n_bits
    for bumper_bit, _, bumper_kind, bumper_x, bumper_y in BUMPER_SWITCHES:
        bumper_contacts[bumper_bit] = (bumper_kind, bumper_x, bumper_y)
    bumper_motion = bp.BumperMotionLatch(bumper_contacts)

def bumper_gate_wheels(left, right):
    """押されている入力へ押し付ける車輪指令を止める（バンパーを使わないならそのまま）."""
    if not BUMPER_ACTIVE:
        return left, right
    return bumper_motion.gate_wheels(left, right, BUMPER_TRACK_M)

# =========================================================
# Servo setup
# =========================================================

servo_pan = PWM(Pin(PIN_SERVO_PAN))
servo_tilt = PWM(Pin(PIN_SERVO_TILT))
servo_pan.freq(SERVO_PWM_FREQ)
servo_tilt.freq(SERVO_PWM_FREQ)

current_pan_deg = 0.0
current_tilt_deg = 0.0

def compensate_angle(angle, actual_per_cmd):
    """欲しい角度を、サーボへ指令する角度に直す（W-13-8）.

    サーボが指令の ``actual_per_cmd`` 倍だけ回るなら、欲しい角度をその比で割って指令する。
    比が 0 以下・非数・極端な値（0.5〜2.0 の外）のときは補正しない（従来どおりに倒す）。
    """
    if not (0.5 <= actual_per_cmd <= 2.0):
        return angle
    return angle / actual_per_cmd


def angle_to_duty_u16(angle):
    pulse_us = CENTER_PULSE_US + (angle * PULSE_PER_DEG)
    return int((pulse_us / 20000.0) * 65535.0)

def set_pan_tilt(pan_input, tilt_input):
    global current_pan_deg, current_tilt_deg
    
    pan_logical = max(PAN_MIN_DEG, min(PAN_MAX_DEG, float(pan_input)))
    tilt_logical = max(TILT_MIN_DEG, min(TILT_MAX_DEG, float(tilt_input)))
    
    current_pan_deg = pan_logical
    current_tilt_deg = tilt_logical
    
    # W-13-8: 補正は原点の補正（OFFSET）より前に掛ける（OFFSET は指令側の角度の補正）.
    pan_cmd = compensate_angle(-pan_logical if PAN_INVERT else pan_logical, PAN_ACTUAL_PER_CMD)
    tilt_cmd = compensate_angle(-tilt_logical if TILT_INVERT else tilt_logical, TILT_ACTUAL_PER_CMD)
    pan_physical = pan_cmd + PAN_OFFSET
    tilt_physical = tilt_cmd + TILT_OFFSET
    
    pan_physical = max(-90.0, min(90.0, pan_physical))
    tilt_physical = max(-90.0, min(90.0, tilt_physical))
    
    servo_pan.duty_u16(angle_to_duty_u16(pan_physical))
    servo_tilt.duty_u16(angle_to_duty_u16(tilt_physical))

set_pan_tilt(0.0, 0.0)

# =========================================================
# PIO Encoder setup (FIFO event mode)
# =========================================================

@rp2.asm_pio()
def pio_encoder_event():
    wrap_target()
    wait(0, pin, 0)
    wait(1, pin, 0)
    mov(isr, null)
    in_(pins, 2)
    push(noblock)
    wrap()

class PIOEncoder:
    def __init__(self, sm_id, pin_a_num, pin_b_num, pull_up=True):
        self.pin_a = Pin(pin_a_num, Pin.IN, Pin.PULL_UP if pull_up else None)
        self.pin_b = Pin(pin_b_num, Pin.IN, Pin.PULL_UP if pull_up else None)
        self.sm = rp2.StateMachine(
            sm_id,
            pio_encoder_event,
            freq=ENC_SM_FREQ,
            in_base=self.pin_a,
            jmp_pin=self.pin_b
        )
        self.pin_a.init(Pin.IN, Pin.PULL_UP if pull_up else None)
        self.pin_b.init(Pin.IN, Pin.PULL_UP if pull_up else None)
        self.count = 0
        self.sm.active(1)

    def poll(self):
        delta = 0
        while self.sm.rx_fifo():
            v = self.sm.get() & 0xFFFFFFFF
            b = (v >> 1) & 1
            if b == 0:
                delta += 1
            else:
                delta -= 1
        self.count += delta
        return delta

    def read(self):
        self.poll()
        return self.count

    def reset(self):
        self.sm.active(0)
        self.sm.restart()
        while self.sm.rx_fifo():
            self.sm.get()
        self.count = 0
        self.sm.active(1)

encoder_l = PIOEncoder(0, PIN_ENC_L_A, PIN_ENC_L_B, ENC_PULLUP)
encoder_r = PIOEncoder(1, PIN_ENC_R_A, PIN_ENC_R_B, ENC_PULLUP)

enc_l_count = 0
enc_r_count = 0
enc_l_last_count = 0
enc_r_last_count = 0
enc_last_cps_ms = now_ms()

enc_l_cps = 0.0
enc_r_cps = 0.0
enc_l_rps = 0.0
enc_r_rps = 0.0

# W-11R: 車輪速度制御の状態。vc_active は「直近の指令が V（速度指令）だった」.
vc_active = False
vc_target_l = 0.0
vc_target_r = 0.0
vc_rps_l = None
vc_rps_r = None
vc_last_ms = now_ms()
if VC_AVAILABLE:
    vc_cfg = wsc.SpeedControlConfig()
    vc_left = wsc.WheelSpeedController(vc_cfg)
    vc_right = wsc.WheelSpeedController(vc_cfg)
    vc_est_l = wsc.RpsEstimator(COUNTS_PER_REV_L)
    vc_est_r = wsc.RpsEstimator(COUNTS_PER_REV_R)
else:
    vc_cfg = vc_left = vc_right = vc_est_l = vc_est_r = None


def vc_stop():
    """速度制御を止めて積分を捨てる（fault のラッチは残す）."""
    global vc_active, vc_target_l, vc_target_r
    vc_active = False
    vc_target_l = 0.0
    vc_target_r = 0.0
    if VC_AVAILABLE:
        vc_left.reset()
        vc_right.reset()


def vc_tick(now):
    """VC_LOOP_MS ごとに回転数を推定し、速度制御中ならモーター出力を更新する.

    推定は速度制御中でなくても回し続ける（切り替えた瞬間から使えるように）.
    """
    global vc_last_ms, vc_rps_l, vc_rps_r
    if not VC_AVAILABLE:
        return
    dt_ms = time.ticks_diff(now, vc_last_ms)
    if dt_ms < VC_LOOP_MS:
        return
    vc_last_ms = now
    vc_rps_l = vc_est_l.add(now, enc_l_count)
    vc_rps_r = vc_est_r.add(now, enc_r_count)
    if not vc_active:
        return
    dt = dt_ms / 1000.0
    # 長く止まっていた（ToF 読み取り等でループが詰まった）ときは積分を暴れさせない.
    if dt > 0.2:
        dt = 0.2
    ul = vc_left.update(vc_target_l, vc_rps_l, dt)
    ur = vc_right.update(vc_target_r, vc_rps_r, dt)
    set_motors(int(round(ul * 100)), int(round(ur * 100)))

def service_encoders():
    global enc_l_count, enc_r_count
    if SIM_MODE:
        _sim_service_encoders()
        return
    encoder_l.poll()
    encoder_r.poll()
    enc_l_count = encoder_l.count * ENC_L_SIGN
    enc_r_count = encoder_r.count * ENC_R_SIGN

def _sim_service_encoders():
    """直近のモーター指令から車輪回転と真のヨーレートを合成する（SIM専用）.

    真値（sim_true_wz）は**スリップを掛ける前**の理想運動学から求め、
    観測エンコーダには SIM_SLIP_FACTOR を掛ける。これにより
    「IMU（真値）は正しく、車輪は過少に報告する」という N19-14 の実機の
    構図を、係数で厳密に制御しながら再現できる。
    """
    global enc_l_count, enc_r_count, sim_rev_l, sim_rev_r
    global sim_last_tick_ms, sim_true_wz

    now = now_ms()
    dt = time.ticks_diff(now, sim_last_tick_ms) / 1000.0
    sim_last_tick_ms = now
    if dt <= 0.0 or dt > 0.5:
        return

    rps_l = _sim_duty_to_rps(sim_last_left_pct, SIM_DEADBAND_L)
    rps_r = _sim_duty_to_rps(sim_last_right_pct, SIM_DEADBAND_R)

    # 真値: スリップ前の理想運動学（IMU へ渡す）
    circ = 2.0 * math.pi * SIM_WHEEL_RADIUS
    sim_true_wz = (rps_r * circ - rps_l * circ) / SIM_TREAD_WIDTH

    # 観測値: スリップを掛けた分だけカウンタへ積む（wheel_odom が見る値）
    sim_rev_l += rps_l * dt * SIM_SLIP_FACTOR
    sim_rev_r += rps_r * dt * SIM_SLIP_FACTOR
    enc_l_count = int(sim_rev_l * COUNTS_PER_REV_L)
    enc_r_count = int(sim_rev_r * COUNTS_PER_REV_R)

def reset_encoders():
    global enc_l_count, enc_r_count
    global enc_l_last_count, enc_r_last_count, enc_last_cps_ms
    global enc_l_cps, enc_r_cps, enc_l_rps, enc_r_rps
    global sim_rev_l, sim_rev_r, sim_true_wz
    # SIM でも合成カウンタを確実に巻き戻す（ENC_RESET は
    # localization 系が原点を取り直すときに使うため、取りこぼすと
    # シムだけ位置がずれ続ける）。
    sim_rev_l = 0.0
    sim_rev_r = 0.0
    sim_true_wz = 0.0
    encoder_l.reset()
    encoder_r.reset()
    enc_l_count = 0
    enc_r_count = 0
    enc_l_last_count = 0
    enc_r_last_count = 0
    enc_last_cps_ms = now_ms()
    enc_l_cps = 0.0
    enc_r_cps = 0.0
    enc_l_rps = 0.0
    enc_r_rps = 0.0
    if VC_AVAILABLE:
        vc_est_l.reset()
        vc_est_r.reset()

def update_encoder_cps():
    global enc_l_count, enc_r_count
    global enc_l_last_count, enc_r_last_count, enc_last_cps_ms
    global enc_l_cps, enc_r_cps, enc_l_rps, enc_r_rps
    # service_encoders()
    now = now_ms()
    dt_ms = time.ticks_diff(now, enc_last_cps_ms)
    if dt_ms <= 0:
        return 0, 0
    dl = enc_l_count - enc_l_last_count
    dr = enc_r_count - enc_r_last_count
    enc_l_cps = (dl * 1000.0) / dt_ms
    enc_r_cps = (dr * 1000.0) / dt_ms
    enc_l_rps = enc_l_cps / COUNTS_PER_REV_L
    enc_r_rps = enc_r_cps / COUNTS_PER_REV_R
    enc_l_last_count = enc_l_count
    enc_r_last_count = enc_r_count
    enc_last_cps_ms = now
    return dl, dr



# =========================================================
# Robust ToF setup & ROS2 Compatibility
# =========================================================

tof = None
tof_status = 'NO_TOF'
last_tof_m = float('nan') # デフォルトをNaNに
last_tof_valid = 0

if USE_TOF:
    i2c = I2C(I2C_ID, sda=Pin(PIN_I2C_SDA), scl=Pin(PIN_I2C_SCL), freq=I2C_FREQ)
    
    def init_tof():
        try:
            import vl53l0x
            sensor = vl53l0x.VL53L0X(i2c)
            return sensor, 'OK'
        except Exception:
            return None, 'TOF_INIT_ERR'
            
    tof, tof_status = init_tof()
else:
    tof_status = 'TOF_DISABLED'

def read_tof_m():
    global tof, last_tof_m, last_tof_valid, tof_status
    
    if not USE_TOF:
        return float('nan'), 0

    if tof is None:
        tof, tof_status = init_tof() # 自動復旧を試みる
        last_tof_m = float('nan')
        last_tof_valid = 0
        return last_tof_m, last_tof_valid

    try:
        mm = tof.read()
        
        # 異常値（0以下や8191等）のフィルタリング
        if mm <= 0 or mm > 8000:
            last_tof_m = float('nan')
            last_tof_valid = 0
            tof_status = 'TOF_SENSOR_ERR'
            return last_tof_m, last_tof_valid
            
        dist_m = mm / 1000.0
        
        # 範囲チェック
        if TOF_MIN_M <= dist_m <= TOF_MAX_M:
            last_tof_m = dist_m
            last_tof_valid = 1
            tof_status = 'OK'
        else:
            last_tof_m = float('nan')
            last_tof_valid = 0
            tof_status = 'TOF_RANGE_ERR'
            
    except Exception:
        # I2Cタイムアウトなどの通信エラー時は再初期化
        tof, tof_status = init_tof()
        last_tof_m = float('nan')
        last_tof_valid = 0
        tof_status = 'TOF_BUSY_ERR'
        
    return last_tof_m, last_tof_valid

# =========================================================
# Battery voltage monitoring (W-5-1, 2026-09-21 コードのみ先行実装)
# =========================================================
# 抵抗分圧式センサー（購入済み、未装備）を GPIO26/ADC0（空きピン）へ配線する想定。
# センサー仕様: 入力 DC 0-25V、「入力電圧を1/5に分圧してADCへ渡す」前提のため
# 暫定 BATTERY_DIVIDER_RATIO=5.0 とする。
# ⚠ 実配線前に必ずテスタで実測して比率を確認すること（W-5-1e、未較正）。
# 4S LiPo満充電16.8Vの場合 16.8/5=3.36V となり Pico の ADC 基準電圧3.3Vを
# わずかに超えうる——比率がこの想定より小さいと ADC ピンへ過電圧を掛ける
# リスクがあるため、W-5-1a（実配線）は本コメントの実測確認を経てから行う。
PIN_BATTERY_ADC = 26
BATTERY_DIVIDER_RATIO = 5.0  # 暫定値、未較正（W-5-1e）
ADC_REF_VOLTAGE = 3.3

battery_adc = ADC(Pin(PIN_BATTERY_ADC))
last_battery_v = float('nan')

def read_battery_voltage():
    """Read the battery pack voltage via the resistor-divider ADC.

    分圧比・逆算式は W-5-1e で実機較正するまで暫定値（未配線時は開放入力の
    ノイズを拾うだけで無意味な値になるが、下流は NaN 前提で扱うため実害はない）。
    """
    global last_battery_v
    try:
        raw_u16 = battery_adc.read_u16()
        v_at_pin = (raw_u16 / 65535.0) * ADC_REF_VOLTAGE
        last_battery_v = v_at_pin * BATTERY_DIVIDER_RATIO
    except Exception:
        last_battery_v = float('nan')
    return last_battery_v

# =========================================================
# Communication setup
# =========================================================

uart = None
if USE_UART:
    try:
        uart = UART(
            UART_ID,
            baudrate=UART_BAUD,
            tx=Pin(PIN_UART_TX),
            rx=Pin(PIN_UART_RX),
            timeout=10
        )
    except Exception:
        uart = None

spoll = uselect.poll()
if USE_USB_STDIO:
    spoll.register(sys.stdin, uselect.POLLIN)

# =========================================================
# State
# =========================================================

last_motor_cmd_ms = now_ms()
last_blink_ms = now_ms()
last_telemetry_ms = now_ms()
last_tof_read_ms = now_ms()
last_battery_read_ms = now_ms()

led = Pin("LED", Pin.OUT)
led_state = 0

is_motor_running = False
buffer = ""
status_text = "BOOT"
last_dl = 0
last_dr = 0

# W-13-10c（2026-12-16）: 受信の 1 周回あたりの上限[文字]。以前は 256 字を超えるとその
# 周回を打ち切り、溜まった分の古い側を捨てていた。周回が遅い（何もしない時点で 127ms）
# ところへ車輪 20 行/秒＋タレット 20 行/秒が来ると、1 周回で読める量が頭打ちになって
# Jetson→Pico の向きに溜まりができ、指令が 0.5〜1.3 秒遅れて実行されていた（W-13-10b）。
RX_MAX_CHARS_PER_LOOP = 1024
# 改行が来ないまま溜まった断片はゴミとして捨てる長さ[文字]。
RX_PARTIAL_MAX = 256


def command_kind(cmd):
    """受信した行の種類を返す: 'S'＝タレット、'D'＝車輪、''＝それ以外."""
    if cmd.startswith('S,'):
        return 'S'
    if cmd.startswith('V,') or cmd.startswith('M,') or cmd.startswith('L:'):
        return 'D'
    return ''


def select_commands(cmds):
    """1 周回で届いた行から実行するものを選ぶ（W-13-10c）.

    タレット（S）と車輪（V/M）は「最後の 1 行だけ」が意味を持つ（目標値の上書き）ので、
    後ろに同じ種類の行がある古い行は飛ばす。それ以外（STOP・VCFG・ENC_*・PING 等）は
    全部、届いた順のまま実行する。残した行どうしの順番は変えない.
    """
    last_s = -1
    last_d = -1
    for i, c in enumerate(cmds):
        k = command_kind(c)
        if k == 'S':
            last_s = i
        elif k == 'D':
            last_d = i
    out = []
    for i, c in enumerate(cmds):
        k = command_kind(c)
        if k == 'S' and i != last_s:
            continue
        if k == 'D' and i != last_d:
            continue
        out.append(c)
    return out


def checksum_hex(payload):
    """Return the 2-digit uppercase hex XOR checksum of `payload` (NMEA style)."""
    c = 0
    for b in payload.encode('ascii'):
        c ^= b
    return '{:02X}'.format(c)


def send_line(line):
    # N18-5 (2026-08-04): 行末に XOR チェックサム `*XX` を付ける。
    # MicroPython の USB CDC stdout は、ホストが読み遅れると行の途中でバイトを
    # 取りこぼす（アイドル時は無傷だが Jetson 側が YOLO/Nav2 で高負荷になると発生）。
    # 実機で `REV_R:6.2564` の `.` が落ちて `REV_R:62564` になり、ホストの
    # 速度・加速度計算を丸ごと汚染する事象を観測した。チェックサムがあれば
    # ホスト側が破損行を確実に捨てられる（大きさによるヒューリスティック棄却と
    # 違い、数字が1桁落ちて「もっともらしい値」になった場合も検出できる）。
    payload = line.rstrip('\n')
    line = payload + '*' + checksum_hex(payload) + '\n'
    if USE_USB_STDIO:
        try:
            sys.stdout.write(line)
        except Exception:
            pass
    if uart is not None:
        try:
            uart.write(line.encode('ascii'))
        except Exception:
            pass

# =========================================================
# Telemetry
# =========================================================

def send_telemetry(force_status=None):
    global last_dl, last_dr, bumper_latched
    global prof_loop_max_us, prof_rx_max_us, prof_tof_max_us, prof_tx_max_us
    global prof_rx_bytes, prof_loops
    status = force_status if force_status is not None else status_text
    last_dl, last_dr = update_encoder_cps()
    rev_l = enc_l_count / COUNTS_PER_REV_L
    rev_r = enc_r_count / COUNTS_PER_REV_R

    # float('nan') を安全に文字列フォーマットするための処理
    tof_str = "nan" if math.isnan(last_tof_m) else f"{last_tof_m:.3f}"
    vbat_str = "nan" if math.isnan(last_battery_v) else f"{last_battery_v:.3f}"

    send_line(
        'T,TOF_M:{},TOF_VALID:{},PAN:{:.1f},TILT:{:.1f},'
        'ENC_L:{},ENC_R:{},DL:{},DR:{},'
        'CPS_L:{:.3f},CPS_R:{:.3f},RPS_L:{:.3f},RPS_R:{:.3f},'
        'REV_L:{:.3f},REV_R:{:.3f},TS_MS:{},MODE:{},WZ:{:.4f},'
        'VBAT:{},VC:{},C1:{}/{},PROF:{}/{}/{}/{}/{}/{},BUMP:{},STATUS:{}'.format(
            tof_str, last_tof_valid,
            current_pan_deg, current_tilt_deg,
            enc_l_count, enc_r_count,
            last_dl, last_dr,
            enc_l_cps, enc_r_cps,
            enc_l_rps, enc_r_rps,
            rev_l, rev_r,
            now_ms(),
            'SIM' if SIM_MODE else 'REAL',
            sim_true_wz,
            vbat_str,
            wsc.telemetry_state(VC_AVAILABLE, vc_active, vc_left, vc_right)
            if VC_AVAILABLE else 'NA',
            # W-11R-5: core1（エンコーダ吸い上げ）の生存と例外の累計.
            int(enc_core1_alive), enc_core1_errors,
            # W-8-4b: 前回送信以降に押されたビット（今押されている分を含む）。NA＝使っていない.
            # W-13-10c: 前回送信以降のループ最長・受信処理最長・ToF 読み最長・
            # 前回テレメトリ送信の所要[ms]、受信バイト数、ループ回数.
            prof_loop_max_us // 1000, prof_rx_max_us // 1000,
            prof_tof_max_us // 1000, prof_tx_max_us // 1000,
            prof_rx_bytes, prof_loops,
            (bumper_latched | bumper_mask) if BUMPER_ACTIVE else 'NA',
            status
        )
    )
    bumper_latched = bumper_mask
    prof_loop_max_us = 0
    prof_rx_max_us = 0
    prof_tof_max_us = 0
    prof_rx_bytes = 0
    prof_loops = 0

# =========================================================
# Command handlers / Main Loop
# =========================================================

def handle_motor_cmd(cmd):
    global last_motor_cmd_ms, is_motor_running, status_text
    global motor_cmd_l, motor_cmd_r, bumper_req_l, bumper_req_r
    body = cmd[2:] if cmd.startswith('M,') else cmd
    if not (body.startswith('L:') and ',R:' in body):
        return False
    try:
        parts = body.split(',')
        l_val = clamp(int(parts[0].replace('L:', '')), -100, 100)
        r_val = clamp(int(parts[1].replace('R:', '')), -100, 100)
        # W-8-4e: 押されたバンパーへ押し付ける指令は止める（離れる動きは通す）.
        bumper_req_l, bumper_req_r = l_val, r_val
        gated_l, gated_r = bumper_gate_wheels(l_val, r_val)
        # W-11R: 出力直接指定が来たら速度制御を降りる（ホストが切り替えた）.
        vc_stop()
        set_motors(gated_l, gated_r)
        motor_cmd_l, motor_cmd_r = gated_l, gated_r
        last_motor_cmd_ms = now_ms()
        is_motor_running = (gated_l != 0 or gated_r != 0)
        status_text = 'BUMP_BLOCK' if (gated_l, gated_r) != (l_val, r_val) else 'OK'
        return True
    except Exception:
        status_text = 'BAD_MOTOR_CMD'
        return False

def handle_velocity_cmd(cmd):
    """W-11R: 速度指令 ``V,L:<rps>,R:<rps>`` と ``VCFG,...`` / ``VC_RESET``."""
    global last_motor_cmd_ms, is_motor_running, status_text
    global vc_active, vc_target_l, vc_target_r
    global motor_cmd_l, motor_cmd_r, bumper_req_l, bumper_req_r
    if cmd == 'VC_RESET':
        if VC_AVAILABLE:
            vc_left.clear_fault()
            vc_right.clear_fault()
        status_text = 'VC_RESET_OK'
        return True
    if cmd.startswith('VCFG,'):
        if not VC_AVAILABLE:
            status_text = 'NO_VC'
            return True
        kv = wsc.parse_config_command(cmd)
        if kv is None:
            status_text = 'BAD_VCFG'
            return True
        unknown = vc_cfg.update(**kv)
        status_text = 'VCFG_OK' if not unknown else 'VCFG_UNKNOWN'
        return True
    if not cmd.startswith('V,'):
        return False
    if not VC_AVAILABLE:
        # 速度制御を持たない Pico では止める（ホストは VC:NA を見て M へ戻る）.
        vc_stop()
        stop_all_motors()
        is_motor_running = False
        status_text = 'NO_VC'
        return True
    parsed = wsc.parse_velocity_command(cmd)
    if parsed is None:
        status_text = 'BAD_VEL_CMD'
        return True
    vc_target_l, vc_target_r = parsed
    # W-8-4e: 押されたバンパーへ押し付ける目標は止める.
    bumper_req_l, bumper_req_r = vc_target_l, vc_target_r
    vc_target_l, vc_target_r = bumper_gate_wheels(vc_target_l, vc_target_r)
    motor_cmd_l, motor_cmd_r = vc_target_l, vc_target_r
    vc_active = True
    last_motor_cmd_ms = now_ms()
    is_motor_running = (vc_target_l != 0.0 or vc_target_r != 0.0)
    if not is_motor_running:
        vc_left.reset()
        vc_right.reset()
        set_motors(0, 0)
    status_text = 'BUMP_BLOCK' if (vc_target_l, vc_target_r) != parsed else 'OK'
    return True


def handle_servo_cmd(cmd):
    global status_text
    if not cmd.startswith('S,'):
        return False
    try:
        kv = {}
        for p in cmd[2:].split(','):
            if ':' in p:
                k, v = p.split(':', 1)
                kv[k.strip().upper()] = v.strip()
        if 'P' not in kv or 'T' not in kv:
            status_text = 'BAD_SERVO_CMD'
            return False
        set_pan_tilt(float(kv['P']), float(kv['T']))
        status_text = 'OK'
        return True
    except Exception:
        status_text = 'BAD_SERVO_CMD'
        return False

def handle_encoder_cmd(cmd):
    global status_text, ENC_L_SIGN, ENC_R_SIGN
    if cmd == 'ENC_RESET':
        reset_encoders()
        status_text = 'ENC_RESET_OK'
        return True
    if not cmd.startswith('ENC_CFG,'):
        return False
    try:
        kv = {}
        for p in cmd[len('ENC_CFG,'):].split(','):
            if ':' in p:
                k, v = p.split(':', 1)
                kv[k.strip().upper()] = v.strip()
        if 'LSIGN' in kv:
            ENC_L_SIGN = -1 if int(kv['LSIGN']) < 0 else 1
        if 'RSIGN' in kv:
            ENC_R_SIGN = -1 if int(kv['RSIGN']) < 0 else 1
        # service_encoders()
        status_text = 'ENC_CFG_OK'
        return True
    except Exception:
        status_text = 'ENC_CFG_ERR'
        return False

def handle_stop_cmd(cmd):
    global is_motor_running, status_text, motor_cmd_l, motor_cmd_r
    global bumper_req_l, bumper_req_r
    if cmd in ('STOP', 'X', 'MOTOR_STOP'):
        vc_stop()
        stop_all_motors()
        is_motor_running = False
        motor_cmd_l, motor_cmd_r = 0, 0
        bumper_req_l, bumper_req_r = 0, 0
        status_text = 'STOPPED'
        return True
    return False

def bumper_service(now):
    """W-8-4e: スイッチを読み、押された入力へ押し付けていたら止める（メインループから毎周期）.

    押された瞬間の動きは、ホストが求めた指令（bumper_req_*、止める前の値）を使う——
    割り込みで PWM は既に 0 なので、実際の出力からは動きが分からないため.
    """
    global bumper_mask, bumper_latched, bumper_irq_pending
    global is_motor_running, status_text, motor_cmd_l, motor_cmd_r
    if not BUMPER_ACTIVE:
        return
    raw_mask = 0
    pressed_level = 0 if BUMPER_ACTIVE_LOW else 1
    for bit, pin in bumper_pins:
        if pin.value() == pressed_level:
            raw_mask |= 1 << bit
    bumper_mask = bumper_debouncer.update(raw_mask, now, time.ticks_diff)
    bumper_latched |= bumper_mask
    bumper_irq_pending = 0
    req_v, req_w = bp.wheels_to_vw(bumper_req_l, bumper_req_r, BUMPER_TRACK_M)
    bumper_motion.update(bumper_mask, req_v, req_w)
    if bumper_motion.blocks_wheels(motor_cmd_l, motor_cmd_r, BUMPER_TRACK_M):
        vc_stop()
        stop_all_motors()
        is_motor_running = False
        motor_cmd_l, motor_cmd_r = 0, 0
        status_text = 'BUMP_STOP'
        send_telemetry(force_status='BUMP_STOP')

def process_command(cmd):
    if handle_motor_cmd(cmd):
        return
    if handle_velocity_cmd(cmd):
        return
    if handle_servo_cmd(cmd):
        return
    if handle_encoder_cmd(cmd):
        return
    if handle_stop_cmd(cmd):
        return
    if cmd == 'PING':
        send_telemetry(force_status='PONG')
        return
    send_telemetry(force_status='UNKNOWN_CMD')

# =========================================================
# Core 1 専任タスク（エンコーダの高速吸い上げ）
# =========================================================
enc_core1_beats = 0
# W-11R-5（2026-10-14）: core1 で service_encoders() が投げた例外の累計。
# 例外でスレッドを終わらせず、次の周期で吸い上げを続ける（テレメトリ C1 欄）.
enc_core1_errors = 0

def encoder_core1_task():
    global enc_core1_beats, enc_core1_errors
    while True:
        try:
            service_encoders()
        except Exception:
            # カウントは PIOEncoder.count に積まれているので、次の周期で
            # enc_*_count を計算し直せば取りこぼしは出ない.
            enc_core1_errors = (enc_core1_errors + 1) & 0xFFFFFF
        # core0 側の生存監視用ハートビート（下記 enc_core1_alive 判定で使う）
        enc_core1_beats = (enc_core1_beats + 1) & 0xFFFFFF
        time.sleep_ms(2) # 2ミリ秒ごとに確実に吸い上げる

# W-11R-5（2026-10-14）: core1 起動後に core0 がモジュールのグローバルを新しく
# 作らないよう、メインループで使う名前を起動前にすべて作っておく。
# rp2 の MicroPython は GIL なしで2コアを動かすため、core0 がグローバル辞書へ
# 名前を足して辞書が作り直される瞬間に core1 が名前を引くと、定義済みの
# 名前でも NameError になる（2026-10-14 実機: core1 が ENC_R_SIGN の NameError で
# 即死し、core0 の肩代わりでカウントを約9割取りこぼしていた）。
# test_main_thread_safety.py がこの不変条件を固定している.
enc_core1_last_beats = 0
enc_core1_check_ms = 0
# W-13-10c: 受信のまとめ読みと区間ごとの所要時間（テレメトリ PROF 欄）.
rx_chars = None
cmds = None
t_loop0 = 0
t_sec0 = 0
t_dur = 0
prof_loop_max_us = 0
prof_rx_max_us = 0
prof_tof_max_us = 0
prof_tx_max_us = 0
prof_rx_bytes = 0
prof_loops = 0
now = 0
elapsed = 0
raw = None
ch = ''
lines = None
line = ''
cmd = ''

# ToFなどの初期化がすべて終わった後、メインループに入る直前でコア1を起動
enc_core1_alive = False
try:
    _thread.start_new_thread(encoder_core1_task, ())
    enc_core1_alive = True
except Exception:
    # スレッド起動に失敗した場合は core0 が肩代わりする（下のメインループ参照）
    enc_core1_alive = False

enc_core1_last_beats = enc_core1_beats
enc_core1_check_ms = now_ms()

# 初回テレメトリ
send_telemetry(force_status='BOOT')
status_text = 'IDLE'

while True:
    t_loop0 = time.ticks_us()
    t_sec0 = t_loop0
    if uart is not None and uart.any():
        try:
            raw = uart.read()
            if raw:
                buffer += raw.decode('ascii')
        except Exception:
            pass

    if USE_USB_STDIO and spoll.poll(0):
        # W-13-10c: 1 文字ずつ文字列を作り直さず、届いている分（上限あり）をまとめて読む。
        # 上限を超えた分は捨てずに次の周回で読む.
        try:
            rx_chars = []
            while len(rx_chars) < RX_MAX_CHARS_PER_LOOP and spoll.poll(0):
                ch = sys.stdin.read(1)
                if not ch:
                    break
                rx_chars.append(ch)
            prof_rx_bytes += len(rx_chars)
            buffer += ''.join(rx_chars)
        except Exception:
            pass

    if '\n' in buffer or '\r' in buffer:
        lines = buffer.replace('\r', '\n').split('\n')
        buffer = lines.pop()
        cmds = []
        for line in lines:
            cmd = line.strip()
            if cmd:
                cmds.append(cmd)
        for cmd in select_commands(cmds):
            process_command(cmd)
    if len(buffer) > RX_PARTIAL_MAX:
        buffer = ''
    t_dur = time.ticks_diff(time.ticks_us(), t_sec0)
    if t_dur > prof_rx_max_us:
        prof_rx_max_us = t_dur

    # W-8-4b: バンパー（押された方向へ進んでいたら止める。押した瞬間は割り込みで既に止めている）
    bumper_service(now_ms())

    # ToFとエンコーダの定期更新（ToFはブロッキングI/Oのため間引く。T-22-11対策）
    now = now_ms()
    if time.ticks_diff(now, last_tof_read_ms) >= TOF_READ_INTERVAL_MS:
        t_sec0 = time.ticks_us()
        read_tof_m()
        t_dur = time.ticks_diff(time.ticks_us(), t_sec0)
        if t_dur > prof_tof_max_us:
            prof_tof_max_us = t_dur
        last_tof_read_ms = now

    # バッテリー電圧の定期更新（W-5-1、1Hz間引き）
    if time.ticks_diff(now, last_battery_read_ms) >= BATTERY_READ_INTERVAL_MS:
        read_battery_voltage()
        last_battery_read_ms = now

    # N18-5 (2026-08-04): エンコーダの吸い上げは core1 に一本化する。
    # 以前は core1（2ms毎）と core0（このループ）の両方から service_encoders() を
    # 呼んでおり、同一の PIO FIFO を2コアが同時に drain し、かつ
    # `PIOEncoder.count += delta` の read-modify-write が競合してカウントを
    # 取りこぼしうる状態だった（じわじわ効く odom ドリフト要因）。
    # core1 が停止した場合だけ core0 が肩代わりする（ハートビートで判定）。
    if time.ticks_diff(now, enc_core1_check_ms) >= 100:
        enc_core1_alive = (enc_core1_beats != enc_core1_last_beats)
        enc_core1_last_beats = enc_core1_beats
        enc_core1_check_ms = now
    if not enc_core1_alive:
        service_encoders()

    # W-11R: 速度制御（推定は常時、出力更新は速度指令中のみ）.
    vc_tick(now_ms())

    elapsed = time.ticks_diff(now_ms(), last_motor_cmd_ms)
    if is_motor_running and elapsed > WD_MS:
        vc_stop()
        stop_all_motors()
        is_motor_running = False
        motor_cmd_l, motor_cmd_r = 0, 0
        bumper_req_l, bumper_req_r = 0, 0
        status_text = 'WD_STOP'
        send_telemetry(force_status='WD_STOP')

    now = now_ms()
    if time.ticks_diff(now, last_telemetry_ms) >= TELEMETRY_INTERVAL_MS:
        t_sec0 = time.ticks_us()
        send_telemetry()
        prof_tx_max_us = time.ticks_diff(time.ticks_us(), t_sec0)
        last_telemetry_ms = now

    if time.ticks_diff(now, last_blink_ms) >= BLINK_INTERVAL_MS:
        led_state = 0 if led_state else 1
        led.value(led_state)
        last_blink_ms = now

    time.sleep_ms(MAIN_LOOP_SLEEP_MS)
    t_dur = time.ticks_diff(time.ticks_us(), t_loop0)
    if t_dur > prof_loop_max_us:
        prof_loop_max_us = t_dur
    prof_loops += 1
