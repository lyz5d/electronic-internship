"""
2026 工训智能小车 — 车载端主控固件 (PY_YSU_F411 / STM32F411CEU6)
==================================================================
已实测确定的 1 对 1 零并线最终硬件接线（车端无 OLED，由手柄 OLED + 手机网页监控）：
  1. L298N（4 口独立 OUT1..4 + GND，单向正转 + 左右独立 PWM 差速；拔掉 ENA/ENB 黑跳帽）：
       OUT1 (IN1=B15) = 右后电机, OUT2 (IN2=B14) = 右前电机 -> 右侧共用 ENA=B5 (TIM3 PWM)
       OUT3 (IN3=B13) = 左前电机, OUT4 (IN4=B12) = 左后电机 -> 左侧共用 ENB=A8 (TIM1 PWM)
       电机另一端统一接 L298N GND；2×18650 (7.4~8.4V) 接 L298N +12V/GND，+5V/GND 供主板 5V/G
  2. 蓝牙从机 YSU_CAR（MAC=14260000026E, ROLE=0, BTMODE=0, 9600bps, www.hc01.com V1.2）：
       3.3V -> 右1(3V3), GND -> 右3(G), RXD -> A2(UART2_TX), TXD -> A3(UART2_RX)
       支持「手柄 YSU_CTRL + 手机 Web BLE」双连接并发收发
  3. 超声波 US-100（GPIO 计时模式，背面无跳帽，Trig >= 20us，采样周期 100ms + 中值滤波）：
       VCC -> 右2(3V3), GND -> 右4(G), Trig -> A9, Echo -> A10
  4. 陀螺仪 MPU-6500（0x68, WHO_AM_I=0x70）：
       VCC -> 左2(5V 板载LDO), GND -> 右5(G), SCL -> B6, SDA -> B7
  5. 无源蜂鸣器：
       VCC -> 顶2(3V3), GND -> 顶3(GND), BEEP -> B9 (TIM11 PWM)
  6. 板载按键 K0 (A0)：短按循环切模式 (J/I/P)，长按 >=1s 陀螺仪水平标零
     板载 LED (C13)：低电平点亮

蓝牙协议汇总（BTMODE=0，严格三模式互斥）：
  - 手机 -> 小车（FFE1 原始 ASCII，支持无换行）：
      切模式(任意模式可用): M (轮切) / MJ (摇杆) / MI (体感) / MP (手机)
      运动控制(仅 P 模式):  F (前进) / L (左转) / R (右转) / S (急停) / + (+10%) / - (-10%)
      辅助功能:             K (开关 30cm 跟随) / Z (水平标零) / B (鸣笛) / ? (帮助)
  - 手柄 -> 小车（与 firmware/12_remote_controller/main.py 完全对齐）：
      H:C,<M>,<thr>,<str>,<gear>,<flw> / H:M,<M> / H:E
  - 小车 -> 手柄 & 手机（4Hz 遥测 + 事件回执）：
      T:<M>,<pitch>,<roll>,<spd>,<dist>,<alarm>,<flw>   (alarm: SAFE/PITCH/ROLL/OBST)
      M:<J|I|P> / OK:MODE=JOY|IMU|PHONE / OK:SPD=<n> / OK:FLW=<0|1> / LOCKED:MODE=...
"""

import math
import time
from machine import Pin, PWM, SoftI2C, UART, time_pulse_us

# ======================== 可调参数区（现场标定只改这里） ========================
MODES = ("J", "I", "P")
MODE_NAMES = {"J": "JOY", "I": "IMU", "P": "PHONE"}

# 电机与差速参数（OUT1..4 + GND 单向正转）
PWM_FREQ_HZ = 1000
MIN_RUN_DUTY = 30        # 非零最低起步占空比 (%)，防止低速嗡嗡不转
LEFT_TRIM = 1.00         # 左右轮直行微调系数（偏左调大 LEFT_TRIM，偏右调大 RIGHT_TRIM）
RIGHT_TRIM = 1.00
PHONE_SPD_DEFAULT = 55   # 手机模式默认油门 (%)
PHONE_SPD_MIN = 35
PHONE_SPD_MAX = 100
PHONE_SPD_STEP = 10
PHONE_TURN_INNER = 0.0   # 手机 L/R 转向时内侧轮占空比比例（0.0=最紧单边差速，0.2=柔和弧线转弯）

# 过桥姿态报警阈值（单位：度，带回差防抖）
PITCH_ALARM_DEG = 14.0   # 情况1：直行过桥俯仰角超限触发
PITCH_CLEAR_DEG = 10.5
ROLL_ALARM_DEG = 12.0    # 情况2：单边桥翻滚角超限触发
ROLL_CLEAR_DEG = 8.5
# 若 MPU-6500 安装方向旋转 90° 或正负相反，改下面三个符号即可
IMU_SWAP_PR = False
IMU_PITCH_SIGN = 1.0
IMU_ROLL_SIGN = 1.0

# 超声波 US-100 避障掉头 & 30cm 跟随参数
US_SAMPLE_MS = 100       # 实测 >= 80ms 才稳定，取 100ms
OBST_STOP_CM = 18.0      # 前方 <= 18cm 判定障碍物过近，停车并掉头
OBST_CONFIRM_HITS = 2    # 连续 2 次 <= 阈值才触发掉头，防单次毛刺误触发
UTURN_STOP_MS = 260      # 掉头前先急停稳车时长
UTURN_TURN_MS = 1150     # 差速掉头 180° 时长（现场按地面摩擦力微调）
UTURN_PWM = 75           # 掉头单侧驱动占空比 (%)
UTURN_COOLDOWN_MS = 700  # 掉头后防立刻重触发冷却时间

FOLLOW_STOP_CM = 14.0    # 跟随安全停距（<14cm 停）
FOLLOW_MAX_CM = 35.0     # 跟随最远捕获距（14~35cm 跟踪移动目标）
FOLLOW_MIN_PWM = 38
FOLLOW_MAX_PWM = 62

# 蓝牙与看门狗参数
BT_TX_GAP_MS = 45        # hc01 V1.2 (9600bps) 两次 AT+SEND 最小间隔
TEL_PERIOD_MS = 250      # 遥测推送频率 4Hz
REMOTE_TIMEOUT_MS = 1200 # 摇杆/体感丢包超过 1.2s 自动归零刹车


# ======================== L298N 四驱单向差速驱动 ========================
class MotorDriver:
    """
    OUT1(IN1=B15)=右后, OUT2(IN2=B14)=右前 -> ENA=B5 (TIM3)
    OUT3(IN3=B13)=左前, OUT4(IN4=B12)=左后 -> ENB=A8 (TIM1)
    电机另一端统一接 L298N GND，单向正转 + 左右独立 PWM 差速转向。
    """

    def __init__(self):
        self.in1 = Pin("B15", Pin.OUT, value=0)  # 右后
        self.in2 = Pin("B14", Pin.OUT, value=0)  # 右前
        self.in3 = Pin("B13", Pin.OUT, value=0)  # 左前
        self.in4 = Pin("B12", Pin.OUT, value=0)  # 左后

        self.ena = PWM(Pin("B5"), freq=PWM_FREQ_HZ, duty_u16=0)  # 右侧 PWM
        self.enb = PWM(Pin("A8"), freq=PWM_FREQ_HZ, duty_u16=0)  # 左侧 PWM

        self.cur_l = 0
        self.cur_r = 0
        self.stop()

    @staticmethod
    def _pct_to_u16(pct, trim):
        if pct <= 0:
            return 0, 0
        p = int(max(MIN_RUN_DUTY, min(100, pct)) * trim)
        p = max(0, min(100, p))
        return p, int(p * 65535 // 100)

    def set_wheels(self, left_pct, right_pct):
        lp, l_u16 = self._pct_to_u16(left_pct, LEFT_TRIM)
        rp, r_u16 = self._pct_to_u16(right_pct, RIGHT_TRIM)

        if l_u16 > 0:
            self.in3.high()
            self.in4.high()
            self.enb.duty_u16(l_u16)
        else:
            self.enb.duty_u16(0)
            self.in3.low()
            self.in4.low()

        if r_u16 > 0:
            self.in1.high()
            self.in2.high()
            self.ena.duty_u16(r_u16)
        else:
            self.ena.duty_u16(0)
            self.in1.low()
            self.in2.low()

        self.cur_l = lp
        self.cur_r = rp

    def stop(self):
        self.ena.duty_u16(0)
        self.enb.duty_u16(0)
        self.in1.low()
        self.in2.low()
        self.in3.low()
        self.in4.low()
        self.cur_l = 0
        self.cur_r = 0

    def avg_speed(self):
        return (self.cur_l + self.cur_r) // 2


def mix_diff_wheels(thr, steer):
    """手柄/体感比例差速混控：thr ∈ [0..100], steer ∈ [-100..+100]"""
    if thr <= 0 and abs(steer) < 12:
        return 0, 0
    if thr <= 0:
        mag = max(MIN_RUN_DUTY + 5, min(100, abs(steer)))
        if steer < 0:
            return 0, mag  # 左转：停左轮、转右轮
        return mag, 0      # 右转：转左轮、停右轮
    s = steer / 100.0
    if s < 0:
        l_pwm = int(thr * (1.0 - 0.90 * abs(s)))
        r_pwm = thr
    elif s > 0:
        l_pwm = thr
        r_pwm = int(thr * (1.0 - 0.90 * s))
    else:
        l_pwm = r_pwm = thr
    return max(0, l_pwm), max(0, r_pwm)


# ======================== 非阻塞无源蜂鸣器 (B9 / TIM11) ========================
class Buzzer:
    def __init__(self, pin_name="B9"):
        self.pwm = PWM(Pin(pin_name), freq=2000, duty_u16=0)
        self.stop_ms = 0
        self.last_alarm_ms = 0
        self.alarm_toggle = False

    def beep(self, freq=2000, dur_ms=80, duty=24000):
        try:
            self.pwm.freq(int(freq))
            self.pwm.duty_u16(int(duty))
            self.stop_ms = time.ticks_add(time.ticks_ms(), dur_ms)
        except Exception:
            pass

    def update(self, now, alarm):
        if self.stop_ms and time.ticks_diff(now, self.stop_ms) >= 0:
            self.pwm.duty_u16(0)
            self.stop_ms = 0

        if alarm == "SAFE":
            return
        # 按报警类型区分音调与节拍（不覆盖短提示音）
        if alarm == "OBST":
            period = 240
            if time.ticks_diff(now, self.last_alarm_ms) >= period:
                self.last_alarm_ms = now
                self.beep(2850, 120, 28000)
        elif alarm == "ROLL":
            period = 320
            if time.ticks_diff(now, self.last_alarm_ms) >= period:
                self.last_alarm_ms = now
                self.alarm_toggle = not self.alarm_toggle
                self.beep(2450 if self.alarm_toggle else 1750, 140, 26000)
        elif alarm == "PITCH":
            period = 400
            if time.ticks_diff(now, self.last_alarm_ms) >= period:
                self.last_alarm_ms = now
                self.beep(2150, 140, 25000)


# ======================== US-100 超声波测距 (GPIO 计时模式) ========================
class US100:
    def __init__(self, trig_pin="A9", echo_pin="A10"):
        self.trig = Pin(trig_pin, Pin.OUT, value=0)
        self.echo = Pin(echo_pin, Pin.IN)
        self.recent = []
        self.dist_cm = None
        self.last_ms = time.ticks_add(time.ticks_ms(), -US_SAMPLE_MS)
        self.fail_cnt = 0

    def _measure_raw(self):
        self.trig.low()
        time.sleep_us(5)
        self.trig.high()
        time.sleep_us(25)  # 实测需 >= 20us 稳定触发
        self.trig.low()
        us = time_pulse_us(self.echo, 1, 25000)  # 最长等 25ms (~4.2m)
        if us <= 0:
            return None
        cm = us * 0.0343 / 2.0
        if cm < 2.0 or cm > 400.0:
            return None
        return cm

    def update(self, now):
        """每隔 US_SAMPLE_MS(100ms) 测距并做 3 点中值滤波，有新有效值返回 True"""
        if time.ticks_diff(now, self.last_ms) < US_SAMPLE_MS:
            return False
        self.last_ms = now
        raw = self._measure_raw()
        if raw is None:
            self.fail_cnt += 1
            if self.fail_cnt >= 3:
                self.dist_cm = None
                self.recent = []
            return True
        self.fail_cnt = 0
        self.recent.append(raw)
        if len(self.recent) > 3:
            self.recent.pop(0)
        s = sorted(self.recent)
        self.dist_cm = s[len(s) // 2]
        return True

    def dist_int(self):
        if self.dist_cm is None:
            return 999
        return int(round(self.dist_cm))


# ======================== MPU-6500 六轴姿态解算 (B6/B7) ========================
class MPU6500:
    def __init__(self, scl_pin="B6", sda_pin="B7", addr=0x68):
        self.i2c = SoftI2C(scl=Pin(scl_pin), sda=Pin(sda_pin), freq=400_000)
        self.addr = addr
        self.ok = False
        self.gx_off = 0.0
        self.gy_off = 0.0
        self.pitch0 = 0.0
        self.roll0 = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.last_ms = time.ticks_ms()
        self._wake()

    def _wake(self):
        try:
            devs = self.i2c.scan()
            if self.addr not in devs:
                self.ok = False
                print("[IMU] B6/B7 未扫描到 0x68, 发现:", [hex(d) for d in devs])
                return
            who = self.i2c.readfrom_mem(self.addr, 0x75, 1)[0]
            self.i2c.writeto_mem(self.addr, 0x6B, b"\x00")  # 唤醒
            time.sleep_ms(30)
            self.i2c.writeto_mem(self.addr, 0x1A, b"\x03")  # DLPF 44Hz 滤除电机震动
            self.i2c.writeto_mem(self.addr, 0x1B, b"\x00")  # Gyro ±250 dps
            self.i2c.writeto_mem(self.addr, 0x1C, b"\x08")  # Accel ±4g
            self.ok = True
            print("[IMU] MPU-6500 就绪, WHO_AM_I =", hex(who))
        except Exception as e:
            self.ok = False
            print("[IMU] 初始化异常:", e)

    @staticmethod
    def _s16(hi, lo):
        v = (hi << 8) | lo
        return v - 65536 if v & 0x8000 else v

    def _read_raw(self):
        buf = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
        ax = self._s16(buf[0], buf[1]) / 8192.0
        ay = self._s16(buf[2], buf[3]) / 8192.0
        az = self._s16(buf[4], buf[5]) / 8192.0
        gx = self._s16(buf[8], buf[9]) / 131.0
        gy = self._s16(buf[10], buf[11]) / 131.0
        return ax, ay, az, gx, gy

    @staticmethod
    def _acc_angles(ax, ay, az):
        p = math.atan2(ay, math.sqrt(ax * ax + az * az)) * 57.2958
        r = math.atan2(-ax, az) * 57.2958
        if IMU_SWAP_PR:
            p, r = r, p
        return p * IMU_PITCH_SIGN, r * IMU_ROLL_SIGN

    def calibrate(self, samples=30):
        if not self.ok:
            return
        sgx = sgy = sp = sr = 0.0
        cnt = 0
        for _ in range(samples):
            try:
                ax, ay, az, gx, gy = self._read_raw()
                p, r = self._acc_angles(ax, ay, az)
                sgx += gx
                sgy += gy
                sp += p
                sr += r
                cnt += 1
            except Exception:
                pass
            time.sleep_ms(10)
        if cnt > 0:
            self.gx_off = sgx / cnt
            self.gy_off = sgy / cnt
            self.pitch0 = sp / cnt
            self.roll0 = sr / cnt
            self.pitch = 0.0
            self.roll = 0.0
            self.last_ms = time.ticks_ms()
            print(
                "[IMU] 水平标零完成: p0={:.1f} r0={:.1f}".format(self.pitch0, self.roll0)
            )

    def zero_attitude(self):
        """将当前车身姿态设为水平零点（供 K0 长按 1s 或手机 Z 指令调用）"""
        if not self.ok:
            return
        self.calibrate(samples=12)

    def update(self, now):
        if not self.ok:
            return False
        try:
            ax, ay, az, gx, gy = self._read_raw()
        except Exception:
            self._wake()
            return False

        dt = time.ticks_diff(now, self.last_ms) / 1000.0
        self.last_ms = now
        if dt <= 0 or dt > 0.25:
            dt = 0.02

        gx -= self.gx_off
        gy -= self.gy_off
        if IMU_SWAP_PR:
            gx, gy = gy, gx
        gx *= IMU_PITCH_SIGN
        gy *= IMU_ROLL_SIGN

        p_acc, r_acc = self._acc_angles(ax, ay, az)
        p_acc -= self.pitch0
        r_acc -= self.roll0

        # 0.88 陀螺仪 + 0.12 加速度计：抑制电机高频抖动且不漂移
        self.pitch = 0.88 * (self.pitch + gx * dt) + 0.12 * p_acc
        self.roll = 0.88 * (self.roll + gy * dt) + 0.12 * r_acc
        return True


# ======================== 蓝牙从机双连通信 (YSU_CAR, BTMODE=0) ========================
class CarBT:
    def __init__(self):
        self.uart = UART(2, baudrate=9600, timeout=0)  # A2=TX->RXD, A3=RX->TXD
        self.buf = b""
        self.handles = set()
        self.ctrl_handle = None
        self.phone_handles = set()
        self.tx_queue = []         # [(is_prio, raw_bytes), ...]
        self.last_tx_ms = 0
        self.queue_adv()

    def queue_adv(self):
        """保持从机可广播，允许手柄与手机同时连接"""
        cmd = b"AT+ADV=1"
        if not any(item[1] == cmd for item in self.tx_queue):
            self.tx_queue.insert(0, (True, cmd))

    def send_to(self, handle, payload, prio=True):
        if not handle:
            return
        raw = "AT+SEND={},{},{}".format(handle, len(payload), payload).encode()
        if prio:
            # 高优事件回执/模式同步插在普通遥测前，并控制队列长度防积压
            if len(self.tx_queue) > 16:
                self.tx_queue = [x for x in self.tx_queue if x[0]][-8:]
            self.tx_queue.append((True, raw))
        else:
            # 遥测帧：若队列已有待发项则跳过本帧，绝不阻塞实时回复
            if len(self.tx_queue) <= 2:
                self.tx_queue.append((False, raw))

    def broadcast(self, payload, prio=True):
        for h in sorted(self.handles):
            self.send_to(h, payload, prio=prio)

    def pump_tx(self, now):
        """非阻塞节拍发送 UART AT 指令，避免 9600bps 下粘包丢帧"""
        if not self.tx_queue:
            return
        if time.ticks_diff(now, self.last_tx_ms) < BT_TX_GAP_MS:
            return
        # 优先取队列中第一条高优命令
        idx = 0
        for i, item in enumerate(self.tx_queue):
            if item[0]:
                idx = i
                break
        _, raw = self.tx_queue.pop(idx)
        try:
            self.uart.write(raw)
        except Exception:
            pass
        self.last_tx_ms = now

    def poll(self):
        """解析 UART 收到的连接事件与数据帧，返回 [(ev_type, handle, payload), ...]"""
        events = []
        n = self.uart.any()
        if n:
            data = self.uart.read(n)
            if data:
                self.buf += data
                if len(self.buf) > 768:
                    self.buf = self.buf[-384:]

        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            s = line.strip().decode("utf-8", "ignore")
            if not s:
                continue
            if s.startswith("IM_CONN:"):
                h = s.split(":", 1)[1].strip()[:4]
                self.handles.add(h)
                self.queue_adv()
                print("[BT] 设备接入 handle =", h, "在线:", sorted(self.handles))
                events.append(("CONN", h, ""))
            elif s.startswith("IM_DISC:"):
                h = s.split(":", 1)[1].strip()[:4]
                self.handles.discard(h)
                self.phone_handles.discard(h)
                if self.ctrl_handle == h:
                    self.ctrl_handle = None
                self.queue_adv()
                print("[BT] 设备断开 handle =", h, "剩余:", sorted(self.handles))
                events.append(("DISC", h, ""))
            elif s.startswith("DATA:"):
                # 格式: DATA:0000,012,<payload>
                parts = s.split(",", 2)
                if len(parts) == 3:
                    h = parts[0].split(":", 1)[1].strip()[:4]
                    payload = parts[2].strip()
                    self.handles.add(h)
                    if payload:
                        events.append(("DATA", h, payload))
        return events


# ======================== 车载主控循环 ========================
def main():
    led = Pin("C13", Pin.OUT, Pin.PULL_NONE)
    led.low()  # 上电校准期间常亮

    btn_k0 = Pin("A0", Pin.IN, Pin.PULL_UP)
    motors = MotorDriver()
    buz = Buzzer("B9")
    us = US100("A9", "A10")
    imu = MPU6500("B6", "B7", 0x68)
    bt = CarBT()

    if imu.ok:
        imu.calibrate(30)

    buz.beep(2200, 90)
    led.high()

    # 核心状态（三模式严格互斥：J=摇杆 / I=体感 / P=手机）
    mode = "J"
    follow = 0
    last_remote_flw = 0

    # 手柄指令缓冲
    remote_thr = 0
    remote_str = 0
    last_remote_rx_ms = 0
    last_mode_sync_ms = 0

    # 手机指令缓冲（支持按住走/点按保持）
    phone_cmd = "S"       # 'S' | 'F' | 'L' | 'R'
    phone_spd = PHONE_SPD_DEFAULT

    # 过桥报警（带回差）
    pitch_alarm = False
    roll_alarm = False
    alarm = "SAFE"

    # 超声波避障掉头状态机
    obst_hits = 0
    obst_near = False
    uturn_phase = 0       # 0=空闲, 1=急停稳车, 2=差速掉头
    uturn_ts = 0
    uturn_cooldown_until = 0

    # 按键 K0 短/长按状态
    k0_down = False
    k0_press_ms = 0
    k0_long_fired = False

    last_tel_ms = 0
    last_stat_ms = 0
    last_imu_ms = 0

    def set_mode(new_mode, src, reply_handle=None):
        nonlocal mode, remote_thr, remote_str, phone_cmd, uturn_phase
        if new_mode not in MODES:
            return
        mode = new_mode
        # 切换模式瞬间立刻停车并清空另一通道动作，严格保证互斥安全
        remote_thr = 0
        remote_str = 0
        phone_cmd = "S"
        uturn_phase = 0
        motors.stop()

        idx = MODES.index(mode)
        buz.beep(1500 + idx * 420, 90)
        print("[MODE] -> {} (来源: {})".format(MODE_NAMES[mode], src))

        # 广播模式同步给所有在线设备（手柄 + 手机）
        bt.broadcast("M:" + mode, prio=True)
        if reply_handle:
            bt.send_to(reply_handle, "OK:MODE=" + MODE_NAMES[mode], prio=True)
        else:
            for ph in sorted(bt.phone_handles):
                bt.send_to(ph, "OK:MODE=" + MODE_NAMES[mode], prio=True)

    def handle_phone_cmd(h, raw_text):
        nonlocal phone_cmd, phone_spd, follow, uturn_phase
        bt.phone_handles.add(h)
        cmd = raw_text.strip().upper()
        if not cmd:
            return

        # 1. 模式切换（任意模式下均可生效）
        if cmd == "M":
            nxt = MODES[(MODES.index(mode) + 1) % len(MODES)]
            set_mode(nxt, "PHONE_M", reply_handle=h)
            return
        if cmd in ("MJ", "MI", "MP"):
            set_mode(cmd[1], "PHONE_" + cmd, reply_handle=h)
            return

        # 2. 辅助功能（任意模式可用）
        if cmd == "K":
            follow = 0 if follow else 1
            if not follow:
                motors.stop()
            buz.beep(2600 if follow else 1200, 80)
            bt.send_to(h, "OK:FLW={}".format(follow), prio=True)
            print("[FOLLOW] 30cm 跟随 =", follow)
            return
        if cmd == "Z":
            motors.stop()
            imu.zero_attitude()
            buz.beep(2400, 110)
            bt.send_to(h, "OK:ZERO", prio=True)
            return
        if cmd == "B":
            buz.beep(1900, 160)
            bt.send_to(h, "OK:BEEP", prio=True)
            return
        if cmd == "?":
            bt.send_to(h, "OK:M/MJ/MI/MP,F/L/R/S,+/-,K,Z,B", prio=True)
            return

        # 3. 运动控制（严格仅 P 模式生效！）
        if cmd in ("F", "L", "R", "S", "+", "-"):
            if mode != "P":
                phone_cmd = "S"
                bt.send_to(h, "LOCKED:MODE=" + MODE_NAMES[mode], prio=True)
                return

            if cmd == "S":
                phone_cmd = "S"
                uturn_phase = 0
                if follow:
                    follow = 0
                    bt.send_to(h, "OK:FLW=0", prio=True)
                motors.stop()
            elif cmd in ("F", "L", "R"):
                # 手动接管方向时，如在跟随则先退出跟随避免抢控制权
                if follow:
                    follow = 0
                    bt.send_to(h, "OK:FLW=0", prio=True)
                phone_cmd = cmd
            elif cmd == "+":
                phone_spd = min(PHONE_SPD_MAX, phone_spd + PHONE_SPD_STEP)
                bt.send_to(h, "OK:SPD={}".format(phone_spd), prio=True)
            elif cmd == "-":
                phone_spd = max(PHONE_SPD_MIN, phone_spd - PHONE_SPD_STEP)
                bt.send_to(h, "OK:SPD={}".format(phone_spd), prio=True)
            return

    def handle_remote_cmd(h, payload, now):
        nonlocal remote_thr, remote_str, last_remote_rx_ms, last_mode_sync_ms
        nonlocal follow, last_remote_flw, uturn_phase
        bt.ctrl_handle = h
        bt.phone_handles.discard(h)

        if payload.startswith("H:C,"):
            f = payload[4:].split(",")
            if len(f) >= 5:
                try:
                    m = f[0].strip()
                    thr = max(0, min(100, int(f[1])))
                    st_v = max(-100, min(100, int(f[2])))
                    r_flw = 1 if int(f[4]) else 0
                except Exception:
                    return

                # 仅在手柄侧跟随开关发生边沿变化时同步，避免覆盖手机 K 键
                if r_flw != last_remote_flw:
                    last_remote_flw = r_flw
                    follow = r_flw
                    buz.beep(2600 if follow else 1200, 70)

                if mode in ("J", "I") and m == mode:
                    remote_thr = thr
                    remote_str = st_v
                    last_remote_rx_ms = now
                elif m != mode:
                    # 车端模式已由手机或 K0 变更，主动把车端权威模式回推给手柄
                    if time.ticks_diff(now, last_mode_sync_ms) >= 600:
                        last_mode_sync_ms = now
                        bt.send_to(h, "M:" + mode, prio=True)
        elif payload.startswith("H:M,"):
            nm = payload[4:5].upper()
            set_mode(nm, "REMOTE")
        elif payload == "H:E":
            remote_thr = 0
            remote_str = 0
            follow = 0
            uturn_phase = 0
            motors.stop()
            buz.beep(1000, 150)
            print("[ESTOP] 收到手柄急停 H:E")

    print("[SYS] 智能小车车载主控已启动！默认模式: JOY, 手机默认油门: {}%".format(phone_spd))

    while True:
        now = time.ticks_ms()

        # 1. 处理蓝牙收发事件
        for ev, h, payload in bt.poll():
            if ev == "CONN":
                bt.send_to(h, "M:" + mode, prio=True)
                buz.beep(2500, 70)
            elif ev == "DISC":
                if bt.ctrl_handle is None and mode in ("J", "I"):
                    remote_thr = 0
                    remote_str = 0
                if not bt.phone_handles and mode == "P":
                    phone_cmd = "S"
                buz.beep(900, 110)
            elif ev == "DATA":
                if payload.startswith("H:"):
                    handle_remote_cmd(h, payload, now)
                else:
                    handle_phone_cmd(h, payload)

        bt.pump_tx(now)

        # 2. 板载按键 K0 (A0)：短按切模式，长按 >=1s 陀螺仪水平标零
        k0_pressed = (btn_k0.value() == 0)
        if k0_pressed and not k0_down:
            k0_down = True
            k0_press_ms = now
            k0_long_fired = False
        elif k0_pressed and k0_down and not k0_long_fired:
            if time.ticks_diff(now, k0_press_ms) >= 1000:
                k0_long_fired = True
                motors.stop()
                imu.zero_attitude()
                buz.beep(2600, 180)
                print("[K0] 长按 1s -> 陀螺仪水平标零完成")
        elif not k0_pressed and k0_down:
            held = time.ticks_diff(now, k0_press_ms)
            k0_down = False
            if not k0_long_fired and held >= 35:
                nxt = MODES[(MODES.index(mode) + 1) % len(MODES)]
                set_mode(nxt, "K0")

        # 3. 更新 MPU-6500 (50Hz) 与过桥俯仰 / 单边桥翻滚双报警
        if time.ticks_diff(now, last_imu_ms) >= 20:
            last_imu_ms = now
            if imu.ok and imu.update(now):
                ap = abs(imu.pitch)
                ar = abs(imu.roll)
                if not pitch_alarm and ap >= PITCH_ALARM_DEG:
                    pitch_alarm = True
                elif pitch_alarm and ap <= PITCH_CLEAR_DEG:
                    pitch_alarm = False

                if not roll_alarm and ar >= ROLL_ALARM_DEG:
                    roll_alarm = True
                elif roll_alarm and ar <= ROLL_CLEAR_DEG:
                    roll_alarm = False

        # 4. 更新 US-100 超声波测距 (100ms 周期 + 3 点中值滤波)
        if us.update(now):
            if us.dist_cm is not None and us.dist_cm <= OBST_STOP_CM:
                obst_hits = min(10, obst_hits + 1)
            else:
                obst_hits = 0
            obst_near = (obst_hits >= OBST_CONFIRM_HITS)

        # 5. 手柄信号超时保护（1.2s 未收到控制包自动刹车）
        if mode in ("J", "I") and (remote_thr > 0 or remote_str != 0):
            if time.ticks_diff(now, last_remote_rx_ms) > REMOTE_TIMEOUT_MS:
                remote_thr = 0
                remote_str = 0

        # 6. 计算本周期预期底盘运动 & 避障掉头 / 30cm 跟随仲裁
        want_forward = False
        des_l = 0
        des_r = 0

        if follow:
            # 附加功能：前方 30cm 移动物体跟随（14~35cm 跟踪，过近停车）
            d = us.dist_cm
            if d is not None and FOLLOW_STOP_CM <= d <= FOLLOW_MAX_CM:
                ratio = (d - FOLLOW_STOP_CM) / (FOLLOW_MAX_CM - FOLLOW_STOP_CM)
                f_pwm = int(FOLLOW_MIN_PWM + ratio * (FOLLOW_MAX_PWM - FOLLOW_MIN_PWM))
                des_l = des_r = f_pwm
            else:
                des_l = des_r = 0
        elif mode in ("J", "I"):
            des_l, des_r = mix_diff_wheels(remote_thr, remote_str)
            want_forward = (remote_thr > 0)
        elif mode == "P":
            if phone_cmd == "F":
                des_l = des_r = phone_spd
                want_forward = True
            elif phone_cmd == "L":
                des_l = int(phone_spd * PHONE_TURN_INNER)
                des_r = phone_spd
            elif phone_cmd == "R":
                des_l = phone_spd
                des_r = int(phone_spd * PHONE_TURN_INNER)
            else:
                des_l = des_r = 0

        # 避障自动停车掉头状态机（非跟随模式下，前进遇近障立即停车并掉头）
        if uturn_phase == 0:
            if (not follow) and obst_near and want_forward and time.ticks_diff(now, uturn_cooldown_until) >= 0:
                uturn_phase = 1
                uturn_ts = now
                motors.stop()
                print("[OBST] 前方障碍 {:.1f}cm -> 停车并自动掉头！".format(us.dist_cm or 0.0))
        elif uturn_phase == 1:
            des_l = des_r = 0
            if time.ticks_diff(now, uturn_ts) >= UTURN_STOP_MS:
                uturn_phase = 2
                uturn_ts = now
        elif uturn_phase == 2:
            # 单向差速原地掉头（左轮正转、右轮停止 -> 绕右轮顺时针掉头 180°）
            des_l = UTURN_PWM
            des_r = 0
            if time.ticks_diff(now, uturn_ts) >= UTURN_TURN_MS:
                uturn_phase = 0
                uturn_cooldown_until = time.ticks_add(now, UTURN_COOLDOWN_MS)
                des_l = des_r = 0
                if mode == "P":
                    phone_cmd = "S"  # 掉头后自动归零等待下一次手机指令
                print("[OBST] 自动掉头完成，恢复控制")

        motors.set_wheels(des_l, des_r)

        # 7. 汇总最高优先级报警状态并驱动蜂鸣器 & LED
        if uturn_phase > 0 or (obst_near and not follow) or (follow and us.dist_cm is not None and us.dist_cm <= 10.0):
            alarm = "OBST"
        elif pitch_alarm and roll_alarm:
            # 同时超限时按超限比例更高者上报
            alarm = "ROLL" if (abs(imu.roll) / ROLL_ALARM_DEG >= abs(imu.pitch) / PITCH_ALARM_DEG) else "PITCH"
        elif roll_alarm:
            alarm = "ROLL"
        elif pitch_alarm:
            alarm = "PITCH"
        else:
            alarm = "SAFE"

        buz.update(now, alarm)
        if alarm != "SAFE":
            led.value(0 if (now // 120) % 2 == 0 else 1)
        elif bt.handles:
            led.low()
        else:
            led.value(0 if (now // 500) % 2 == 0 else 1)

        # 8. 定时广播遥测帧 (4Hz) 给手柄 & 手机
        if bt.handles and time.ticks_diff(now, last_tel_ms) >= TEL_PERIOD_MS:
            last_tel_ms = now
            tel = "T:{},{:+.1f},{:+.1f},{},{},{},{}".format(
                mode,
                imu.pitch,
                imu.roll,
                motors.avg_speed(),
                us.dist_int(),
                alarm,
                1 if follow else 0,
            )
            bt.broadcast(tel, prio=False)

        # 9. 串口诊断打印 (2Hz)
        if time.ticks_diff(now, last_stat_ms) >= 500:
            last_stat_ms = now
            print(
                "[CAR] M={} L/R={:3d}/{:3d}% P={:+.1f} R={:+.1f} D={}cm ALM={} FLW={} BT={}".format(
                    MODE_NAMES[mode],
                    motors.cur_l,
                    motors.cur_r,
                    imu.pitch,
                    imu.roll,
                    us.dist_int(),
                    alarm,
                    follow,
                    sorted(bt.handles),
                )
            )

        time.sleep_ms(10)


if __name__ == "__main__":
    main()
