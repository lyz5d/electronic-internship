"""
2026 工训智能小车 — 双摇杆 + 陀螺仪无线遥控手柄固件 (PY_YSU_F411)
==================================================================
硬件接线（全 3V3 / 板载 LDO 安全供电，支持洞洞板并线 & 粗接直插自动兼容）：
  1. 蓝牙主模块 YSU_CTRL (ROLE=1, BTMODE=0, 9600):
       3.3V -> 右1(3V3), GND -> 右3(G), TXD -> 右14(A3), RXD -> 右15(A2)
  2. 左摇杆 HW-504 #1（油门 + 档位 + 定速锁，必须接 3V3！）：
       +5V -> 右2(3V3), GND -> 右4(G), VRy -> 右8(B1), VRx -> 右9(B0), SW -> 右6(B10)
  3. 右摇杆 HW-504 #2（转向 + 切模式 + 跟随/急停，必须接 3V3！）：
       +5V -> 顶2(3V3), GND -> 右5(G), VRx -> 右11(A6), VRy -> 右16(A1), SW -> 左4(B12)
  4. OLED 0.96 寸 (SSD1306, 0x3C):
       VCC -> 左1(5V或3V3), GND -> 左3(G), SCL -> 左17(B6), SDA -> 左18(B7)
  5. MPU-6500 陀螺仪 (0x68，自动兼容三种总线):
       - 手柄终版双总线（默认优先）：独立 SoftI2C B9(SCL) / B8(SDA)
       - 洞洞板并线接法：与 OLED 共用 B6(SCL) / B7(SDA)
       - 粗接免并线接法：B8(SCL) / B5(SDA)
  6. 无源蜂鸣器（选接）：
       BEEP -> B5(TIM3_CH2，手柄终版)（老版曾用 B9）, VCC -> 3V3, GND -> G
  7. 板载按键 K0 (PA0) 与板载 LED (PC13)：免接线

蓝牙通信协议（与小车端 YSU_CAR 14260000026E 配套，BTMODE=0）：
  上行（手柄 -> 小车）：
    H:C,<M>,<thr>,<str>,<gear>,<flw>   控制帧（M=J/I/P, thr=0..100, str=-100..100, gear=1..5, flw=0/1）
    H:M,<M>                            模式切换事件（M=J/I/P）
    H:E                                急停/鸣笛事件
  下行（小车 -> 手柄）：
    T:<M>,<pitch>,<roll>,<spd>,<dist>,<alarm>,<flw>  遥测监视帧
    M:<J|I|P>                          小车模式同步（例如手机 APP 切换了模式）
"""

import math
import time
from machine import ADC, Pin, PWM, SoftI2C, UART

try:
    from ssd1306 import SSD1306_I2C
except ImportError:
    SSD1306_I2C = None

# ======================== 配置常量 ========================
CAR_MAC = "14260000026E"  # YSU_CAR 从机 MAC

MODES = ("J", "I", "P")  # J=双摇杆, I=陀螺仪体感, P=手机蓝牙
MODE_NAMES = {"J": "JOY", "I": "IMU", "P": "PHN"}
GEARS = (40, 55, 70, 85, 100)  # 5 档油门上限 (%)

# 摇杆方向极性（若推上变成往下，将对应符号改为 -1）
LY_SIGN = -1  # HW-504 常见前推 ADC 减小，若方向相反改 +1
LX_SIGN = 1
RX_SIGN = 1
RY_SIGN = -1

DEADZONE_JOY = 0.14     # 摇杆中位死区 (14%)
IMU_DEAD_DEG = 12.0     # 体感倾角死区 (±12°)
IMU_MAX_DEG = 40.0      # 满舵/满油门倾角 (40°)
SHAKE_G_THRESH = 1.15   # 甩手切模式加速度突变阈值 (|a|-1g > 1.15g)
SHAKE_COOLDOWN_MS = 1600


# ======================== 非阻塞蜂鸣器 ========================
class Buzzer:
    def __init__(self, pin_name="B5"):
        self.pwm = PWM(Pin(pin_name), freq=2000, duty_u16=0)
        self.stop_ms = 0

    def beep(self, freq=1800, dur_ms=60):
        try:
            self.pwm.freq(int(freq))
            self.pwm.duty_u16(24000)
            self.stop_ms = time.ticks_add(time.ticks_ms(), dur_ms)
        except Exception:
            pass

    def update(self, now):
        if self.stop_ms and time.ticks_diff(now, self.stop_ms) >= 0:
            self.pwm.duty_u16(0)
            self.stop_ms = 0


# ======================== 修复版 MPU-6500（无漂移互补滤波） ========================
class MPU6500:
    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        self.ok = False
        self.gx_off = 0.0
        self.gy_off = 0.0
        self.gz_off = 0.0
        self.pitch0 = 0.0
        self.roll0 = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.amag = 1.0
        self.last_ms = time.ticks_ms()
        self._wake()

    def _wake(self):
        try:
            who = self.i2c.readfrom_mem(self.addr, 0x75, 1)[0]
            self.i2c.writeto_mem(self.addr, 0x6B, b"\x00")  # 退出休眠
            time.sleep_ms(30)
            self.i2c.writeto_mem(self.addr, 0x1A, b"\x03")  # DLPF 44Hz 抗抖滤波
            self.i2c.writeto_mem(self.addr, 0x1B, b"\x00")  # Gyro ±250 dps
            self.i2c.writeto_mem(self.addr, 0x1C, b"\x08")  # Accel ±4g (方便测甩手!)
            self.ok = True
            print("[IMU] MPU-6500 就绪, WHO_AM_I =", hex(who))
        except Exception as e:
            self.ok = False
            print("[IMU] 初始化失败:", e)

    @staticmethod
    def _s16(hi, lo):
        v = (hi << 8) | lo
        return v - 65536 if v & 0x8000 else v

    def _read_raw(self):
        buf = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
        # ±4g => 8192 LSB/g; ±250 dps => 131 LSB/(°/s)
        ax = self._s16(buf[0], buf[1]) / 8192.0
        ay = self._s16(buf[2], buf[3]) / 8192.0
        az = self._s16(buf[4], buf[5]) / 8192.0
        gx = self._s16(buf[8], buf[9]) / 131.0
        gy = self._s16(buf[10], buf[11]) / 131.0
        gz = self._s16(buf[12], buf[13]) / 131.0
        return ax, ay, az, gx, gy, gz

    def calibrate(self, samples=30):
        if not self.ok:
            return
        sgx = sgy = sgz = sp = sr = 0.0
        cnt = 0
        for _ in range(samples):
            try:
                ax, ay, az, gx, gy, gz = self._read_raw()
                sgx += gx
                sgy += gy
                sgz += gz
                sp += math.atan2(ay, math.sqrt(ax * ax + az * az)) * 57.2958
                sr += math.atan2(-ax, az) * 57.2958
                cnt += 1
            except Exception:
                pass
            time.sleep_ms(10)
        if cnt > 0:
            self.gx_off = sgx / cnt
            self.gy_off = sgy / cnt
            self.gz_off = sgz / cnt
            self.pitch0 = sp / cnt
            self.roll0 = sr / cnt
            self.pitch = 0.0
            self.roll = 0.0
            self.last_ms = time.ticks_ms()
            print(
                "[IMU] 零点校准完成: p0={:.1f} r0={:.1f} g_off=({:.1f},{:.1f})".format(
                    self.pitch0, self.roll0, self.gx_off, self.gy_off
                )
            )

    def zero_attitude(self):
        """将当前手持姿态记为水平零点"""
        if not self.ok:
            return
        try:
            ax, ay, az, _, _, _ = self._read_raw()
            self.pitch0 = math.atan2(ay, math.sqrt(ax * ax + az * az)) * 57.2958
            self.roll0 = math.atan2(-ax, az) * 57.2958
            self.pitch = 0.0
            self.roll = 0.0
        except Exception:
            pass

    def update(self, now):
        if not self.ok:
            return False
        try:
            ax, ay, az, gx, gy, gz = self._read_raw()
        except Exception:
            self._wake()
            return False

        dt = time.ticks_diff(now, self.last_ms) / 1000.0
        self.last_ms = now
        if dt <= 0 or dt > 0.25:
            dt = 0.02

        # 正确轴向匹配：pitch(ay) 配 gx，roll(-ax) 配 gy，并减掉零偏
        gx -= self.gx_off
        gy -= self.gy_off
        pitch_acc = math.atan2(ay, math.sqrt(ax * ax + az * az)) * 57.2958 - self.pitch0
        roll_acc = math.atan2(-ax, az) * 57.2958 - self.roll0

        # 0.85 陀螺仪 + 0.15 加速度计：响应顺滑且永不漂移
        self.pitch = 0.85 * (self.pitch + gx * dt) + 0.15 * pitch_acc
        self.roll = 0.85 * (self.roll + gy * dt) + 0.15 * roll_acc
        self.amag = math.sqrt(ax * ax + ay * ay + az * az)
        return True


# ======================== 双摇杆管理 ========================
class DualJoystick:
    def __init__(self):
        # 左摇杆: VRy=B1(油门), VRx=B0(档位), SW=B10(定速锁)
        self.ly = ADC(Pin("B1"))
        self.lx = ADC(Pin("B0"))
        self.sw1 = Pin("B10", Pin.IN, Pin.PULL_UP)

        # 右摇杆: VRx=A6(转向), VRy=A1(跟随/急停), SW=B12(切模式)
        self.rx = ADC(Pin("A6"))
        self.ry = ADC(Pin("A1"))
        self.sw2 = Pin("B12", Pin.IN, Pin.PULL_UP)

        self.mid_ly = 32768
        self.mid_lx = 32768
        self.mid_rx = 32768
        self.mid_ry = 32768
        self.left_gnd_err = False
        self.right_gnd_err = False
        self.calibrate()

    def calibrate(self, samples=16):
        sly = slx = srx = sry = 0
        for _ in range(samples):
            sly += self.ly.read_u16()
            slx += self.lx.read_u16()
            srx += self.rx.read_u16()
            sry += self.ry.read_u16()
            time.sleep_ms(5)
        self.mid_ly = sly // samples
        self.mid_lx = slx // samples
        self.mid_rx = srx // samples
        self.mid_ry = sry // samples
        # 若两轴同时逼近 65535 说明摇杆 GND 虚接或未接，用默认中位防止误动作
        if self.mid_ly > 62000 and self.mid_lx > 62000:
            self.left_gnd_err = True
            self.mid_ly = self.mid_lx = 32768
            print("[JOY] 警告: 左摇杆读数满偏(>62000)，请检查左摇杆 GND/3V3 接线！")
        if self.mid_rx > 62000 and self.mid_ry > 62000:
            self.right_gnd_err = True
            self.mid_rx = self.mid_ry = 32768
            print("[JOY] 警告: 右摇杆读数满偏(>62000)，请检查右摇杆 GND/3V3 接线！")
        print(
            "[JOY] 中位校准: L=({},{}) R=({},{})".format(
                self.mid_lx, self.mid_ly, self.mid_rx, self.mid_ry
            )
        )

    @staticmethod
    def _norm(val, mid, sign):
        d = (val - mid) / 30000.0 * sign
        if d > 1.0:
            d = 1.0
        elif d < -1.0:
            d = -1.0
        if abs(d) < DEADZONE_JOY:
            return 0.0
        # 扣除死区后重新平滑映射到 0..1
        mag = (abs(d) - DEADZONE_JOY) / (1.0 - DEADZONE_JOY)
        return mag if d > 0 else -mag

    def read(self):
        v_ly = self.ly.read_u16()
        v_lx = self.lx.read_u16()
        v_rx = self.rx.read_u16()
        v_ry = self.ry.read_u16()

        self.left_gnd_err = v_ly > 64500 and v_lx > 64500
        self.right_gnd_err = v_rx > 64500 and v_ry > 64500

        ly = 0.0 if self.left_gnd_err else self._norm(v_ly, self.mid_ly, LY_SIGN)
        lx = 0.0 if self.left_gnd_err else self._norm(v_lx, self.mid_lx, LX_SIGN)
        rx = 0.0 if self.right_gnd_err else self._norm(v_rx, self.mid_rx, RX_SIGN)
        ry = 0.0 if self.right_gnd_err else self._norm(v_ry, self.mid_ry, RY_SIGN)
        return lx, ly, rx, ry


# ======================== 蓝牙主机通信 (YSU_CTRL) ========================
class BTLink:
    def __init__(self, car_mac=CAR_MAC):
        self.car_mac = car_mac
        self.uart = UART(2, baudrate=9600, timeout=0)  # A2=TX, A3=RX
        self.buf = b""
        self.connected = False
        self.handle = "0000"
        self.last_conn_try = -10000
        self.last_rx_ms = 0

    def _raw_send(self, text):
        # 汇承 V1.2 AT 指令不加 \r\n！
        self.uart.write(text.encode())

    def try_connect(self, now):
        if self.connected:
            return
        if time.ticks_diff(now, self.last_conn_try) >= 3500:
            self.last_conn_try = now
            print("[BT] 尝试连接小车 YSU_CAR:", self.car_mac)
            self._raw_send("AT+CONNECT=0," + self.car_mac)

    def send_payload(self, payload):
        if not self.connected:
            return False
        cmd = "AT+SEND={},{},{}".format(self.handle, len(payload), payload)
        self._raw_send(cmd)
        return True

    def poll(self, now):
        """读取串口返回事件与小车遥测，返回 [(event_type, data), ...]"""
        events = []
        n = self.uart.any()
        if n:
            self.buf += self.uart.read(n)
            if len(self.buf) > 512:
                self.buf = self.buf[-256:]
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            s = line.strip().decode("utf-8", "ignore")
            if not s:
                continue
            if s.startswith("IM_CONN:"):
                self.handle = s.split(":", 1)[1].strip()[:4]
                self.connected = True
                self.last_rx_ms = now
                print("[BT] 已连接小车! handle =", self.handle)
                events.append(("CONN", self.handle))
            elif s.startswith("IM_DISC:"):
                self.connected = False
                print("[BT] 小车已断开:", s)
                events.append(("DISC", s))
            elif s.startswith("DATA:"):
                # 格式: DATA:0000,016,T:...
                parts = s.split(",", 2)
                if len(parts) == 3:
                    self.connected = True
                    self.last_rx_ms = now
                    events.append(("DATA", parts[2]))
        return events


# ======================== 硬件自动探测 ========================
def init_oled_and_imu():
    oled = None
    imu = None

    # 1. 优先初始化 B6/B7 (OLED，并检查 MPU-6500 是否并接在同一总线上)
    i2c_main = SoftI2C(scl=Pin("B6"), sda=Pin("B7"), freq=400_000)
    devs_main = i2c_main.scan()
    print("[I2C B6/B7] 扫描到:", [hex(d) for d in devs_main])

    if SSD1306_I2C is not None:
        if 0x3C in devs_main:
            oled = SSD1306_I2C(128, 64, i2c_main, addr=0x3C)
        elif 0x3D in devs_main:
            oled = SSD1306_I2C(128, 64, i2c_main, addr=0x3D)

    if 0x68 in devs_main:
        print("[IMU] 在共用总线 B6/B7 上检测到 MPU-6500 (0x68)")
        imu = MPU6500(i2c_main, 0x68)
    else:
        # 2. 手柄洞洞板终版独立 SoftI2C：B9(SCL) / B8(SDA)
        i2c_imu = SoftI2C(scl=Pin("B9"), sda=Pin("B8"), freq=100_000)
        devs_imu = i2c_imu.scan()
        print("[I2C B9/B8] 扫描到:", [hex(d) for d in devs_imu])
        if 0x68 in devs_imu:
            print("[IMU] 在独立总线 B9/B8 上检测到 MPU-6500 (0x68)")
            imu = MPU6500(i2c_imu, 0x68)
        else:
            print("[IMU] 未检测到 MPU-6500，将仅使用双摇杆模式运行")

    return oled, imu


# ======================== OLED 监视屏刷新 ========================
def draw_oled(oled, st, now):
    if oled is None:
        return
    oled.fill(0)

    # 1. 顶部反显状态栏 (y=0..11)
    oled.fill_rect(0, 0, 128, 11, 1)
    mname = MODE_NAMES[st["mode"]]
    g_pct = GEARS[st["gear_idx"]]
    link_s = "OK" if st["bt_ok"] else "--"
    header = "{} G{}:{}% {}".format(mname, st["gear_idx"] + 1, g_pct, link_s)
    oled.text(header[:16], 1, 2, 0)

    # 2. 当前控制指令行 (y=14..22)
    thr = st["thr"]
    steer = st["str"]
    if st["mode"] == "P":
        line2 = "PHONE CTRL..."
    else:
        s_dir = "C" if steer == 0 else ("L" if steer < 0 else "R")
        flags = ""
        if st["cruise"]:
            flags += "K"  # Lock
        if st["follow"]:
            flags += "F"  # Follow
        line2 = "T:{:3d} S:{}{:2d} {}".format(thr, s_dir, abs(steer), flags)
    oled.text(line2[:16], 0, 14, 1)

    # 3. 实时油门进度条 (y=25..33)
    oled.rect(0, 25, 128, 8, 1)
    bar_w = int(124 * thr / 100)
    if bar_w > 0:
        oled.fill_rect(2, 27, bar_w, 4, 1)

    # 4. 姿态监视行 (y=38..46)：已收小车遥测则显示车态，否则显示手柄本机 IMU
    if st["has_car_tel"]:
        p_txt = "CAR P:{:+.0f} R:{:+.0f}".format(st["car_p"], st["car_r"])
    elif st["imu_ok"]:
        p_txt = "HDL P:{:+.0f} R:{:+.0f}".format(st["hdl_p"], st["hdl_r"])
    else:
        p_txt = "IMU: NOT FOUND"
    oled.text(p_txt[:16], 0, 38, 1)

    # 5. 底部距离/报警/诊断行 (y=52..62)
    alarm = st["car_alarm"]
    if st["has_car_tel"]:
        if alarm != "SAFE" and ((now // 250) % 2 == 0):
            # 报警反显闪烁
            oled.fill_rect(0, 51, 128, 13, 1)
            oled.text("D:{:3d}cm !{}".format(st["car_d"], alarm)[:16], 2, 53, 0)
        else:
            tag = "FOLW" if st["car_flw"] else alarm
            oled.text("D:{:3d}cm [{}]".format(st["car_d"], tag)[:16], 0, 53, 1)
    else:
        if st["joy_err"]:
            oled.text("WARN: JOY GND!", 0, 53, 1)
        else:
            oled.text("WAIT CAR LINK...", 0, 53, 1)

    oled.show()


# ======================== 主循环 ========================
def main():
    led = Pin("C13", Pin.OUT, Pin.PULL_NONE)
    led.low()  # 初始化亮灯

    btn_k0 = Pin("A0", Pin.IN, Pin.PULL_UP)
    buz = Buzzer("B5")  # 手柄终版 B5(TIM3_CH2)，彻底避开 MPU-6500 独立 I2C (B9/B8)
    oled, imu = init_oled_and_imu()

    if oled:
        oled.fill(0)
        oled.text("YSU REMOTE CTRL", 4, 16, 1)
        oled.text("Calibrating...", 8, 34, 1)
        oled.show()

    joy = DualJoystick()
    if imu and imu.ok:
        imu.calibrate(30)

    bt = BTLink(CAR_MAC)
    buz.beep(2200, 80)
    led.high()

    st = {
        "mode": "J",        # J / I / P
        "gear_idx": 1,      # 默认 G2 = 55%
        "cruise": False,    # 左摇杆定速锁
        "follow": False,    # 30cm 跟随模式开关
        "thr": 0,           # 0..100
        "str": 0,           # -100..+100
        "bt_ok": False,
        "imu_ok": bool(imu and imu.ok),
        "hdl_p": 0.0,
        "hdl_r": 0.0,
        "joy_err": False,
        # 监视小车回传遥测
        "has_car_tel": False,
        "car_p": 0.0,
        "car_r": 0.0,
        "car_spd": 0,
        "car_d": 999,
        "car_alarm": "SAFE",
        "car_flw": 0,
    }

    # 按键与边沿状态
    prev_k0 = 1
    prev_sw1 = 1
    prev_sw2 = 1
    prev_gear_dir = 0
    prev_ry_dir = 0
    last_shake_ms = -5000
    last_tx_ms = 0
    last_oled_ms = 0
    last_print_ms = 0
    last_alarm_beep_ms = 0

    def switch_mode(reason):
        idx = (MODES.index(st["mode"]) + 1) % len(MODES)
        st["mode"] = MODES[idx]
        st["cruise"] = False
        st["thr"] = 0
        st["str"] = 0
        if st["mode"] == "I" and imu and imu.ok:
            imu.zero_attitude()  # 切入体感瞬间把当前手姿标零
        buz.beep(1500 + idx * 450, 90)
        print("[MODE] 切换 -> {} (来源: {})".format(MODE_NAMES[st["mode"]], reason))
        bt.send_payload("H:M," + st["mode"])

    print("[SYS] 遥控器启动完成！默认模式: JOY, 档位: G2(55%)")

    while True:
        now = time.ticks_ms()
        buz.update(now)

        # 1. 维护蓝牙连接 & 接收小车遥测/模式同步
        bt.try_connect(now)
        for ev, data in bt.poll(now):
            if ev == "CONN":
                st["bt_ok"] = True
                buz.beep(2600, 100)
                bt.send_payload("H:M," + st["mode"])
            elif ev == "DISC":
                st["bt_ok"] = False
                st["has_car_tel"] = False
                buz.beep(800, 150)
            elif ev == "DATA":
                # 解析小车遥测: T:<M>,<pitch>,<roll>,<spd>,<dist>,<alarm>,<flw>
                if data.startswith("T:"):
                    parts = data[2:].split(",")
                    if len(parts) >= 6:
                        try:
                            if parts[0] in MODES and parts[0] != st["mode"]:
                                st["mode"] = parts[0]
                                st["cruise"] = False
                            st["car_p"] = float(parts[1])
                            st["car_r"] = float(parts[2])
                            st["car_spd"] = int(parts[3])
                            st["car_d"] = int(parts[4])
                            st["car_alarm"] = parts[5].strip()[:6]
                            st["car_flw"] = int(parts[6]) if len(parts) >= 7 else 0
                            st["has_car_tel"] = True
                        except Exception:
                            pass
                elif data.startswith("M:"):
                    nm = data[2:3]
                    if nm in MODES and nm != st["mode"]:
                        st["mode"] = nm
                        st["cruise"] = False
                        buz.beep(2000, 80)
                        print("[SYNC] 车端同步模式 ->", MODE_NAMES[nm])

        st["bt_ok"] = bt.connected

        # 2. 更新手柄本机 IMU（用于体感控车 & 甩手切模式）
        if imu and imu.ok and imu.update(now):
            st["hdl_p"] = imu.pitch
            st["hdl_r"] = imu.roll
            # 甩手切模式检测（带 1.6s 冷却防误触）
            if abs(imu.amag - 1.0) > SHAKE_G_THRESH:
                if time.ticks_diff(now, last_shake_ms) > SHAKE_COOLDOWN_MS:
                    last_shake_ms = now
                    switch_mode("IMU_SHAKE")

        # 3. 扫描按键（板载 PA0 / 右摇杆 SW2 切模式；左摇杆 SW1 切定速锁）
        k0 = btn_k0.value()
        sw1 = joy.sw1.value()
        sw2 = joy.sw2.value()

        if prev_k0 == 1 and k0 == 0:
            switch_mode("PA0")
        if prev_sw2 == 1 and sw2 == 0:
            switch_mode("JOY_SW2")
        if prev_sw1 == 1 and sw1 == 0:
            if st["mode"] == "J":
                st["cruise"] = not st["cruise"]
                buz.beep(2400 if st["cruise"] else 1200, 70)
                print("[CRUISE] 定速巡航 =", st["cruise"])
        prev_k0, prev_sw1, prev_sw2 = k0, sw1, sw2

        # 4. 读取双摇杆
        lx, ly, rx, ry = joy.read()
        st["joy_err"] = joy.left_gnd_err or joy.right_gnd_err

        # 左摇杆左右拨：切 5 档油门（边沿触发）
        gdir = 1 if lx > 0.65 else (-1 if lx < -0.65 else 0)
        if gdir != 0 and prev_gear_dir == 0 and st["mode"] != "P":
            new_idx = max(0, min(len(GEARS) - 1, st["gear_idx"] + gdir))
            if new_idx != st["gear_idx"]:
                st["gear_idx"] = new_idx
                buz.beep(1600 + new_idx * 250, 50)
                print("[GEAR] 油门档位 -> G{} ({}%)".format(new_idx + 1, GEARS[new_idx]))
        prev_gear_dir = gdir

        # 右摇杆上下推：上推切换 30cm 跟随，下拉急停/鸣笛
        rdir = 1 if ry > 0.72 else (-1 if ry < -0.72 else 0)
        if rdir != 0 and prev_ry_dir == 0:
            if rdir == 1:
                st["follow"] = not st["follow"]
                buz.beep(2800 if st["follow"] else 1100, 80)
                print("[FOLLOW] 30cm 跟随 =", st["follow"])
            else:
                st["cruise"] = False
                st["thr"] = 0
                st["str"] = 0
                buz.beep(900, 120)
                print("[ESTOP] 一键急停/鸣笛!")
                bt.send_payload("H:E")
        prev_ry_dir = rdir

        # 5. 按当前互斥模式计算目标油门 & 转向
        gear_max = GEARS[st["gear_idx"]]
        if st["mode"] == "J":
            # 左摇杆下拉立刻解除定速并刹车
            if ly < -0.35:
                st["cruise"] = False
                thr = 0
            elif st["cruise"]:
                thr = gear_max
            elif ly > 0:
                # 线性比例油门：起步 25% ~ 当前档位上限
                thr = int(25 + (gear_max - 25) * ly)
            else:
                thr = 0
            steer = int(rx * 100)
            st["thr"] = thr
            st["str"] = steer

        elif st["mode"] == "I":
            if imu and imu.ok:
                # 前倾（pitch > 死区）前进加速，后仰减速停止
                p = st["hdl_p"]
                r = st["hdl_r"]
                if p > IMU_DEAD_DEG:
                    ratio = min(1.0, (p - IMU_DEAD_DEG) / (IMU_MAX_DEG - IMU_DEAD_DEG))
                    thr = int(25 + (gear_max - 25) * ratio)
                else:
                    thr = 0
                if abs(r) > IMU_DEAD_DEG:
                    s_ratio = min(1.0, (abs(r) - IMU_DEAD_DEG) / (IMU_MAX_DEG - IMU_DEAD_DEG))
                    steer = int(s_ratio * 100) * (1 if r > 0 else -1)
                else:
                    steer = 0
                st["thr"] = thr
                st["str"] = steer
            else:
                st["thr"] = 0
                st["str"] = 0

        else:
            # PHONE 模式：完全让出运动控制权
            st["thr"] = 0
            st["str"] = 0

        # 6. 同步车端报警声提示（不阻塞）
        if st["has_car_tel"] and st["car_alarm"] != "SAFE":
            if time.ticks_diff(now, last_alarm_beep_ms) >= 600:
                last_alarm_beep_ms = now
                buz.beep(3000 if st["car_alarm"] == "OBST" else 2400, 80)

        # 7. 定时向小车发送控制帧（JOY/IMU 10Hz；PHONE 2Hz 心跳维持同步）
        tx_int = 100 if st["mode"] != "P" else 500
        if bt.connected and time.ticks_diff(now, last_tx_ms) >= tx_int:
            last_tx_ms = now
            pkt = "H:C,{},{},{},{},{}".format(
                st["mode"],
                st["thr"],
                st["str"],
                st["gear_idx"] + 1,
                1 if st["follow"] else 0,
            )
            bt.send_payload(pkt)

        # 8. 刷新 OLED (10Hz) & 串口打印诊断 (2Hz)
        if time.ticks_diff(now, last_oled_ms) >= 100:
            last_oled_ms = now
            draw_oled(oled, st, now)
            # 板载灯心跳：连上小车常亮微闪，未连慢闪
            led.value(0 if (st["bt_ok"] or (now // 500) % 2 == 0) else 1)

        if time.ticks_diff(now, last_print_ms) >= 500:
            last_print_ms = now
            print(
                "[STAT] M={} G{}({}%) T={:3d} S={:+4d} LCK={} FLW={} | IMU=({:+.1f},{:+.1f}) | BT={} CAR=({:+.1f},{:+.1f},{}cm,{})".format(
                    MODE_NAMES[st["mode"]],
                    st["gear_idx"] + 1,
                    gear_max,
                    st["thr"],
                    st["str"],
                    int(st["cruise"]),
                    int(st["follow"]),
                    st["hdl_p"],
                    st["hdl_r"],
                    "OK" if st["bt_ok"] else "--",
                    st["car_p"],
                    st["car_r"],
                    st["car_d"],
                    st["car_alarm"],
                )
            )

        time.sleep_ms(20)


if __name__ == "__main__":
    main()
