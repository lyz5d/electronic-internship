# 多传感器连续调音防空警报系统（通过传感器程度直接改变音调，手操调出警报声）
# 硬件接线：
#   1. US-100 超声波（GPIO 计时）：VCC->3V3, GND->G, Trig->A9, Echo->A10
#   2. MPU-6500 姿态传感器（I2C1）：VCC->5V, GND->G, SCL->B6, SDA->B7
#   3. HW-504 双轴摇杆：+5V->3V3, GND->G, VRx->A1(ADC), VRy->B0(ADC), SW->B1
#   4. 蜂鸣器模块（PWM TIM11）：VCC->5V, GND->G, BEEP->B9
#   5. 模式切换按钮：板载 PA0（按一下循环切换 3 个控制量）

from machine import Pin, PWM, I2C, ADC, time_pulse_us
import math
import time

# ==================== 1. 硬件初始化 ====================
buzzer = PWM(Pin('B9'), freq=500, duty_u16=0)
led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
led.high()
btn_mode = Pin('A0', Pin.IN, Pin.PULL_UP)

trig = Pin('A9', Pin.OUT, value=0)
echo = Pin('A10', Pin.IN)

i2c = I2C(1, freq=100000)  # 100kHz 对长杜邦线抗干扰更强
MPU_ADDR = 0x68
mpu_ok = False
last_mpu_retry = 0

adc_x = ADC(Pin('A1'))
adc_y = ADC(Pin('B0'))
joy_sw = Pin('B1', Pin.IN, Pin.PULL_UP)


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def init_mpu():
    global mpu_ok, i2c
    try:
        i2c = I2C(1, freq=100000)
        if MPU_ADDR in i2c.scan():
            i2c.writeto_mem(MPU_ADDR, 0x6B, b'\x01')
            time.sleep_ms(30)
            i2c.writeto_mem(MPU_ADDR, 0x1A, b'\x03')
            i2c.writeto_mem(MPU_ADDR, 0x1B, b'\x00')
            i2c.writeto_mem(MPU_ADDR, 0x1C, b'\x00')
            mpu_ok = True
            return True
    except Exception:
        pass
    mpu_ok = False
    return False


def read_mpu_accel_unit():
    global mpu_ok, last_mpu_retry
    if not mpu_ok:
        now = time.ticks_ms()
        if time.ticks_diff(now, last_mpu_retry) >= 400:
            last_mpu_retry = now
            init_mpu()
        if not mpu_ok:
            return None
    try:
        raw = i2c.readfrom_mem(MPU_ADDR, 0x3B, 6)
        ax = s16(raw[0], raw[1]) / 16384.0
        ay = s16(raw[2], raw[3]) / 16384.0
        az = s16(raw[4], raw[5]) / 16384.0
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm < 0.2:
            # 瞬间断电复电后 MPU 会回到默认休眠态（全 0），自动重新唤醒
            mpu_ok = False
            return None
        return (ax / norm, ay / norm, az / norm)
    except Exception:
        mpu_ok = False
        return None


def calibrate_mpu_rest():
    """开机采集 10 次静止加速度方向作为 0° 基准"""
    if not mpu_ok:
        return (0.0, 0.0, 1.0)
    sx = sy = sz = 0.0
    n = 0
    for _ in range(10):
        u = read_mpu_accel_unit()
        if u is not None:
            sx += u[0]
            sy += u[1]
            sz += u[2]
            n += 1
        time.sleep_ms(5)
    if n == 0:
        return (0.0, 0.0, 1.0)
    norm = math.sqrt(sx * sx + sy * sy + sz * sz)
    return (sx / norm, sy / norm, sz / norm)


def calibrate_joystick_center():
    """开机采 16 次摇杆静止值作为中位零点"""
    sx = 0
    sy = 0
    for _ in range(16):
        sx += adc_x.read_u16()
        sy += adc_y.read_u16()
        time.sleep_ms(3)
    return sx / 16.0, sy / 16.0


# ==================== 2. 传感器读取 ====================
us_recent = []


def read_ultrasonic_cm():
    trig.low()
    time.sleep_us(5)
    trig.high()
    time.sleep_us(20)
    trig.low()
    us = time_pulse_us(echo, 1, 25000)
    if us <= 0:
        return None
    cm = us * 0.0343 / 2.0
    if cm < 2.0 or cm > 400.0:
        return None
    us_recent.append(cm)
    if len(us_recent) > 3:
        us_recent.pop(0)
    return sorted(us_recent)[len(us_recent) // 2]


def read_mpu_tilt_deg(rest_vec):
    u = read_mpu_accel_unit()
    if u is None:
        return None
    dot = clamp(u[0] * rest_vec[0] + u[1] * rest_vec[1] + u[2] * rest_vec[2], -1.0, 1.0)
    return math.acos(dot) * 57.29578


def read_joystick_norm(cx, cy):
    dx = clamp((adc_x.read_u16() - cx) / 30000.0, -1.0, 1.0)
    dy = clamp((adc_y.read_u16() - cy) / 30000.0, -1.0, 1.0)
    return dx, dy


# ==================== 3. 提示音与主循环 ====================
def beep_hint(count):
    for _ in range(count):
        buzzer.freq(1200)
        buzzer.duty_u16(10000)
        led.low()
        time.sleep_ms(60)
        buzzer.duty_u16(0)
        led.high()
        time.sleep_ms(60)


MODES = [
    "1-超声波距离调音 (US-100)",
    "2-陀螺仪倾角调音 (MPU-6500)",
    "3-双轴摇杆调音 (VRx+VRy双控)",
]


def main():
    init_mpu()
    rest_vec = calibrate_mpu_rest()
    cx, cy = calibrate_joystick_center()

    mode = 0
    last_us_ts = 0
    last_print_ts = time.ticks_ms()
    dist_cm = None
    smooth_freq = 500.0

    print("=== 手操调音防空警报已启动（按 PA0 循环切换 3 个控制量）===")
    print("MPU-6500:", "OK" if mpu_ok else "未检测到", "| 摇杆中位:", int(cx), int(cy))
    print(">>> 当前模式:", MODES[mode])
    beep_hint(1)

    while True:
        now_ms = time.ticks_ms()

        # 按 PA0 循环切换控制量：1.超声波 -> 2.陀螺仪 -> 3.摇杆
        if btn_mode.value() == 0:
            time.sleep_ms(20)
            if btn_mode.value() == 0:
                buzzer.duty_u16(0)
                mode = (mode + 1) % 3
                print("\n>>> 切换控制量 ->", MODES[mode])
                while btn_mode.value() == 0:
                    time.sleep_ms(10)
                beep_hint(mode + 1)

        active = False
        target_freq = 400.0
        duty = 14000
        info = ""

        if mode == 0:
            # 模式 1：超声波距离直接线性映射到音调（45cm 低音 300Hz -> 5cm 高音 1600Hz）
            # 手在超声波上方上下慢慢拉动，即可手动拉出“呜——哇——”警报声
            if time.ticks_diff(now_ms, last_us_ts) >= 55:
                last_us_ts = now_ms
                d = read_ultrasonic_cm()
                if d is not None:
                    dist_cm = d
            if dist_cm is not None and dist_cm < 45.0:
                level = clamp((45.0 - dist_cm) / 40.0, 0.0, 1.0)
                active = True
                target_freq = 300.0 + level * 1300.0
                duty = int(8000 + level * 16000)
                info = "距离=%5.1fcm 程度=%3d%%" % (dist_cm, int(level * 100))
            else:
                info = "距离=%s (超出45cm静音)" % ("--cm" if dist_cm is None else "%.1fcm" % dist_cm)

        elif mode == 1:
            # 模式 2：MPU-6500 倾斜程度直接映射到音调（15° 低音 300Hz -> 80° 高音 1600Hz）
            # 拿在手里来回倾斜摆动，即可手操拉出高低起伏的防空警报
            tilt = read_mpu_tilt_deg(rest_vec)
            if tilt is not None:
                if tilt > 15.0:
                    level = clamp((tilt - 15.0) / 65.0, 0.0, 1.0)
                    active = True
                    target_freq = 300.0 + level * 1300.0
                    duty = int(8000 + level * 16000)
                    info = "倾角=%4.1f° 程度=%3d%%" % (tilt, int(level * 100))
                else:
                    info = "倾角=%4.1f° (静止静音)" % tilt
            else:
                info = "MPU-6500 未连接"

        else:
            # 模式 3：双轴摇杆 X/Y 两个轴同时控制音调与响度
            #   - VRx 左右推：大幅度连续改变主音调（-1 -> 300Hz, +1 -> 1300Hz）
            #   - VRy 上下推：叠加拉升/压低音调（-1 -> -150Hz, +1 -> +550Hz）并同步控制响度
            #   - 画圈旋转摇杆即可手操拉出丝滑连续的防空警报声；松手回中静音
            dx, dy = read_joystick_norm(cx, cy)
            mag = math.sqrt(dx * dx + dy * dy)
            if joy_sw.value() == 0:
                active = True
                target_freq = 1800.0
                duty = 24000
                info = "SW按下! 最高音调"
            elif mag > 0.12:
                active = True
                base_x = 800.0 + dx * 500.0     # X 轴控制：300 ~ 1300 Hz
                delta_y = dy * 450.0            # Y 轴叠加：-450 ~ +450 Hz
                target_freq = clamp(base_x + delta_y, 220.0, 1900.0)
                duty = int(7000 + clamp((dy + 1.0) * 0.5, 0.0, 1.0) * 17000)
                info = "VRx=%+.2f VRy=%+.2f" % (dx, dy)
            else:
                info = "VRx=%+.2f VRy=%+.2f (回中静音)" % (dx, dy)

        # 轻微滑音平滑（让手动拉音调丝滑像真实警报，没有刺耳锯齿台阶）
        if active:
            smooth_freq = 0.65 * smooth_freq + 0.35 * target_freq
            buzzer.freq(int(clamp(smooth_freq, 180, 3500)))
            buzzer.duty_u16(duty)
            led.low()
        else:
            buzzer.duty_u16(0)
            led.high()

        if time.ticks_diff(now_ms, last_print_ts) >= 250:
            last_print_ts = now_ms
            out_str = "音调=%4dHz" % int(smooth_freq) if active else "静音"
            print("[%s] %s | %s" % (MODES[mode][:6], info, out_str))

        time.sleep_ms(12)


if __name__ == '__main__':
    main()
