# -*- coding: utf-8 -*-
"""
STM32F411CEU6 (PY_YSU_F411_PRO) + US-100 + MH-FMD + L298N + SSD1306 OLED(I2C)

功能：
  1) US-100 串口测距，前方 30cm 内蜂鸣器报警（带 2cm 回差，越近叫得越急）
  2) 用超声波距离差分估算车速，OLED 实时显示 距离 / 速度 / PWM / 报警状态
  3) L298N 双电机 PWM 调速，默认占空比 0（车不动，安全），改 MOTOR_DUTY 才跑

接线：
  US-100   VCC->3V3/5V  Trig/Tx->A10  Echo/Rx->A9   GND->GND   (跳线帽短接=串口模式)
  MH-FMD   VCC->5V      IO->A8        GND->GND
  OLED     VCC->3V3     GND->GND      SCL->PB6      SDA->PB7
  L298N    ENA->PB0(PWM) IN1->PB12 IN2->PB13 | ENB->PB1(PWM) IN3->PB14 IN4->PB15
           +12V->电池正  GND->电池负 并且必须与板子 GND 相连
  注意：L298N 上 ENA/ENB 的短接跳线帽必须拔掉，否则不能调速
"""

import time
import machine
from machine import UART, Pin, PWM

try:
    from ssd1306 import SSD1306_I2C
    HAS_DRV = True
except Exception as e:
    print('缺少 ssd1306.py 驱动:', e)
    HAS_DRV = False

# ==================== 配置 ====================
TRIGGER_CM = 30.0        # 报警距离
HYST_CM    = 2.0         # 回差
FRAME_WAIT = 120         # 等回帧超时 ms
SAMPLE_MS  = 60          # 采样间隔
BEEP_FREQ  = 2700        # 无源蜂鸣器谐振频率
DUTY_BEEP  = 30000
SPEED_WIN  = 5           # 用最近 5 帧算速度
JUMP_CM    = 15.0        # 单帧跳变超过此值视为误读
OLED_EVERY = 250         # OLED 刷新周期 ms
MOTOR_DUTY = 0           # 0~100，0=不动（安全默认值），要跑改成 30~50
MOTOR_FREQ = 1000
MAX_LOOPS  = 0           # 0=一直运行；调试时可设成 8 只跑八轮
# ==============================================

# ---------- US-100 ----------
uart = UART(1, 9600)

# ---------- 蜂鸣器 ----------
buzzer = PWM(Pin('A8'))
buzzer.freq(BEEP_FREQ)
buzzer.duty_u16(0)

# ---------- L298N ----------
ena = PWM(Pin('B0'))
ena.freq(MOTOR_FREQ)
ena.duty_u16(0)
enb = PWM(Pin('B1'))
enb.freq(MOTOR_FREQ)
enb.duty_u16(0)
in1 = Pin('B12', Pin.OUT, value=0)
in2 = Pin('B13', Pin.OUT, value=0)
in3 = Pin('B14', Pin.OUT, value=0)
in4 = Pin('B15', Pin.OUT, value=0)

# ---------- OLED ----------
oled = None
if HAS_DRV:
    # 本固件不支持 I2C(1, scl=..., sda=...)，I2C(1) 默认就是 B6/B7
    try:
        i2c = machine.I2C(1)
    except Exception:
        i2c = machine.SoftI2C(scl=Pin('B6'), sda=Pin('B7'), freq=400000)
    try:
        oled = SSD1306_I2C(128, 64, i2c)
        print('OLED ok, addr=', hex(i2c.scan()[0]))
    except Exception as e:
        print('OLED 初始化失败（查 SCL/SDA 和供电）:', e)
        oled = None


# ---------- 电机 ----------
def motor_forward(percent):
    percent = max(0, min(100, percent))
    d = int(percent * 65535 / 100)
    in1.value(1)
    in2.value(0)
    in3.value(1)
    in4.value(0)
    ena.duty_u16(d)
    enb.duty_u16(d)


def motor_stop():
    ena.duty_u16(0)
    enb.duty_u16(0)


# ---------- 蜂鸣器 ----------
def buzz_on():
    buzzer.duty_u16(DUTY_BEEP)


def buzz_off():
    buzzer.duty_u16(0)


# ---------- 测距 ----------
def us100_once():
    while uart.any():
        uart.read(uart.any())
    uart.write(b'\x55')
    buf = bytearray()
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < FRAME_WAIT:
        n = uart.any()
        if n:
            buf += uart.read(n)
            if len(buf) >= 2:
                break
        time.sleep_ms(2)
    if len(buf) < 2:
        return None
    mm = (buf[0] << 8) | buf[1]
    if mm < 20 or mm > 4500:
        return None
    return mm / 10.0


def read_distance():
    vals = []
    for _ in range(3):
        d = us100_once()
        if d is not None:
            vals.append(d)
        time.sleep_ms(20)
    if not vals:
        return None
    vals.sort()
    return vals[len(vals) // 2]


# ---------- 记录与测速 ----------
hist = []


def push(t, d):
    if hist and abs(d - hist[-1][1]) > JUMP_CM:
        return False
    hist.append((t, d))
    while len(hist) > SPEED_WIN:
        hist.pop(0)
    return True


def calc_speed():
    if len(hist) < 2:
        return None
    t0, d0 = hist[0]
    t1, d1 = hist[-1]
    dt = time.ticks_diff(t1, t0) / 1000.0
    if dt < 0.15:
        return None
    return (d0 - d1) / dt          # cm/s，向墙靠近为正


# ---------- 显示 ----------
def draw(d, v, alarm, duty):
    if oled is None:
        return
    oled.fill(0)
    oled.text('SMART CAR', 0, 0)
    if d is None:
        oled.text('DIST    --- cm', 0, 12)
    else:
        oled.text('DIST %6.1fcm' % d, 0, 12)
    if v is None:
        oled.text('SPD     ---', 0, 22)
    else:
        oled.text('SPD %6.1fcm/s' % v, 0, 22)
    oled.text('PWM %3d%%   %s' % (duty, 'ALM' if alarm else ' OK'), 0, 32)
    oled.text('ALARM < %2.0fcm' % TRIGGER_CM, 0, 44)
    # 距离条：0~150cm
    w = 0 if d is None else int(min(max(d, 0.0), 150.0) / 150.0 * 120)
    oled.rect(0, 54, 124, 10, 1)
    if w > 0:
        oled.fill_rect(1, 55, w, 8, 1)
    oled.show()


# ---------- 启动 ----------
print('=== 智能车 距离/速度 监测启动 ===')
for _ in range(2):
    buzz_on()
    time.sleep_ms(120)
    buzz_off()
    time.sleep_ms(120)

if MOTOR_DUTY > 0:
    motor_forward(MOTOR_DUTY)
print('电机占空比 %d%%' % MOTOR_DUTY)

alarm = False
fail = 0
last_oled = 0
last_log = 0
d_last = None
v_last = None
loop = 0

while True:
    loop += 1
    d = read_distance()
    now = time.ticks_ms()

    if d is None:
        fail += 1
        if fail == 1 or fail % 20 == 0:
            print('!! 读不到距离（连续 %d 次）' % fail)
    else:
        fail = 0
        d_last = d
        push(now, d)
        if (not alarm) and d < TRIGGER_CM - HYST_CM:
            alarm = True
            print('>> 报警  %.1f cm' % d)
        elif alarm and d > TRIGGER_CM + HYST_CM:
            alarm = False
            print('-- 解除  %.1f cm' % d)

    v_last = calc_speed()

    # 报警鸣叫
    if alarm and d_last is not None:
        buzz_on()
        time.sleep_ms(60)
        buzz_off()
        time.sleep_ms(int(min(400, max(80, d_last * 10))))
    else:
        buzz_off()

    # OLED 定时刷新
    if time.ticks_diff(now, last_oled) >= OLED_EVERY:
        last_oled = now
        draw(d_last, v_last, alarm, MOTOR_DUTY)

    # 串口日志 1 秒一次
    if time.ticks_diff(now, last_log) >= 1000:
        last_log = now
        print('距离 %s  速度 %s  报警 %s' % (
            '--' if d_last is None else '%.1fcm' % d_last,
            '--' if v_last is None else '%.1fcm/s' % v_last,
            'ON' if alarm else 'ok'))

    if not alarm:
        time.sleep_ms(SAMPLE_MS)

    if MAX_LOOPS and loop >= MAX_LOOPS:
        buzz_off()
        motor_stop()
        print('=== 已跑满 %d 轮，退出 ===' % MAX_LOOPS)
        break
