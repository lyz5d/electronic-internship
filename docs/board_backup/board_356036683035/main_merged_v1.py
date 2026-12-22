# -*- coding: utf-8 -*-
# main.py -- STM32F411 蓝牙小车 + US-100 测距 + 蜂鸣器 + SSD1306 OLED（合并版）
#
# 蓝牙   UART2  PA2/PA3   9600   （手机/主蓝牙发文本，取最后一个逗号后的命令）
# US-100 UART1  PA9/PA10  9600   （跳线帽短接=串口模式）
# 蜂鸣器 A8 5V
# OLED   I2C1   B6=SCL B7=SDA
# 电机   ENA=A6 ENB=A7；IN1=B0 IN2=B1 IN3=B10 IN4=B12
#
# 命令: F 前进  S 停车  L 左转(左轮停右轮正转)  R 右转(右轮停左轮正转)
#       只做正转，不倒转；B 等同停车
import machine
import time

cpu = machine.Pin.cpu
BAUD = 9600
SPEED = 600
CMDS = 'FBLRS'
STOP_MS = 800
TRIGGER_CM = 30.0
HYST_CM = 2.0
US_EVERY = 220
OLED_EVERY = 250
SPEED_WIN = 5


class Car:
    def __init__(self):
        self.in1 = machine.Pin(cpu.B0, machine.Pin.OUT)
        self.in2 = machine.Pin(cpu.B1, machine.Pin.OUT)
        self.in3 = machine.Pin(cpu.B10, machine.Pin.OUT)
        self.in4 = machine.Pin(cpu.B12, machine.Pin.OUT)
        self.ena = machine.PWM(machine.Pin(cpu.A6))
        self.enb = machine.PWM(machine.Pin(cpu.A7))
        self.ena.freq(10000)
        self.enb.freq(10000)
        self.stop()

    @staticmethod
    def _duty(pwm, v):
        if v < 0:
            v = -v
        if v > 1000:
            v = 1000
        pwm.duty_u16(v * 65535 // 1000)

    def _side(self, a, b, pwm, v):
        if v >= 0:
            a.value(1)
            b.value(0)
        else:
            a.value(0)
            b.value(1)
        self._duty(pwm, v)

    def set(self, left, right):
        self._side(self.in1, self.in2, self.ena, left)
        self._side(self.in3, self.in4, self.enb, right)

    def stop(self):
        self.set(0, 0)


def parse(line):
    s = line.strip()
    if not s:
        return None
    last = s.split(',')[-1].strip().upper()
    if len(last) == 1 and last in CMDS:
        return last
    for ch in s.upper():
        if ch in CMDS:
            return ch
    return None


def us_once():
    while us.any():
        us.read(us.any())
    us.write(b'\x55')
    t0 = time.ticks_ms()
    buf = bytearray()
    while time.ticks_diff(time.ticks_ms(), t0) < 60:
        n = us.any()
        if n:
            buf += us.read(n)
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
    vs = []
    for _ in range(2):
        d = us_once()
        if d is not None:
            vs.append(d)
        time.sleep_ms(15)
    if not vs:
        return None
    vs.sort()
    return vs[len(vs) // 2]


us = machine.UART(1, BAUD)
buzzer = machine.PWM(machine.Pin('A8'))
buzzer.freq(2700)
buzzer.duty_u16(0)

oled = None
try:
    from ssd1306 import SSD1306_I2C
    i2c = machine.I2C(1)
    oled = SSD1306_I2C(128, 64, i2c)
    print('OLED OK', hex(i2c.scan()[0]) if i2c.scan() else '')
except Exception as e:
    print('OLED ERR', e)
    oled = None


def draw(cmd, dist, spd, alarm):
    if oled is None:
        return
    oled.fill(0)
    oled.text('SMART CAR', 0, 0)
    oled.text('CMD  ' + cmd, 0, 12)
    if dist is None:
        oled.text('DIST    ---', 0, 24)
    else:
        oled.text('DIST %5.1fcm' % dist, 0, 24)
    if spd is None:
        oled.text('SPD     ---', 0, 36)
    else:
        oled.text('SPD %5.1fcm/s' % spd, 0, 36)
    oled.text('ALM  ' + ('ON' if alarm else 'ok'), 0, 48)
    oled.show()


def main():
    car = Car()
    uart = machine.UART(2, BAUD)
    led = machine.Pin(cpu.C13, machine.Pin.OUT)
    led.value(1)

    speed = SPEED
    cmd = 'S'
    last_cmd_ms = time.ticks_ms()
    blink = time.ticks_ms()
    buf = bytearray()
    last_rx = time.ticks_ms()
    hist = []
    dist = None
    spd = None
    alarm = False
    next_us = time.ticks_ms()
    last_draw = 0

    uart.write('CAR READY\r\n')
    print('CAR READY')

    try:
        while True:
            data = uart.read()
            if data:
                last_rx = time.ticks_ms()
                for b in data:
                    if b in (10, 13):
                        if buf:
                            line = buf.decode('utf-8', 'ignore')
                            print('LINE', line)
                            c = parse(line)
                            if c is not None:
                                cmd = c
                                last_cmd_ms = last_rx
                                uart.write(c + '\r\n')
                            buf = bytearray()
                    else:
                        if len(buf) < 80:
                            buf.append(b)
            elif buf and time.ticks_diff(time.ticks_ms(), last_rx) > 80:
                line = buf.decode('utf-8', 'ignore')
                print('LINE', line)
                c = parse(line)
                if c is not None:
                    cmd = c
                    last_cmd_ms = time.ticks_ms()
                    uart.write(c + '\r\n')
                buf = bytearray()

            if time.ticks_diff(time.ticks_ms(), last_cmd_ms) > STOP_MS:
                cmd = 'S'

            if cmd == 'F':
                car.set(speed, speed)
            elif cmd == 'L':
                car.set(0, speed)
            elif cmd == 'R':
                car.set(speed, 0)
            else:
                car.set(0, 0)

            now = time.ticks_ms()
            if time.ticks_diff(now, next_us) >= 0:
                next_us = (now + US_EVERY) & 0x3FFFFFFF
                d = read_distance()
                if d is not None:
                    dist = d
                    hist.append((now, d))
                    while len(hist) > SPEED_WIN:
                        hist.pop(0)
                    if (not alarm) and dist < TRIGGER_CM - HYST_CM:
                        alarm = True
                    elif alarm and dist > TRIGGER_CM + HYST_CM:
                        alarm = False
                if alarm and dist is not None:
                    buzzer.duty_u16(30000)
                    time.sleep_ms(50)
                    buzzer.duty_u16(0)
                    time.sleep_ms(int(min(300, max(60, dist * 8))))
                else:
                    buzzer.duty_u16(0)

            if len(hist) >= 2:
                t0, d0 = hist[0]
                t1, d1 = hist[-1]
                dt = time.ticks_diff(t1, t0) / 1000.0
                if dt > 0.15:
                    spd = (d0 - d1) / dt
                else:
                    spd = None
            else:
                spd = None

            now = time.ticks_ms()
            if time.ticks_diff(now, last_draw) >= OLED_EVERY:
                last_draw = now
                draw(cmd, dist, spd, alarm)
            if time.ticks_diff(now, blink) >= 1000:
                blink = now
                led.value(0 if led.value() else 1)
            time.sleep_ms(5)
    except KeyboardInterrupt:
        car.stop()
        buzzer.duty_u16(0)
        uart.write('STOP\r\n')
        raise


main()
