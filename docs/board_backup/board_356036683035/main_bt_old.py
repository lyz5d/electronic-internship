# -*- coding: utf-8 -*-
# main.py -- STM32F411 蓝牙小车（MicroPython）
#
# 手机端用蓝牙串口/聊天 App 发文本，每行取最后一个逗号后的字段当命令：
#   F 前进   S 停车
#   L 左转（左轮停、右轮正转，不倒转）
#   R 右转（右轮停、左轮正转，不倒转）
#   全部轮子只做正转，不再有倒转；B 保留但等同于停车
#   也兼容直接发单字符 F/L/R/S
#
# 接线：
#   PA6  -> L298N ENA      PA7  -> L298N ENB
#   PB0  -> IN1  (左轮)    PB1  -> IN2
#   PB10 -> IN3  (右轮)    PB12 -> IN4
#   PA9  -> HC-05 RXD      PA10 <- HC-05 TXD
#   5V 共地，L298N 12V 接电池
import machine
import time

cpu = machine.Pin.cpu

ENA, ENB = cpu.A6, cpu.A7
IN1, IN2 = cpu.B0, cpu.B1
IN3, IN4 = cpu.B10, cpu.B12
LED = cpu.C13
BAUD = 9600
SPEED = 600
CMDS = 'FBLRS'


class Car:
    def __init__(self):
        self.in1 = machine.Pin(IN1, machine.Pin.OUT)
        self.in2 = machine.Pin(IN2, machine.Pin.OUT)
        self.in3 = machine.Pin(IN3, machine.Pin.OUT)
        self.in4 = machine.Pin(IN4, machine.Pin.OUT)
        self.ena = machine.PWM(machine.Pin(ENA))
        self.enb = machine.PWM(machine.Pin(ENB))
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


def main():
    car = Car()
    uart = machine.UART(2, BAUD)
    led = machine.Pin(LED, machine.Pin.OUT)
    led.value(1)

    speed = SPEED
    cmd = 'S'
    blink = time.ticks_ms()
    buf = bytearray()
    last_rx = time.ticks_ms()

    uart.write('CAR READY\r\n')
    print('CAR READY')

    def handle(line):
        nonlocal cmd
        print('LINE', line)
        c = parse(line)
        if c is not None:
            cmd = c
            uart.write(c + '\r\n')

    try:
        while True:
            data = uart.read()
            if data:
                last_rx = time.ticks_ms()
                for b in data:
                    if b in (10, 13):
                        if buf:
                            handle(buf.decode('utf-8', 'ignore'))
                            buf = bytearray()
                    else:
                        if len(buf) < 80:
                            buf.append(b)
            elif buf and time.ticks_diff(time.ticks_ms(), last_rx) > 80:
                handle(buf.decode('utf-8', 'ignore'))
                buf = bytearray()

            if cmd == 'F':
                car.set(speed, speed)
            elif cmd == 'L':
                car.set(0, speed)
            elif cmd == 'R':
                car.set(speed, 0)
            else:
                car.set(0, 0)

            now = time.ticks_ms()
            if time.ticks_diff(now, blink) >= 1000:
                blink = now
                led.value(0 if led.value() else 1)
            time.sleep_ms(10)
    except KeyboardInterrupt:
        car.stop()
        uart.write('STOP\r\n')
        raise


main()
