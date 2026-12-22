"""
双主控双超声波单屏同显 —— 主控 B（从机 / 远端超声采集端）
硬件接线（PY_YSU_F411）：
  1. US-100 超声波 #2（背面无跳帽 -> GPIO 计时模式）：
       VCC -> 右 3V3(1), GND -> 右 G(3), Trig -> A9, Echo -> A10
  2. UART(2) 通信口（接蓝牙模块 #2 或与主控 A 有线直连）：
       A2 (TX) -> 蓝牙 RXD / 主控 A A3
       A3 (RX) -> 蓝牙 TXD / 主控 A A2
       (若接蓝牙：蓝牙 3.3V -> 右 3V3(2), GND -> 右 G(4)，严禁接 5V！)
       (若有线直连：两板 G 必须共地！)

协议格式（UART2 @ 9600 bps，每 120 ms 发送一帧）：
  有效距离 -> "D2:23.4\\n"
  超时/超量程 -> "D2:ERR\\n"
板载 LED (PC13) 每次发送成功闪烁一下，便于脱机供电时肉眼确认运行正常。
"""

import time
from machine import Pin, UART, time_pulse_us

trig = Pin("A9", Pin.OUT, value=0)
echo = Pin("A10", Pin.IN)
uart = UART(2, baudrate=9600)  # A2=TX, A3=RX
led = Pin("C13", Pin.OUT, Pin.PULL_NONE)
led.high()

recent = []


def read_distance_cm():
    trig.low()
    time.sleep_us(5)
    trig.high()
    time.sleep_us(20)
    trig.low()
    us = time_pulse_us(echo, 1, 30000)
    if us <= 0:
        return None
    cm = us * 0.0343 / 2.0
    if cm < 2.0 or cm > 450.0:
        return None
    recent.append(cm)
    if len(recent) > 3:
        recent.pop(0)
    s = sorted(recent)
    return s[len(s) // 2]


def main():
    print("主控 B 启动：US-100(A9/A10) -> UART2(A2/A3 @ 9600)")
    cnt = 0
    while True:
        cm = read_distance_cm()
        if cm is not None:
            msg = "D2:{:.1f}\n".format(cm)
        else:
            msg = "D2:ERR\n"

        uart.write(msg)

        # 发送心跳闪烁（低电平点亮）
        led.low()
        time.sleep_ms(15)
        led.high()

        cnt += 1
        if cnt % 4 == 0:
            print("[主控B] 发送:", msg.strip())

        time.sleep_ms(105)


if __name__ == "__main__":
    main()
