"""
双主控双超声波单屏同显 —— 主控 A（主机 / OLED 显示端）
硬件接线（PY_YSU_F411）：
  1. US-100 超声波 #1（背面无跳帽 -> GPIO 计时模式）：
       VCC -> 右 3V3(1), GND -> 右 G(3), Trig -> A9, Echo -> A10
  2. 0.96 寸 I2C OLED (SSD1306, 128x64, SoftI2C)：
       GND -> 左 G(3), VCC -> 左 5V(1) 或 3V3, SCL -> B6, SDA -> B7
  3. UART(2) 通信口（接蓝牙模块 #1 或与主控 B 有线直连）：
       A2 (TX) -> 蓝牙 RXD / 主控 B A3
       A3 (RX) -> 蓝牙 TXD / 主控 B A2
       (若接蓝牙：蓝牙 3.3V -> 右 3V3(2), GND -> 右 G(4)，严禁接 5V！)
       (若有线直连：两板 G 必须共地！)

按键功能（板载 K0 / PA0）：
  单击切换进度条量程：60 cm <-> 200 cm
"""

import time
from machine import Pin, SoftI2C, UART, time_pulse_us
from ssd1306 import SSD1306_I2C

# --- 硬件初始化 ---
trig = Pin("A9", Pin.OUT, value=0)
echo = Pin("A10", Pin.IN)

i2c = SoftI2C(scl=Pin("B6"), sda=Pin("B7"), freq=400_000)
oled = SSD1306_I2C(128, 64, i2c, addr=0x3C)

uart = UART(2, baudrate=9600, timeout=0)  # A2=TX, A3=RX
led = Pin("C13", Pin.OUT, Pin.PULL_NONE)
led.high()  # 低电平亮，先熄灭
btn = Pin("A0", Pin.IN, Pin.PULL_UP)

# --- 参数与状态 ---
LINK_TIMEOUT_MS = 1800
BAR_SCALES = (60.0, 200.0)
scale_idx = 0

local_recent = []
rx_buf = bytearray()
remote_cm = None
remote_err = False
last_rx_ms = -99999


def read_local_cm():
    """读取本机 US-100 #1 距离（cm），失败返回 None"""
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
    local_recent.append(cm)
    if len(local_recent) > 3:
        local_recent.pop(0)
    s = sorted(local_recent)
    return s[len(s) // 2]


def poll_uart():
    """非阻塞读取 UART(2)，解析来自主控 B 的 D2:<cm>\\n 数据帧"""
    global remote_cm, remote_err, last_rx_ms
    while uart.any():
        data = uart.read()
        if not data:
            break
        for b in data:
            if b in (10, 13):  # \n 或 \r
                if rx_buf:
                    line = bytes(rx_buf).decode("ascii", "ignore").strip()
                    rx_buf[:] = b""
                    _parse_line(line)
            else:
                if len(rx_buf) < 40:
                    rx_buf.append(b)
                else:
                    rx_buf[:] = b""


def _parse_line(line):
    global remote_cm, remote_err, last_rx_ms
    if not line:
        return
    now = time.ticks_ms()
    if line.startswith("D2:"):
        payload = line[3:].strip()
        if payload == "ERR":
            remote_cm = None
            remote_err = True
            last_rx_ms = now
            led.value(0 if led.value() else 1)
            return
        try:
            val = float(payload)
            if 0.0 <= val <= 500.0:
                remote_cm = val
                remote_err = False
                last_rx_ms = now
                led.value(0 if led.value() else 1)
        except ValueError:
            pass
    else:
        # 兼容纯数字测试发送（如手机蓝牙调试器直接发 "25.5"）
        try:
            val = float(line)
            if 0.0 <= val <= 500.0:
                remote_cm = val
                remote_err = False
                last_rx_ms = now
                led.value(0 if led.value() else 1)
        except ValueError:
            pass


def draw_bar(x, y, w, h, cm, max_cm):
    oled.rect(x, y, w, h, 1)
    if cm is None:
        return
    ratio = cm / max_cm
    if ratio < 0.0:
        ratio = 0.0
    elif ratio > 1.0:
        ratio = 1.0
    fill_w = int((w - 2) * ratio)
    if fill_w > 0:
        oled.fill_rect(x + 1, y + 1, fill_w, h - 2, 1)


def render(local_cm, link_ok):
    max_cm = BAR_SCALES[scale_idx]
    oled.fill(0)

    # 顶部反显状态栏
    oled.fill_rect(0, 0, 128, 11, 1)
    oled.text("DUAL US100", 2, 2, 0)
    status = "LINK" if link_ok else "WAIT"
    oled.text(status, 92, 2, 0)

    # 通道 1：主控 A 本机超声
    if local_cm is not None:
        s1 = "A:{:5.1f} cm".format(local_cm)
    else:
        s1 = "A: ---.- cm"
    oled.text(s1, 2, 16, 1)
    oled.text("{}c".format(int(max_cm)), 102, 16, 1)
    draw_bar(2, 27, 124, 7, local_cm, max_cm)

    # 通道 2：主控 B 远端超声
    if not link_ok:
        s2 = "B: OFFLINE"
        bar_val = None
    elif remote_err or remote_cm is None:
        s2 = "B: ---.- cm"
        bar_val = None
    else:
        s2 = "B:{:5.1f} cm".format(remote_cm)
        bar_val = remote_cm
    oled.text(s2, 2, 41, 1)
    draw_bar(2, 52, 124, 7, bar_val, max_cm)

    oled.show()


def main():
    global scale_idx
    print("主控 A 启动：本机 US-100(A9/A10) + OLED(B6/B7) + UART2(A2/A3 @ 9600)")
    last_btn = 1
    last_btn_ms = 0
    last_log_ms = 0

    while True:
        now = time.ticks_ms()

        # 按键切换进度条量程
        b = btn.value()
        if last_btn == 1 and b == 0 and time.ticks_diff(now, last_btn_ms) > 220:
            scale_idx = (scale_idx + 1) % len(BAR_SCALES)
            last_btn_ms = now
            print("进度条量程切换为:", int(BAR_SCALES[scale_idx]), "cm")
        last_btn = b

        poll_uart()
        local_cm = read_local_cm()
        poll_uart()

        link_ok = time.ticks_diff(time.ticks_ms(), last_rx_ms) <= LINK_TIMEOUT_MS
        if not link_ok:
            led.high()  # 断开时熄灭指示灯

        render(local_cm, link_ok)

        if time.ticks_diff(now, last_log_ms) >= 500:
            last_log_ms = now
            a_str = "{:.1f}cm".format(local_cm) if local_cm is not None else "ERR"
            b_str = (
                "{:.1f}cm".format(remote_cm)
                if (link_ok and remote_cm is not None)
                else ("ERR" if link_ok else "OFFLINE")
            )
            print("[主控A] CH1(本机)={} | CH2(远端)={}".format(a_str, b_str))

        time.sleep_ms(60)


if __name__ == "__main__":
    main()
