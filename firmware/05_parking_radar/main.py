# 汽车倒车雷达（US-100 超声波 GPIO 计时模式 + 蜂鸣器）
# 硬件接线（已实测验证）：
#   US-100（背面无跳帽 -> GPIO 计时模式）：
#     VCC -> 3V3, GND -> G, Trig -> A9, Echo -> A10
#   蜂鸣器模块：
#     VCC -> 3V3, GND -> G, BEEP -> B9
#   静音/恢复开关：板载 PA0（按一下随时一键静音/开启）

from machine import Pin, PWM, time_pulse_us
import time

# 1. 初始化硬件
trig = Pin('A9', Pin.OUT, value=0)
echo = Pin('A10', Pin.IN)

buzzer = PWM(Pin('B9'), freq=2000, duty_u16=0)
led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
led.high()
btn = Pin('A0', Pin.IN, Pin.PULL_UP)

# 2. 倒车雷达参数（单位：cm / ms / Hz）
SAFE_CM = 45.0       # 超过 45 cm 安全静音（放在桌上不会误响）
DANGER_CM = 10.0     # 小于等于 10 cm 危险持续长鸣
BEEP_ON_MS = 55      # 每次“滴”的发声时长
BEEP_DUTY = 12000    # 音量占空比（清脆不刺耳；想更大声可改到 32768）

muted = False
recent = []          # 最近 3 次读数，用于中值滤波防毛刺


def read_distance_cm():
    """US-100 GPIO 模式测距（返回 cm，超时或异常返回 None）"""
    trig.low()
    time.sleep_us(5)
    trig.high()
    time.sleep_us(20)
    trig.low()
    us = time_pulse_us(echo, 1, 30000)  # 最长等 30 ms（约 5 米）
    if us <= 0:
        return None
    cm = us * 0.0343 / 2.0
    if cm < 2.0 or cm > 450.0:
        return None
    return cm


def median_filter(val):
    recent.append(val)
    if len(recent) > 3:
        recent.pop(0)
    s = sorted(recent)
    return s[len(s) // 2]


def buzzer_on(freq):
    if muted:
        buzzer.duty_u16(0)
    else:
        buzzer.freq(freq)
        buzzer.duty_u16(BEEP_DUTY)


def buzzer_off():
    buzzer.duty_u16(0)


def check_mute_button():
    global muted
    if btn.value() == 0:
        time.sleep_ms(20)
        if btn.value() == 0:
            muted = not muted
            if muted:
                buzzer_off()
                print(">>> [已静音] 再按 PA0 恢复声音")
            else:
                print(">>> [声音已开启]")
            while btn.value() == 0:
                time.sleep_ms(10)


def calc_radar_params(dist_cm):
    """
    根据距离返回 (模式, 频率Hz, 间隔ms)：
      - 'safe':   > 45 cm，静音
      - 'beep':   10 ~ 45 cm，越靠近滴声越急促、音调微升
      - 'danger': <= 10 cm，持续长鸣
    """
    if dist_cm is None or dist_cm > SAFE_CM:
        return ('safe', 2000, 0)
    if dist_cm <= DANGER_CM:
        return ('danger', 2500, 0)
    # 将 10~45 cm 归一化到 0.0~1.0（越近越接近 0）
    ratio = (dist_cm - DANGER_CM) / (SAFE_CM - DANGER_CM)
    # 间隔从 40 ms（极急促）平滑拉长到 550 ms（慢滴）
    gap_ms = int(40 + (ratio ** 1.45) * 510)
    # 音调随靠近升高：2000 Hz -> 2380 Hz
    freq = int(2380 - ratio * 380)
    return ('beep', freq, gap_ms)


def main():
    print("=== 汽车倒车雷达已启动（US-100 GPIO 模式，按 PA0 一键静音/恢复）===")
    last_meas = time.ticks_add(time.ticks_ms(), -100)
    last_print = time.ticks_ms()
    dist_cm = None

    beeping = False
    state_ts = time.ticks_ms()

    while True:
        now = time.ticks_ms()
        check_mute_button()

        # 每 60 ms 测一次距
        if time.ticks_diff(now, last_meas) >= 60:
            last_meas = now
            raw = read_distance_cm()
            if raw is not None:
                dist_cm = median_filter(raw)

        mode, freq, gap_ms = calc_radar_params(dist_cm)

        if mode == 'safe':
            buzzer_off()
            led.high()
            beeping = False
        elif mode == 'danger':
            buzzer_on(freq)
            led.low()
            beeping = True
        else:
            elapsed = time.ticks_diff(now, state_ts)
            if beeping:
                if elapsed >= BEEP_ON_MS:
                    buzzer_off()
                    led.high()
                    beeping = False
                    state_ts = now
            else:
                if elapsed >= gap_ms:
                    buzzer_on(freq)
                    led.low()
                    beeping = True
                    state_ts = now

        # 每 250 ms 打印一次状态
        if time.ticks_diff(now, last_print) >= 250:
            last_print = now
            if dist_cm is None:
                print("距离: -- cm")
            else:
                tag = "长鸣危险!" if mode == 'danger' else ("逼近(%dms)" % gap_ms if mode == 'beep' else "安全")
                print("距离: %5.1f cm | %s%s" % (dist_cm, tag, " [静音]" if muted else ""))

        time.sleep_ms(5)


if __name__ == '__main__':
    main()
