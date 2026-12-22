# 作业：叮咚门铃 + 10色 RGB 闪烁电路（STM32F411 MicroPython）
# 原理对照（NE555 叮咚门铃）：
#   - 按下 PA0：发出高音“叮”（1047 Hz，对应 555 电路 R1 被短路时的较高频 f1≈1013 Hz）
#   - 抬起 PA0：切换低音“咚”（784 Hz，对应 R1 串入时的较低频 f2≈760 Hz，纯四度 4:3）
#               并延时约 0.5 s（模拟 R4*C1 放电延时）后自动停止声音
#   - RGB 闪烁：触发门铃后清晰依次闪烁 10 种不同颜色（亮 130 ms / 灭 30 ms）
#
# 硬件接线（沿用当前接线无需改动）：
#   RGB 模块（共阴）：R -> B6, G -> B7, B -> B8, GND -> G
#   蜂鸣器模块：VCC -> 3V3, BEEP -> B9, GND -> G
#   门铃按钮：板载 PA0（低电平按下）

from machine import Pin, PWM
import time

# 1. 初始化外设（B6/B7=TIM4, B8=TIM10, B9=TIM11，定时器互不冲突）
pwm_r = PWM(Pin('B6'), freq=1000, duty_u16=0)
pwm_g = PWM(Pin('B7'), freq=1000, duty_u16=0)
pwm_b = PWM(Pin('B8'), freq=1000, duty_u16=0)
buzzer = PWM(Pin('B9'), freq=1047, duty_u16=0)

board_led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
board_led.high()
btn = Pin('A0', Pin.IN, Pin.PULL_UP)

# 2. 门铃参数
DING_FREQ = 1047   # 按下：高音“叮”（C6）
DONG_FREQ = 784    # 抬起：低音“咚”（G5，4:3 纯四度）
DONG_MS = 500      # 抬起后“咚”持续延时（模拟 R4*C1 放电时间）

# 3. 10 种肉眼高区分度颜色：(名称, R, G, B)
COLORS_10 = [
    ("1-红 Red",       255,   0,   0),
    ("2-橙 Orange",    255,  45,   0),
    ("3-黄 Yellow",    255, 160,   0),
    ("4-黄绿 Lime",    100, 255,   0),
    ("5-纯绿 Green",     0, 255,   0),
    ("6-青 Cyan",        0, 255, 180),
    ("7-天蓝 SkyBlue",   0,  90, 255),
    ("8-深蓝 Blue",      0,   0, 255),
    ("9-紫 Purple",    150,   0, 255),
    ("10-品红 Pink",   255,   0, 120),
]


def set_rgb(r, g, b):
    pwm_r.duty_u16(r * 257)
    pwm_g.duty_u16(g * 257)
    pwm_b.duty_u16(b * 257)


def rgb_off():
    set_rgb(0, 0, 0)


def tone(freq):
    if freq > 0:
        buzzer.freq(freq)
        buzzer.duty_u16(8000)  # 柔和音量（约 12% 占空比，教室不刺耳；想更大声改回 32768）
    else:
        buzzer.duty_u16(0)


def is_pressed():
    return btn.value() == 0


def sleep_check_press(ms, dong_start_ms=None):
    """延时 ms 毫秒；若传入 dong_start_ms 则到期自动停“咚”；若中途再次按下则提前返回 True"""
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        if dong_start_ms is not None:
            if time.ticks_diff(time.ticks_ms(), dong_start_ms) >= DONG_MS:
                tone(0)
        if is_pressed():
            time.sleep_ms(15)
            if is_pressed():
                return True
        time.sleep_ms(5)
    return False


def main():
    print("=== 叮咚门铃 + 10色 RGB 闪烁已就绪（按住 PA0=叮，松开=咚）===")
    rgb_off()
    tone(0)

    while True:
        # 等待按下 PA0（消抖）
        if is_pressed():
            time.sleep_ms(20)
            if not is_pressed():
                continue

            # ===== 阶段 1：按下 -> 高音“叮” =====
            print("[按下] 叮! (%d Hz)" % DING_FREQ)
            tone(DING_FREQ)
            board_led.low()

            # 按住期间持续“叮”，同时 RGB 轮流闪烁
            hold_idx = 0
            while is_pressed():
                _, r, g, b = COLORS_10[hold_idx % 10]
                set_rgb(r, g, b)
                t0 = time.ticks_ms()
                while is_pressed() and time.ticks_diff(time.ticks_ms(), t0) < 110:
                    time.sleep_ms(5)
                rgb_off()
                t0 = time.ticks_ms()
                while is_pressed() and time.ticks_diff(time.ticks_ms(), t0) < 30:
                    time.sleep_ms(5)
                hold_idx += 1

            # 松开消抖
            time.sleep_ms(20)

            # ===== 阶段 2：抬起 -> 低音“咚” + 清晰依次闪烁 10 种不同颜色 =====
            print("[抬起] 咚! (%d Hz)，开始 10 色闪烁" % DONG_FREQ)
            tone(DONG_FREQ)
            board_led.high()
            dong_start = time.ticks_ms()

            for name, r, g, b in COLORS_10:
                print("  LED:", name)
                set_rgb(r, g, b)
                if sleep_check_press(130, dong_start):
                    break  # 中途再次按下，立刻重新触发“叮”
                rgb_off()
                if sleep_check_press(35, dong_start):
                    break

            # 确保结束时彻底静音并灭灯（若不是因中途再次按下而跳出）
            if not is_pressed():
                tone(0)
                rgb_off()
                print("[完成] 待机中...\n")

        time.sleep_ms(10)


if __name__ == '__main__':
    main()
