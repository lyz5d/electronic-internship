# 蜂鸣器 + RGB 全彩灯光秀音乐盒
# 硬件接线：
#   RGB 模块（共阴）：R -> B6, G -> B7, B -> B8, GND -> G
#   蜂鸣器模块：VCC -> 3V3, BEEP -> B9, GND -> G
#   切歌按键：板载 PA0（演奏中随时按下切下一首）
from machine import Pin, PWM
import time

# 1. 初始化硬件（实测 B6/B7=TIM4, B8=TIM10, B9=TIM11，频率完全独立不冲突）
pwm_r = PWM(Pin('B6'), freq=1000, duty_u16=0)
pwm_g = PWM(Pin('B7'), freq=1000, duty_u16=0)
pwm_b = PWM(Pin('B8'), freq=1000, duty_u16=0)
buzzer = PWM(Pin('B9'), freq=523, duty_u16=0)

board_led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
board_led.high()
btn = Pin('A0', Pin.IN, Pin.PULL_UP)

# 2. 音符频率表（Hz，0 表示休止符）
NOTES = {
    'R': 0,
    'E4': 330, 'F4': 349, 'FS4': 370, 'G4': 392, 'GS4': 415,
    'A4': 440, 'AS4': 466, 'B4': 494,
    'C5': 523, 'CS5': 554, 'D5': 587, 'DS5': 622, 'E5': 659,
    'F5': 698, 'FS5': 740, 'G5': 784, 'GS5': 831, 'A5': 880,
    'AS5': 932, 'B5': 988,
    'C6': 1047, 'D6': 1175, 'E6': 1319,
}

# 3. 曲库：(曲名, 基准节拍ms, [(音符, 拍数), ...])
SONGS = [
    (
        "Super Mario Bros (超级马里奥)",
        140,
        [
            # Intro
            ('E5', 1), ('E5', 1), ('R', 1), ('E5', 1),
            ('R', 1), ('C5', 1), ('E5', 2),
            ('G5', 2), ('R', 2), ('G4', 2), ('R', 2),
            # Theme A x2
            ('C5', 2), ('R', 1), ('G4', 2), ('R', 1), ('E4', 2), ('R', 1),
            ('A4', 1), ('R', 1), ('B4', 1), ('R', 1), ('AS4', 1), ('A4', 2),
            ('G4', 1.3), ('E5', 1.3), ('G5', 1.3), ('A5', 2),
            ('F5', 1), ('G5', 1), ('R', 1), ('E5', 1),
            ('R', 1), ('C5', 1), ('D5', 1), ('B4', 2), ('R', 1),

            ('C5', 2), ('R', 1), ('G4', 2), ('R', 1), ('E4', 2), ('R', 1),
            ('A4', 1), ('R', 1), ('B4', 1), ('R', 1), ('AS4', 1), ('A4', 2),
            ('G4', 1.3), ('E5', 1.3), ('G5', 1.3), ('A5', 2),
            ('F5', 1), ('G5', 1), ('R', 1), ('E5', 1),
            ('R', 1), ('C5', 1), ('D5', 1), ('B4', 2), ('R', 1),
            # Theme B
            ('R', 2), ('G5', 1), ('FS5', 1), ('F5', 1), ('DS5', 2), ('E5', 1),
            ('R', 1), ('GS4', 1), ('A4', 1), ('C5', 1), ('R', 1), ('A4', 1), ('C5', 1), ('D5', 1),
            ('R', 2), ('G5', 1), ('FS5', 1), ('F5', 1), ('DS5', 2), ('E5', 1),
            ('R', 1), ('C6', 2), ('C6', 1), ('C6', 2), ('R', 3),
            ('R', 2), ('G5', 1), ('FS5', 1), ('F5', 1), ('DS5', 2), ('E5', 1),
            ('R', 1), ('GS4', 1), ('A4', 1), ('C5', 1), ('R', 1), ('A4', 1), ('C5', 1), ('D5', 1),
            ('R', 2), ('DS5', 2), ('R', 1), ('D5', 2), ('R', 1), ('C5', 3), ('R', 4),
        ],
    ),
    (
        "Ode to Joy (欢乐颂)",
        320,
        [
            ('E5', 1), ('E5', 1), ('F5', 1), ('G5', 1),
            ('G5', 1), ('F5', 1), ('E5', 1), ('D5', 1),
            ('C5', 1), ('C5', 1), ('D5', 1), ('E5', 1),
            ('E5', 1.5), ('D5', 0.5), ('D5', 2),

            ('E5', 1), ('E5', 1), ('F5', 1), ('G5', 1),
            ('G5', 1), ('F5', 1), ('E5', 1), ('D5', 1),
            ('C5', 1), ('C5', 1), ('D5', 1), ('E5', 1),
            ('D5', 1.5), ('C5', 0.5), ('C5', 2),

            ('D5', 1), ('D5', 1), ('E5', 1), ('C5', 1),
            ('D5', 1), ('E5', 0.5), ('F5', 0.5), ('E5', 1), ('C5', 1),
            ('D5', 1), ('E5', 0.5), ('F5', 0.5), ('E5', 1), ('D5', 1),
            ('C5', 1), ('D5', 1), ('G4', 2),

            ('E5', 1), ('E5', 1), ('F5', 1), ('G5', 1),
            ('G5', 1), ('F5', 1), ('E5', 1), ('D5', 1),
            ('C5', 1), ('C5', 1), ('D5', 1), ('E5', 1),
            ('D5', 1.5), ('C5', 0.5), ('C5', 2), ('R', 2),
        ],
    ),
    (
        "Twinkle Star (小星星)",
        340,
        [
            ('C5', 1), ('C5', 1), ('G5', 1), ('G5', 1),
            ('A5', 1), ('A5', 1), ('G5', 2),
            ('F5', 1), ('F5', 1), ('E5', 1), ('E5', 1),
            ('D5', 1), ('D5', 1), ('C5', 2),

            ('G5', 1), ('G5', 1), ('F5', 1), ('F5', 1),
            ('E5', 1), ('E5', 1), ('D5', 2),
            ('G5', 1), ('G5', 1), ('F5', 1), ('F5', 1),
            ('E5', 1), ('E5', 1), ('D5', 2),

            ('C5', 1), ('C5', 1), ('G5', 1), ('G5', 1),
            ('A5', 1), ('A5', 1), ('G5', 2),
            ('F5', 1), ('F5', 1), ('E5', 1), ('E5', 1),
            ('D5', 1), ('D5', 1), ('C5', 2), ('R', 2),
        ],
    ),
]


def set_rgb(r, g, b):
    """设置共阴 RGB 亮度（0~255）"""
    pwm_r.duty_u16(int(r * 257))
    pwm_g.duty_u16(int(g * 257))
    pwm_b.duty_u16(int(b * 257))


def hue_to_rgb(h):
    """色相 h (0~360) 转 RGB (0~255)"""
    h = h % 360
    x = int((1 - abs((h / 60) % 2 - 1)) * 255)
    if h < 60:
        return (255, x, 0)
    elif h < 120:
        return (x, 255, 0)
    elif h < 180:
        return (0, 255, x)
    elif h < 240:
        return (0, x, 255)
    elif h < 300:
        return (x, 0, 255)
    return (255, 0, x)


def freq_to_color(freq):
    """按音高（330Hz~1050Hz）映射到彩虹色环"""
    if freq <= 0:
        return (0, 0, 0)
    ratio = (freq - 330) / 720
    if ratio < 0:
        ratio = 0
    elif ratio > 1:
        ratio = 1
    return hue_to_rgb(ratio * 300)


def check_skip():
    """检测 PA0 切歌按键（带消抖）"""
    if btn.value() == 0:
        time.sleep_ms(20)
        if btn.value() == 0:
            buzzer.duty_u16(0)
            set_rgb(255, 255, 255)
            while btn.value() == 0:
                time.sleep_ms(10)
            set_rgb(0, 0, 0)
            return True
    return False


def play_note(note_name, duration_ms):
    freq = NOTES.get(note_name, 0)
    sound_ms = int(duration_ms * 0.82)  # 82% 发声 + 18% 断音间隔，颗粒感更强
    gap_ms = duration_ms - sound_ms
    base_r, base_g, base_b = freq_to_color(freq)

    if freq > 0:
        buzzer.freq(freq)
        buzzer.duty_u16(32768)  # 50% 方波
        board_led.low()
    else:
        buzzer.duty_u16(0)
        board_led.high()

    # 发声期间让 RGB 从满亮平滑衰减（律动呼吸效果），同时实时轮询切歌键
    steps = max(1, sound_ms // 12)
    step_ms = sound_ms // steps
    for s in range(steps):
        if check_skip():
            return True
        if freq > 0:
            fade = 1.0 - 0.65 * (s / steps)
            set_rgb(int(base_r * fade), int(base_g * fade), int(base_b * fade))
        else:
            set_rgb(0, 0, 0)
        time.sleep_ms(step_ms)

    # 音符间隙静音熄灯
    buzzer.duty_u16(0)
    board_led.high()
    set_rgb(0, 0, 0)

    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < gap_ms:
        if check_skip():
            return True
        time.sleep_ms(5)
    return False


def main():
    idx = 0
    print("=== 蜂鸣器 + RGB 音乐盒启动（按 PA0 切歌）===")
    while True:
        title, beat_ms, melody = SONGS[idx]
        print(">> 正在演奏:", title)
        for note, beats in melody:
            if play_note(note, int(beats * beat_ms)):
                break
        idx = (idx + 1) % len(SONGS)
        time.sleep_ms(400)


if __name__ == '__main__':
    main()
