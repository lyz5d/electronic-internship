# 板载 LED（PC13）软件 PWM 呼吸灯
# 说明：STM32F411CE 的 PC13 无硬件定时器 PWM 通道，且为低电平点亮（0 亮 / 1 灭），
#       因此采用 500 Hz 软件 PWM + Gamma 视觉亮度校正实现平滑呼吸效果。
from machine import Pin
import time

led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
led.high()  # 初始熄灭

PERIOD_US = 2000      # PWM 周期 2000 us（500 Hz，无肉眼频闪）
STEPS = 100           # 单程亮度级数（0 -> 100）
FRAMES_PER_STEP = 6   # 每级亮度保持 6 个周期（约 12 ms，单次呼吸约 2.4 秒）

# 预计算 Gamma=2.2 亮度表（人眼对暗部更敏感，非线性映射更顺滑）
DUTY_TABLE = [int(((i / STEPS) ** 2.2) * PERIOD_US) for i in range(STEPS + 1)]


def show_level(on_us):
    off_us = PERIOD_US - on_us
    if on_us <= 0:
        led.high()
        time.sleep_us(PERIOD_US)
    elif off_us <= 0:
        led.low()
        time.sleep_us(PERIOD_US)
    else:
        led.low()
        time.sleep_us(on_us)
        led.high()
        time.sleep_us(off_us)


# 构建一个完整的呼吸序列：渐亮 -> 渐暗
SEQUENCE = DUTY_TABLE + DUTY_TABLE[-2:0:-1]

while True:
    for on_us in SEQUENCE:
        for _ in range(FRAMES_PER_STEP):
            show_level(on_us)
