# 板载按钮控制LED亮灭（带消抖与松手检测）
from machine import Pin
import time

led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
btn = Pin("A0", Pin.IN, Pin.PULL_UP)
x = 0
led.high()  # 初始熄灭

while True:
    if btn.value() == 0:
        time.sleep(0.02)  # 消抖延时
        if btn.value() == 0:
            x += 1
            print('按键按下次数总计：', x)
            if x % 2 == 1:
                led.low()
            else:
                led.high()
            while btn.value() == 0:  # 等待按键松开
                time.sleep(0.01)
