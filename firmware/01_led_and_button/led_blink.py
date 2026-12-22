# LED控制
# value()函数循环开关灯
from machine import Pin
import time

led = Pin('C13', Pin.OUT, Pin.PULL_NONE)

while True:
    led.value(0)
    time.sleep(0.5)
    led.value(1)
    time.sleep(0.5)
