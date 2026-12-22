# 计时测距
from machine import Pin
import time
trig=Pin('A10',Pin.OUT)                 # trig——PA10
echo=Pin('A9',Pin.IN,Pin.PULL_DOWN)    # echo——PA9

while True:
    trig.high() #给trig引脚至少10us的高电平启动测量
    time.sleep_us(20)
    trig.low()
    while echo.value()==0:#若没有完成测量，继续执行
        trig.high()
        time.sleep_us(10)
        trig.low()
    if echo.value()==1:#完成测量
        tstart=time.ticks_us()
        while echo.value()==1:
            pass
        tend=time.ticks_us()
        tc=tend-tstart
        distance=tc*0.034/2
        print(distance,'cm')

    time.sleep(0.5)


