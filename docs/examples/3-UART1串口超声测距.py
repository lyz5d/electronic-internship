# UART1串口超声测距
from machine import UART     #插上跳帽
import time

uart = UART(1,9600)      #TX-A9,RX-A10
uart.init(9600, bits=8, parity=None, stop=1)
while True:
    uart.read()
    uart.write(b'\x55')  #开始测量指令
    time.sleep(0.1)
    buf1 = bytearray(2)
    uart.readinto(buf1, 2)
    distance = (buf1[0] * 256 + buf1[1])/10  #距离值，单位：cm
    print("Distance = {}cm".format(distance))



