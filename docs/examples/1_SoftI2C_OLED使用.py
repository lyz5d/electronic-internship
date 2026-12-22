from machine import SoftI2C, Pin
from ssd1306 import SSD1306_I2C
import time

i2c=SoftI2C(scl=Pin("A5"), sda=Pin("A4"), freq=400000)
print('已扫描到的从机地址为：',i2c.scan())

oled = SSD1306_I2C(128, 64, i2c)
oled.text("Hello YSU",0,0)
# oled.fill(1)
# oled.line(0, 0, 50, 0, 1)#画一条线
# oled.pixel(0, 30, 1)#画一个点
# oled.rect(0, 0, 50, 10，1)#画空心矩形
# oled.fill_rect(10, 10, 30, 50,1)#画实心矩形

oled.show()
print('显示完成')

