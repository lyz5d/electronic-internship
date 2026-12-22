import machine
import time

cpu = machine.Pin.cpu
p = machine.PWM(machine.Pin(cpu.B0))
p.freq(1000)
a = machine.Pin(cpu.B12, machine.Pin.OUT)
b = machine.Pin(cpu.B13, machine.Pin.OUT)
a.value(1)
b.value(0)
p.duty_u16(65535)
print('A_FULL')
time.sleep(3)
p.duty_u16(13107)
print('A_20')
time.sleep(3)
p.duty_u16(0)
print('A_OFF')
