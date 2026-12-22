import machine
import time

cpu = machine.Pin.cpu
ena = machine.PWM(machine.Pin(cpu.B0))
ena.freq(1000)
in1 = machine.Pin(cpu.B12, machine.Pin.OUT)
in2 = machine.Pin(cpu.B13, machine.Pin.OUT)
in1.value(1)
in2.value(0)
levels = (65535, 52428, 39321, 26214, 13107)
names = ('100%', '80%', '60%', '40%', '20%')
for i in range(len(levels)):
    ena.duty_u16(levels[i])
    print('LEFT_DUTY', names[i])
    time.sleep(5)
ena.duty_u16(0)
print('LEFT_TEST_DONE')
