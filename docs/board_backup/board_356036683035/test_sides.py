import machine
import time

cpu = machine.Pin.cpu
ena = machine.PWM(machine.Pin(cpu.B0))
ena.freq(1000)
enb = machine.PWM(machine.Pin(cpu.B1))
enb.freq(1000)
a1 = machine.Pin(cpu.B12, machine.Pin.OUT)
a2 = machine.Pin(cpu.B13, machine.Pin.OUT)
b1 = machine.Pin(cpu.B14, machine.Pin.OUT)
b2 = machine.Pin(cpu.B15, machine.Pin.OUT)


def run(pwm, p1, p2, v):
    p1.value(1)
    p2.value(0)
    pwm.duty_u16(v * 65535 // 1000)


print('A_ON')
run(ena, a1, a2, 810)
time.sleep(6)
ena.duty_u16(0)
time.sleep(1)
print('B_ON')
run(enb, b1, b2, 810)
time.sleep(6)
enb.duty_u16(0)
print('SIDES_DONE')
