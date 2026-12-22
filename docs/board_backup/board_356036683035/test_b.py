import machine
import time

cpu = machine.Pin.cpu
qa = machine.PWM(machine.Pin(cpu.A6))
qb = machine.PWM(machine.Pin(cpu.A7))
qa.freq(10000)
qb.freq(10000)
j1 = machine.Pin(cpu.B0, machine.Pin.OUT)
j2 = machine.Pin(cpu.B1, machine.Pin.OUT)
j3 = machine.Pin(cpu.B10, machine.Pin.OUT)
j4 = machine.Pin(cpu.B12, machine.Pin.OUT)

j1.value(1)
j2.value(0)
j3.value(1)
j4.value(0)
qa.duty_u16(65535)
qb.duty_u16(65535)
print('PHASE_B_ON')
time.sleep(10)
qa.duty_u16(0)
qb.duty_u16(0)
j1.value(0)
j3.value(0)
print('PHASE_B_OFF')
