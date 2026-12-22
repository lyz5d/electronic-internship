# MPU-6500 / MPU-9250 100 Hz 原始无滤波数据高速发送端
# 接线：VCC->3V3, GND->G, SCL->B6, SDA->B7
# 特点：关闭芯片内部低通滤波（DLPF=OFF），不做任何软件滤波，直接输出最原始的 ax/ay/az/gx/gy/gz

from machine import Pin, I2C
import time

i2c = I2C(1, freq=400000)  # B6=SCL, B7=SDA
led = Pin('C13', Pin.OUT, Pin.PULL_NONE)
led.high()
btn = Pin('A0', Pin.IN, Pin.PULL_UP)

ADDR = 0x68


def s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def init_mpu_raw():
    addrs = i2c.scan()
    if ADDR not in addrs:
        return None
    who = i2c.readfrom_mem(ADDR, 0x75, 1)[0]
    # 唤醒芯片
    i2c.writeto_mem(ADDR, 0x6B, b'\x01')
    time.sleep_ms(30)
    # 关闭硬件低通滤波，输出原始数据
    # CONFIG=0x00 (陀螺仪最高带宽 250 Hz)，ACCEL_CONFIG2=0x08 (旁路加速度计 DLPF，1130 Hz 原始带宽)
    i2c.writeto_mem(ADDR, 0x1A, b'\x00')
    i2c.writeto_mem(ADDR, 0x1B, b'\x00')  # Gyro ±250 dps (131 LSB/dps)
    i2c.writeto_mem(ADDR, 0x1C, b'\x00')  # Accel ±2g (16384 LSB/g)
    i2c.writeto_mem(ADDR, 0x1D, b'\x08')  # Accel FCHOICE_B=1 -> 无硬件滤波
    return who


def main():
    who = None
    while who is None:
        who = init_mpu_raw()
        if who is None:
            print('E,no_mpu,' + str(i2c.scan()))
            led.value(0 if led.value() else 1)
            time.sleep_ms(300)

    chip = 'MPU-9250' if who == 0x71 else ('MPU-6500' if who == 0x70 else 'IMU-0x%02X' % who)
    print('I,%s,0x%02X' % (chip, who))

    last_us = time.ticks_us()
    cnt = 0

    while True:
        try:
            raw = i2c.readfrom_mem(ADDR, 0x3B, 14)
        except Exception:
            print('E,read_fail')
            time.sleep_ms(50)
            continue

        now_us = time.ticks_us()
        dt_ms = time.ticks_diff(now_us, last_us) / 1000.0
        last_us = now_us
        if dt_ms <= 0 or dt_ms > 200:
            dt_ms = 10.0

        ax = s16(raw[0], raw[1]) / 16384.0
        ay = s16(raw[2], raw[3]) / 16384.0
        az = s16(raw[4], raw[5]) / 16384.0
        temp = s16(raw[6], raw[7]) / 333.87 + 21.0
        gx = s16(raw[8], raw[9]) / 131.0
        gy = s16(raw[10], raw[11]) / 131.0
        gz = s16(raw[12], raw[13]) / 131.0
        rst = 1 if btn.value() == 0 else 0

        # 超精简 CSV 帧（~50 字节，约 100 Hz，极低延迟）
        print('R,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.1f,%.2f,%d' % (ax, ay, az, gx, gy, gz, temp, dt_ms, rst))

        cnt += 1
        if cnt % 50 == 0:
            led.value(0 if led.value() else 1)
        time.sleep_ms(8)


if __name__ == '__main__':
    main()
