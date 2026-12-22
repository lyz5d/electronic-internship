"""
0.96 寸 I2C OLED (SSD1306, 128x64) 硬件测试脚本
默认接线（PY_YSU_F411 硬件 I2C(1)）：
    OLED GND -> 主板 G
    OLED VCC -> 主板 3V3
    OLED SCL -> 主板 B6
    OLED SDA -> 主板 B7
"""

import time
from machine import SoftI2C, Pin
from ssd1306 import SSD1306_I2C


def init_oled():
    # STM32 固件内置 ssd1306 的 write_data 使用了 i2c.writevto()，
    # 硬件 I2C(1) 不支持 writevto，因此需在 B6/B7 上使用 SoftI2C
    i2c = SoftI2C(scl=Pin("B6"), sda=Pin("B7"), freq=400_000)
    devs = i2c.scan()
    print("SoftI2C(B6/B7) 扫描结果:", [hex(d) for d in devs])
    if 0x3C in devs:
        addr = 0x3C
    elif 0x3D in devs:
        addr = 0x3D
    else:
        raise OSError("未检测到 OLED (0x3C/0x3D)，请检查 GND/VCC/SCL(B6)/SDA(B7) 接线！")
    oled = SSD1306_I2C(128, 64, i2c, addr=addr)
    return oled, addr


def main():
    oled, addr = init_oled()
    print("OLED 初始化成功，地址:", hex(addr))

    # 1. 静态全要素画面测试（边框 + 文字 + 反显标题栏）
    oled.fill(0)
    oled.rect(0, 0, 128, 64, 1)
    oled.fill_rect(2, 2, 124, 14, 1)
    oled.text("PY_YSU_F411", 20, 5, 0)  # 反显文字
    oled.text("OLED 128x64 OK", 8, 22, 1)
    oled.text("I2C1 Addr:" + hex(addr), 8, 34, 1)
    oled.text("SCL:B6  SDA:B7", 8, 46, 1)
    oled.show()
    time.sleep(2)

    # 2. 动态刷新测试（弹跳方块 + 进度条，约 4 秒）
    bx, by = 10, 26
    vx, vy = 3, 2
    print("开始动态刷新测试（约 4 秒）...")
    for frame in range(80):
        oled.fill(0)
        oled.rect(0, 0, 128, 64, 1)
        oled.text("OLED TEST", 4, 4, 1)
        oled.text("F:" + str(frame), 82, 4, 1)
        oled.hline(0, 15, 128, 1)

        # 弹跳方块
        oled.fill_rect(bx, by, 10, 10, 1)
        bx += vx
        by += vy
        if bx <= 2 or bx >= 116:
            vx = -vx
        if by <= 17 or by >= 42:
            vy = -vy

        # 底部进度条
        oled.rect(4, 54, 120, 7, 1)
        bar_w = int((frame + 1) * 116 / 80)
        oled.fill_rect(6, 56, bar_w, 3, 1)

        oled.show()
        time.sleep_ms(50)

    # 3. 最终驻留画面（脚本退出后 OLED 仍保持显示）
    oled.fill(0)
    oled.rect(0, 0, 128, 64, 1)
    oled.fill_rect(2, 2, 124, 14, 1)
    oled.text("OLED TEST OK!", 12, 5, 0)
    oled.text("Hello YSU F411", 8, 22, 1)
    oled.text("128x64 SSD1306", 8, 34, 1)
    oled.text("I2C1:" + hex(addr) + " PASS", 8, 48, 1)
    oled.show()
    print("OLED 全部测试完成，最终画面已驻留显示！")


if __name__ == "__main__":
    main()
