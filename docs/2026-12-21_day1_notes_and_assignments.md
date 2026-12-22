# 2026-12-21 电子工艺实习（Day 1）信息、实测参数与原始图片归档

本文件汇总 2026-12-21 全天已核验的硬件实测信息、课堂课件推导、全套模块接线方案、已完成项目及全部 11 张原始图片索引。

---

## 1. 原始图片归档索引（共 11 张）

### A. 课堂 PPT 课件（`Materials/slides/`）
1. [2026-12-21_01_machine_Pin_LED闪烁控制.jpg](ref_images/2026-12-21_01_machine_Pin_LED闪烁控制.jpg) — `5.2.1` 板载 `PC13` LED 原理图（`510Ω` 接 `3V3`，低电平亮）与闪烁代码
2. [2026-12-21_02_machine_Pin_板载按键单击切换.jpg](ref_images/2026-12-21_02_machine_Pin_板载按键单击切换.jpg) — `5.2.2` 板载 `PA0` 按键原理图（按下接 GND）与单击切换代码
3. [2026-12-21_03_machine_PWM_呼吸灯与定时器引脚表.jpg](ref_images/2026-12-21_03_machine_PWM_呼吸灯与定时器引脚表.jpg) — `machine.PWM` 呼吸灯（`A0—C13` 飞线）与 STM32F411 定时器 PWM 引脚表
4. [2026-12-21_04_NE555叮咚门铃电路及原理.jpg](ref_images/2026-12-21_04_NE555叮咚门铃电路及原理.jpg) — NE555 叮咚门铃电路图与周期计算公式

### B. 主控板、外设模块与接线实物照（`Materials/schematics/`）
5. [PY_YSU_F411_board_photo.jpg](ref_images/PY_YSU_F411_board_photo.jpg) — 燕山大学工程训练中心 `PY_YSU_F411`（STM32F411CEU6）主板高清正面照
6. [module_buzzer_and_rgb_led.jpg](ref_images/module_buzzer_and_rgb_led.jpg) — 3P 无源蜂鸣器模块 + 4P 共阴 RGB LED 模块（含 `1.2kΩ` 限流电阻）
7. [module_mpu6500_front.jpg](ref_images/module_mpu6500_front.jpg) — 蓝色 `MPU-9250/6500` 姿态传感器正面与 X/Y/Z 丝印坐标系
8. [module_us100_front.jpg](ref_images/module_us100_front.jpg) — 绿色 `US-100` 超声波测距模块正面（5P：`VCC/Trig/Echo/GND/GND`）
9. [module_hw504_joystick.jpg](ref_images/module_hw504_joystick.jpg) — 黑色 `HW-504` 双轴 PS2 摇杆模块（5P：`GND/+5V/VRx/VRy/SW`）
10. [module_us100_back_no_jumper.jpg](ref_images/module_us100_back_no_jumper.jpg) — `US-100` 背面实拍（2P `Select` 为空针无跳帽 → GPIO 计时模式）
11. [2026-12-21_us100_and_buzzer_wiring.jpg](ref_images/2026-12-21_us100_and_buzzer_wiring.jpg) — `US-100` + 更换后的新蜂鸣器实测接线照

---

## 2. 硬件与外设实测档案

完整主板原理图还原与 40P 排针定义见 [PY_YSU_F411_schematic_and_pinout.md](PY_YSU_F411_schematic_and_pinout.md)。

| 外设/器件 | 实测型号/关键参数 | 实测要点与避坑记录 |
| :--- | :--- | :--- |
| **主控板** | `PY_YSU_F411`（STM32F411CE，`PY_YSU_F411_PRO`，MicroPython `v1.29.0`） | 空载 RAM `~86 KB`，板载 U 盘 Flash `47 KB`；板载 8 脚 Flash 实测为 Winbond `W25Q32`（`0xEF 0x40 0x16`，接 `SPI1`: `CS=A4, SCK=A5, MOSI=A7, MISO=B4`）。**禁用脚**：`A11/A12/C14/C15`；**慎用脚**：`B2/B3/B4/A13/A14/A15`。 |
| **无源蜂鸣器** | 3P（`VCC / BEEP / GND`），高电平/PWM 驱动有效 | 接 `B9`（`TIM11_CH1`），与 `B6/B7 (TIM4)`、`B8 (TIM10)` 定时器完全独立互不冲突；上午初代蓝色蜂鸣器故障，下午已更换新模块。 |
| **共阴 RGB LED** | 4P（`R / G / B / GND`），板载 `1.2 kΩ`（`122`）电阻 | 高电平点亮，可直接接 3.3V PWM（推荐 `B6/B7/B8`）。 |
| **MPU-6500** | 实测 `I2C` 地址 `0x68`，`WHO_AM_I = 0x70`（真 **MPU-6500** 六轴） | 自带板载 3.3V LDO，可接主板 `5V` 或 `3V3`；未校准原始陀螺仪零偏实测约 `gx=+2.8, gy=+2.4, gz=-2.0 °/s`；建议 `I2C` 用 `100 kHz` 并在代码里加掉线自动重连唤醒。 |
| **US-100 超声波** | 背面 `Select` 无跳帽 → **GPIO 计时模式** | `Trig=A9, Echo=A10` 实测稳定读数（`58.0~58.8 cm`）；注意 `Echo` 空闲被模块拉低为 `0V`，若读数持续 `-2` 优先检查 `VCC/GND` 供电与共地是否虚接。 |
| **HW-504 双轴摇杆** | 5P（`GND / +5V / VRx / VRy / SW`） | ⚠️ **严禁接 `5V`，必须接 `3V3`**（保护 STM32 ADC 3.3V 耐压）；实测静止中位 `VRx ≈ 31750`、`VRy ≈ 33740`，`SW` 上拉未按为 `1`；若两轴同时飙至 `65500+` 则说明 **`GND` 虚接/断开**。 |

---

## 3. 课堂作业核心理论推导：NE555 叮咚门铃频率计算

对照课件 [2026-12-21_04_NE555叮咚门铃电路及原理.jpg](ref_images/2026-12-21_04_NE555叮咚门铃电路及原理.jpg)，参数：$R_1 = R_2 = R_3 = R_4 = 47\text{ k}\Omega$，$C_2 = 10\text{ nF}$，$C_1 = 10\ \mu\text{F}$：

- **按下 S1（高音“叮”，$R_1$ 被 $D_2$ 短路）**：
  $$T_{\text{叮}} = 0.7 (R_2 + 2R_3) C_2 = 0.7 \times 141\text{ k}\Omega \times 10\text{ nF} = 0.987\text{ ms} \implies f_{\text{叮}} \approx \mathbf{1013\text{ Hz}}$$
- **松开 S1（低音“咚”，$R_1$ 串入）**：
  $$T_{\text{咚}} = 0.7 (R_2 + 2R_3 + R_1) C_2 = 0.7 \times 188\text{ k}\Omega \times 10\text{ nF} = 1.316\text{ ms} \implies f_{\text{咚}} \approx \mathbf{760\text{ Hz}}$$
- **频率比**：$f_{\text{叮}} / f_{\text{咚}} = 4 / 3$（音乐纯四度音程）；余音放电时间常数 $\tau = R_4 C_1 = 0.47\text{ s}$（实际维持约 $0.5\text{ s} \sim 0.8\text{ s}$）。

---

## 4. 全套 4 模块免面包板直插总方案（15 根线，零冲突）

| 模块 | 模块引脚 | 主板排针 | 备注 |
| :--- | :--- | :--- | :--- |
| **MPU-6500** | `VCC / GND / SCL / SDA` | `左5V(1) / 右G(3) / B6 / B7` | 板载 LDO 自动降 3.3V，其余 6 脚悬空 |
| **US-100 超声波** | `VCC / GND / Trig / Echo` | `右3V3(1) / 右G(4) / A9 / A10` | 背面无跳帽，GPIO 计时模式 |
| **HW-504 摇杆** | `+5V / GND / VRx / VRy / SW` | `右3V3(2) / 右G(5) / A1 / B0 / B1` | 供电必须接 `3V3` |
| **蜂鸣器** | `VCC / GND / BEEP` | `左5V(2) / 左G(3) / B9` | `TIM11_CH1` 独立 PWM |
| **模式按钮** | 板载按键 `K0` | `PA0` | 免接线 |

---

## 5. 已完成的实验项目目录（`firmware/`）

| 项目目录 | 说明 |
| :--- | :--- |
| `Projects/01_led_and_button/` | 5.2 课堂实验：板载 LED 闪烁（`led_blink.py`）与按键消抖单击切换（`main.py`） |
| `Projects/02_breathing_led/` | 板载 `PC13` 500 Hz 软件 PWM + Gamma 2.2 平滑呼吸灯 |
| `Projects/03_music_lightshow/` | 蜂鸣器 + RGB 声光同步音乐盒（《超级马里奥》《欢乐颂》《小星星》，`PA0` 切歌） |
| `Projects/04_dingdong_rgb/` | 作业：NE555 风格叮咚门铃（按下叮、抬起咚延时停）+ 10 色高区分度 RGB 闪烁 |
| `Projects/05_parking_radar/` | 汽车倒车雷达（US-100 GPIO 测距 + 蜂鸣器渐急报警，`PA0` 一键静音） |
| `Projects/06_imu_visualizer/` | 100 Hz 原始无滤波 MPU-6500 固件 + Node.js/Three.js 3D 桌面实时姿态可视化网页 |
| `Projects/07_air_raid_siren/` | 作业：多传感器连续手操调音防空警报（`PA0` 循环切换：超声 / 陀螺仪倾角 / 双轴摇杆） |

> 另：两块主控板的原有文件均已备份至 `docs/board_backup/2026-12-21_initial/` 与 `docs/board_backup/board_367C38493233/`。
