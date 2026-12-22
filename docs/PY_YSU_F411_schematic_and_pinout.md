# PY_YSU_F411（STM32F411CEU6）主板原理图还原与引脚速查

> 本文档根据主板实物高清照片与板载 MicroPython（`PY_YSU_F411_PRO`）实测寄存器/电学探测综合还原，适用于燕山大学工程训练中心 STM32F411CE 主控板。
>
> 注：因主板为黑油多层 PCB，部分内层/底层走线无法单靠顶层肉眼确认，关键引脚均已通过 **STM32 寄存器读取 + 上下拉电学探测 + SPI 芯片 JEDEC ID 实测** 验证；个别无丝印标记的辅助阻容标注为“推测”。

---

## 1. 功能框图（原理图还原）

```mermaid
flowchart LR
    subgraph PWR["电源与USB-C"]
        USBC["Type-C 5V/D-/D+"] -->|"R7,R6 = 5.1kΩ CC下拉"| GND1["GND"]
        USBC -->|"5V"| LDO["U2 AMS1117-3.3 (C12,C13)"]
        LDO -->|"3V3"| PWRLED["PWR红灯 (R14=510Ω)"]
        USBC -->|"R4=22Ω D-"| PA11["PA11 (USB_DM)"]
        USBC -->|"R5=22Ω D+"| PA12["PA12 (USB_DP)"]
    end

    subgraph MCU["主控 STM32F411CEU6 (UFQFPN48)"]
        PA11
        PA12
        CORE["Cortex-M4 100MHz\n512KB Flash / 128KB RAM"]
    end

    subgraph CLK["时钟电路"]
        HSE["25.000MHz 晶振 (C10,C11)"] -->|"PH0 / PH1"| CORE
        LSE["32.768kHz 晶振 (C5,C8,C9)"] -->|"PC14 / PC15"| CORE
    end

    subgraph BOOT["复位/启动/下载"]
        RSTBTN["RST按键 + R13(10kΩ) + C7"] -->|"NRST"| CORE
        SWD["顶部5P: BT0/3V3/GND/DIO/CLK"] -->|"BOOT0, PA13, PA14"| CORE
        R3["R3 = 5.1kΩ 下拉"] -->|"PB2 (BOOT1)"| CORE
    end

    subgraph ONBOARD["板载外设"]
        CORE -->|"PC13 (低电平亮)"| LED["C13 LED (R17=510Ω -> 3V3)"]
        BTN["PA0按键 -> GND"] -->|"PA0 (开PULL_UP)"| CORE
        CORE -->|"PA4(CS), PA5(SCK)\nPA7(MOSI), PB4(MISO)"| FLASH["Winbond W25Q32\n4MB SPI Flash (C14)"]
    end
```

---

## 2. 重点：不能乱用 / 受限引脚清单

### A. 排针上明确禁止当普通 GPIO 使用的引脚
| 引脚 | 板载用途（已实测验证） | 不能用的原因 |
| :--- | :--- | :--- |
| **`PA11`** | USB `D-`（经 `R4=22Ω` 接 Type-C，AF10） | 操作会导致 USB 串口和 U 盘立刻掉线（板子排针处通常也不建议焊接/连接） |
| **`PA12`** | USB `D+`（经 `R5=22Ω` 接 Type-C，AF10） | 同上，USB 通信专用 |
| **`PC14`** | 32.768 kHz 晶振（LSE `OSC32_IN`） | 物理直连晶振与电容，实测内部上拉拉不动；STM32 限制其驱动能力极弱 |
| **`PC15`** | 32.768 kHz 晶振（LSE `OSC32_OUT`） | 同上，晶振专用 |

### B. B 口 / 启动与调试相关的受限引脚（极易踩坑！）
| 引脚 | 板载用途（已实测验证） | 注意事项 |
| :--- | :--- | :--- |
| **`PB2`** | `BOOT1` 启动配置脚（经 `R3=5.1kΩ` 下拉到 GND） | 实测内部上拉无法拉高（固定为 `0`），**不要当普通输入/上拉引脚**，更不能在上电复位时被外部拉高 |
| **`PB3`** | 默认 JTAG `JTDO/SWO`（复位为 `AF0`） | 复位瞬间为调试复用态，做普通 IO 时需重新初始化，且部分调试场景会冲突 |
| **`PB4`** | 默认 JTAG `NJTRST`（`AF0`）**且直连板载 W25Q32 `DO/MISO`** | 物理挂接板载 SPI Flash；如果同时使用 `PA4` 拉低则会与 W25Q32 总线冲突 |
| **`PA13` / `PA14`** | `SWDIO` / `SWCLK`（引出在顶部 5 针下载口） | ST-Link 烧录调试专用，未引出到左右排针 |
| **`PA15`** | 默认 JTAG `JTDI`（复位为 `AF0`） | 复位默认复用态，需在代码里明确配置 `Pin('A15', ...)` 才转为普通 IO |

### C. 板载外设已占用的引脚（可用但需避开冲突）
| 引脚 | 板载连接 | 说明 |
| :--- | :--- | :--- |
| **`PC13`** | 板载蓝色/红色用户 LED（经 `R17=510Ω` 接 `3V3`） | 低电平点亮，实测悬空/下拉也被拉高为 `1` |
| **`PA0`** | 板载用户按键（按下接 `GND`） | 需开 `Pin.PULL_UP`；按下时接通 GND，外接推挽输出时注意勿按按键短路 |
| **`PA4` / `PA5` / `PA7` / `PB4`** | 板载 **Winbond W25Q32**（4 MB SPI Flash，JEDEC ID `0xEF 0x40 0x16`） | 分别是 `/CS`、`SCK`、`MOSI`、`MISO`。不用板载 Flash 时，只要不把 `PA4` 拉低，`PA5/PA7/PB4` 不受影响；但接外设时尽量优先用其它空闲引脚 |

---

## 3. 左右 20P 排针完整引脚图（实物俯视，USB 口朝上）

| 左侧排针（上→下） | 备注 / 常用复用 | 右侧排针（上→下） | 备注 / 常用复用 |
| :---: | :--- | :---: | :--- |
| `5V` | USB 5V 电源 | `3V3` | LDO 3.3V 输出 |
| `5V` | USB 5V 电源 | `3V3` | LDO 3.3V 输出 |
| `G` | GND | `G` | GND |
| `B12` | SPI2_NSS / 普通 IO | `G` | GND |
| `B13` | SPI2_SCK / 普通 IO | `G` | GND |
| `B14` | SPI2_MISO / 普通 IO | `B10` | **I2C2_SCL** / 普通 IO |
| `B15` | SPI2_MOSI / 普通 IO | `B2` | ⚠️ **BOOT1（板载 5.1kΩ 下拉，慎用）** |
| `A8` | **I2C3_SCL** / PWM / 普通 IO | `B1` | ADC / PWM / 普通 IO |
| `A9 (TX)` | **UART1_TX**（超声/串口常用） | `B0` | ADC / PWM / 普通 IO |
| `A10 (RX)` | **UART1_RX**（超声/串口常用） | `A7` | SPI1_MOSI（挂 W25Q32 DI）/ ADC / PWM |
| `A11` | ❌ **USB_DM（禁用）** | `A6` | ADC / PWM / 普通 IO |
| `A12` | ❌ **USB_DP（禁用）** | `A5` | SPI1_SCK（挂 W25Q32 CLK）/ ADC |
| `A15` | 默认 JTDI（配置后可用） | `A4` | SPI1_CS（挂 W25Q32 /CS）/ ADC |
| `B3` | ⚠️ 默认 JTDO（谨慎使用） | `A3` | **UART2_RX**（蓝牙常用）/ ADC |
| `B4` | ⚠️ 默认 NJTRST + **W25Q32 MISO** | `A2` | **UART2_TX**（蓝牙常用）/ ADC |
| `B5` | 普通 IO / PWM | `A1` | ADC / PWM / 普通 IO |
| `B6` | **I2C1_SCL** / PWM / 普通 IO | `A0` | 板载按键 `K0`（按下接 GND）/ ADC |
| `B7` | **I2C1_SDA** / PWM / 普通 IO | `C15` | ❌ **32.768kHz 晶振（禁用）** |
| `B8` | **I2C3_SDA** / PWM / 普通 IO | `C14` | ❌ **32.768kHz 晶振（禁用）** |
| `B9` | **I2C2_SDA** / PWM / 普通 IO | `C13` | 板载指示灯（低电平亮） |

### 顶部 5P 排针（左→右）
`BT0`（BOOT0） · `3V3` · `GND` · `DIO`（`PA13` SWDIO） · `CLK`（`PA14` SWCLK）

### 实物照片单应性推算尺寸（2.54 mm 标准网格）
- **`PY_YSU_F411` 左右 2×20P 排针中心距**：**`11` 格（`27.94 mm`）**（经顶部 5P 丝印框/针距、UFQFPN48 引脚跨距与正交角、圆形校徽宽高比交叉核验，误差 `<1%`；显著优于 `10` 格或 `12` 格）。
- **`MPU-6500`**：10P 排针占 `10` 格高，PCB 平放宽约 **`6` 格**（`~15.2 mm`）。
- **无源蜂鸣器**：3P 排针，PCB 平放长约 **`9.3` 格**、高约 **`4.6` 格**（插直 3P 排母竖立更省面积）。
- **共阴 RGB LED**：4P 排针，PCB 约 **`5 × 5` 格**（平放含灯头长约 `7.3` 格）。
- **`US-100` 超声波**：5P 排针，PCB 约 **`19 × 9.2` 格**（标准 `45 × 20 mm`，排针位于长边正中）。

---

## 4. MicroPython 固件（`PY_YSU_F411_PRO`）硬件外设默认引脚映射

以下为直接查询板载固件寄存器获得的真实映射：
- `UART(1)`：`TX = A9`, `RX = A10`
- `UART(2)`：`TX = A2`, `RX = A3`
- `I2C(1)`：`SCL = B6`, `SDA = B7`
- `I2C(2)`：`SCL = B10`, `SDA = B9`
- `I2C(3)`：`SCL = A8`, `SDA = B8`
- `SPI(1)`：`SCK = A5`, `MISO = B4`, `MOSI = A7`（板载 `W25Q32` 使用此总线，`CS = A4`）
- `SPI(2)`：`SCK = B13`, `MISO = B14`, `MOSI = B15`
- 内置冻结驱动模块：`ssd1306`、`dht`、`max7219`、`tm1638`、`ws2812`、`onewire`

### 硬件定时器 PWM 可用引脚表（课堂课件核对）
| 定时器 | 可用 PWM 引脚（注意避开 `PA11` / `PB3` / `PB4` 等受限脚） |
| :--- | :--- |
| `TIM1` | `PA8`, `PA9`, `PA10`, ~~`PA11`~~, `PA7`, `PB0`, `PB1`, `PB13`, `PB14`, `PB15` |
| `TIM2` | `PA0`, `PA1`, `PA2`, `PA3`, `PA5`, `PA15`, ~~`PB3`~~, `PB10` |
| `TIM3` | `PA6`, `PA7`, `PB0`, `PB1`, ~~`PB4`~~, `PB5` |
| `TIM4` | `PB6`, `PB7`, `PB8`, `PB9` |
| `TIM5 (32位)` | `PA0`, `PA1`, `PA2`, `PA3` |
| `TIM9` | `PA2`, `PA3` |
| `TIM10` | `PB8` |
| `TIM11` | `PB9` |

### 课堂已发放外设模块记录
- **共阴 RGB LED 模块（4P：`R` / `G` / `B` / `GND`）**：板载 `1.2 kΩ`（丝印 `122`）限流电阻，共阴极接 `GND`，高电平/PWM 占空比越大越亮。推荐接 `TIM4`（`PB6/PB7/PB8`）或 `PA6/PB0/PB1`。
- **蜂鸣器模块（3P：`VCC` / `BEEP` / `GND`）**：带 `PWR` 和 `WORK` 指示灯及三极管驱动（丝印 `J6`），接 `3V3` 与 `GND`，`BEEP` 接任意 PWM 引脚（如 `PB9` 或 `PA6`），实测为无源蜂鸣器、高电平/PWM 驱动有效。
- **MPU-9250/6500 姿态传感器（I2C）**：接 `VCC→3V3`、`GND→G`、`SCL→PB6`（或 `PB10`）、`SDA→PB7`（或 `PB9`），其余引脚悬空，默认 I2C 地址 `0x68`（`WHO_AM_I` 寄存器 `0x75`）。
- **US-100 超声波测距模块**：支持双模式（由背面跳线帽控制）：
  - **插跳帽（UART 串口模式，推荐）**：`VCC→3V3`、`GND→G`、`Trig/TX→PA9(UART1_TX)`、`Echo/RX→PA10(UART1_RX)`，`9600 8N1`，发 `0x55` 读 2 字节距离（mm）、发 `0x50` 读温度。
  - **拔跳帽（GPIO 计时模式）**：传统 Trig/Echo 测高电平脉宽。
- **HW-504 双轴摇杆模块（5P：`GND` / `+5V` / `VRx` / `VRy` / `SW`）**：⚠️ **供电务必接 `3V3`（勿接 `5V`，防止超 STM32 ADC 3.3V 耐压）**；推荐 `VRx→PA1`、`VRy→PB0`（ADC 通道）、`SW→PB1`（`Pin.PULL_UP` 按下为 0）。
