# Electronic Craft Internship

电子工艺实习完整工程仓库（硬件洞洞板图纸、MicroPython 嵌入式固件、跨平台工具与文档）。

## 📱 手机网页 BLE 控车监测台（GitHub Pages 零安装直开）

- **在线 HTTPS 控制台**：**https://lyz5d.github.io/electronic-internship/tools/car_web_ctrl/**（零 CDN 依赖单文件 [index.html](tools/car_web_ctrl/index.html)，手机用 **Chrome / Edge** 打开直连 `YSU_CAR`）
  - 支持 SVG 人工地平仪、Pitch/Roll 过桥报警与震动、US-100 彩色测距条、三模式严格互斥切换（`MJ`/`MI`/`MP`/`M`）、按住走/点按保持双操控模式、异步串行 BLE 发送队列（急停 `S` 插队）及电脑键盘调试。
- **配套车端固件**：[firmware/14_smart_car/main.py](firmware/14_smart_car/main.py)（L298N 四口单向差速 + US-100 100ms 中值滤波避障掉头 + MPU-6500 过桥双报警 + 30cm 物体跟随 + 手柄/手机双连并发）

## 图纸直达（`hardware/`，扁平放置）

### ⭐ 双板合并打印焊接手册（8 页白底 A4 300DPI，粗锡线 · 0 回环 · 一图一页）
- **[solder_guide_remote_and_car.pdf](hardware/solder_guide_remote_and_car.pdf)**（P1–4 遥控器横板 `54×33` · **OLED 顶行 01 / 主控贴底行 14..33 宽 12 列 / 独立双 I2C + B5 蜂鸣器 / 0 回环 / 4 飞线**；P5–8 智能小车竖板 `33×54`，含正面摆放 / 背面镜像粗线 / 独立飞线大图 / 通断全测与防连锡表）

### 1. 双摇杆 + 陀螺仪无线遥控手柄（`PY-9X15CM-2.54`，Switch-Lite 双手布局）
- **⭐ 全拖锡少飞线终版（0 背面交叉 / 0 冗余回环 / 4 飞线 / OLED 顶行 01 零干涉）**：
  - 正面布局图：[remote_perfboard_top.png](hardware/remote_perfboard_top.png)
  - 背面镜像连焊图：[remote_perfboard_bottom.png](hardware/remote_perfboard_bottom.png)
  - 精确坐标与万用表全测表：[remote_perfboard_coords.md](hardware/remote_perfboard_coords.md)
- **历史备选 · 井字线束版（旧孔位参考）**：
  - 正面布局图：[remote_harness_top.png](hardware/remote_harness_top.png) / 背面：[remote_harness_bottom.png](hardware/remote_harness_bottom.png) / 施工表：[remote_harness_coords.md](hardware/remote_harness_coords.md)

### 2. 智能小车车载主控板（`PY-9X15CM-2.54` 竖板 `33×54` = `8.38×13.72 cm`，匹配长条底盘）
- **⭐ 规范单层连焊版（0 背面交叉 / 4 飞线 `< 5` 条，100% 符合题目要求）**：
  - 正面布局图（`US-100` 车头朝前、`USB-C` 车尾调试）：[car_perfboard_top.png](hardware/car_perfboard_top.png)
  - 背面镜像连焊图（含 41 处黄圈防连锡点）：[car_perfboard_bottom.png](hardware/car_perfboard_bottom.png)
  - 精确坐标 / 飞线 / 通断全测 / L298N 安全清单：[car_perfboard_coords.md](hardware/car_perfboard_coords.md)
- *(旧横板 `54×33` 少焊线束版 `car_harness_*` 方向相反，仅作接线参考，如需少焊版请重排为竖板 `33×54`)*

### 3. 五角星电子幸运转盘（NE555 + CD4017 + CHV31）
- 正面布局图：[perfboard_front_layout.png](hardware/perfboard_front_layout.png)
- 背面连焊图：[perfboard_back_solder.png](hardware/perfboard_back_solder.png)
- 坐标表：[perfboard_coords.md](hardware/perfboard_coords.md)
- 方案一元件图：[perfboard_plan01_front_components.png](hardware/perfboard_plan01_front_components.png) / [A4 打印 PDF](hardware/perfboard_plan01_front_components_A4.pdf) / [多方案汇总 PDF](hardware/perfboard_plans_1_2_3_4_6_A4.pdf)

## 目录结构

```text
.
├── hardware/           # 全部洞洞板图纸与坐标表（扁平直放，深度 1）
├── firmware/           # MicroPython 开发板代码（01..10 实验 + 12 手柄固件 + 14 智能小车固件）
├── tools/              # 跨平台工具与网页（car_web_ctrl 手机 BLE 控制台、布线求解、蓝牙 AT/回环、PC 模拟小车等）
├── docs/               # 引脚图、Day1/Day2 笔记、蓝牙协议、参考图、课程例程与板载备份
├── AGENTS.md           # AI Agent 协作指南
└── requirements.txt    # Python 依赖（mpremote / pyserial / bleak / pillow）
```

## 快速使用

```bash
# 安装 Python 依赖
pip install -r requirements.txt

# 重新生成手柄洞洞板图纸（主板实拍推算排距 11 格=27.94mm，自动输出到 hardware/）
python3 tools/solve_perfboard_layout.py --mcu-dx 11

# 实验室拉取更新
git clone https://github.com/lyz5d/electronic-internship.git
git pull
```

> Windows PowerShell 下可使用 `.\tools\mp.ps1 info|ls|run|deploy` 管理 MicroPython 开发板；`tools/imu_visualizer_web/` 可在目录内执行 `npm install && node server.mjs` 启动 3D 姿态网页。
