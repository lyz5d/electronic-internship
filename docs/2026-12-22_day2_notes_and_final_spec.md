# 2026-12-22 电子工艺实习（Day 2）全量进度、硬件档案与迁移说明

本文件汇总 2026-12-22 新发模块、最终考核题目、蓝牙三端并发实测配置、手柄遥控器已验证代码，以及迁移至新电脑的一键环境恢复命令。

---

## 1. Day 2 归档图片索引（共 9 张）
- `Materials/schematics/modules/`：
  1. [module_l298n_front.jpg](ref_images/module_l298n_front.jpg) / [module_l298n_back.jpg](ref_images/module_l298n_back.jpg) — L298N 双路 H 桥驱动模块正反面（注意通电前清理 `+5V` 柱散落铜丝）
  2. [module_dc_fan_motor.jpg](ref_images/module_dc_fan_motor.jpg) — 130 小型直流电机 + 四叶黄风扇
  3. [module_4wd_car_chassis.jpg](ref_images/module_4wd_car_chassis.jpg) — 4WD 四驱 TT 减速电机小车底盘
  4. [module_battery_box.jpg](ref_images/module_battery_box.jpg) — 黑色带盖电池盒（1 个）
  5. [ref_perfboard_solder_back.jpg](ref_images/ref_perfboard_solder_back.jpg) / [ref_perfboard_py_9x15cm_front.jpg](ref_images/ref_perfboard_py_9x15cm_front.jpg) — 单层连焊工艺参考与 `PY-9X15CM-2.54` 洞洞板实物（51 列 × 33 行）
- `Materials/slides/`：
  6. [2026-12-22_01_电池盒与L298N电机驱动.jpg](ref_images/2026-12-22_01_电池盒与L298N电机驱动.jpg) — 电池盒 + L298N 驱动风扇/车轮 PPT（第 83 页）
  7. [2026-12-22_02_2026工训软件题目_第1页.jpg](ref_images/2026-12-22_02_2026工训软件题目_第1页.jpg) — 最终综合大作业题目要求（第 1/2 页）

---

## 2. 最终考核题目摘要（第 1/2 页，冲 90 分困难档 + 附加分）
- **基础（60 分）**：摇杆手柄控车（前进/左转/右转/加速/减速）+ OLED 显示车辆姿态（含俯仰角等）与速度 + 超声波遇近障停车并掉头、蜂鸣器报警。
- **进阶（75 分）**：加入手机蓝牙控车；支持摇杆按钮/板载按钮/手机蓝牙切换控制模式（2 模式互斥）。
- **困难（90 分）**：加入陀螺仪控车；支持摇杆按钮/板载按钮/陀螺仪/手机蓝牙切换控制模式（3 模式互斥）。
- **过桥必测（每种模式过桥 2 次）**：
  - 情况 1：直行过桥，**俯仰角（Pitch）超阈值报警**；
  - 情况 2：两轮走单边桥，**翻滚角（Roll）超阈值报警**。
- **附加项**：前方 `30 cm` 有物体移动时具备跟随功能。
- **焊接要求**：
  1. **严禁将任何模块直接焊到电路板**，必须使用排母/排针具备可拆卸能力（焊死 1 个焊点扣 1 分）；
  2. 车载板 & 手柄板使用洞洞板连焊走线，L298N、摇杆通过杜邦线和排针连接单片机（老师已口头补充：飞线不计分，但仍建议单层整洁布线）。

---

## 3. 已配置并实测通过的双蓝牙三端并发档案（`www.hc01.com V1.2`）
详见 [Projects/11_bluetooth_playground/README.md](bluetooth_protocol.md)：
- **从机 `YSU_CAR`**（装小车，未贴“主”）：MAC `14260000026E`，`ROLE=0`，`BTMODE=0`，`9600` bps。每收到 `IM_CONN`/`IM_DISC` 后发送 `AT+ADV=1` 保持广播，实测可**同时连接手柄 (`0000`) + 手机/电脑 BLE (`0001`)** 全双工并发收发！
- **主机 `YSU_CTRL`**（装手柄，贴“主”）：MAC `0926000002BD`，`ROLE=1`，`BTMODE=0`，`BIND=14260000026E`，`9600` bps；开机发 `AT+CONNECT=0,14260000026E` 自动连小车。

---

## 4. 已验证完成的手柄遥控器进度（`firmware/12_remote_controller/` & `hardware/`）
- **固件**：[main.py](../firmware/12_remote_controller/main.py)（已烧录至主板 `356036683035` 并实测一次通过：OLED `0x3C`、MPU-6500 `0x68` 修复轴向互补滤波+零偏校准、双摇杆 `HW-504`×2 4 路 ADC 自动中位校准、蓝牙 `YSU_CTRL` 10Hz 自动连接双向收发）。
- **PC 模拟小车测试台**：[pc_mock_car.py](../tools/pc_mock_car.py)（插 `YSU_CAR` 即可在电脑端模拟小车并触发过桥俯仰/翻滚/障碍报警回传手柄 OLED）。
- **待续任务**：
  1. ✅ 已完成 `tools/solve_perfboard_layout.py` 单层零飞线/零交叉洞洞板求解，图纸已直放 `hardware/remote_perfboard_top.png`、`hardware/remote_perfboard_bottom.png`、`hardware/remote_perfboard_coords.md`；
  2. 焊接手柄洞洞板 & 设计焊接车载端洞洞板；
  3. 编写车载端固件（L298N 四轮 + US-100 避障掉头/30cm 跟随 + MPU-6500 过桥 Pitch/Roll 报警 + OLED + 蜂鸣器 + RGB + `YSU_CAR` 三端互斥控制）与手机蓝牙 APP 对接。

---

## 5. 迁移到自己电脑后的一键恢复环境步骤
解压到任意无中文路径（如 `E:\EE_Practice`）后，在 PowerShell 中执行：
```powershell
cd E:\EE_Practice
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
# 验证主控板连接：
.\tools\mp.ps1 info
```
*(若要运行 `tools/imu_visualizer_web`，在该目录执行 `npm install` 即可恢复 `node_modules`。)*
