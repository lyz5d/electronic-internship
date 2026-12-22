# AGENTS.md — Workspace Guide for AI Agents

本文件用于指导在本工作区（`electronic-internship`）中协作的 AI Agent（如 Antigravity / AGY、Hermes、Codex 等）。

---

## 1. 项目定位与真实工作流

这是一个**单人全栈主导**的电子工艺实习工程仓库，采用**双机异地协作模式**：

* **宿主机（Arch Linux 台式机，宿舍）**：主力开发与分析大脑（通过 AGY Remote Control / Hermes 远程操控）。
  * 已安装工具：`ngspice-47`（含全套 XSPICE 混合信号模块）、`KiCad 10`、`Python 3`（`numpy`/`scipy`/`matplotlib`/`Pillow`）、`qemu`/`virt-manager`、`gh` CLI。
  * 未安装：`wine`、Multisim。
* **现场机（Windows 笔记本，实验室）**：只作拉取代码、串口烧录、硬件实测与运行 Windows 闭源专用工具的终端。
* **同步通道**：公开 GitHub 仓库 `https://github.com/lyz5d/electronic-internship`（单人直接维护 `main` 分支，实验室电脑可免登录直接 `git pull`）。

---

## 2. 严格安全与 Git 铁律（必读！）

1. **本仓库为 Public（公开仓库）**：
   * **严禁提交**任何在 `raw/` 目录下的本地原始素材（包括老师发的电路原图、现场实拍照片、解压的资料包 PDF/原厂例程、`raw/NOTES.md`），绝对禁止对 `raw/` 使用 `git add -f`。
   * **严禁提交**大型二进制文件或安装包（`*.zip`, `*.exe`, `*.msi`, `*.dll`, `*.apk`, `*.mp4` 等，已在 `.gitignore` 中拦截）。
   * 提交到公开仓库的代码、注释与文档中，**不要包含学校名称、个人敏感信息、密钥或课程原图**。
2. **在实验室 Windows 电脑操作时**：
   * 不要修改该电脑的 `git config --global`；如需在现场提交，仅使用 `git config --local` 并使用最小权限临时令牌。

---

## 3. 工作区目录结构

```text
.
├── AGENTS.md           # 本指南（公开仓库追踪）
├── README.md           # 仓库说明与拉取命令（公开仓库追踪）
├── .gitignore          # 强制隔离 raw/、资料包与大二进制
├── firmware/           # ⭐ 仅放要同步进 MicroPython 开发板的纯净代码
├── hardware/           # 轻量化自建仿真网表/工程、自制配置文件
├── tools/              # 跨平台 Python 工具脚本（Linux / Windows 通用）
├── docs/               # 自整理的引脚表、通信协议、调试记录（脱敏版）
└── raw/                # [仅本地，已 gitignore] 原始资料库（见下节）
```

### 本地原始素材库（若在 Arch 台式机上运行，优先查阅）

当你在主开发机工作且本地存在 `raw/` 目录时，**不要重新解压根目录的 1GB 压缩包**，直接读取已整理好的本地参考：

* **`raw/NOTES.md`**：⭐ 首选上下文入口！已汇总老师电路图的逐引脚核对结果、CHV31/SU-03T 硬件排错要点、MicroPython 例程引脚冲突清单与最新进度。
* **`raw/photos/`**：老师下发的电路图（`teacher_schematic_lucky_wheel.jpg`）及后续现场实拍照片（焊板、接线、示波器波形等）。
* **`raw/extracted/`**：从大资料包提取的轻量化参考文档与原厂例程：
  * `raw/extracted/micropython/`：5 个原版 MicroPython 外设例程
  * `raw/extracted/chv31/`：CHV31 芯片/下载器手册、烧录指南、FAQ、`config.txt`
  * `raw/extracted/su03t/`：SU-03T 串口协议 `readme.txt`、示例配置 JSON、烧录指南
  * `raw/extracted/hardware_docs/`：Multisim 说明、CH340G USB2TTL 原理图与驱动文档

*(若本机没有 `raw/` 目录——例如在实验室拉取的纯净仓库——不要报错，按仓库内已有文档与用户最新指令推进。)*

---

## 4. 硬件与软件技术栈速览

### 硬件电路部分
* **核心课题**：双 NE555 + CD4017 + 10 路 NPN/LED + 蜂鸣器 + CHV31 语音模块的 10 路电子幸运转盘（详见本地 `raw/NOTES.md`）。
* **CHV31 语音芯片**：SOP8 封装，杰理系私有 `.f1a` 音频格式（总容量 ≤ 416KB），3 路 IO 电平触发（不支持串口控制），7/8 脚 105 电容必焊且 5V 下严禁短接。

### 嵌入式软件部分
* **主控**：运行 MicroPython 的 STM32 开发板（引脚风格 `A4/A5`、`B6/B7`、`A9/A10`，UART1=`PA9/PA10`）。
* **外设模块**：
  * `SSD1306` 128×64 I2C OLED（例程中文字模为左右双 8×16 块、逐行、MSB 在前）；
  * `US-100` 超声波测距（串口模式 `9600bps` 发 `0x55` 读 2 字节 `/10` cm，或 Trig/Echo 计时模式）；
  * `MPU6500` 六轴 IMU（I2C `0x68`，互补滤波解算 Pitch/Roll + 温度）；
  * `HC` 系列串口透传蓝牙模块；
  * `SU-03T` 离线语音识别模块（智能公元 `smartpi.cn` 网页配词条，串口帧 `0xAA 0x55 <msgno> <params...> 0x55 0xAA`）。

---

## 5. Linux vs Windows 工具链边界（给方案时务必遵守）

* **优先使用现代跨平台 / Linux 原生替代**：
  * MicroPython 开发与部署：`mpremote`（替代 Mu Editor）；
  * 串口调试：`tio` / `pyserial` / `Serial Studio`（替代 `sscom`、`HC-T`）；
  * OLED 中文字模：`tools/` 下的 Python + `Pillow` 脚本（替代 2002 年的 `PCtoLCD2002`）；
  * 音频前期处理：`edge-tts` / `ffmpeg` + 手写 `config.txt`（替代老旧 `TTSTools` 与参数工具）；
  * 电路预仿真验证：本机 `ngspice-47` + `matplotlib` 或 `KiCad 10`。
* **必须留给 Windows 现场机（或 Win VM / Wine）的闭源环节**：
  * Multisim 14 原生 `.ms14` 图形工程（若课程强求 `.ms14`）；
  * CHV31 的 MP3→`.f1a` 私有编码（`音频文件转换工具.exe`）与 `CH downloadtool V8.exe` 烧录；
  * SU-03T 的 `UniOneUpdateTool.exe` 串口固件烧录（依赖上电握手与 `MSCOMM32.OCX`）。

---

## 6. 代码与协作规范

1. **引脚集中管理**：所有 MicroPython 引脚号、I2C/UART 参数、阈值常量必须集中写在 `firmware/config.py`，严禁散落硬编码在各个驱动文件里（原厂例程之间存在明显引脚冲突）。
2. **`firmware/` 保持纯净**：不要把 PC 端工具脚本、图片、大文件放进 `firmware/`，保证现场可直接将整个 `firmware/` 目录同步进开发板。
3. **跨平台脚本优先**：写入 `tools/` 的脚本需同时兼容 Linux 和 Windows（避免写死 `/dev/ttyUSB0` 或 Linux 专属 shell 语法，用 `pathlib` 和命令行参数）。
4. **维护状态同步**：当用户发来新照片或阶段进展更新时，将照片归档到 `raw/photos/` 并同步更新 `raw/NOTES.md` 中的进度与排错记录。
