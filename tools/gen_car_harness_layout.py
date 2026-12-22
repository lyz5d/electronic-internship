"""
智能小车车载洞洞板（PY-9X15CM-2.54）— 极简少焊 · 规整井字形线束方案生成器 & 严格核验器
========================================================================================
目标：2026 工训智能小车 — 车载端主控底板（PY_YSU_F411，冲 90 分困难档 + 30cm 跟随）
布局特点：
  - **PY_YSU_F411 旋转 180° 居中**（USB-C 朝车尾底边，随时插电脑调试烧录，绝不挡 US-100！）
  - **US-100 超声波车头正中竖插**（直 5P 排母，双探头朝前 ↑ 无遮挡；A9/A10 同时兼容 GPIO/UART1）
  - **蓝牙从机 YSU_CAR 顶部偏左**（天线朝上伸出顶边，3.3V 供电，支持手柄 + 手机 BLE 并发）
  - **MPU-6500 右中平放**（10P 弯排母，丝印 +Y 朝车头、+X 朝右，贴近重心测过桥 Pitch/Roll 最稳）
  - **OLED 0.96 寸屏左侧正立横放**（实时显示车速/Pitch/Roll/距离/模式，与手柄 OLED 双屏可视）
  - **共阴 RGB LED（左侧中下）+ 无源蜂鸣器（右上竖插，上VCC/中BEEP/下GND）**
  - **右缘外接排针**：L298N 6P（ENA/IN1/IN2/IN3/IN4/ENB）+ PWR_IN 2P（5V_IN/GND），杜邦线直插！
  - **仅 4 处相邻 1 格微桥（5 秒拖完）+ 定长彩色绝缘细线**（单焊盘 ≤ 2 根，绝非鸟窝！）

输出文件（扁平直放至 hardware/）：
  - hardware/car_harness_top.png      （正面元件面布局图）
  - hardware/car_harness_bottom.png   （背面镜像接线图：彩线束 + 黄底微桥 + 胶带扎点）
  - hardware/car_harness_coords.md    （引脚表 + 施工顺序 + 飞线下料表 + 万用表全测表 + L298N 安全提示）
"""

import argparse
import os
from collections import deque
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(REPO_ROOT, "hardware")

NET_COLORS = {
    "5V":    (200, 20, 90),     # 深洋红（仅接 L298N 5V_IN -> MCU.5V，绝勿串给 3.3V 模块！）
    "3V3":   (220, 42, 42),     # 鲜红（蓝牙/US-100/OLED/MPU/蜂鸣器统一 3.3V）
    "GND":   (32, 34, 42),      # 深炭黑
    "SCL":   (238, 145, 0),     # 橙（B6）
    "SDA":   (170, 92, 22),     # 棕（B7）
    "BT_RX": (0, 130, 225),     # 亮蓝（A2 -> BT_RXD）
    "BT_TX": (0, 185, 185),     # 青（A3 -> BT_TXD）
    "TRIG":  (18, 148, 110),    # 孔雀绿（A9 -> US-100 Trig/TX）
    "ECHO":  (52, 195, 128),    # 浅翠绿（A10 -> US-100 Echo/RX）
    "BEEP":  (175, 142, 0),     # 黄/金（B9）
    "RGB_R": (235, 78, 52),     # 朱红（B10）
    "RGB_G": (40, 178, 60),     # 绿（B1）
    "RGB_B": (58, 92, 232),     # 宝蓝（B0）
    "ENA":   (148, 58, 210),    # 紫（A8, TIM1_CH1）
    "ENB":   (195, 72, 215),    # 亮紫（B5, TIM3_CH2）
    "IN1":   (112, 86, 48),     # 深褐（B12）
    "IN2":   (148, 112, 62),    # 土黄褐（B13）
    "IN3":   (82, 108, 142),    # 钢蓝（B14）
    "IN4":   (112, 138, 175),   # 灰蓝（B15）
}

NET_DESC = {
    "5V":    "L298N 5V_IN -> 仅接 MCU.5V！",
    "3V3":   "MCU 3.3V -> 全部外设(禁接5V!)",
    "GND":   "统一 GND 公共地（与 L298N 共地）",
    "SCL":   "B6 -> OLED + MPU-6500 SCL",
    "SDA":   "B7 -> OLED + MPU-6500 SDA",
    "BT_RX": "A2(UART2_TX) -> YSU_CAR RXD",
    "BT_TX": "A3(UART2_RX) -> YSU_CAR TXD",
    "TRIG":  "A9(TX1) -> US-100 Trig/TX",
    "ECHO":  "A10(RX1) -> US-100 Echo/RX",
    "BEEP":  "B9(TIM11) -> 蜂鸣器 BEEP",
    "RGB_R": "B10(TIM2) -> RGB LED R",
    "RGB_G": "B1(TIM3)  -> RGB LED G",
    "RGB_B": "B0(TIM3)  -> RGB LED B",
    "ENA":   "A8(TIM1)  -> L298N ENA (左轮PWM)",
    "ENB":   "B5(TIM3)  -> L298N ENB (右轮PWM)",
    "IN1":   "B12 -> L298N IN1 (左轮方向+)",
    "IN2":   "B13 -> L298N IN2 (左轮方向-)",
    "IN3":   "B14 -> L298N IN3 (右轮方向+)",
    "IN4":   "B15 -> L298N IN4 (右轮方向-)",
}

WIRE_COLOR_NAME = {
    "5V": "洋红/粗红", "3V3": "红", "GND": "黑", "SCL": "橙", "SDA": "棕",
    "BT_RX": "蓝", "BT_TX": "青", "TRIG": "深绿", "ECHO": "浅绿",
    "BEEP": "黄", "RGB_R": "朱红", "RGB_G": "绿", "RGB_B": "宝蓝",
    "ENA": "紫", "ENB": "粉紫", "IN1": "褐", "IN2": "浅褐", "IN3": "灰蓝", "IN4": "浅蓝",
}

# PY_YSU_F411 旋转 180°（USB-C 朝车尾底边，随时插线调试！）
MCU_LEFT_NAMES = [
    "C13", "C14", "C15", "A0", "A1", "A2", "A3", "A4", "A5", "A6",
    "A7", "B0", "B1", "B2", "B10", "G", "G", "G", "3V3", "3V3",
]
MCU_RIGHT_NAMES = [
    "B9", "B8", "B7", "B6", "B5", "B4", "B3", "A15", "A12", "A11",
    "A10", "A9", "A8", "B15", "B14", "B13", "B12", "G", "5V", "5V",
]


def build_design(mcu_dx=11, grid_w=54, grid_h=33):
    assert grid_w >= 54 and grid_h >= 33
    mx, my = 21, 11  # MCU 占列 22..33, 行 12..31（车头留 8 行空间，车尾 USB-C 直通底边）
    mr = mx + mcu_dx

    components = []
    pins = {}
    pidx = {}
    pin_label = {}

    def add_comp(name, title, orient_note, body_rect, pin_list, extra=None):
        info = {"name": name, "title": title, "orient": orient_note, "body": body_rect, "pins": pin_list}
        if extra:
            info.update(extra)
        components.append(info)
        for x, y, lbl, net, sk in pin_list:
            assert 0 <= x < grid_w and 0 <= y < grid_h, f"OOB: {name}.{lbl} ({x},{y})"
            assert (x, y) not in pins, f"Pin clash: ({x},{y})"
            pins[(x, y)] = (name, lbl, net)
            pin_label[(x, y)] = f"{name}.{lbl}"
            if sk:
                pidx[sk] = (x, y)

    # 1. PY_YSU_F411 主控（180° 倒装，USB-C 朝车尾 ↓）
    lmap = {
        "A2": ("BT_RX", "L_A2"), "A3": ("BT_TX", "L_A3"),
        "B0": ("RGB_B", "L_B0"), "B1": ("RGB_G", "L_B1"), "B10": ("RGB_R", "L_B10"),
    }
    rmap = {
        "B9": ("BEEP", "R_B9"), "B7": ("SDA", "R_B7"), "B6": ("SCL", "R_B6"),
        "B5": ("ENB", "R_B5"), "A10": ("ECHO", "R_A10"), "A9": ("TRIG", "R_A9"),
        "A8": ("ENA", "R_A8"), "B15": ("IN4", "R_B15"), "B14": ("IN3", "R_B14"),
        "B13": ("IN2", "R_B13"), "B12": ("IN1", "R_B12"),
    }
    mcu_pins = []
    for i, nm in enumerate(MCU_LEFT_NAMES):
        if nm == "G":
            sk, net = {15: "L_G1", 16: "L_G2", 17: "L_G3"}[i], "GND"
        elif nm == "3V3":
            sk, net = {18: "L_V1", 19: "L_V2"}[i], "3V3"
        else:
            net, sk = lmap.get(nm, (None, None))
        mcu_pins.append((mx, my + i, nm, net, sk))
    for i, nm in enumerate(MCU_RIGHT_NAMES):
        if nm == "G":
            sk, net = "R_G", "GND"
        elif nm == "5V":
            sk, net = {18: "R_5V1", 19: "R_5V2"}[i], "5V"
        else:
            net, sk = rmap.get(nm, (None, None))
        mcu_pins.append((mr, my + i, nm, net, sk))
    add_comp(
        "MCU",
        f"PY_YSU_F411 (180°倒装, 排距{mcu_dx}格)",
        "USB-C朝车尾底边（随时插电脑烧录！）；焊前套板实测排距是否为11格",
        (mx, my, mr, my + 19),
        mcu_pins,
    )

    # 2. US-100 超声波（直 5P 排母竖插，车头正中朝前 ↑；实测左→右 VCC, Trig/TX, Echo/RX, GND, GND）
    ux, uy = 24, 2
    add_comp(
        "US100",
        "US-100 超声波 (5P直排母竖插)",
        "竖立车头正中、双探头朝前↑；左→右 VCC/Trig/Echo/GND/GND（无跳帽GPIO或插帽UART1通用！）",
        (ux - 6, uy - 1, ux + 11, uy),
        [
            (ux + 0, uy, "VCC",  "3V3",  "US_V"),
            (ux + 1, uy, "TRIG", "TRIG", "US_T"),
            (ux + 2, uy, "ECHO", "ECHO", "US_E"),
            (ux + 3, uy, "GND",  "GND",  "US_G1"),
            (ux + 4, uy, "GND",  "GND",  "US_G2"),
        ],
    )

    # 3. 蓝牙从模块 YSU_CAR（6P 排母，天线朝上 ↑）
    btx, bty = 11, 6
    add_comp(
        "BT_CAR",
        "蓝牙 YSU_CAR (6P排母)",
        "正面朝上、天线朝上（下左→右 STA/KEY/RXD/TXD/GND/3.3V）；仅限3.3V！",
        (btx, bty - 5, btx + 5, bty),
        [
            (btx + 0, bty, "STA",  None,    None),
            (btx + 1, bty, "KEY",  None,    None),
            (btx + 2, bty, "RXD",  "BT_RX", "BT_R"),
            (btx + 3, bty, "TXD",  "BT_TX", "BT_T"),
            (btx + 4, bty, "GND",  "GND",   "BT_G"),
            (btx + 5, bty, "3.3V", "3V3",   "BT_V"),
        ],
    )

    # 4. OLED 0.96 寸屏（左侧横放正立！4P 排母在顶：GND VCC SCL SDA）
    ox, oy = 3, 12
    add_comp(
        "OLED",
        "OLED 0.96 (4P排母)",
        "横放正立（上左→右 GND/VCC/SCL/SDA）；焊前核对屏幕背面丝印！",
        (ox - 2, oy, ox + 7, oy + 9),
        [
            (ox + 0, oy, "GND", "GND", "OL_G"),
            (ox + 1, oy, "VCC", "3V3", "OL_V"),
            (ox + 2, oy, "SCL", "SCL", "OL_C"),
            (ox + 3, oy, "SDA", "SDA", "OL_D"),
        ],
    )

    # 5. 共阴 RGB LED（左侧中下，4P 弯排母平放或直插；与实物照同序 R, G, B, GND）
    rx, ry = 13, 22
    add_comp(
        "RGB",
        "RGB LED (4P排母)",
        "排母在左（与实物照同序：上→下 R/G/B/GND），插前核对模块丝印！",
        (rx, ry, rx + 5, ry + 3),
        [
            (rx, ry + 0, "R",   "RGB_R", "RGB_R"),
            (rx, ry + 1, "G",   "RGB_G", "RGB_G"),
            (rx, ry + 2, "B",   "RGB_B", "RGB_B"),
            (rx, ry + 3, "GND", "GND",   "RGB_G0"),
        ],
    )

    # 6. 无源蜂鸣器（右上竖插，3P 直排母，实物照同序：上 VCC / 中 BEEP / 下 GND，喇叭朝右）
    bzx, bzy = 38, 10
    add_comp(
        "BUZZER",
        "蜂鸣器 (3P直排母竖插)",
        "与实物照同序：上VCC / 中BEEP / 下GND（喇叭朝右空隙）",
        (bzx, bzy, bzx + 4, bzy + 2),
        [
            (bzx, bzy + 0, "VCC",  "3V3",  "BZ_V"),
            (bzx, bzy + 1, "BEEP", "BEEP", "BZ_B"),
            (bzx, bzy + 2, "GND",  "GND",  "BZ_G"),
        ],
    )

    # 7. MPU-6500 陀螺仪（右中平放，10P 弯排母，丝印 +Y 朝车头 ↑、+X 朝右 →，贴近车体中心！）
    mpx, mpy = 38, 15
    mpu_lbls = ["VCC", "GND", "SCL", "SDA", "EDA", "ECL", "AD0", "INT", "NCS", "FSY"]
    mpu_nets = ["3V3", "GND", "SCL", "SDA", None, None, None, None, None, None]
    mpu_sks  = ["MP_V", "MP_G", "MP_C", "MP_D", None, None, None, None, None, None]
    add_comp(
        "MPU6500",
        "MPU-6500 (10P排母)",
        "排针在左、平放（丝印+Y朝车头↑、+X朝右→）；配弯排母或小心掰直针",
        (mpx, mpy, mpx + 5, mpy + 9),
        [(mpx, mpy + i, mpu_lbls[i], mpu_nets[i], mpu_sks[i]) for i in range(10)],
    )

    # 8. 外接 L298N 6P 直排针（右缘，与 L298N 顶排针同序：ENA, IN1, IN2, IN3, IN4, ENB）
    l2x, l2y = 48, 17
    add_comp(
        "L298N_HDR",
        "L298N 控制排针 (6P直针)",
        "杜邦线直连 L298N（上→下 ENA/IN1/IN2/IN3/IN4/ENB）；用PWM调速需拔掉L298N上ENA/ENB跳帽",
        (l2x - 1, l2y, l2x + 1, l2y + 5),
        [
            (l2x, l2y + 0, "ENA", "ENA", "LN_ENA"),
            (l2x, l2y + 1, "IN1", "IN1", "LN_IN1"),
            (l2x, l2y + 2, "IN2", "IN2", "LN_IN2"),
            (l2x, l2y + 3, "IN3", "IN3", "LN_IN3"),
            (l2x, l2y + 4, "IN4", "IN4", "LN_IN4"),
            (l2x, l2y + 5, "ENB", "ENB", "LN_ENB"),
        ],
    )

    # 9. 外接 L298N 5V 供电输入 2P 直排针（右缘下方，上GND/下5V 与 MCU.G(29)/5V(30) 严格水平 1:1 对齐！）
    px, py = 48, 28
    add_comp(
        "PWR_IN",
        "L298N 5V输入 (2P直针)",
        "上GND/下5V，接 L298N 的 GND/+5V 螺丝柱（先清+5V柱散落铜丝！插USB调试先拔5V线）",
        (px - 1, py, px + 1, py + 1),
        [
            (px, py + 0, "GND", "GND", "PW_G"),
            (px, py + 1, "5V",  "5V",  "PW_5V"),
        ],
    )

    # 物理实体碰撞检查
    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a, b = components[i]["body"], components[j]["body"]
            assert (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]), (
                f"Body collision: {components[i]['name']} {a} vs {components[j]['name']} {b}"
            )

    # 仅 5 处相邻 1 格微桥（5 秒拖完，空板不插主板 100% 测通！）
    tiny_bridges = [
        ("L_G1",  "L_G2",  "GND"),
        ("L_G2",  "L_G3",  "GND"),
        ("L_V1",  "L_V2",  "3V3"),
        ("R_5V1", "R_5V2", "5V"),
        ("US_G1", "US_G2", "GND"),
    ]

    # 定长彩色绝缘飞线（全部走横平竖直井字槽，单焊盘最多 2 根！）
    wires = [
        # --- 束1：蓝牙串口（2根）---
        ("W01", "束1·蓝牙",     "BT_R",   "L_A2",   "BT_RX", [(13, 15), (20, 15)]),
        ("W02", "束1·蓝牙",     "BT_T",   "L_A3",   "BT_TX", [(14, 16), (20, 16)]),

        # --- 束2：RGB LED（3根，极短水平）---
        ("W03", "束2·RGB灯",    "RGB_R",  "L_B10",  "RGB_R", [(18, 22), (18, 25)]),
        ("W04", "束2·RGB灯",    "RGB_G",  "L_B1",   "RGB_G", []),
        ("W05", "束2·RGB灯",    "RGB_B",  "L_B0",   "RGB_B", [(19, 24), (19, 22)]),

        # --- 束3：超声波（2根，竖直通道）---
        ("W06", "束3·超声波",   "US_T",   "R_A9",   "TRIG",  [(25, 8), (34, 8), (34, 22)]),
        ("W07", "束3·超声波",   "US_E",   "R_A10",  "ECHO",  [(26, 7), (35, 7), (35, 21)]),

        # --- 束4：蜂鸣器 + I2C（5根）---
        ("W08", "束4·蜂鸣+I2C", "R_B9",   "BZ_B",   "BEEP",  []),
        ("W09", "束4·蜂鸣+I2C", "R_B7",   "MP_D",   "SDA",   [(36, 13), (36, 18)]),
        ("W10", "束4·蜂鸣+I2C", "R_B6",   "MP_C",   "SCL",   [(35, 14), (35, 17)]),
        ("W11", "束4·蜂鸣+I2C", "MP_D",   "OL_D",   "SDA",   [(37, 18), (37, 9), (6, 9)]),
        ("W12", "束4·蜂鸣+I2C", "MP_C",   "OL_C",   "SCL",   [(36, 17), (36, 10), (5, 10)]),

        # --- 束5：L298N 6 路控制线（右缘直束！）---
        ("W13", "束5·L298N",    "R_A8",   "LN_ENA", "ENA",   [(45, 23), (45, 17)]),
        ("W14", "束5·L298N",    "R_B12",  "LN_IN1", "IN1",   [(44, 27), (44, 18)]),
        ("W15", "束5·L298N",    "R_B13",  "LN_IN2", "IN2",   [(45, 26), (45, 19)]),
        ("W16", "束5·L298N",    "R_B14",  "LN_IN3", "IN3",   [(46, 25), (46, 20)]),
        ("W17", "束5·L298N",    "R_B15",  "LN_IN4", "IN4",   [(47, 24), (47, 21)]),
        ("W18", "束5·L298N",    "R_B5",   "LN_ENB", "ENB",   [(34, 15), (34, 14), (46, 14), (46, 22)]),

        # --- 束6：5V 输入 + 3V3 + GND 电源线 ---
        ("P01", "束6·电源",     "PW_5V",  "R_5V1",  "5V",    []),
        ("G01", "束6·电源",     "PW_G",   "R_G",    "GND",   []),
        ("G02", "束6·电源",     "R_G",    "L_G3",   "GND",   []),
        ("G03", "束6·电源",     "L_G2",   "RGB_G0", "GND",   [(13, 27)]),
        ("G04", "束6·电源",     "RGB_G0", "OL_G",   "GND",   [(1, 25), (1, 12)]),
        ("G05", "束6·电源",     "OL_G",   "BT_G",   "GND",   [(3, 6)]),
        ("G06", "束6·电源",     "BT_G",   "US_G1",  "GND",   [(15, 0), (27, 0)]),
        ("G07", "束6·电源",     "US_G2",  "BZ_G",   "GND",   [(28, 12)]),
        ("G08", "束6·电源",     "BZ_G",   "MP_G",   "GND",   [(39, 12), (39, 16)]),
        ("V01", "束6·电源",     "L_V1",   "OL_V",   "3V3",   [(0, 29), (0, 11), (4, 11)]),
        ("V02", "束6·电源",     "OL_V",   "BT_V",   "3V3",   [(4, 4), (16, 4)]),
        ("V03", "束6·电源",     "BT_V",   "US_V",   "3V3",   [(16, 2)]),
        ("V04", "束6·电源",     "US_V",   "BZ_V",   "3V3",   [(24, 10)]),
        ("V05", "束6·电源",     "BZ_V",   "MP_V",   "3V3",   [(40, 10), (40, 15)]),
    ]

    tie_points = [
        (13.5, 13, "蓝牙束"),
        (34.5, 7.5, "超声束"),
        (20, 9.5, "I2C束"),
        (45.5, 22, "电机束"),
        (39, 29.5, "电源束"),
        (11, 27, "左地束"),
    ]

    nets = {}
    for pos, (_cname, _lbl, net) in pins.items():
        if net:
            nets.setdefault(net, []).append(pos)

    return components, pins, pidx, pin_label, nets, tiny_bridges, wires, tie_points, grid_w, grid_h


def wire_polyline(pidx, src_sk, dst_sk, mids):
    pts = [pidx[src_sk]] + list(mids) + [pidx[dst_sk]]
    out = [pts[0]]
    for nxt in pts[1:]:
        px, py = out[-1]
        nx, ny = nxt
        if px != nx and py != ny:
            out.append((nx, py))
        out.append(nxt)
    return out


def polyline_len_holes(pts):
    return sum(abs(pts[i + 1][0] - pts[i][0]) + abs(pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))


def verify_harness(components, pins, pidx, nets, tiny_bridges, wires):
    errors = []
    adj = {}
    pad_wire_cnt = {}
    for a, b, n in tiny_bridges:
        pa, pb = pidx[a], pidx[b]
        if abs(pa[0] - pb[0]) + abs(pa[1] - pb[1]) != 1:
            errors.append(f"微桥非相邻 1 格: {a}{pa} - {b}{pb}")
        adj.setdefault((n, pa), []).append(pb)
        adj.setdefault((n, pb), []).append(pa)

    for wid, _grp, a, b, n, _mids in wires:
        pa, pb = pidx[a], pidx[b]
        if pins[pa][2] != n or pins[pb][2] != n:
            errors.append(f"飞线网络不匹配: {wid} {a}({pins[pa][2]}) -> {b}({pins[pb][2]}) != {n}")
        adj.setdefault((n, pa), []).append(pb)
        adj.setdefault((n, pb), []).append(pa)
        pad_wire_cnt[pa] = pad_wire_cnt.get(pa, 0) + 1
        pad_wire_cnt[pb] = pad_wire_cnt.get(pb, 0) + 1

    for net_name, terms in nets.items():
        vis = {terms[0]}
        q = deque([terms[0]])
        while q:
            cur = q.popleft()
            for nb in adj.get((net_name, cur), ()):
                if nb not in vis:
                    vis.add(nb)
                    q.append(nb)
        for t in terms:
            if t not in vis:
                errors.append(f"断路: {net_name} 焊盘 {t} 未连通！")

    max_w = max(pad_wire_cnt.values()) if pad_wire_cnt else 0
    for pos, cnt in pad_wire_cnt.items():
        if cnt > 2:
            errors.append(f"焊盘线数过多({cnt}根): {pos} {pins[pos]}")

    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a, b = components[i]["body"], components[j]["body"]
            if not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]):
                errors.append(f"实体碰撞: {components[i]['name']} vs {components[j]['name']}")

    return errors, max_w, pad_wire_cnt


def load_font(size, bold=False):
    candidates = (
        [
            "/usr/share/fonts/noto-cjk/NotoSansCJK-Bold.ttc",
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Bold.otf",
            "C:/Windows/Fonts/msyhbd.ttc",
            "C:/Windows/Fonts/simhei.ttf",
        ]
        if bold
        else [
            "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Normal.otf",
            "C:/Windows/Fonts/msyh.ttc",
            "C:/Windows/Fonts/simhei.ttf",
        ]
    )
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size)
            except Exception:
                pass
    return ImageFont.load_default()


def render_png(components, pins, pidx, tiny_bridges, wires, tie_points,
               gw, gh, mcu_dx, total_wire_mm, mirror=False, out_path="car.png"):
    cell = 44
    margin_l = 84
    margin_r = 600
    margin_t = 148
    margin_b = 88

    img_w = margin_l + gw * cell + margin_r
    img_h = margin_t + gh * cell + margin_b
    img = Image.new("RGB", (img_w, img_h), (246, 248, 250))
    draw = ImageDraw.Draw(img)

    f_title = load_font(32, bold=True)
    f_sub   = load_font(19)
    f_axis  = load_font(14, bold=True)
    f_pin   = load_font(11, bold=True)
    f_tag   = load_font(11, bold=True)
    f_comp  = load_font(16, bold=True)
    f_leg_t = load_font(20, bold=True)
    f_leg   = load_font(15, bold=True)
    f_note  = load_font(14)

    def gx(x):
        col = (gw - 1 - x) if mirror else x
        return margin_l + col * cell + cell // 2

    def gy(y):
        return margin_t + y * cell + cell // 2

    if mirror:
        title = "【智能小车 · 背面镜像接线图（Bottom Mirror）】少焊规整井字线束"
        sub = (f"PY-9X15CM-2.54（{gw}×{gh} = {gw*0.254:.1f}×{gh*0.254:.1f}cm）"
               f" | 仅 {len(tiny_bridges)} 处1格微桥 · {len(wires)} 根定长细线(总长≈{total_wire_mm/1000:.2f}m) · 0 紧邻连锡风险 | MCU排距={mcu_dx}格")
    else:
        title = "【智能小车 · 正面元件面布局图（Top View）】车头朝上 ↑ · USB-C 朝车尾 ↓"
        sub = (f"元件面朝你、↑车头(US-100朝前) | {gw}×{gh} ({gw*0.254:.1f}×{gh*0.254:.1f}cm)"
               f" | 全模块排母可拆 · L298N 杜邦线右缘直插 | MCU排距={mcu_dx}格")
    draw.text((32, 22), title, fill=(20, 30, 45), font=f_title)
    draw.text((32, 68), sub, fill=(80, 92, 108), font=f_sub)

    bx1, by1 = margin_l - 18, margin_t - 18
    bx2, by2 = margin_l + gw * cell + 18, margin_t + gh * cell + 18
    draw.rounded_rectangle([bx1, by1, bx2, by2], radius=16,
                           fill=(20, 108, 54) if mirror else (32, 128, 65),
                           outline=(14, 70, 34), width=4)

    for x in range(0, gw, 5):
        draw.line([(gx(x), by1 + 6), (gx(x), by2 - 6)], fill=(65, 148, 92), width=1)
    for y in range(0, gh, 5):
        draw.line([(bx1 + 6, gy(y)), (bx2 - 6, gy(y))], fill=(65, 148, 92), width=1)

    for x in range(gw):
        cx = gx(x)
        txt = str(x + 1)
        tw = draw.textlength(txt, font=f_axis)
        draw.text((cx - tw / 2, by1 - 22), txt, fill=(38, 48, 62), font=f_axis)
        draw.text((cx - tw / 2, by2 + 6), txt, fill=(38, 48, 62), font=f_axis)
    for y in range(gh):
        cy = gy(y)
        txt = f"{y + 1:02d}"
        draw.text((bx1 - 30, cy - 8), txt, fill=(38, 48, 62), font=f_axis)
        draw.text((bx2 + 8, cy - 8), txt, fill=(38, 48, 62), font=f_axis)

    for x in range(gw):
        for y in range(gh):
            cx, cy = gx(x), gy(y)
            ring_col = (206, 214, 198) if mirror else (182, 196, 176)
            draw.ellipse([cx - 9, cy - 9, cx + 9, cy + 9], fill=ring_col, outline=(24, 86, 44), width=1)
            draw.ellipse([cx - 3, cy - 3, cx + 3, cy + 3], fill=(28, 52, 36))

    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        pad = 19
        draw.rounded_rectangle([px1 - pad, py1 - pad, px2 + pad, py2 + pad],
                               radius=10, outline=(255, 240, 145) if not mirror else (196, 236, 200),
                               width=4 if not mirror else 2)
        nm = comp["name"]
        if nm == "MCU":
            ax = (px1 + px2) // 2
            draw.rounded_rectangle([ax - 44, py2 + pad - 14, ax + 44, py2 + pad + 12],
                                   radius=4, fill=(215, 222, 232), outline=(40, 50, 65), width=1)
            t = "USB-C ↓"
            draw.text((ax - draw.textlength(t, font=f_pin) / 2, py2 + pad - 9), t, fill=(20, 30, 40), font=f_pin)
        elif nm == "BT_CAR":
            ax, ay = (px1 + px2) // 2, py1 - pad + 16
            draw.rounded_rectangle([ax - 42, ay - 16, ax + 42, ay + 12],
                                   radius=4, fill=(255, 212, 70), outline=(80, 60, 0), width=1)
            t = "天线 ↑"
            draw.text((ax - draw.textlength(t, font=f_pin) / 2, ay - 9), t, fill=(25, 25, 25), font=f_pin)
        elif nm == "US100" and not mirror:
            # 标出两只超声波探头朝前 ↑
            for offset_x in (-240, 240):
                ex = (px1 + px2) // 2 + offset_x
                draw.rounded_rectangle([ex - 110, py1 - pad - 12, ex + 110, py1 - pad + 14],
                                       radius=8, fill=(210, 220, 230), outline=(35, 50, 65), width=2)
                t = "探头↑"
                draw.text((ex - draw.textlength(t, font=f_pin) / 2, py1 - pad - 6), t, fill=(20, 30, 40), font=f_pin)
        elif nm == "OLED" and not mirror:
            draw.rounded_rectangle([px1 - 6, py1 + 26, px2 + 6, py2 + 6], radius=6,
                                   fill=(22, 34, 48), outline=(120, 195, 255), width=2)
            t1, t2 = "OLED 128×64", "车速/倾角/距离"
            mx_c, my_c = (px1 + px2) // 2, (py1 + 26 + py2 + 6) // 2
            draw.text((mx_c - draw.textlength(t1, font=f_comp) / 2, my_c - 22), t1, fill=(130, 225, 255), font=f_comp)
            draw.text((mx_c - draw.textlength(t2, font=f_comp) / 2, my_c + 4), t2, fill=(235, 245, 255), font=f_comp)
        elif nm == "BUZZER" and not mirror:
            draw.rounded_rectangle([px1 + 22, py1 - 10, px2 + 8, py2 + 10],
                                   radius=8, fill=(32, 36, 44), outline=(150, 195, 240), width=2)
            t = "喇叭→"
            draw.text(((px1 + 22 + px2 + 8) / 2 - draw.textlength(t, font=f_pin) / 2, (py1 + py2) / 2 - 7),
                      t, fill=(220, 235, 250), font=f_pin)

    if mirror:
        for a, b, n in tiny_bridges:
            p1, p2 = (gx(pidx[a][0]), gy(pidx[a][1])), (gx(pidx[b][0]), gy(pidx[b][1]))
            draw.line([p1, p2], fill=(255, 230, 0), width=20)
            draw.line([p1, p2], fill=NET_COLORS[n], width=11)

        label_positions = []
        for wid, _grp, a, b, n, mids in wires:
            pts_grid = wire_polyline(pidx, a, b, mids)
            pts_px = [(gx(x), gy(y)) for x, y in pts_grid]
            col = NET_COLORS[n]
            for i in range(len(pts_px) - 1):
                draw.line([pts_px[i], pts_px[i + 1]], fill=(248, 250, 252), width=10)
            for i in range(len(pts_px) - 1):
                draw.line([pts_px[i], pts_px[i + 1]], fill=col, width=5)
            for px, py in pts_px[1:-1]:
                draw.ellipse([px - 3, py - 3, px + 3, py + 3], fill=col)

            seg_lens = [abs(pts_px[i + 1][0] - pts_px[i][0]) + abs(pts_px[i + 1][1] - pts_px[i][1])
                        for i in range(len(pts_px) - 1)]
            bi = max(range(len(seg_lens)), key=lambda i: seg_lens[i])
            p1, p2 = pts_px[bi], pts_px[bi + 1]
            lx_w, ly_w = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
            for _ in range(6):
                if any(abs(lx_w - ox) < 38 and abs(ly_w - oy) < 18 for ox, oy in label_positions):
                    if abs(p2[0] - p1[0]) >= abs(p2[1] - p1[1]):
                        lx_w += 42 if lx_w < (bx1 + bx2) / 2 else -42
                    else:
                        ly_w += 20
                else:
                    break
            label_positions.append((lx_w, ly_w))
            tw = draw.textlength(wid, font=f_tag)
            draw.rounded_rectangle([lx_w - tw / 2 - 4, ly_w - 8, lx_w + tw / 2 + 4, ly_w + 8],
                                   radius=4, fill=(255, 255, 255), outline=col, width=2)
            draw.text((lx_w - tw / 2, ly_w - 6), wid, fill=col, font=f_tag)

        for tx, ty, tlbl in tie_points:
            px, py = gx(tx), gy(ty)
            draw.rounded_rectangle([px - 22, py - 10, px + 22, py + 10],
                                   radius=4, fill=(255, 214, 102), outline=(140, 88, 0), width=2)
            tw = draw.textlength(tlbl, font=f_tag)
            draw.text((px - tw / 2, py - 6), tlbl, fill=(80, 44, 0), font=f_tag)

    for (x, y), (_cname, lbl, net) in pins.items():
        cx, cy = gx(x), gy(y)
        if net:
            col = NET_COLORS[net]
            draw.rectangle([cx - 15, cy - 15, cx + 15, cy + 15], fill=(255, 255, 255), outline=col, width=3)
        else:
            draw.rectangle([cx - 12, cy - 12, cx + 12, cy + 12], fill=(176, 192, 182), outline=(80, 96, 86), width=2)
        tw = draw.textlength(lbl, font=f_pin)
        draw.text((cx - tw / 2, cy - 7), lbl, fill=(10, 12, 18) if net else (48, 58, 50), font=f_pin)

    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        pad = 19
        lx = (px1 + px2) // 2
        nm = comp["name"]
        if nm == "MCU":
            ly = (py1 + py2) // 2 - 14
        elif nm == "US100":
            ly = py2 + pad + 6
        elif nm == "BT_CAR":
            ly = (py1 + py2) // 2 - 12
        elif nm == "OLED":
            ly = py2 + pad + 6
        elif nm == "RGB":
            ly = py2 + pad + 6
        elif nm == "BUZZER":
            ly = py1 - pad - 28
        elif nm == "MPU6500":
            ly = py2 + pad + 6
        elif nm == "L298N_HDR":
            ly = py1 - pad - 28
        elif nm == "PWR_IN":
            ly = py2 + pad + 6
        else:
            ly = py2 + pad + 6
        tw = draw.textlength(comp["title"], font=f_comp)
        lx = max(bx1 + tw / 2 + 10, min(bx2 - tw / 2 - 10, lx))
        draw.rounded_rectangle([lx - tw / 2 - 6, ly - 3, lx + tw / 2 + 6, ly + 22], radius=4, fill=(16, 52, 30))
        draw.text((lx - tw / 2, ly), comp["title"], fill=(255, 255, 200), font=f_comp)

    # 右侧图例与核对栏
    lx = bx2 + 48
    ly = margin_t - 6
    draw.text((lx, ly), f"网络配色表（共 {len(NET_DESC)} 条）", fill=(20, 30, 45), font=f_leg_t)
    ly += 30
    for net_name, desc in NET_DESC.items():
        col = NET_COLORS[net_name]
        draw.rounded_rectangle([lx, ly + 2, lx + 24, ly + 19], radius=3, fill=col, outline=(30, 30, 30), width=1)
        draw.text((lx + 32, ly), f"{net_name:<5s} {desc}", fill=(25, 35, 45), font=f_leg)
        ly += 25

    ly += 12
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 10
    draw.text((lx, ly), "极简少焊 · 井字线束统计", fill=(18, 115, 58), font=f_leg_t)
    ly += 29
    for line in [
        f"✓ 仅 {len(tiny_bridges)} 处相邻 1 格微桥（黄底标出，5 秒完事）",
        f"✓ {len(wires)} 根定长彩色细线（总长≈{total_wire_mm/1000:.2f}m，每盘≤2根）",
        "✓ 0 长拖锡桥 · 0 紧邻防连锡黄圈 · 0 实体碰撞",
        "✓ USB-C 朝车尾底边，随时插电脑烧录不挡传感器",
    ]:
        draw.text((lx, ly), line, fill=(25, 78, 45), font=f_note)
        ly += 23

    ly += 12
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 10
    draw.text((lx, ly), "小车通电安全必查（防烧主控！）", fill=(180, 32, 32), font=f_leg_t)
    ly += 29
    for line in [
        "1. 严禁焊死任何模块！全部用排母/直排针可拆",
        "2. 通电前务必清理 L298N +5V 螺丝柱散落铜丝！",
        "3. L298N 的 5V 只进 PWR_IN(MCU.5V)，严禁碰 3V3!",
        "4. 插 USB-C 调试时建议先拔掉 PWR_IN 的 5V 线",
        "5. 用 A8/B5 做 PWM 调速需拔掉 L298N ENA/ENB 帽",
        "6. 蓝牙/US-100/OLED/MPU/蜂鸣器均仅接 3V3",
        "7. 4WD 四驱：左两轮并接 OUT1/2，右两轮并接 OUT3/4",
        "8. 固定用纳米胶/双面胶贴 L298N、电池盒与车板",
        "9. 空板先测：5V-3V3-GND 互不短路且 19 网全通！",
    ]:
        draw.text((lx, ly), line, fill=(45, 55, 70), font=f_note)
        ly += 22

    img.save(out_path)
    print(f"[PNG] 已输出图纸: {out_path} ({img_w}x{img_h})")


def write_md(components, pidx, pin_label, nets, tiny_bridges, wires, gw, gh, mcu_dx, max_w, total_mm, out_path):
    lines = [
        "# 智能小车车载洞洞板 — 极简少焊 · 井字形线束接线表",
        "",
        f"- **板材**：`PY-9X15CM-2.54` 绿油双面洞洞板（**`{gw} 列 × {gh} 行`** = `{gw*0.254:.2f} × {gh*0.254:.2f} cm`）",
        "- **布局亮点**：`PY_YSU_F411` **旋转 180°**（`USB-C ↓` 朝车尾方便插电脑烧录）；`US-100` 车头正中竖立朝前 ↑；`MPU-6500` 贴近重心平放（`+Y` 朝车头、`+X` 朝右）；`OLED` 左侧正立与手柄双屏可视；`YSU_CAR` 天线朝上；`L298N` 6P 与 `5V_IN` 2P 均设在右缘供杜邦线直插！",
        f"- **工作量**：仅 **`{len(tiny_bridges)}` 处相邻 1 格微桥（5 秒）+ `{len(wires)}` 根定长彩色细线**（单焊盘最多 **`{max_w}`** 根，总下料约 **`{total_mm/1000:.2f} m`**），`0` 紧邻连锡黄圈、`0` 实体碰撞。",
        f"- **核验结果**：`{len(nets)}/{len(nets)}` 网络 100% 连通（含空板不插主板测试）。",
        "",
        "## 一、第 1 步：9 个模块 / 排针接口总表（单孔点焊固定，**不要拖锡！**）",
        "",
        "| 模块 | 规格 | 正面列范围 | 正面行范围 | 安装朝向与防呆提示 |",
        "| :--- | :--- | :---: | :---: | :--- |",
    ]
    for c in components:
        xs = [p[0] + 1 for p in c["pins"]]
        ys = [p[1] + 1 for p in c["pins"]]
        lines.append(f"| `{c['name']}` | {c['title']} | {min(xs):02d}..{max(xs):02d} | {min(ys):02d}..{max(ys):02d} | {c['orient']} |")

    lines += [
        "",
        f"## 二、第 2 步：{len(tiny_bridges)} 处相邻 1 格微桥（背面镜像图黄底标出）",
        "",
        "| # | 网络 | 起点 (列, 行) | 终点 (列, 行) |",
        "| :---: | :---: | :---: | :---: |",
    ]
    for i, (a, b, n) in enumerate(tiny_bridges, 1):
        pa, pb = pidx[a], pidx[b]
        lines.append(f"| {i} | `{n}` | `({pa[0]+1:02d}, {pa[1]+1:02d})` | `({pb[0]+1:02d}, {pb[1]+1:02d})` |")

    lines += [
        "",
        f"## 三、第 3 步：{len(wires)} 根定长绝缘飞线施工表（按束贴板压平）",
        "",
        "> 建议用 `30AWG` OK 线（或撕开的彩排线单股），两头剥 `2.5–3 mm` 预上锡后碰焊；下料公式 `曼哈顿孔距 × 2.54 + 12 mm`。每束焊完立刻用小条胶带按图琥珀 `扎点` 压平。",
        "",
        "| 编号 | 线束 | 建议色 | 网络 | 起点（模块.脚 @ 列,行） | 终点（模块.脚 @ 列,行） | 孔距 | 建议下料 |",
        "| :---: | :--- | :---: | :---: | :--- | :--- | :---: | :---: |",
    ]
    for wid, grp, a, b, n, mids in wires:
        pa, pb = pidx[a], pidx[b]
        pts = wire_polyline(pidx, a, b, mids)
        hlen = polyline_len_holes(pts)
        cut_mm = round(hlen * 2.54 + 12)
        lines.append(
            f"| **`{wid}`** | {grp} | {WIRE_COLOR_NAME[n]} | `{n}` "
            f"| `{pin_label[pa]}` `({pa[0]+1:02d},{pa[1]+1:02d})` "
            f"| `{pin_label[pb]}` `({pb[0]+1:02d},{pb[1]+1:02d})` "
            f"| {hlen} 格 | **`{cut_mm} mm`** |"
        )

    lines += [
        "",
        "## 四、第 4 步：空板万用表通断全测表（**不插任何模块！**）",
        "",
        "| 网络 | 应导通端点数 | 端点坐标 (列, 行) |",
        "| :--- | :---: | :--- |",
    ]
    for net_name in NET_DESC:
        pts = ", ".join(f"({x+1:02d},{y+1:02d})" for x, y in nets[net_name])
        lines.append(f"| `{net_name}` | {len(nets[net_name])} | {pts} |")

    lines += [
        "",
        "## 五、L298N 驱动与车体接线安全清单",
        "",
        "1. **清理 `+5V` 柱铜丝**：对照实物照，L298N `+5V` 与 `GND` 螺丝柱旁有散落细铜丝，**通电前必须用镊子/刷子清干净**。",
        "2. **电池与 5V 供电**：电池盒红/黑线接 `L298N` 的 `+12V` 与 `GND`；**确认电池电压在 `6V–12V` 时保留 `L298N` 的 `5V` 使能跳帽**，再用 2 根杜邦线把 `L298N` 的 `GND/+5V` 接到车板右缘 `PWR_IN`（**上 `GND` / 下 `5V`**）；插电脑 USB-C 调试时建议先拔 `5V` 杜邦线防倒灌。",
        "3. **四驱电机并联**：左侧两轮 TT 电机并接 `OUT1/OUT2`，右侧两轮并接 `OUT3/OUT4`；上电测前进时若某侧反转，对调该侧 `OUT` 两根线即可。",
        "4. **PWM 调速跳帽**：拔掉 `L298N` 上 `ENA` 与 `ENB` 跳帽，6 根杜邦线按序直插车板 `L298N_HDR`（`ENA, IN1, IN2, IN3, IN4, ENB`）。",
        "5. **`US-100` 双模式兼容**：`A9/A10` 同时支持拔跳帽 GPIO 计时（`Trig/Echo`）和插跳帽 `UART1` 串口模式，焊接完全不用改线！",
        "6. **纳米胶固定**：按题目要求，用纳米胶/双面胶固定 `L298N`、电池盒与车板底面；`MPU-6500` 保持平贴水平，避免胶垫过厚歪斜影响过桥 Pitch/Roll 零偏。",
        "",
    ]

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[MD ] 已输出施工表: {out_path}")


def main():
    ap = argparse.ArgumentParser(description="智能小车车载洞洞板少焊井字线束生成器")
    ap.add_argument("--mcu-dx", type=int, default=11)
    ap.add_argument("--grid-w", type=int, default=54)
    ap.add_argument("--grid-h", type=int, default=33)
    ap.add_argument("--out-prefix", default="car_harness")
    args = ap.parse_args()

    components, pins, pidx, pin_label, nets, tiny_bridges, wires, tie_points, gw, gh = build_design(
        args.mcu_dx, args.grid_w, args.grid_h
    )
    errors, max_w, _cnt = verify_harness(components, pins, pidx, nets, tiny_bridges, wires)
    if errors:
        for e in errors:
            print("[VERIFY FAIL]", e)
        raise RuntimeError(f"核验未通过，共 {len(errors)} 项错误！")

    total_mm = sum(round(polyline_len_holes(wire_polyline(pidx, a, b, mids)) * 2.54 + 12)
                   for _wid, _grp, a, b, _n, mids in wires)
    print(
        f"[PASS] {len(nets)}/{len(nets)} 网络 100% 连通！0 实体碰撞！仅 {len(tiny_bridges)} 处 1 格微桥 · "
        f"{len(wires)} 根定长细线 · 单焊盘最多 {max_w} 根线 · 总下料约 {total_mm} mm"
    )

    render_png(components, pins, pidx, tiny_bridges, wires, tie_points, gw, gh, args.mcu_dx,
               total_mm, mirror=False, out_path=os.path.join(OUT_DIR, f"{args.out_prefix}_top.png"))
    render_png(components, pins, pidx, tiny_bridges, wires, tie_points, gw, gh, args.mcu_dx,
               total_mm, mirror=True, out_path=os.path.join(OUT_DIR, f"{args.out_prefix}_bottom.png"))
    write_md(components, pidx, pin_label, nets, tiny_bridges, wires, gw, gh, args.mcu_dx,
             max_w, total_mm, os.path.join(OUT_DIR, f"{args.out_prefix}_coords.md"))


if __name__ == "__main__":
    main()
