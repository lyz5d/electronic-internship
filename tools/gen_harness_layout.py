"""
Switch-Lite 双手手柄洞洞板 — 极简少焊 · 规整井字形线束方案生成器 & 严格核验器
======================================================================================
针对“全拖锡洞洞板（508 格）焊接太难、易连锡虚焊”的实际痛点设计：
  - **保留真·双手手柄对称布局**（左摇杆 J1 最左 / 右摇杆 J2 最右，均 0° 正装对称居中；
    OLED 顶部居中正立；蓝牙天线朝上；PY_YSU_F411 180° 倒装 USB-C 朝下；蜂鸣器直插竖立）
  - **100% 原样兼容 firmware/12_remote_controller/main.py**（零改动固件）
  - **仅保留 3 处相邻 1 格短桥**（5 秒拖完！0 长拖锡桥！0 紧邻黄圈防连锡点！）
  - **26 根定长彩色绝缘飞线**（30AWG OK 线 / 硅胶线 / 剥皮彩排线），全部横平竖直走背面
    5 条“井字形线束槽”，单焊盘最多 2 根细线、零大锡坨、绝非鸟窝！
  - **自动核验**：13/13 网络 100% 连通（含空板不插主板测试）、0 实体碰撞、每焊盘线数 <= 2、
    输出每根飞线的精确下料长度（含剥皮弯折余量）。

输出文件（扁平直放至 hardware/）：
  - hardware/remote_harness_top.png      （正面元件面布局图：清爽无飞线、外观如成品手柄）
  - hardware/remote_harness_bottom.png   （背面镜像接线图：5 束井字形彩线 + 3 处微桥 + 胶带固定点）
  - hardware/remote_harness_coords.md    （按焊接顺序编排的分束施工清单 + 下料表 + 万用表全测表）
"""

import argparse
import os
from collections import deque
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(REPO_ROOT, "hardware")

NET_COLORS = {
    "3V3":   (220, 42, 42),    # 红
    "GND":   (32, 34, 42),     # 黑
    "SCL":   (238, 145, 0),    # 橙
    "SDA":   (170, 92, 22),    # 棕
    "BT_RX": (0, 130, 225),    # 蓝
    "BT_TX": (0, 185, 185),    # 青
    "J1_SW": (135, 62, 205),   # 紫
    "J1_Y":  (32, 165, 72),    # 翠绿
    "J1_X":  (108, 195, 32),   # 草绿
    "J2_X":  (215, 42, 155),   # 玫红
    "J2_Y":  (240, 98, 130),   # 粉红
    "J2_SW": (92, 82, 225),    # 靛蓝
    "BEEP":  (175, 142, 0),    # 黄/金
}

NET_DESC = {
    "3V3":   "统一 3.3V（严禁接 5V！）",
    "GND":   "统一 GND 公共地",
    "SCL":   "B6 -> OLED + MPU SCL",
    "SDA":   "B7 -> OLED + MPU SDA",
    "BT_TX": "A3(RX) -> 蓝牙 TXD",
    "BT_RX": "A2(TX) -> 蓝牙 RXD",
    "J1_SW": "B10 -> 左摇杆 SW1",
    "J1_Y":  "B1  -> 左摇杆 VRy（油门）",
    "J1_X":  "B0  -> 左摇杆 VRx（档位）",
    "J2_X":  "A6  -> 右摇杆 VRx（转向）",
    "J2_Y":  "A1  -> 右摇杆 VRy（跟随/急停）",
    "J2_SW": "B12 -> 右摇杆 SW2（切模式）",
    "BEEP":  "B9  -> 无源蜂鸣器 BEEP",
}

WIRE_COLOR_NAME = {
    "3V3": "红", "GND": "黑", "SCL": "橙", "SDA": "棕",
    "BT_RX": "蓝", "BT_TX": "青", "J1_SW": "紫", "J1_Y": "绿",
    "J1_X": "草绿/白", "J2_X": "玫红/白", "J2_Y": "粉", "J2_SW": "靛蓝",
    "BEEP": "黄",
}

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
    mx, my = 21, 13
    mr = mx + mcu_dx
    assert mr <= 33, "mcu_dx 过大，会压缩蜂鸣器空间！"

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

    # 1. PY_YSU_F411 主控（180° 倒装，USB-C 朝下）
    lmap = {
        "A1": ("J2_Y", "L_A1"), "A2": ("BT_RX", "L_A2"), "A3": ("BT_TX", "L_A3"),
        "A6": ("J2_X", "L_A6"), "B0": ("J1_X", "L_B0"), "B1": ("J1_Y", "L_B1"),
        "B10": ("J1_SW", "L_B10"),
    }
    rmap = {
        "B9": ("BEEP", "R_B9"), "B7": ("SDA", "R_B7"),
        "B6": ("SCL", "R_B6"), "B12": ("J2_SW", "R_B12"),
    }
    mcu_pins = []
    for i, nm in enumerate(MCU_LEFT_NAMES):
        if nm == "G":
            sk = {15: "L_G1", 16: "L_G2", 17: "L_G3"}[i]
            net = "GND"
        elif nm == "3V3":
            sk = {18: "L_V1", 19: "L_V2"}[i]
            net = "3V3"
        else:
            net, sk = lmap.get(nm, (None, None))
        mcu_pins.append((mx, my + i, nm, net, sk))
    for i, nm in enumerate(MCU_RIGHT_NAMES):
        if nm == "G":
            net, sk = "GND", "R_G"
        else:
            net, sk = rmap.get(nm, (None, None))
        mcu_pins.append((mr, my + i, nm, net, sk))
    add_comp(
        "MCU",
        f"PY_YSU_F411 (180°倒装, 排距{mcu_dx}格)",
        "旋转180°、USB-C朝下；RST/PA0在OLED正下方；焊前先套板确认排距再点焊四角",
        (mx, my, mr, my + 19),
        mcu_pins,
    )

    # 2. 左摇杆 HW-504 #1（0° 正装最左侧，左留 1 孔边距）
    j1x, j1y = 4, 25
    add_comp(
        "J1_LEFT",
        "左摇杆 J1 (5P排母)",
        "0°正装（左→右 GND/+5V/VRx/VRy/SW）；+5V 务必接 3V3！推荐配弯排母平放或短杜邦线+铜柱",
        (j1x - 3, j1y - 14, j1x + 7, j1y - 3),
        [
            (j1x + 0, j1y, "GND", "GND",   "J1_G"),
            (j1x + 1, j1y, "3V3", "3V3",   "J1_V"),
            (j1x + 2, j1y, "VRx", "J1_X",  "J1_X"),
            (j1x + 3, j1y, "VRy", "J1_Y",  "J1_Y"),
            (j1x + 4, j1y, "SW1", "J1_SW", "J1_SW"),
        ],
        extra={"thumb_center": (j1x + 2, j1y - 9)},
    )

    # 3. 右摇杆 HW-504 #2（0° 正装最右侧，右留 1 孔边距，与 J1 严格对称）
    j2x, j2y = 45, 25
    add_comp(
        "J2_RIGHT",
        "右摇杆 J2 (5P排母)",
        "0°正装（左→右 GND/+5V/VRx/VRy/SW）；+5V 务必接 3V3！与 J1 严格对称",
        (j2x - 3, j2y - 14, j2x + 7, j2y - 3),
        [
            (j2x + 0, j2y, "GND", "GND",   "J2_G"),
            (j2x + 1, j2y, "3V3", "3V3",   "J2_V"),
            (j2x + 2, j2y, "VRx", "J2_X",  "J2_X"),
            (j2x + 3, j2y, "VRy", "J2_Y",  "J2_Y"),
            (j2x + 4, j2y, "SW2", "J2_SW", "J2_SW"),
        ],
        extra={"thumb_center": (j2x + 2, j2y - 9)},
    )

    # 4. 蓝牙 YSU_CTRL（正面朝上、天线朝上伸出顶边）
    btx, bty = 12, 6
    add_comp(
        "BT_CTRL",
        "蓝牙 YSU_CTRL (6P排母)",
        "正面朝上、天线朝上（下左→右 STA/KEY/RXD/TXD/GND/3.3V）；焊前核对丝印！",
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

    # 5. OLED 0.96 寸屏（顶部居中正立横放）
    ox, oy = 25, 2
    add_comp(
        "OLED",
        "OLED 0.96 (4P排母)",
        "顶部居中正立横放（上左→右 GND/VCC/SCL/SDA）；焊前核对背面丝印！",
        (ox - 3, oy, ox + 6, oy + 9),
        [
            (ox + 0, oy, "GND", "GND", "OL_G"),
            (ox + 1, oy, "VCC", "3V3", "OL_V"),
            (ox + 2, oy, "SCL", "SCL", "OL_C"),
            (ox + 3, oy, "SDA", "SDA", "OL_D"),
        ],
    )

    # 6. MPU-6500 陀螺仪（顶部右侧平放）
    mpx, mpy = 36, 2
    mpu_lbls = ["VCC", "GND", "SCL", "SDA", "EDA", "ECL", "AD0", "INT", "NCS", "FSY"]
    mpu_nets = ["3V3", "GND", "SCL", "SDA", None, None, None, None, None, None]
    mpu_sks  = ["MP_V", "MP_G", "MP_C", "MP_D", None, None, None, None, None, None]
    add_comp(
        "MPU6500",
        "MPU-6500 (10P排母)",
        "排针在左；用弯排母（或小心掰直针）平放，确保 X/Y 轴平行手柄板面",
        (mpx, mpy, mpx + 5, mpy + 9),
        [(mpx, mpy + i, mpu_lbls[i], mpu_nets[i], mpu_sks[i]) for i in range(10)],
    )

    # 7. 无源蜂鸣器（直 3P 排母竖插！按实物照正立顺序：上 VCC / 中 BEEP / 下 GND，喇叭朝右）
    #    距 MCU 右排母 4 格(10.2mm)，喇叭向右占至列 41，距 J2(列 43) 留 2 格(5.1mm)空隙！
    bzx, bzy = 36, 14
    add_comp(
        "BUZZER",
        "蜂鸣器 (3P直排母竖插)",
        "直插竖立、与实物照同序：上VCC / 中BEEP / 下GND（喇叭朝右空隙，距 J2 留足间隙）",
        (bzx, bzy, bzx + 4, bzy + 2),
        [
            (bzx, bzy + 0, "VCC",  "3V3",  "BZ_V"),
            (bzx, bzy + 1, "BEEP", "BEEP", "BZ_B"),
            (bzx, bzy + 2, "GND",  "GND",  "BZ_G"),
        ],
    )

    # 物理实体碰撞检查
    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a, b = components[i]["body"], components[j]["body"]
            assert (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]), (
                f"Body collision: {components[i]['name']} {a} vs {components[j]['name']} {b}"
            )

    # 仅 3 处相邻 1 格微桥（5 秒拖完，保证空板不插主板也能 100% 测通，且 MCU 每个电源脚只需焊 1 根线！）
    tiny_bridges = [
        ("L_G1", "L_G2", "GND"),
        ("L_G2", "L_G3", "GND"),
        ("L_V1", "L_V2", "3V3"),
    ]

    # 26 根井字形定长绝缘飞线（全部用 0-based 正面折线点描述，横平竖直走 5 条主线束槽）
    # (编号, 线束组, 起点, 终点, 网络, 内部拐点列表)
    wires = [
        # --- 束1：左摇杆信号（3根，贴底左横槽行25~28）---
        ("W01", "束1·左摇杆", "J1_X",  "L_B0",  "J1_X",  [(6, 24), (20, 24)]),
        ("W02", "束1·左摇杆", "J1_Y",  "L_B1",  "J1_Y",  []),
        ("W03", "束1·左摇杆", "J1_SW", "L_B10", "J1_SW", [(8, 27), (20, 27)]),

        # --- 束2：蓝牙串口（2根，竖走列18~19）---
        ("W04", "束2·蓝牙",   "BT_R",  "L_A2",  "BT_RX", [(14, 18), (20, 18)]),
        ("W05", "束2·蓝牙",   "BT_T",  "L_A3",  "BT_TX", [(15, 19), (20, 19)]),

        # --- 束3：蜂鸣器 + I2C 菊花链（5根，右上极短三角槽，留足离 MCU 排针间隙）---
        ("W06", "束3·蜂鸣+I2C", "R_B9", "BZ_B", "BEEP",  [(33, 13), (33, 15)]),
        ("W07", "束3·蜂鸣+I2C", "R_B7", "MP_D", "SDA",   [(34, 15), (34, 5)]),
        ("W08", "束3·蜂鸣+I2C", "MP_D", "OL_D", "SDA",   [(28, 5)]),
        ("W09", "束3·蜂鸣+I2C", "R_B6", "MP_C", "SCL",   [(35, 16), (35, 4)]),
        ("W10", "束3·蜂鸣+I2C", "MP_C", "OL_C", "SCL",   [(27, 4)]),

        # --- 束4：右摇杆信号（3根，SW短线 + 2根平行跨主控贴板捆扎）---
        ("W11", "束4·右摇杆", "R_B12", "J2_SW", "J2_SW", [(49, 29)]),
        ("W12", "束4·右摇杆", "L_A6",  "J2_X",  "J2_X",  [(47, 22)]),
        ("W13", "束4·右摇杆", "L_A1",  "J2_Y",  "J2_Y",  [(24, 17), (24, 21), (48, 21)]),

        # --- 束5：GND 公共地菊花链（7根黑线，沿外缘与底边走槽）---
        ("G01", "束5·GND地线", "L_G1", "BT_G",  "GND",   [(16, 28)]),
        ("G02", "束5·GND地线", "BT_G", "OL_G",  "GND",   [(16, 1), (25, 1)]),
        ("G03", "束5·GND地线", "OL_G", "MP_G",  "GND",   [(25, 3), (35, 3)]),
        ("G04", "束5·GND地线", "MP_G", "BZ_G",  "GND",   [(38, 3), (38, 16)]),
        ("G05", "束5·GND地线", "L_G2", "J1_G",  "GND",   [(4, 29)]),
        ("G06", "束5·GND地线", "L_G3", "R_G",   "GND",   []),
        ("G07", "束5·GND地线", "R_G",  "J2_G",  "GND",   [(45, 30)]),

        # --- 束6：3V3 电源菊花链（6根红线，沿顶边与底缘走槽）---
        ("V01", "束6·3V3电源", "L_V2", "J1_V",  "3V3",   [(5, 32)]),
        ("V02", "束6·3V3电源", "L_V1", "J2_V",  "3V3",   [(46, 31)]),
        ("V03", "束6·3V3电源", "J2_V", "BZ_V",  "3V3",   [(46, 14)]),
        ("V04", "束6·3V3电源", "BZ_V", "MP_V",  "3V3",   [(41, 14), (41, 2)]),
        ("V05", "束6·3V3电源", "MP_V", "OL_V",  "3V3",   [(36, 0), (26, 0)]),
        ("V06", "束6·3V3电源", "OL_V", "BT_V",  "3V3",   [(17, 2)]),
    ]

    # 胶带 / 扎带 / 热熔胶点固定位置（0-based，画在背面图中帮助理线防翘起）
    tie_points = [
        (12, 26, "左束扎点"),
        (15, 13, "蓝牙束"),
        (34.5, 8, "I2C束"),
        (36, 21.5, "跨线胶带"),
        (39, 30.5, "底干线"),
        (14, 30.5, "底干线"),
    ]

    nets = {}
    for pos, (_cname, _lbl, net) in pins.items():
        if net:
            nets.setdefault(net, []).append(pos)

    return components, pins, pidx, pin_label, nets, tiny_bridges, wires, tie_points, grid_w, grid_h


def wire_polyline(pidx, src_sk, dst_sk, mids):
    pts = [pidx[src_sk]] + list(mids) + [pidx[dst_sk]]
    # 自动补齐可能非正交的最后一段（确保严格曼哈顿横平竖直！）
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
    # 1. 严格 13/13 网络连通性（仅依靠 3 处 1 格微桥 + 26 根绝缘线，0 依赖主板内部铜皮！）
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

    # 2. 单焊盘线数上限（绝不堆大锡坨！）
    max_w = max(pad_wire_cnt.values()) if pad_wire_cnt else 0
    for pos, cnt in pad_wire_cnt.items():
        if cnt > 2:
            errors.append(f"焊盘线数过多({cnt}根): {pos} {pins[pos]}")

    # 3. 实体无碰撞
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
               gw, gh, mcu_dx, total_wire_mm, mirror=False, out_path="harness.png"):
    cell = 44
    margin_l = 84
    margin_r = 580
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
    f_comp  = load_font(17, bold=True)
    f_leg_t = load_font(21, bold=True)
    f_leg   = load_font(16, bold=True)
    f_note  = load_font(15)

    def gx(x):
        col = (gw - 1 - x) if mirror else x
        return margin_l + col * cell + cell // 2

    def gy(y):
        return margin_t + y * cell + cell // 2

    if mirror:
        title = "【背面镜像接线图（Bottom Mirror）】极简少焊 · 6 束井字形绝缘飞线（绝非鸟窝）"
        sub = (f"PY-9X15CM-2.54（{gw}×{gh} = {gw*0.254:.1f}×{gh*0.254:.1f}cm）"
               f" | 仅 {len(tiny_bridges)} 处1格微桥 · {len(wires)} 根定长细线(总长≈{total_wire_mm/1000:.2f}m) · 0 紧邻连锡风险 | MCU排距={mcu_dx}格")
    else:
        title = "【正面元件面布局图（Top View）】Switch-Lite 双手手柄 · 正面清爽无飞线"
        sub = (f"元件面朝你、USB-C朝下 | {gw}×{gh} ({gw*0.254:.1f}×{gh*0.254:.1f}cm)"
               f" | 左右摇杆0°正装对称 · 全部飞线走背面井字线槽 · 仅焊排母 | MCU排距={mcu_dx}格")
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

    # 元件外框与结构示意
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
            if not mirror:
                t_btn = "RST / PA0 (K0)"
                draw.rounded_rectangle([ax - 56, py1 - 15, ax + 56, py1 + 7],
                                       radius=4, fill=(40, 52, 68), outline=(185, 200, 220), width=1)
                draw.text((ax - draw.textlength(t_btn, font=f_pin) / 2, py1 - 11),
                          t_btn, fill=(235, 242, 250), font=f_pin)
        elif nm == "BT_CTRL":
            ax, ay = (px1 + px2) // 2, py1 - pad + 16
            draw.rounded_rectangle([ax - 42, ay - 16, ax + 42, ay + 12],
                                   radius=4, fill=(255, 212, 70), outline=(80, 60, 0), width=1)
            t = "天线 ↑"
            draw.text((ax - draw.textlength(t, font=f_pin) / 2, ay - 9), t, fill=(25, 25, 25), font=f_pin)
        elif nm == "OLED" and not mirror:
            draw.rounded_rectangle([px1 - 6, py1 + 26, px2 + 6, py2 + 6], radius=6,
                                   fill=(22, 34, 48), outline=(120, 195, 255), width=2)
            t1, t2 = "OLED 128×64", "文字水平正立 ↑"
            mx_c, my_c = (px1 + px2) // 2, (py1 + 26 + py2 + 6) // 2
            draw.text((mx_c - draw.textlength(t1, font=f_comp) / 2, my_c - 22), t1, fill=(130, 225, 255), font=f_comp)
            draw.text((mx_c - draw.textlength(t2, font=f_comp) / 2, my_c + 4), t2, fill=(235, 245, 255), font=f_comp)
        elif nm in ("J1_LEFT", "J2_RIGHT") and not mirror:
            tcx, tcy = comp["thumb_center"]
            cx_t, cy_t = gx(tcx), gy(tcy)
            r = int(cell * 4.1)
            draw.ellipse([cx_t - r, cy_t - r, cx_t + r, cy_t + r],
                         fill=(38, 44, 52), outline=(190, 205, 220), width=3)
            r2 = int(cell * 3.1)
            draw.ellipse([cx_t - r2, cy_t - r2, cx_t + r2, cy_t + r2], outline=(95, 108, 122), width=2)
            p_xs = sorted(gx(p[0]) for p in comp["pins"])
            p_y = gy(comp["pins"][0][1])
            draw.rounded_rectangle([p_xs[0] - 16, py2 + pad, p_xs[-1] + 16, p_y - 16],
                                   radius=4, fill=(55, 62, 72), outline=(220, 226, 232), width=1)
        elif nm == "BUZZER" and not mirror:
            # 喇叭朝右，留足间隙
            draw.rounded_rectangle([px1 + 22, py1 - 10, px2 + 8, py2 + 10],
                                   radius=8, fill=(32, 36, 44), outline=(150, 195, 240), width=2)
            t = "喇叭→"
            draw.text(((px1 + 22 + px2 + 8) / 2 - draw.textlength(t, font=f_pin) / 2, (py1 + py2) / 2 - 7),
                      t, fill=(220, 235, 250), font=f_pin)

    # 背面镜像图：先画 3 处 1 格微桥（亮黄粗底衬，极醒目）
    if mirror:
        for a, b, n in tiny_bridges:
            p1, p2 = (gx(pidx[a][0]), gy(pidx[a][1])), (gx(pidx[b][0]), gy(pidx[b][1]))
            draw.line([p1, p2], fill=(255, 230, 0), width=20)
            draw.line([p1, p2], fill=NET_COLORS[n], width=11)

        # 再画 26 根井字形彩色绝缘细线（先白边再彩线，交叉清晰绝不糊成一团！）
        label_positions = []
        for wid, _grp, a, b, n, mids in wires:
            pts_grid = wire_polyline(pidx, a, b, mids)
            pts_px = [(gx(x), gy(y)) for x, y in pts_grid]
            col = NET_COLORS[n]
            for i in range(len(pts_px) - 1):
                draw.line([pts_px[i], pts_px[i + 1]], fill=(248, 250, 252), width=11)
            for i in range(len(pts_px) - 1):
                draw.line([pts_px[i], pts_px[i + 1]], fill=col, width=6)
            for px, py in pts_px[1:-1]:
                draw.ellipse([px - 4, py - 4, px + 4, py + 4], fill=col)

            # 在最长的一段中央标出编号徽章（尽量避开已放徽章）
            seg_lens = [abs(pts_px[i + 1][0] - pts_px[i][0]) + abs(pts_px[i + 1][1] - pts_px[i][1])
                        for i in range(len(pts_px) - 1)]
            bi = max(range(len(seg_lens)), key=lambda i: seg_lens[i])
            p1, p2 = pts_px[bi], pts_px[bi + 1]
            lx_w, ly_w = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
            # 轻避碰撞
            for _ in range(5):
                if any(abs(lx_w - ox) < 38 and abs(ly_w - oy) < 20 for ox, oy in label_positions):
                    if abs(p2[0] - p1[0]) >= abs(p2[1] - p1[1]):
                        lx_w += 42 if lx_w < (bx1 + bx2) / 2 else -42
                    else:
                        ly_w += 22
                else:
                    break
            if wid == "W06":
                lx_w, ly_w = gx(33), gy(14)
            label_positions.append((lx_w, ly_w))
            tw = draw.textlength(wid, font=f_tag)
            draw.rounded_rectangle([lx_w - tw / 2 - 4, ly_w - 8, lx_w + tw / 2 + 4, ly_w + 8],
                                   radius=4, fill=(255, 255, 255), outline=col, width=2)
            draw.text((lx_w - tw / 2, ly_w - 6), wid, fill=col, font=f_tag)

        # 画出胶带/热熔胶固定点示意（半透明琥珀小条）
        for tx, ty, tlbl in tie_points:
            px, py = gx(tx), gy(ty)
            draw.rounded_rectangle([px - 22, py - 10, px + 22, py + 10],
                                   radius=4, fill=(255, 214, 102), outline=(140, 88, 0), width=2)
            tw = draw.textlength(tlbl, font=f_tag)
            draw.text((px - tw / 2, py - 6), tlbl, fill=(80, 44, 0), font=f_tag)

    # 焊盘与丝印文字（画在飞线之上，孔位永远清楚！）
    for (x, y), (_cname, lbl, net) in pins.items():
        cx, cy = gx(x), gy(y)
        if net:
            col = NET_COLORS[net]
            draw.rectangle([cx - 15, cy - 15, cx + 15, cy + 15], fill=(255, 255, 255), outline=col, width=3)
        else:
            draw.rectangle([cx - 12, cy - 12, cx + 12, cy + 12], fill=(176, 192, 182), outline=(80, 96, 86), width=2)
        tw = draw.textlength(lbl, font=f_pin)
        draw.text((cx - tw / 2, cy - 7), lbl, fill=(10, 12, 18) if net else (48, 58, 50), font=f_pin)

    # 元件标题标签
    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        pad = 19
        lx = (px1 + px2) // 2
        nm = comp["name"]
        if nm == "MCU":
            ly = (py1 + py2) // 2 - 42
        elif nm == "OLED":
            ly = py2 + pad + 4
        elif nm == "MPU6500":
            ly = py1 - pad - 28
        elif nm == "BUZZER":
            ly = py1 - pad - 28
        elif nm in ("J1_LEFT", "J2_RIGHT"):
            ly = py1 - pad - 30
        elif nm == "BT_CTRL":
            ly = (py1 + py2) // 2 - 12
        else:
            ly = py2 + pad + 4
        tw = draw.textlength(comp["title"], font=f_comp)
        lx = max(bx1 + tw / 2 + 10, min(bx2 - tw / 2 - 10, lx))
        draw.rounded_rectangle([lx - tw / 2 - 6, ly - 3, lx + tw / 2 + 6, ly + 22], radius=4, fill=(16, 52, 30))
        draw.text((lx - tw / 2, ly), comp["title"], fill=(255, 255, 200), font=f_comp)

    # 右侧说明栏
    lx = bx2 + 52
    ly = margin_t
    draw.text((lx, ly), "网络配色表（13 条）", fill=(20, 30, 45), font=f_leg_t)
    ly += 34
    for net_name, desc in NET_DESC.items():
        col = NET_COLORS[net_name]
        draw.rounded_rectangle([lx, ly + 2, lx + 26, ly + 20], radius=4, fill=col, outline=(30, 30, 30), width=1)
        draw.text((lx + 34, ly), f"{net_name:<6s} {desc}", fill=(25, 35, 45), font=f_leg)
        ly += 29

    ly += 14
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 12
    draw.text((lx, ly), "极简少焊方案对比（对比全拖锡）", fill=(18, 115, 58), font=f_leg_t)
    ly += 32
    for line in [
        "✓ 长拖锡桥：508 格 → 0 格（降 99.4%）",
        f"✓ 仅剩微桥：{len(tiny_bridges)} 处相邻 1 格（黄底标出）",
        "   · MCU.G: (22,29)-(22,30)-(22,31)",
        "   · MCU.3V3: (22,32)-(22,33)",
        f"✓ 绝缘飞线：{len(wires)} 根（单焊盘最多 2 根）",
        "✓ 紧邻黄圈防连锡点：19 处 → 0 处！",
        "✓ 建议线材：30AWG OK线 / 剥皮彩排线",
        "   (比杜邦线细 3 倍，贴板捆扎超规整)",
        "✓ 琥珀标“扎点”处用一小条电工胶带/",
        "   高温胶带或小滴热熔胶压平即不翘！",
    ]:
        draw.text((lx, ly), line, fill=(25, 78, 45) if line.startswith("✓") else (45, 55, 70), font=f_note)
        ly += 25

    ly += 14
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 12
    draw.text((lx, ly), "4 步防翻车施工顺序（约 35 分钟）", fill=(180, 32, 32), font=f_leg_t)
    ly += 32
    for line in [
        "第1步：焊全部排母（单孔点焊固定，不拖锡）",
        "      焊前套板核对 MCU=11格 & 模块丝印！",
        "第2步：拖 3 处 1 格微桥（5 秒搞定）",
        "第3步：按 束1→束6 分色剪线、剥皮 3mm、",
        "      上锡、贴背面按槽焊接（详见 coords.md）",
        "      每束焊完立刻剪断线头并用胶带压平！",
        "第4步：空板不插任何模块，万用表全测：",
        "      · 3V3-GND 不短路",
        "      · 13 条网络各自全导通后再逐一插模块！",
        "⚠️ HW-504 的 +5V 和蓝牙务必只接 3V3！",
        "⚠️ 蜂鸣器直插竖立：上VCC / 中BEEP / 下GND",
    ]:
        col_t = (180, 28, 28) if line.startswith("⚠️") else (45, 55, 70)
        draw.text((lx, ly), line, fill=col_t, font=f_note)
        ly += 25

    img.save(out_path)
    print(f"[PNG] 已输出图纸: {out_path} ({img_w}x{img_h})")


def write_md(components, pidx, pin_label, nets, tiny_bridges, wires, gw, gh, mcu_dx, max_w, total_mm, out_path):
    lines = [
        "# Switch-Lite 双手手柄 — 极简少焊 · 井字形线束接线表",
        "",
        f"- **板材**：`PY-9X15CM-2.54` 绿油双面洞洞板（**`{gw} 列 × {gh} 行`** = `{gw*0.254:.2f} × {gh*0.254:.2f} cm`）",
        "- **为什么选此方案**：相比全拖锡方案（`508` 格连焊 + `19` 处紧邻黄圈），本方案 **0 长拖锡桥、0 紧邻连锡风险**，仅需 **3 处 1 格微桥（5 秒）+ 26 根定长彩色细线（走 6 束横平竖直线槽，绝非鸟窝）**，预计 35 分钟完成、调试极易！",
        "- **固件兼容**：100% 原样兼容 `firmware/12_remote_controller/main.py`（无需改任何引脚）",
        f"- **主控排距**：`MCU_DX = {mcu_dx}` 格（`{mcu_dx*2.54:.2f} mm`，焊前套板复测）",
        f"- **核验结果**：`13/13` 网络 100% 连通（含空板不插主板测试）｜`0` 实体碰撞｜单焊盘最多 **`{max_w}`** 根线｜总飞线下料约 **`{total_mm/1000:.2f} m`**",
        "- **推荐线材**：`30AWG` OK 单芯镀锡绝缘线（首选，细且定型好，贴板超平整）或剥开的彩色杜邦/灰排线单股；**两端各剥 2.5–3 mm 预上锡再碰焊**，一次成型不虚焊！",
        "",
        "## 一、第 1 步：7 个可拆卸排母位置表（单孔点焊固定，**不要拖锡！**）",
        "",
        "| 模块 | 规格 | 正面焊孔列范围 | 正面焊孔行范围 | 朝向与丝印防呆 |",
        "| :--- | :--- | :---: | :---: | :--- |",
    ]
    for c in components:
        xs = [p[0] + 1 for p in c["pins"]]
        ys = [p[1] + 1 for p in c["pins"]]
        lines.append(f"| `{c['name']}` | {c['title']} | {min(xs):02d}..{max(xs):02d} | {min(ys):02d}..{max(ys):02d} | {c['orient']} |")

    lines += [
        "",
        "## 二、第 2 步：仅 3 处相邻 1 格微桥（背面镜像图黄底标出）",
        "",
        "| # | 网络 | 起点 (列, 行) | 终点 (列, 行) | 作用 |",
        "| :---: | :---: | :---: | :---: | :--- |",
    ]
    for i, (a, b, n) in enumerate(tiny_bridges, 1):
        pa, pb = pidx[a], pidx[b]
        lines.append(f"| {i} | `{n}` | `({pa[0]+1:02d}, {pa[1]+1:02d})` | `({pb[0]+1:02d}, {pb[1]+1:02d})` | 让 MCU 每个电源脚最多只焊 1 根线，并保证空板可测通 |")

    lines += [
        "",
        "## 三、第 3 步：26 根定长绝缘飞线施工表（按束焊接，每束用胶带压平！）",
        "",
        "> **建议下料公式**：`曼哈顿孔距 × 2.54 mm + 12 mm（剥皮与弯折余量）`。用 **电工胶带 / 琥珀高温胶带（或极小热熔胶点）** 在背面图琥珀标 `扎点` 处压平，绝不会翘成鸟窝！",
        "",
        "| 编号 | 线束 | 建议线色 | 网络 | 起点（模块.脚 @ 列,行） | 终点（模块.脚 @ 列,行） | 走线孔距 | 建议下料 |",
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
        "## 五、省时防翻车小贴士",
        "",
        "1. **焊一束、测一束**：每焊完一束（如 `束1·左摇杆`），用万用表蜂鸣档立刻响一下确认通了再做下一束，比最后一起排错快 5 倍。",
        "2. **先剪线再上锡**：按上表直接一次性剪好 26 段线并分类摆开，每段两头剥 `3 mm` 沾松香预上锡，随后往排母焊脚上一靠就牢。",
        "3. **严禁接 `5V`**：`HW-504` 的 `+5V` 和蓝牙 `YSU_CTRL` 务必都接 `3V3`；空板测完 `3V3` 与 `GND` **确认不短路** 后再逐个插模块。",
        "4. **蜂鸣器朝向**：本方案蜂鸣器采用直 3P 排母竖插，与实物照同序——**上 `VCC` / 中 `BEEP` / 下 `GND`**（喇叭筒朝右指向空隙，距 `J2` 留有 `2` 格余量）。",
        "5. **如果觉得还有点慢**：`束1`~`束4` 信号线也可直接剪开 1 根 `40P` 彩排线撕成 2/3/5 股小排线一起焊，平贴背面比单根更规整！",
        "",
    ]

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[MD ] 已输出施工表: {out_path}")


def main():
    ap = argparse.ArgumentParser(description="Switch-Lite 双手手柄极简少焊 · 井字形线束生成器")
    ap.add_argument("--mcu-dx", type=int, default=11, help="PY_YSU_F411 排母格距（实拍推算 11 格=27.94mm）")
    ap.add_argument("--grid-w", type=int, default=54)
    ap.add_argument("--grid-h", type=int, default=33)
    ap.add_argument("--out-prefix", default="remote_harness")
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
        f"[PASS] 13/13 网络 100% 连通！0 实体碰撞！仅 {len(tiny_bridges)} 处 1 格微桥 · "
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
