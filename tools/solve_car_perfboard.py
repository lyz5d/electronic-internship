"""
智能小车车载洞洞板（竖板 33×54）单层拖锡少飞线求解器 & 严格 DRC 审计器
==========================================================================
针对 4WD 智能小车底盘（长条形，窄边朝前）采用 **33 列宽 × 54 行长（8.38 × 13.72 cm）竖板布局**！
满足题目全部硬性要求：
  - **全部模块排母/直排针可拆卸安装（严禁焊死任何模块）**
  - **单层背面拖锡连焊 · 0 背面交叉 · 严格 < 5 条飞线 · 0 依赖主板内部暗线桥**
  - **`US-100` 车头正中竖插朝前 ↑（A9/A10 同时兼容 GPIO/UART1）**
  - **`PY_YSU_F411` 180° 倒装居中（USB-C ↓ 朝车尾底边，随时插电脑烧录不挡传感器）**
  - **`OLED` + `MPU-6500` 同侧排布（彻底避免 I2C 与超声 TRIG/ECHO 交叉！）**
  - **`L298N` 6P 控制排针与 `5V_IN` 2P 电源排针设在右缘，杜邦线直插**

输出文件（扁平直放至 hardware/）：
  - hardware/car_perfboard_top.png      （正面元件面布局图）
  - hardware/car_perfboard_bottom.png   （背面焊接面水平镜像图，翻面直接照图拖锡）
  - hardware/car_perfboard_coords.md    （坐标表 + 飞线清单 + 万用表全测表 + 防连锡复查表 + L298N 安全提示）
"""

import argparse
import heapq
import math
import os
from collections import deque
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(REPO_ROOT, "hardware")

DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))
DIAG = ((1, 1), (1, -1), (-1, 1), (-1, -1))

NET_COLORS = {
    "5V":    (200, 20, 90),     # 深洋红（仅接 L298N 5V_IN -> MCU.5V）
    "3V3":   (220, 42, 42),     # 鲜红（全部外设 3.3V）
    "GND":   (32, 34, 42),      # 深炭黑
    "SCL":   (238, 145, 0),     # 橙（B6）
    "SDA":   (170, 92, 22),     # 棕（B7）
    "BT_RX": (0, 130, 225),     # 亮蓝（A2 -> YSU_CAR RXD）
    "BT_TX": (0, 185, 185),     # 青（A3 -> YSU_CAR TXD）
    "TRIG":  (18, 148, 110),    # 深绿（A9 -> US-100 Trig/TX）
    "ECHO":  (52, 195, 128),    # 翠绿（A10 -> US-100 Echo/RX）
    "BEEP":  (175, 142, 0),     # 黄/金（B9）
    "RGB_R": (235, 78, 52),     # 朱红（B10）
    "RGB_G": (40, 178, 60),     # 绿（B1）
    "RGB_B": (58, 92, 232),     # 宝蓝（B0）
    "ENA":   (148, 58, 210),    # 紫（B5, TIM3_CH2）
    "ENB":   (195, 72, 215),    # 粉紫（A8, TIM1_CH1）
    "IN1":   (112, 86, 48),     # 深褐（B15）
    "IN2":   (148, 112, 62),    # 土褐（B14）
    "IN3":   (82, 108, 142),    # 钢蓝（B13）
    "IN4":   (112, 138, 175),   # 灰蓝（B12）
}

NET_DESC = {
    "5V":    "L298N 5V_IN -> 仅接 MCU.5V！",
    "3V3":   "MCU 3.3V -> 全部外设(禁接5V!)",
    "GND":   "统一 GND 公共地（与 L298N 共地）",
    "SCL":   "B6 -> OLED + MPU-6500 SCL",
    "SDA":   "B7 -> OLED + MPU-6500 SDA",
    "BT_RX": "A2(TX2) -> YSU_CAR RXD",
    "BT_TX": "A3(RX2) -> YSU_CAR TXD",
    "TRIG":  "A9(TX1) -> US-100 Trig/TX",
    "ECHO":  "A10(RX1) -> US-100 Echo/RX",
    "BEEP":  "B9(TIM11) -> 蜂鸣器 BEEP",
    "RGB_R": "B10(TIM2) -> RGB LED R",
    "RGB_G": "B1(TIM3)  -> RGB LED G",
    "RGB_B": "B0(TIM3)  -> RGB LED B",
    "ENA":   "B5(TIM3)  -> L298N ENA (左轮PWM)",
    "ENB":   "A8(TIM1)  -> L298N ENB (右轮PWM)",
    "IN1":   "B15 -> L298N IN1 (左轮方向+)",
    "IN2":   "B14 -> L298N IN2 (左轮方向-)",
    "IN3":   "B13 -> L298N IN3 (右轮方向+)",
    "IN4":   "B12 -> L298N IN4 (右轮方向-)",
}

MCU_LEFT_NAMES = [
    "C13", "C14", "C15", "A0", "A1", "A2", "A3", "A4", "A5", "A6",
    "A7", "B0", "B1", "B2", "B10", "G", "G", "G", "3V3", "3V3",
]
MCU_RIGHT_NAMES = [
    "B9", "B8", "B7", "B6", "B5", "B4", "B3", "A15", "A12", "A11",
    "A10", "A9", "A8", "B15", "B14", "B13", "B12", "G", "5V", "5V",
]


def build_design(mcu_dx=11, grid_w=33, grid_h=54):
    assert grid_w >= 33 and grid_h >= 54, "竖版车载板需至少 33 列 × 54 行！"
    mx, my = 10, 21  # cols 11..22, rows 22..41（底部留 12 行空位给 USB-C 线直插！）
    mr = mx + mcu_dx

    components = []
    pins = {}
    pidx = {}

    def add_comp(name, title, orient_note, body_rect, pin_list):
        components.append({"name": name, "title": title, "orient": orient_note, "body": body_rect, "pins": pin_list})
        for x, y, lbl, net, sk in pin_list:
            assert 0 <= x < grid_w and 0 <= y < grid_h, f"OOB: {name}.{lbl} ({x},{y})"
            assert (x, y) not in pins, f"Pin clash: ({x},{y})"
            pins[(x, y)] = (name, lbl, net)
            if sk:
                assert sk not in pidx, f"Dup key: {sk}"
                pidx[sk] = (x, y)

    # 1. PY_YSU_F411 主控（180° 倒装，USB-C 朝车尾 ↓）
    lmap = {
        "A2": ("BT_RX", "L_A2"), "A3": ("BT_TX", "L_A3"),
        "B0": ("RGB_B", "L_B0"), "B1": ("RGB_G", "L_B1"), "B10": ("RGB_R", "L_B10"),
    }
    rmap = {
        "B9": ("BEEP", "R_B9"), "B7": ("SDA", "R_B7"), "B6": ("SCL", "R_B6"),
        "B5": ("ENA", "R_B5"), "A10": ("ECHO", "R_A10"), "A9": ("TRIG", "R_A9"),
        "A8": ("ENB", "R_A8"), "B15": ("IN1", "R_B15"), "B14": ("IN2", "R_B14"),
        "B13": ("IN3", "R_B13"), "B12": ("IN4", "R_B12"),
    }
    mcu_pins = []
    for i, nm in enumerate(MCU_LEFT_NAMES):
        if nm == "G":
            net, sk = ("GND", "L_G") if i == 17 else (None, None)
        elif nm == "3V3":
            net, sk = ("3V3", "L_V") if i == 19 else (None, None)
        else:
            net, sk = lmap.get(nm, (None, None))
        mcu_pins.append((mx, my + i, nm, net, sk))
    for i, nm in enumerate(MCU_RIGHT_NAMES):
        if nm == "G":
            net, sk = "GND", "R_G"
        elif nm == "5V":
            net, sk = ("5V", "R_5V") if i == 18 else (None, None)
        else:
            net, sk = rmap.get(nm, (None, None))
        mcu_pins.append((mr, my + i, nm, net, sk))
    add_comp(
        "MCU",
        f"PY_YSU_F411 (180°, 距{mcu_dx})",
        "旋转180°居中、USB-C朝车尾底边（随时插电脑调试！）；焊前先套板实测排距",
        (mx, my, mr, my + 19),
        mcu_pins,
    )

    # 2. US-100 超声波（直 5P 排母竖立，车头正中朝前 ↑）
    ux, uy = 14, 2
    add_comp(
        "US100",
        "US-100 (5P直排母竖插)",
        "竖立车头正中、双探头朝前↑；左→右 VCC/Trig/Echo/GND/GND（GPIO/UART1 通用）",
        (ux - 6, uy - 1, ux + 11, uy),
        [
            (ux + 0, uy, "VCC",  "3V3",  "US_V"),
            (ux + 1, uy, "TRIG", "TRIG", "US_T"),
            (ux + 2, uy, "ECHO", "ECHO", "US_E"),
            (ux + 3, uy, "GND",  "GND",  "US_G"),
            (ux + 4, uy, "GND",  "GND",  "US_G2"),
        ],
    )

    # 3. OLED 0.96 寸屏（右上横放正立；与 MPU-6500 同侧，避免 I2C 跨超声线！）
    ox, oy = 25, 7
    add_comp(
        "OLED",
        "OLED 0.96 (4P排母)",
        "右上横放正立（上左→右 GND/VCC/SCL/SDA）；焊前核对屏幕背面丝印！",
        (ox - 3, oy, ox + 6, oy + 9),
        [
            (ox + 0, oy, "GND", "GND", "OL_G"),
            (ox + 1, oy, "VCC", "3V3", "OL_V"),
            (ox + 2, oy, "SCL", "SCL", "OL_C"),
            (ox + 3, oy, "SDA", "SDA", "OL_D"),
        ],
    )

    # 4. MPU-6500 陀螺仪（右中平放，+Y 朝车头 ↑、+X 朝右 →）
    mpx, mpy = 25, 19
    mpu_lbls = ["VCC", "GND", "SCL", "SDA", "EDA", "ECL", "AD0", "INT", "NCS", "FSY"]
    mpu_nets = ["3V3", "GND", "SCL", "SDA", None, None, None, None, None, None]
    mpu_sks  = ["MP_V", "MP_G", "MP_C", "MP_D", None, None, None, None, None, None]
    add_comp(
        "MPU6500",
        "MPU-6500 (10P排母)",
        "排针在左、弯排母平放（+Y 朝车头↑、+X 朝右→），测过桥 Pitch/Roll 最稳",
        (mpx, mpy, mpx + 5, mpy + 9),
        [(mpx, mpy + i, mpu_lbls[i], mpu_nets[i], mpu_sks[i]) for i in range(10)],
    )

    # 5. 蓝牙从机 YSU_CAR（左中，天线朝上 ↑）
    btx, bty = 1, 19
    add_comp(
        "BT_CAR",
        "YSU_CAR (6P)",
        "正面朝上、天线朝上（下左→右 STA/KEY/RXD/TXD/GND/3.3V）；仅限 3.3V！",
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

    # 6. 共阴 RGB LED（左下，实物照旋转 180°：排母在右，上→下 GND/B/G/R，灯头朝左！）
    rx, ry = 3, 33
    add_comp(
        "RGB",
        "RGB(4P)",
        "实物照旋180°（排母在右、灯头朝左，上→下 GND/B/G/R），插前核对丝印！",
        (rx - 3, ry, rx, ry + 3),
        [
            (rx, ry + 0, "GND", "GND",   "RGB_G0"),
            (rx, ry + 1, "B",   "RGB_B", "RGB_B"),
            (rx, ry + 2, "G",   "RGB_G", "RGB_GRN"),
            (rx, ry + 3, "R",   "RGB_R", "RGB_R"),
        ],
    )

    # 7. 无源蜂鸣器（左下方，3P 直排母竖插：上 VCC / 中 BEEP / 下 GND，喇叭朝右）
    bzx, bzy = 2, 41
    add_comp(
        "BUZZER",
        "蜂鸣器(3P竖)",
        "直排母竖插、同实物照序：上VCC / 中BEEP / 下GND（喇叭朝右空隙）",
        (bzx, bzy, bzx + 4, bzy + 2),
        [
            (bzx, bzy + 0, "VCC",  "3V3",  "BZ_V"),
            (bzx, bzy + 1, "BEEP", "BEEP", "BZ_B"),
            (bzx, bzy + 2, "GND",  "GND",  "BZ_G"),
        ],
    )

    # 8. L298N 6P 直排针（右缘，与 MCU 右侧同序零交叉，杜邦线直连 L298N！）
    l2x, l2y = 30, 31
    add_comp(
        "L298N_HDR",
        "L298N(6P)",
        "杜邦线按标签插接 L298N（上→下 ENA/ENB/IN1/IN2/IN3/IN4）；PWM 须拔 L298N 上 ENA/ENB 帽",
        (l2x - 1, l2y, l2x + 1, l2y + 5),
        [
            (l2x, l2y + 0, "ENA", "ENA", "LN_ENA"),
            (l2x, l2y + 1, "ENB", "ENB", "LN_ENB"),
            (l2x, l2y + 2, "IN1", "IN1", "LN_IN1"),
            (l2x, l2y + 3, "IN2", "IN2", "LN_IN2"),
            (l2x, l2y + 4, "IN3", "IN3", "LN_IN3"),
            (l2x, l2y + 5, "IN4", "IN4", "LN_IN4"),
        ],
    )

    # 9. L298N 5V 供电输入 2P 直排针（右缘下方，上 GND / 下 5V，水平直对 MCU.G/5V！）
    px, py = 30, 39
    add_comp(
        "PWR_IN",
        "5V输入(2P)",
        "上GND / 下5V，接 L298N GND/+5V 柱（先清+5V柱散落铜丝！插USB调试先拔5V线）",
        (px - 1, py, px + 1, py + 1),
        [
            (px, py + 0, "GND", "GND", "PW_G"),
            (px, py + 1, "5V",  "5V",  "PW_5V"),
        ],
    )

    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a, b = components[i]["body"], components[j]["body"]
            assert (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]), (
                f"Body collision: {components[i]['name']} {a} vs {components[j]['name']} {b}"
            )

    nets = {}
    for pos, (_cname, _lbl, net) in pins.items():
        if net:
            nets.setdefault(net, []).append(pos)

    # 4 根绝缘飞线（满足老师“飞线小于 5 条”要求）
    jumpers = [
        ("J1", "R_B9", "BZ_B", "BEEP", "细绝缘线（建议贴背面固定，避开 USB-C）"),
        ("J2", "OL_G", "MP_G", "GND",  "短绝缘线（正面直连）"),
        ("J3", "L_V",  "BT_V", "3V3",  "绝缘细线（正面/背面均可）"),
        ("J4", "US_V", "OL_V", "3V3",  "短绝缘线（正面直连）"),
    ]

    # 单层背面拖锡平面生成树边集（0 交叉、0 依赖主板暗线桥）
    tree_edges = [
        ("US_T", "R_A9", "TRIG"), ("US_E", "R_A10", "ECHO"),
        ("R_B7", "MP_D", "SDA"), ("MP_D", "OL_D", "SDA"),
        ("R_B6", "MP_C", "SCL"), ("MP_C", "OL_C", "SCL"),
        ("R_B5", "LN_ENA", "ENA"), ("R_A8", "LN_ENB", "ENB"),
        ("R_B15", "LN_IN1", "IN1"), ("R_B14", "LN_IN2", "IN2"),
        ("R_B13", "LN_IN3", "IN3"), ("R_B12", "LN_IN4", "IN4"),
        ("R_5V", "PW_5V", "5V"),
        ("BT_R", "L_A2", "BT_RX"), ("BT_T", "L_A3", "BT_TX"),
        ("RGB_B", "L_B0", "RGB_B"), ("RGB_GRN", "L_B1", "RGB_G"), ("RGB_R", "L_B10", "RGB_R"),
        ("US_G", "US_G2", "GND"), ("US_G2", "OL_G", "GND"), ("MP_G", "PW_G", "GND"),
        ("PW_G", "R_G", "GND"), ("R_G", "L_G", "GND"), ("L_G", "RGB_G0", "GND"),
        ("L_G", "BZ_G", "GND"), ("BT_G", "RGB_G0", "GND"),
        ("BT_V", "US_V", "3V3"), ("OL_V", "MP_V", "3V3"), ("L_V", "BZ_V", "3V3"),
    ]
    return components, pins, pidx, nets, tree_edges, jumpers, grid_w, grid_h


# ======================== PathFinder 平面布线 + 降邻接打磨 ========================
def find_adj_pairs(cell_nets, pin_set):
    pairs = set()
    for (x, y), ns in cell_nets.items():
        for n in ns:
            for dx, dy in DIRS:
                nb = (x + dx, y + dy)
                nns = cell_nets.get(nb)
                if not nns:
                    continue
                for nn in nns:
                    if nn != n and not ((x, y) in pin_set and nb in pin_set):
                        pairs.add(tuple(sorted(((x, y), nb))))
    return pairs


def count_diag_pairs(occ, pin_set):
    pairs = set()
    for (x, y), n in occ.items():
        if n == "__NC__":
            continue
        is_pin = (x, y) in pin_set
        for dx, dy in DIAG:
            nb = (x + dx, y + dy)
            nn = occ.get(nb)
            if nn is None or nn == n or nn == "__NC__":
                continue
            if not (is_pin and nb in pin_set):
                pairs.add(tuple(sorted(((x, y), nb))))
    return len(pairs)


def route_pathfinder(pins, pidx, tree_edges, jumpers, gw, gh, max_iters=260):
    pin_owner = {pos: (n if n is not None else "__NC__") for pos, (_, _, n) in pins.items()}
    pin_set = set(pins.keys())
    hist = {}
    adj_hist = {}
    cell_nets = {}
    edge_paths = {k: [] for k in tree_edges}
    for a, b, n in tree_edges:
        cell_nets.setdefault(pidx[a], set()).add(n)
        cell_nets.setdefault(pidx[b], set()).add(n)
    for _jid, a, b, n, _note in jumpers:
        cell_nets.setdefault(pidx[a], set()).add(n)
        cell_nets.setdefault(pidx[b], set()).add(n)

    def clear_edge(key):
        n = key[2]
        ep_src, ep_dst = pidx[key[0]], pidx[key[1]]
        for c in edge_paths[key]:
            if c == ep_src or c == ep_dst:
                continue
            if not any(c in ep for k2, ep in edge_paths.items() if k2 != key and k2[2] == n):
                if c in cell_nets:
                    cell_nets[c].discard(n)
                    if not cell_nets[c]:
                        del cell_nets[c]
        edge_paths[key] = []

    best = None
    best_it = 0
    for it in range(max_iters):
        pf = 6.0 + it * 3.0
        af = 1.5 if best is None else min(50.0, 4.5 + (it - best_it) * 1.5)
        for key in tree_edges:
            a, b, n = key
            clear_edge(key)
            src, dst = pidx[a], pidx[b]
            pq = [(0.0, 0.0, src[0], src[1], -1)]
            bg = {(src[0], src[1], -1): 0.0}
            par = {}
            found = None
            while pq:
                _f, g, x, y, pd = heapq.heappop(pq)
                if (x, y) == dst:
                    found = (x, y, pd)
                    break
                if g > bg.get((x, y, pd), 1e18):
                    continue
                for di, (dx, dy) in enumerate(DIRS):
                    nx, ny = x + dx, y + dy
                    if not (0 <= nx < gw and 0 <= ny < gh):
                        continue
                    if (nx, ny) == dst:
                        cc = 0.0
                    else:
                        po = pin_owner.get((nx, ny))
                        if po is not None and po != n:
                            continue
                        cc = 1.0 + hist.get((nx, ny), 0.0)
                        cn = cell_nets.get((nx, ny))
                        if cn and any(nn != n for nn in cn):
                            cc += pf * 15.0
                        for d2x, d2y in DIRS:
                            nb = (nx + d2x, ny + d2y)
                            ncn = cell_nets.get(nb)
                            if ncn and any(nn != n for nn in ncn) and nb not in pin_set:
                                cc += af + adj_hist.get((nx, ny), 0.0)
                            if pin_owner.get(nb) == "__NC__":
                                cc += 4.5 if best is None else 12.0
                        if best is not None:
                            for d2x, d2y in DIAG:
                                nb = (nx + d2x, ny + d2y)
                                ncn = cell_nets.get(nb)
                                if ncn and any(nn != n for nn in ncn) and nb not in pin_set:
                                    cc += 0.45
                    tc = 0.0 if (pd == -1 or pd == di) else 0.22
                    ng = g + cc + tc
                    st = (nx, ny, di)
                    if ng < bg.get(st, 1e18):
                        bg[st] = ng
                        par[st] = (x, y, pd)
                        heapq.heappush(pq, (ng + abs(nx - dst[0]) + abs(ny - dst[1]), ng, nx, ny, di))
            if found is None:
                raise RuntimeError(f"边 {key} 无法找到路径！")
            path = []
            st = found
            while st is not None:
                path.append((st[0], st[1]))
                st = par.get(st)
            edge_paths[key] = path
            for c in path:
                cell_nets.setdefault(c, set()).add(n)

        overlaps = [c for c, ns in cell_nets.items() if len(ns) > 1]
        adj_pairs = find_adj_pairs(cell_nets, pin_set)
        for c in overlaps:
            hist[c] = hist.get(c, 0.0) + 8.0
        for p1, p2 in adj_pairs:
            inc = 0.85 if best is not None else 0.35
            adj_hist[p1] = adj_hist.get(p1, 0.0) + inc
            adj_hist[p2] = adj_hist.get(p2, 0.0) + inc

        if not overlaps:
            occ = {c: next(iter(ns)) for c, ns in cell_nets.items()}
            for pos, (_, _, n) in pins.items():
                if n is None:
                    occ[pos] = "__NC__"
            routed = {}
            for c, n in occ.items():
                if n != "__NC__":
                    routed.setdefault(n, set()).add(c)
            diag_cnt = count_diag_pairs(occ, pin_set)
            bends = 0
            for cells in routed.values():
                for x, y in cells:
                    has_h = ((x - 1, y) in cells) or ((x + 1, y) in cells)
                    has_v = ((x, y - 1) in cells) or ((x, y + 1) in cells)
                    if has_h and has_v:
                        bends += 1
            total_len = sum(len(v) for v in routed.values())
            cand = (len(adj_pairs), diag_cnt, bends, total_len, occ, routed, adj_pairs)
            if best is None or cand[:4] < best[:4]:
                best = cand
                best_it = it
                print(
                    f"  [iter {it:3d}] 0背面交叉! 紧邻防连锡={cand[0]:2d} 处, "
                    f"对角贴邻={cand[1]:2d} 处, 拐点={cand[2]:3d}, 焊点格={cand[3]}"
                )
            if cand[0] == 0:
                break

    if best is None:
        raise RuntimeError("PathFinder 未能在迭代上限内收敛至 0 重叠解！")
    return best


def verify_drc(components, pins, pidx, nets, routed, occ, jumpers):
    errors = []
    pin_set = set(pins.keys())
    jumper_adj = {}
    for _jid, a, b, n, _note in jumpers:
        pa, pb = pidx[a], pidx[b]
        jumper_adj.setdefault((n, pa), []).append(pb)
        jumper_adj.setdefault((n, pb), []).append(pa)

    for net_name, terminals in nets.items():
        cells = routed.get(net_name, set())
        if not terminals:
            continue
        vis = {terminals[0]}
        q = deque([terminals[0]])
        while q:
            x, y = q.popleft()
            for dx, dy in DIRS:
                nb = (x + dx, y + dy)
                if nb in cells and nb not in vis:
                    vis.add(nb)
                    q.append(nb)
            for nb in jumper_adj.get((net_name, (x, y)), ()):
                if nb not in vis:
                    vis.add(nb)
                    q.append(nb)
        for t in terminals:
            if t not in vis:
                errors.append(f"断路: {net_name} 终端 {t} 未连通!")

    seen = {}
    for net_name, cells in routed.items():
        for c in cells:
            if c in seen:
                errors.append(f"短路重叠: {net_name} 与 {seen[c]} 共享 {c}!")
            seen[c] = net_name
    for pos, (cname, lbl, net) in pins.items():
        if net is None and seen.get(pos) is not None:
            errors.append(f"误踩空焊盘: {cname}.{lbl}@{pos} 被 {seen[pos]} 占用!")
        elif net is not None and seen.get(pos) != net:
            errors.append(f"焊盘网络错误: {cname}.{lbl}@{pos} 应为 {net} 实为 {seen[pos]}!")

    if len(jumpers) >= 5:
        errors.append(f"飞线违规: {len(jumpers)} >= 5 条！")

    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a, b = components[i]["body"], components[j]["body"]
            if not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]):
                errors.append(f"实体碰撞: {components[i]['name']} vs {components[j]['name']}")

    adj_pairs = []
    for (x, y), n in occ.items():
        if n == "__NC__":
            continue
        for dx, dy in ((1, 0), (0, 1)):
            nb = (x + dx, y + dy)
            nn = occ.get(nb)
            if nn is None or nn == n or nn == "__NC__":
                continue
            if not ((x, y) in pin_set and nb in pin_set):
                is_pin_root = ((x, y) in pin_set) or (nb in pin_set)
                adj_pairs.append(((x, y), n, nb, nn, is_pin_root))
    return errors, adj_pairs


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


def draw_dashed_line(draw, p1, p2, color, width=5, dash=18, gap=12):
    x1, y1 = p1
    x2, y2 = p2
    dist = math.hypot(x2 - x1, y2 - y1)
    if dist < 1:
        return
    ux, uy = (x2 - x1) / dist, (y2 - y1) / dist
    pos = 0.0
    while pos < dist:
        end = min(dist, pos + dash)
        draw.line([(x1 + ux * pos, y1 + uy * pos), (x1 + ux * end, y1 + uy * end)], fill=color, width=width)
        pos += dash + gap


def render_board_png(components, pins, pidx, routed, jumpers, adj_pairs, gw, gh, mcu_dx,
                     diag_cnt, total_len, bends, mirror=False, out_path="car.png"):
    cell = 44
    margin_l = 84
    margin_r = 660
    margin_t = 148
    margin_b = 88

    img_w = margin_l + gw * cell + margin_r
    img_h = margin_t + gh * cell + margin_b
    img = Image.new("RGB", (img_w, img_h), (246, 248, 250))
    draw = ImageDraw.Draw(img)

    f_title = load_font(31, bold=True)
    f_sub   = load_font(18)
    f_axis  = load_font(14, bold=True)
    f_pin   = load_font(11, bold=True)
    f_tag   = load_font(12, bold=True)
    f_comp  = load_font(16, bold=True)
    f_leg_t = load_font(22, bold=True)
    f_leg   = load_font(17, bold=True)
    f_note  = load_font(16)

    def gx(x):
        col = (gw - 1 - x) if mirror else x
        return margin_l + col * cell + cell // 2

    def gy(y):
        return margin_t + y * cell + cell // 2

    if mirror:
        title = "【智能小车 · 竖板背面镜像图】单层连焊 · 0 交叉 · 4 飞线 (<5)"
        sub = (f"PY-9X15CM-2.54 竖放（{gw}列宽×{gh}行长 = {gw*0.254:.1f}×{gh*0.254:.1f}cm）"
               f" | 焊点格={total_len} · 黄圈={len(adj_pairs)}处 · MCU排距={mcu_dx}格")
    else:
        title = "【智能小车 · 竖板正面布局图】↑ 车头(US-100) · ↓ 车尾(USB-C)"
        sub = (f"元件面朝你、匹配4WD长条底盘（{gw}列宽×{gh}行长 = {gw*0.254:.1f}×{gh*0.254:.1f}cm）"
               f" | 虚线={len(jumpers)}根飞线(<5) · 全排母可拆 · MCU排距={mcu_dx}格")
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
            ring_col = (212, 218, 204) if mirror else (182, 196, 176)
            draw.ellipse([cx - 10, cy - 10, cx + 10, cy + 10], fill=ring_col, outline=(24, 86, 44), width=1)
            draw.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=(28, 52, 36))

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
            for offset_x in (-240, 240):
                ex = (px1 + px2) // 2 + offset_x
                draw.rounded_rectangle([ex - 110, py1 - pad - 12, ex + 110, py1 - pad + 14],
                                       radius=8, fill=(210, 220, 230), outline=(35, 50, 65), width=2)
                t = "探头↑"
                draw.text((ex - draw.textlength(t, font=f_pin) / 2, py1 - pad - 6), t, fill=(20, 30, 40), font=f_pin)
        elif nm == "OLED" and not mirror:
            draw.rounded_rectangle([px1 - 6, py1 + 26, px2 + 6, py2 + 6], radius=6,
                                   fill=(22, 34, 48), outline=(120, 195, 255), width=2)
        elif nm == "BUZZER" and not mirror:
            draw.rounded_rectangle([px1 + 22, py1 - 10, px2 + 8, py2 + 10],
                                   radius=8, fill=(32, 36, 44), outline=(150, 195, 240), width=2)
            t = "喇叭→"
            draw.text(((px1 + 22 + px2 + 8) / 2 - draw.textlength(t, font=f_pin) / 2, (py1 + py2) / 2 - 7),
                      t, fill=(220, 235, 250), font=f_pin)

    # 连焊走线
    for net_name, cells in routed.items():
        col = NET_COLORS[net_name]
        w = 13 if mirror else 5
        drawn = set()
        for (x, y) in cells:
            for dx, dy in ((1, 0), (0, 1)):
                nb = (x + dx, y + dy)
                if nb in cells and ((x, y), nb) not in drawn:
                    drawn.add(((x, y), nb))
                    p1, p2 = (gx(x), gy(y)), (gx(nb[0]), gy(nb[1]))
                    if mirror:
                        draw.line([p1, p2], fill=(238, 242, 246), width=w + 5)
                    draw.line([p1, p2], fill=col, width=w)
        rc = (w // 2) + 2 if mirror else 4
        for (x, y) in cells:
            cx, cy = gx(x), gy(y)
            if mirror:
                draw.ellipse([cx - rc - 2, cy - rc - 2, cx + rc + 2, cy + rc + 2], fill=(238, 242, 246))
            draw.ellipse([cx - rc, cy - rc, cx + rc, cy + rc], fill=col)

    # 正面图飞线
    if not mirror:
        for jid, a, b, n, _note in jumpers:
            p1, p2 = (gx(pidx[a][0]), gy(pidx[a][1])), (gx(pidx[b][0]), gy(pidx[b][1]))
            col = NET_COLORS[n]
            draw_dashed_line(draw, p1, p2, (255, 255, 255), width=10, dash=18, gap=14)
            draw_dashed_line(draw, p1, p2, col, width=6, dash=18, gap=14)
            frac = {"J1": 0.28, "J2": 0.50, "J3": 0.45, "J4": 0.50}.get(jid, 0.5)
            mx_j, my_j = p1[0] + (p2[0] - p1[0]) * frac, p1[1] + (p2[1] - p1[1]) * frac
            lbl_j = f"{jid}:{n}"
            tw = draw.textlength(lbl_j, font=f_tag)
            draw.rounded_rectangle([mx_j - tw / 2 - 5, my_j - 11, mx_j + tw / 2 + 5, my_j + 11],
                                   radius=5, fill=(255, 255, 255), outline=col, width=3)
            draw.text((mx_j - tw / 2, my_j - 7), lbl_j, fill=col, font=f_tag)

    # 焊盘与丝印
    for (x, y), (_cname, lbl, net) in pins.items():
        cx, cy = gx(x), gy(y)
        if net:
            col = NET_COLORS[net]
            draw.rectangle([cx - 15, cy - 15, cx + 15, cy + 15], fill=(255, 255, 255), outline=col, width=3)
        else:
            draw.rectangle([cx - 12, cy - 12, cx + 12, cy + 12], fill=(176, 192, 182), outline=(80, 96, 86), width=2)
        tw = draw.textlength(lbl, font=f_pin)
        draw.text((cx - tw / 2, cy - 7), lbl, fill=(10, 12, 18) if net else (48, 58, 50), font=f_pin)

    # 背面图高亮防连锡黄点 & J1..J4 落点角标
    if mirror:
        for (x1, y1), _n1, (x2, y2), _n2, _is_root in adj_pairs:
            p1, p2 = (gx(x1), gy(y1)), (gx(x2), gy(y2))
            mx_p, my_p = (p1[0] + p2[0]) // 2, (p1[1] + p2[1]) // 2
            draw.ellipse([mx_p - 7, my_p - 7, mx_p + 7, my_p + 7], fill=(255, 228, 0), outline=(180, 25, 0), width=2)
        for jid, a, b, n, _note in jumpers:
            col = NET_COLORS[n]
            for sk in (a, b):
                px, py = gx(pidx[sk][0]), gy(pidx[sk][1])
                tw = draw.textlength(jid, font=f_pin)
                bx_t, by_t = px + 11, py - 24
                draw.rounded_rectangle([bx_t - 3, by_t - 2, bx_t + tw + 3, by_t + 14],
                                       radius=3, fill=(255, 255, 255), outline=col, width=2)
                draw.text((bx_t, by_t), jid, fill=col, font=f_pin)

    # OLED 正立文字提示（画在透视线之后）
    for comp in components:
        if comp["name"] == "OLED" and not mirror:
            x1, y1, x2, y2 = comp["body"]
            px1, px2 = sorted([gx(x1), gx(x2)])
            py1, py2 = gy(y1), gy(y2)
            t1, t2 = "OLED 128×64", "车速/倾角/距离"
            mx_c, my_c = (px1 + px2) // 2, (py1 + 26 + py2 + 6) // 2
            w_box = max(draw.textlength(t1, font=f_comp), draw.textlength(t2, font=f_comp)) / 2 + 12
            draw.rounded_rectangle([mx_c - w_box, my_c - 28, mx_c + w_box, my_c + 28],
                                   radius=6, fill=(18, 28, 42), outline=(100, 180, 240), width=1)
            draw.text((mx_c - draw.textlength(t1, font=f_comp) / 2, my_c - 22), t1, fill=(130, 225, 255), font=f_comp)
            draw.text((mx_c - draw.textlength(t2, font=f_comp) / 2, my_c + 4), t2, fill=(235, 245, 255), font=f_comp)

    # 元件标题
    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        pad = 19
        lx = (px1 + px2) // 2
        nm = comp["name"]
        if nm == "MCU":
            ly = (py1 + py2) // 2 - 14
        elif nm == "BT_CAR":
            ly = (py1 + py2) // 2 - 12
        elif nm in ("BUZZER", "L298N_HDR"):
            ly = py1 - pad - 28
        else:
            ly = py2 + pad + 5
        tw = draw.textlength(comp["title"], font=f_comp)
        lx = max(bx1 + tw / 2 + 10, min(bx2 - tw / 2 - 10, lx))
        draw.rounded_rectangle([lx - tw / 2 - 6, ly - 3, lx + tw / 2 + 6, ly + 22], radius=4, fill=(16, 52, 30))
        draw.text((lx - tw / 2, ly), comp["title"], fill=(255, 255, 200), font=f_comp)

    # 右侧图例栏（竖板高度充裕 2612px，字号清晰大气！）
    lx = bx2 + 54
    ly = margin_t
    draw.text((lx, ly), f"网络配色表（共 {len(NET_DESC)} 条）", fill=(20, 30, 45), font=f_leg_t)
    ly += 38
    for net_name, desc in NET_DESC.items():
        col = NET_COLORS[net_name]
        draw.rounded_rectangle([lx, ly + 3, lx + 28, ly + 22], radius=4, fill=col, outline=(30, 30, 30), width=1)
        draw.text((lx + 38, ly), f"{net_name:<5s} {desc}", fill=(25, 35, 45), font=f_leg)
        ly += 34

    ly += 24
    draw.line([(lx, ly), (img_w - 30, ly)], fill=(195, 205, 215), width=2)
    ly += 18
    draw.text((lx, ly), f"绝缘飞线清单（共 {len(jumpers)} 条，限 < 5 条）", fill=(20, 62, 130), font=f_leg_t)
    ly += 38
    for jid, a, b, n, _note in jumpers:
        pa, pb = pidx[a], pidx[b]
        mm = math.hypot(pa[0] - pb[0], pa[1] - pb[1]) * 2.54
        draw.line([(lx, ly + 11), (lx + 28, ly + 11)], fill=NET_COLORS[n], width=4)
        draw.text((lx + 36, ly), f"{jid} ({n}): ({pa[0]+1:02d},{pa[1]+1:02d})→({pb[0]+1:02d},{pb[1]+1:02d}) ≈{mm:.0f}mm",
                  fill=(30, 40, 52), font=f_note)
        ly += 30

    ly += 24
    draw.line([(lx, ly), (img_w - 30, ly)], fill=(195, 205, 215), width=2)
    ly += 18
    draw.text((lx, ly), f"DRC 审计结果（焊点格 = {total_len}）", fill=(18, 115, 58), font=f_leg_t)
    ly += 38
    for line in [
        f"✓ {len(NET_DESC)}/{len(NET_DESC)} 网络 100% 连通",
        f"✓ 0 背面交叉 · {len(jumpers)} 根飞线(<5) · 0 暗线桥",
        "✓ 0 误踩空焊盘 · 0 模块实体碰撞",
        f"⚠ 紧邻防连锡点：{len(adj_pairs)} 处（背面黄圈标注）",
        f"  对角贴邻：{diag_cnt} 处 | 拐点：{bends}",
    ]:
        col_t = (175, 95, 0) if line.startswith("⚠") else (20, 95, 50)
        draw.text((lx, ly), line, fill=col_t, font=f_note)
        ly += 30

    ly += 24
    draw.line([(lx, ly), (img_w - 30, ly)], fill=(195, 205, 215), width=2)
    ly += 18
    draw.text((lx, ly), "焊前与通电必查清单（防烧板！）", fill=(180, 32, 32), font=f_leg_t)
    ly += 38
    for line in [
        "1. 严禁焊死任何模块！全用排母/直针可拆",
        f"2. PY_YSU_F411 180°倒装（USB-C朝车尾↓）",
        f"   套板核对排距 = {mcu_dx} 格({mcu_dx*2.54:.2f}mm)",
        "3. 通电前清干净 L298N +5V 柱散落铜丝！",
        "4. L298N 5V 仅进 PWR_IN(MCU.5V)，严禁碰 3V3!",
        "5. 插 USB-C 调试先拔 PWR_IN 的 5V 线防倒灌",
        "6. 用 B5/A8 PWM 调速须拔 L298N ENA/ENB 帽",
        "7. 4WD 四驱：左两轮并 OUT1/2，右两轮并 OUT3/4",
        "8. 蓝牙/US-100/OLED/MPU/蜂鸣器均仅接 3V3",
        "9. RGB 旋180°灯头朝左（上→下 GND/B/G/R）",
        "10. 蜂鸣器直插竖立（上VCC/中BEEP/下GND）",
        "11. 纳米胶/双面胶固定车板、L298N、电池盒",
        "12. 空板先测：5V-3V3-GND 不短路、黄圈不连锡",
        "    且 19 条网络各自全导通后再插模块！",
    ]:
        draw.text((lx, ly), line, fill=(45, 55, 70), font=f_note)
        ly += 29

    img.save(out_path)
    print(f"[PNG] 已输出图纸: {out_path} ({img_w}x{img_h})")


def write_coords_md(components, pidx, nets, jumpers, adj_pairs, gw, gh, mcu_dx, diag_cnt, total_len, bends, out_path):
    lines = [
        "# 智能小车车载洞洞板（竖板 33×54）— 单层连焊少飞线坐标表",
        "",
        f"- **板材**：`PY-9X15CM-2.54` 竖放（**`{gw} 列宽 × {gh} 行长`** = `{gw*0.254:.2f} × {gh*0.254:.2f} cm`，严丝合缝匹配 4WD 长条底盘！）",
        "- **核心指标**：**`0` 背面交叉 · `4` 根绝缘飞线（满足 `< 5` 条要求）· `0` 暗线桥 · `0` 实体碰撞**",
        f"- **连焊难度参考**：共 **`{total_len}` 格焊点**、拐点 `{bends}`、紧邻防连锡点 **`{len(adj_pairs)}` 处**（背面黄圈标注）、对角贴邻 `{diag_cnt}` 处",
        f"- **主控排距**：`MCU_DX = {mcu_dx}` 格（`{mcu_dx*2.54:.2f} mm`，`180°` 倒装，`USB-C ↓` 朝车尾底边）",
        "",
        "## 一、9 个模块 / 排针接口总表",
        "",
        "| 模块 | 规格 | 正面列范围 | 正面行范围 | 安装朝向与实物防呆提示 |",
        "| :--- | :--- | :---: | :---: | :--- |",
    ]
    for c in components:
        xs = [p[0] + 1 for p in c["pins"]]
        ys = [p[1] + 1 for p in c["pins"]]
        lines.append(f"| `{c['name']}` | {c['title']} | {min(xs):02d}..{max(xs):02d} | {min(ys):02d}..{max(ys):02d} | {c['orient']} |")

    sk_to_label = {(x, y): f"{c['name']}.{lbl}" for c in components for x, y, lbl, _n, _s in c["pins"]}
    lines += [
        "",
        f"## 二、绝缘飞线清单（共 `{len(jumpers)}` 条，严格 `< 5` 条）",
        "",
        "| 编号 | 网络 | 起点 | 起点 (列, 行) | 终点 | 终点 (列, 行) | 直线距离 | 建议走线面 |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |",
    ]
    for jid, a, b, n, note in jumpers:
        pa, pb = pidx[a], pidx[b]
        mm = math.hypot(pa[0] - pb[0], pa[1] - pb[1]) * 2.54
        lines.append(
            f"| **`{jid}`** | `{n}` | `{sk_to_label[pa]}` | `({pa[0]+1:02d}, {pa[1]+1:02d})` "
            f"| `{sk_to_label[pb]}` | `({pb[0]+1:02d}, {pb[1]+1:02d})` | `≈{mm:.1f} mm` | {note} |"
        )

    lines += ["", "## 三、外设排母 / 排针逐脚坐标表", ""]
    for c in components:
        if c["name"] == "MCU":
            continue
        lines.append(f"### `{c['name']}` — {c['title']}")
        lines.append("| 正面孔位 (列, 行) | 丝印 | 网络 | 说明 |")
        lines.append("| :---: | :---: | :---: | :--- |")
        for x, y, lbl, net, _sk in c["pins"]:
            desc = NET_DESC[net] if net else "空置（机械支撑，不连焊）"
            lines.append(f"| `({x+1:02d}, {y+1:02d})` | `{lbl}` | `{net or 'NC'}` | {desc} |")
        lines.append("")

    lines += [
        "## 四、万用表通断全测表（焊完空板 + 4 根飞线，不插任何模块！）",
        "",
        "| 网络 | 应导通端点数 | 端点坐标 (列, 行) |",
        "| :--- | :---: | :--- |",
    ]
    for net_name in NET_DESC:
        pts = ", ".join(f"({x+1:02d},{y+1:02d})" for x, y in nets[net_name])
        lines.append(f"| `{net_name}` | {len(nets[net_name])} | {pts} |")

    lines += [
        "",
        f"## 五、紧邻防连锡重点复查表（共 `{len(adj_pairs)}` 处，对应背面镜像图黄圈）",
        "",
        "| # | 孔位 A (列, 行) | 网络 A | 孔位 B (列, 行) | 网络 B | 类型 |",
        "| :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for idx, (p1, n1, p2, n2, is_root) in enumerate(sorted(adj_pairs), 1):
        typ = "封装脚根" if is_root else "相邻走线"
        lines.append(f"| {idx} | `({p1[0]+1:02d}, {p1[1]+1:02d})` | `{n1}` | `({p2[0]+1:02d}, {p2[1]+1:02d})` | `{n2}` | {typ} |")

    lines += [
        "",
        "## 六、L298N 与车载安全清单",
        "",
        "1. **清理 `+5V` 柱散落铜丝**（实物照已见明显细铜丝横跨 `+5V`/`GND` 柱）。",
        "2. **`5V` 严格隔离**：`L298N` 的 `+5V/GND` 只进右缘 `PWR_IN`（上 `GND` / 下 `5V`）给 `MCU.5V`；蓝牙、`US-100`、`OLED`、`MPU-6500`、蜂鸣器全走 `3V3`；插 USB-C 调试时先拔 `5V` 线防倒灌。",
        "3. **拔除 `ENA/ENB` 跳帽**：本方案用 `ENA=B5(TIM3)`、`ENB=A8(TIM1)` 做 PWM 调速，方向脚 `IN1..4=B15/B14/B13/B12`（与车载固件严格对齐）。",
        "4. **四驱电机并联**：左两轮并接 `OUT1/OUT2`，右两轮并接 `OUT3/OUT4`；通电测前进若某侧反转，对调该侧两根线。",
        "5. **纳米胶固定**：用纳米胶/双面胶固定车板、电池盒与 `L298N`。",
        "",
    ]

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[MD ] 已输出坐标表: {out_path}")


def main():
    ap = argparse.ArgumentParser(description="智能小车竖板 33x54 单层连焊少飞线求解器")
    ap.add_argument("--mcu-dx", type=int, default=11)
    ap.add_argument("--grid-w", type=int, default=33)
    ap.add_argument("--grid-h", type=int, default=54)
    ap.add_argument("--max-iters", type=int, default=260)
    ap.add_argument("--out-prefix", default="car_perfboard")
    args = ap.parse_args()

    print(f"[1/4] 构建竖版车载板拓扑 (MCU_DX={args.mcu_dx}, {args.grid_w}x{args.grid_h})...")
    components, pins, pidx, nets, tree_edges, jumpers, gw, gh = build_design(args.mcu_dx, args.grid_w, args.grid_h)
    print(f"      模块数: {len(components)}, 总焊盘: {len(pins)}, 网络数: {len(nets)}, 背面边: {len(tree_edges)}, 飞线: {len(jumpers)}")

    print("[2/4] 启动 PathFinder 零背面交叉布线 + 降邻接打磨...")
    adj_cnt, diag_cnt, bends, total_len, occ, routed, _ = route_pathfinder(
        pins, pidx, tree_edges, jumpers, gw, gh, max_iters=args.max_iters
    )

    print("[3/4] 运行独立严格 DRC 审计...")
    errors, adj_pairs = verify_drc(components, pins, pidx, nets, routed, occ, jumpers)
    if errors:
        for e in errors[:20]:
            print("  [DRC FAIL]", e)
        raise RuntimeError(f"DRC 未通过，共 {len(errors)} 项错误！")
    n_root = sum(1 for item in adj_pairs if item[4])
    print(
        f"  [DRC PASS] {len(nets)}/{len(nets)} 网络 100% 连通！0 背面交叉！{len(jumpers)} 根飞线(<5)！0 暗线桥！0 实体碰撞！"
        f"\n             紧邻防连锡点={len(adj_pairs)} 处（脚根 {n_root} + 走线 {len(adj_pairs)-n_root}），"
        f"对角贴邻={diag_cnt}，拐点={bends}，焊点格={total_len}"
    )

    print("[4/4] 渲染竖板正面图、背面镜像连焊图与坐标表...")
    render_board_png(components, pins, pidx, routed, jumpers, adj_pairs, gw, gh, args.mcu_dx,
                     diag_cnt, total_len, bends, mirror=False,
                     out_path=os.path.join(OUT_DIR, f"{args.out_prefix}_top.png"))
    render_board_png(components, pins, pidx, routed, jumpers, adj_pairs, gw, gh, args.mcu_dx,
                     diag_cnt, total_len, bends, mirror=True,
                     out_path=os.path.join(OUT_DIR, f"{args.out_prefix}_bottom.png"))
    write_coords_md(components, pidx, nets, jumpers, adj_pairs, gw, gh, args.mcu_dx,
                    diag_cnt, total_len, bends,
                    os.path.join(OUT_DIR, f"{args.out_prefix}_coords.md"))


if __name__ == "__main__":
    main()
