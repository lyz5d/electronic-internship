"""
单层洞洞板（PY-9X15CM-2.54）Switch-Lite 双手手柄布局自动布线求解器 & 严格 DRC 审计器
======================================================================================
目标：2026 工训智能小车 — 双摇杆 + 陀螺仪无线遥控手柄（PY_YSU_F411）
固件兼容：100% 原样兼容已实测通过的 firmware/12_remote_controller/main.py
          （共享 I2C: OLED + MPU-6500 共用 B6=SCL / B7=SDA，左右摇杆均 0° 正装，零改动固件！）

人体工学与核心拓扑：
  - **真·双手手柄布局（类 Switch Lite）**：左摇杆 J1 在板最左、右摇杆 J2 在板最右，均 0° 正装对称居中
  - **主控 PY_YSU_F411 旋转 180°**（USB-C 朝下位于双手掌之间；板载 RST/PA0 按键刚好在 OLED 正下方）
  - **OLED 0.96 寸屏顶部居中正立横放**（文字水平阅读舒适，不歪脖子）
  - **蓝牙 YSU_CTRL 正面朝上、天线朝上伸出顶边**（排母在下，左→右 STA/KEY/RXD/TXD/GND/3.3V，双手握持不遮天线）
  - **MPU-6500 顶部右侧平放**（10P 弯排母，保持 X/Y 轴平行手柄板面）
  - **无源蜂鸣器配直 3P 排母竖立**（GND 在上 / BEEP 在中 / VCC 在下，喇叭朝左空隙）
  - **严格 0 背面交叉 · 0 暗线桥 · 4 根绝缘飞线（满足“飞线小于 5 条”要求）**
  - 自动执行 Phase 1（PathFinder 消除全部背面交叉/重叠）+ Phase 2（降邻接打磨：压低异网正交贴邻）

输出文件（扁平直放至 hardware/）：
  - hardware/remote_perfboard_top.png      （正面元件面布局图，含摇杆摇臂示意与 J1~J4 飞线标注）
  - hardware/remote_perfboard_bottom.png   （背面焊接面水平镜像图，含 J1~J4 落点与黄圈防连锡提示）
  - hardware/remote_perfboard_coords.md    （精确孔位坐标表 + 飞线清单 + 通断全测表 + 焊前防呆清单）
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
    "3V3":     (220, 42, 42),    # 鲜红
    "GND":     (32, 34, 42),     # 深炭黑
    "SCL":     (238, 145, 0),    # 橙黄
    "SDA":     (170, 92, 22),    # 琥珀棕
    "BT_RX":   (0, 130, 225),    # 亮蓝 (A2/TX -> BT_RXD)
    "BT_TX":   (0, 185, 185),    # 青色 (A3/RX -> BT_TXD)
    "J1_SW":   (135, 62, 205),   # 紫罗兰 (B10)
    "J1_Y":    (32, 165, 72),    # 翠绿 (B1 油门)
    "J1_X":    (108, 195, 32),   # 草绿 (B0 档位)
    "J2_X":    (215, 42, 155),   # 玫红 (A6 转向)
    "J2_Y":    (240, 98, 130),   # 粉红 (A1 跟随/急停)
    "J2_SW":   (92, 82, 225),    # 靛蓝 (B12 切模式)
    "BEEP":    (175, 142, 0),    # 橄榄金 (B9)
}

NET_DESC = {
    "3V3":   "统一 3.3V 总线（严禁接 5V！）",
    "GND":   "统一 GND 公共地线",
    "SCL":   "B6 -> OLED + MPU-6500 SCL",
    "SDA":   "B7 -> OLED + MPU-6500 SDA",
    "BT_TX": "A3(UART2_RX) -> 蓝牙 TXD",
    "BT_RX": "A2(UART2_TX) -> 蓝牙 RXD",
    "J1_SW": "B10 -> 左摇杆 SW1（定速锁）",
    "J1_Y":  "B1  -> 左摇杆 VRy（油门）",
    "J1_X":  "B0  -> 左摇杆 VRx（档位）",
    "J2_X":  "A6  -> 右摇杆 VRx（转向）",
    "J2_Y":  "A1  -> 右摇杆 VRy（跟随/急停）",
    "J2_SW": "B12 -> 右摇杆 SW2（切模式）",
    "BEEP":  "B9  -> 无源蜂鸣器 BEEP",
}

# PY_YSU_F411 旋转 180°（USB-C 朝下）：原右排针到左（逆序），原左排针到右（逆序）
MCU_LEFT_NAMES = [
    "C13", "C14", "C15", "A0", "A1", "A2", "A3", "A4", "A5", "A6",
    "A7", "B0", "B1", "B2", "B10", "G", "G", "G", "3V3", "3V3",
]
MCU_RIGHT_NAMES = [
    "B9", "B8", "B7", "B6", "B5", "B4", "B3", "A15", "A12", "A11",
    "A10", "A9", "A8", "B15", "B14", "B13", "B12", "G", "5V", "5V",
]


def build_design(mcu_dx=11, grid_w=54, grid_h=33):
    """
    坐标系：正面元件面俯视（0-based x: 0..grid_w-1 左->右, y: 0..grid_h-1 上->下）。
    默认 54×33 完整对应实发 PY-9X15CM-2.54 绿油双面洞洞板。
    """
    assert grid_w >= 54 and grid_h >= 33, "Switch-Lite 双手手柄布局至少需要 54×33 孔！"
    mx = 21
    my = 13  # MCU 占行 13..32（1-based: 14..33），给顶部 OLED 留足完整高度且无碰撞
    mr = mx + mcu_dx
    assert mr <= 35, f"mcu_dx={mcu_dx} 过大，右侧排母会挤压蜂鸣器空间！"

    components = []
    pins = {}
    pidx = {}

    def add_comp(name, title, orient_note, body_rect, pin_list, extra=None):
        info = {
            "name": name,
            "title": title,
            "orient": orient_note,
            "body": body_rect,
            "pins": pin_list,
        }
        if extra:
            info.update(extra)
        components.append(info)
        for x, y, lbl, net, sym_key in pin_list:
            assert 0 <= x < grid_w and 0 <= y < grid_h, f"Pin OOB: {name} {lbl} ({x},{y})"
            assert (x, y) not in pins, f"Pin overlap: ({x},{y})"
            pins[(x, y)] = (name, lbl, net)
            if sym_key:
                pidx[sym_key] = (x, y)

    # 1. PY_YSU_F411 主控板（旋转 180°，USB-C 朝下位于底边正中）
    lmap = {
        "A1": ("J2_Y", "L_5"), "A2": ("BT_RX", "L_R"), "A3": ("BT_TX", "L_T"),
        "A6": ("J2_X", "L_4"), "B0": ("J1_X", "L_3"), "B1": ("J1_Y", "L_2"),
        "B10": ("J1_SW", "L_1"),
    }
    rmap = {
        "B9": ("BEEP", "R_B"), "B7": ("SDA", "R_D"),
        "B6": ("SCL", "R_C"), "B12": ("J2_SW", "R_6"),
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
            net, sk = ("GND", "R_G")
        else:
            net, sk = rmap.get(nm, (None, None))
        mcu_pins.append((mr, my + i, nm, net, sk))
    add_comp(
        "MCU",
        f"PY_YSU_F411 (180°倒装, 排距{mcu_dx}格)",
        "旋转180°、USB-C朝下（底边正中出线）；RST/PA0按键位于OLED正下方；焊前先套板实测排距",
        (mx, my, mr, my + 19),
        mcu_pins,
    )

    # 2. 左摇杆 HW-504 #1（0°正装最左侧；排针在底行 26，PCB 占列 02..12、行 12..23）
    #    左右各留 1 孔边距（col 01 给左缘 3V3 总线），左右摇杆完全对称！
    j1x, j1y = 4, 25
    add_comp(
        "J1_LEFT",
        "左摇杆 J1 (5P排母)",
        "0°正装（排母在下，左→右 GND/+5V/VRx/VRy/SW）；+5V 务必接 3V3，严禁接 5V！建议配弯排母平放或短杜邦线+铜柱",
        (j1x - 3, j1y - 14, j1x + 7, j1y - 3),
        [
            (j1x + 0, j1y, "GND", "GND",   "J1_G"),
            (j1x + 1, j1y, "3V3", "3V3",   "J1_V"),
            (j1x + 2, j1y, "VRx", "J1_X",  "J1_3"),
            (j1x + 3, j1y, "VRy", "J1_Y",  "J1_2"),
            (j1x + 4, j1y, "SW1", "J1_SW", "J1_1"),
        ],
        extra={"thumb_center": (j1x + 2, j1y - 9)},
    )

    # 3. 右摇杆 HW-504 #2（0°正装最右侧；排针在底行 26，PCB 占列 43..53、行 12..23）
    j2x, j2y = 45, 25
    add_comp(
        "J2_RIGHT",
        "右摇杆 J2 (5P排母)",
        "0°正装（排母在下，左→右 GND/+5V/VRx/VRy/SW）；+5V 务必接 3V3！与 J1 对称位于右手拇指处",
        (j2x - 3, j2y - 14, j2x + 7, j2y - 3),
        [
            (j2x + 0, j2y, "GND", "GND",   "J2_G"),
            (j2x + 1, j2y, "3V3", "3V3",   "J2_V"),
            (j2x + 2, j2y, "VRx", "J2_X",  "J2_4"),
            (j2x + 3, j2y, "VRy", "J2_Y",  "J2_5"),
            (j2x + 4, j2y, "SW2", "J2_SW", "J2_6"),
        ],
        extra={"thumb_center": (j2x + 2, j2y - 9)},
    )

    # 4. 蓝牙主模块 YSU_CTRL（正面朝上、天线朝上伸出顶边，双手握持不遮挡！）
    btx, bty = 12, 6
    add_comp(
        "BT_CTRL",
        "蓝牙 YSU_CTRL (6P排母)",
        "正面朝上、天线朝上（排母在下，左→右 STA/KEY/RXD/TXD/GND/3.3V）；焊前务必核对丝印！",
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

    # 5. OLED 0.96 寸屏（顶部居中正立横放！4P 排母在顶：GND VCC SCL SDA）
    ox, oy = 25, 2
    add_comp(
        "OLED",
        "OLED 0.96 (4P排母)",
        "顶部居中正立横放（排母在上，左→右 GND/VCC/SCL/SDA）；焊前核对背面丝印！",
        (ox - 3, oy, ox + 6, oy + 9),
        [
            (ox + 0, oy, "GND", "GND", "OL_G"),
            (ox + 1, oy, "VCC", "3V3", "OL_V"),
            (ox + 2, oy, "SCL", "SCL", "OL_C"),
            (ox + 3, oy, "SDA", "SDA", "OL_D"),
        ],
    )

    # 6. MPU-6500 陀螺仪（顶部右侧平放，10P 弯排母，排针在左）
    mpx, mpy = 36, 2
    mpu_lbls = ["VCC", "GND", "SCL", "SDA", "EDA", "ECL", "AD0", "INT", "NCS", "FSY"]
    mpu_nets = ["3V3", "GND", "SCL", "SDA", None, None, None, None, None, None]
    mpu_sks  = ["MP_V", "MP_G", "MP_C", "MP_D", None, None, None, None, None, None]
    add_comp(
        "MPU6500",
        "MPU-6500 (10P排母)",
        "排针在左；建议用弯排母（或小心掰直针）平放，保证 X/Y 轴平行手柄板面",
        (mpx, mpy, mpx + 5, mpy + 9),
        [(mpx, mpy + i, mpu_lbls[i], mpu_nets[i], mpu_sks[i]) for i in range(10)],
    )

    # 7. 无源蜂鸣器（直 3P 排母竖立！GND 在上 / BEEP 在中 / VCC 在下，喇叭朝左空隙，距主板 6 格充裕）
    bzx, bzy = 39, 17
    add_comp(
        "BUZZER",
        "蜂鸣器 (3P直排母竖插)",
        "直插竖立省面积！上GND / 中BEEP / 下VCC（插反将反接电源，插前对照模块丝印！喇叭朝左空隙）",
        (bzx - 4, bzy, bzx, bzy + 2),
        [
            (bzx, bzy + 0, "GND",  "GND",  "BZ_G"),
            (bzx, bzy + 1, "BEEP", "BEEP", "BZ_B"),
            (bzx, bzy + 2, "VCC",  "3V3",  "BZ_V"),
        ],
    )

    # 物理实体碰撞检查（含 HW-504 全尺寸 PCB + OLED 10×10 + MPU 6×10 + 竖立蜂鸣器喇叭厚度）
    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a = components[i]["body"]
            b = components[j]["body"]
            overlap = not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])
            assert not overlap, f"Body collision: {components[i]['name']} {a} vs {components[j]['name']} {b}"

    # 整理网络表
    nets = {}
    for pos, (_cname, _lbl, net) in pins.items():
        if net:
            nets.setdefault(net, []).append(pos)

    # 4 根绝缘飞线（满足老师“飞线小于 5 条”要求）
    jumpers = [
        ("J1", "L_4", "J2_4", "J2_X", "绝缘细线（建议贴背面或走排母间隙）"),
        ("J2", "L_5", "J2_5", "J2_Y", "绝缘细线（建议贴背面或走排母间隙）"),
        ("J3", "L_V", "J1_V", "3V3",  "绝缘细线（正面/背面均可）"),
        ("J4", "OL_G", "MP_G", "GND", "短绝缘细线（正面直连）"),
    ]

    # 背面单层拖锡平面生成树边集（不含 4 根飞线；0 交叉、0 依赖主板暗线桥）
    tree_edges = [
        ("L_1", "J1_1", "J1_SW"), ("L_2", "J1_2", "J1_Y"), ("L_3", "J1_3", "J1_X"),
        ("L_T", "BT_T", "BT_TX"), ("L_R", "BT_R", "BT_RX"),
        ("R_B", "BZ_B", "BEEP"),
        ("R_C", "OL_C", "SCL"), ("OL_C", "MP_C", "SCL"),
        ("R_D", "OL_D", "SDA"), ("OL_D", "MP_D", "SDA"),
        ("R_6", "J2_6", "J2_SW"),
        ("J1_G", "L_G", "GND"), ("L_G", "R_G", "GND"),
        ("J1_G", "BT_G", "GND"), ("BT_G", "OL_G", "GND"),
        ("L_V", "BT_V", "3V3"), ("BT_V", "OL_V", "3V3"),
        ("OL_V", "MP_V", "3V3"), ("MP_V", "BZ_V", "3V3"), ("BZ_V", "J2_V", "3V3"),
        ("MP_G", "BZ_G", "GND"), ("BZ_G", "J2_G", "GND"),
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


def route_pathfinder(pins, pidx, tree_edges, jumpers, gw, gh, max_iters=220):
    pin_owner = {pos: (n if n is not None else "__NC__") for pos, (_, _, n) in pins.items()}
    pin_set = set(pins.keys())
    hist = {}
    adj_hist = {}
    cell_nets = {}
    edge_paths = {k: [] for k in tree_edges}
    for a, b, n in tree_edges:
        cell_nets.setdefault(pidx[a], set()).add(n)
        cell_nets.setdefault(pidx[b], set()).add(n)
    # 飞线落点焊盘必须保留给对应网络（防其他走线误占用）
    for _jid, a, b, n, _note in jumpers:
        cell_nets.setdefault(pidx[a], set()).add(n)
        cell_nets.setdefault(pidx[b], set()).add(n)

    def clear_edge(key):
        n = key[2]
        ep_src = pidx[key[0]]
        ep_dst = pidx[key[1]]
        for c in edge_paths[key]:
            if c == ep_src or c == ep_dst:
                continue
            if not any(c in ep for k2, ep in edge_paths.items() if k2 != key and k2[2] == n):
                if c in cell_nets:
                    cell_nets[c].discard(n)
                    if not cell_nets[c]:
                        del cell_nets[c]
        edge_paths[key] = []

    best = None  # (adj_cnt, diag_cnt, bends, total_len, occ, routed, adj_pairs)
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
                raise RuntimeError(f"边 {key} 无法找到路径（请增大板幅或检查封装）")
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


# ======================== 独立严格 DRC 审计器 ========================
def verify_drc(components, pins, pidx, nets, routed, occ, jumpers):
    errors = []
    pin_set = set(pins.keys())

    # 1. 所有网络 100% 连通（背面 4-连通拖锡 + 显式 J1~J4 绝缘飞线，0 依赖主板暗线桥）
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

    # 2. 无跨网重叠 & 未踩空焊盘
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
            errors.append(f"焊盘网络错误: {cname}.{lbl}@{pos} 应为 {net} 实为 {seen.get(pos)}!")

    # 3. 飞线数严格小于 5 条
    if len(jumpers) >= 5:
        errors.append(f"飞线数量违规: {len(jumpers)} >= 5 条！")

    # 4. 物理实体无重叠
    for i in range(len(components)):
        for j in range(i + 1, len(components)):
            a, b = components[i]["body"], components[j]["body"]
            if not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]):
                errors.append(f"实体碰撞: {components[i]['name']} vs {components[j]['name']}")

    # 5. 分类统计异网正交紧邻（非致命，焊完需重点复测）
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


# ======================== 高清图纸渲染 (正面 & 背面镜像) ========================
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
    dx, dy = x2 - x1, y2 - y1
    dist = math.hypot(dx, dy)
    if dist < 1:
        return
    ux, uy = dx / dist, dy / dist
    pos = 0.0
    while pos < dist:
        end = min(dist, pos + dash)
        draw.line([(x1 + ux * pos, y1 + uy * pos), (x1 + ux * end, y1 + uy * end)], fill=color, width=width)
        pos += dash + gap


def render_board_png(components, pins, pidx, routed, jumpers, adj_pairs, gw, gh, mcu_dx,
                     diag_cnt, total_len, bends, mirror=False, out_path="board.png"):
    cell = 44
    margin_l = 84
    margin_r = 560
    margin_t = 148
    margin_b = 88

    img_w = margin_l + gw * cell + margin_r
    img_h = margin_t + gh * cell + margin_b
    img = Image.new("RGB", (img_w, img_h), (246, 248, 250))
    draw = ImageDraw.Draw(img)

    f_title = load_font(33, bold=True)
    f_sub   = load_font(19)
    f_axis  = load_font(14, bold=True)
    f_pin   = load_font(11, bold=True)
    f_tag   = load_font(13, bold=True)
    f_comp  = load_font(17, bold=True)
    f_leg_t = load_font(22, bold=True)
    f_leg   = load_font(17, bold=True)
    f_note  = load_font(15)

    def gx(x):
        col = (gw - 1 - x) if mirror else x
        return margin_l + col * cell + cell // 2

    def gy(y):
        return margin_t + y * cell + cell // 2

    if mirror:
        title = "【背面焊接面镜像图（Bottom Mirror）】Switch-Lite 双手手柄 · 翻面照图拖锡"
        sub = (f"PY-9X15CM-2.54 洞洞板（{gw}列×{gh}行 = {gw*0.254:.1f}×{gh*0.254:.1f}cm）"
               f" | 0背面交叉 · {len(jumpers)}根飞线(<5) · 0暗线桥 | 黄圈={len(adj_pairs)}处防连锡 | MCU排距={mcu_dx}格")
    else:
        title = "【正面元件面布局图（Top View）】Switch-Lite 双手手柄 · 左右摇杆对称居中"
        sub = (f"元件面朝你、USB-C朝下 | {gw}列×{gh}行 ({gw*0.254:.1f}×{gh*0.254:.1f}cm)"
               f" | 左右摇杆0°正装 · 虚线={len(jumpers)}根绝缘飞线(<5) · 仅焊排母 | MCU排距={mcu_dx}格")
    draw.text((32, 22), title, fill=(20, 30, 45), font=f_title)
    draw.text((32, 68), sub, fill=(80, 92, 108), font=f_sub)

    bx1 = margin_l - 18
    by1 = margin_t - 18
    bx2 = margin_l + gw * cell + 18
    by2 = margin_t + gh * cell + 18
    board_fill = (20, 108, 54) if mirror else (32, 128, 65)
    draw.rounded_rectangle([bx1, by1, bx2, by2], radius=16, fill=board_fill, outline=(14, 70, 34), width=4)

    # 5 格辅助定位线
    for x in range(0, gw, 5):
        cx = gx(x)
        draw.line([(cx, by1 + 6), (cx, by2 - 6)], fill=(65, 148, 92), width=1)
    for y in range(0, gh, 5):
        cy = gy(y)
        draw.line([(bx1 + 6, cy), (bx2 - 6, cy)], fill=(65, 148, 92), width=1)

    # 行列坐标（背面镜像后列号随物理孔号右->左递增）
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

    # 铜环与过孔
    for x in range(gw):
        for y in range(gh):
            cx, cy = gx(x), gy(y)
            ring_col = (212, 218, 204) if mirror else (182, 196, 176)
            draw.ellipse([cx - 10, cy - 10, cx + 10, cy + 10], fill=ring_col, outline=(24, 86, 44), width=1)
            draw.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=(28, 52, 36))

    # 元件轮廓框 & 机械特征示意图
    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        pad = 19
        ocol = (255, 240, 145) if not mirror else (196, 236, 200)
        draw.rounded_rectangle([px1 - pad, py1 - pad, px2 + pad, py2 + pad],
                               radius=10, outline=ocol, width=4 if not mirror else 2)
        nm = comp["name"]
        if nm == "MCU":
            ax = (px1 + px2) // 2
            draw.rounded_rectangle([ax - 44, py2 + pad - 14, ax + 44, py2 + pad + 12],
                                   radius=4, fill=(215, 222, 232), outline=(40, 50, 65), width=1)
            t = "USB-C ↓"
            draw.text((ax - draw.textlength(t, font=f_pin) / 2, py2 + pad - 9), t, fill=(20, 30, 40), font=f_pin)
        elif nm == "BT_CTRL":
            ax = (px1 + px2) // 2
            ay = py1 - pad + 16
            draw.rounded_rectangle([ax - 42, ay - 16, ax + 42, ay + 12],
                                   radius=4, fill=(255, 212, 70), outline=(80, 60, 0), width=1)
            t = "天线 ↑"
            draw.text((ax - draw.textlength(t, font=f_pin) / 2, ay - 9), t, fill=(25, 25, 25), font=f_pin)
        elif nm == "OLED" and not mirror:
            draw.rounded_rectangle([px1 - 6, py1 + 26, px2 + 6, py2 + 6], radius=6,
                                   fill=(22, 34, 48), outline=(120, 195, 255), width=2)
        elif nm in ("J1_LEFT", "J2_RIGHT") and not mirror:
            # 画出 HW-504 摇杆拇指帽示意圆，直观体现双手握持手感！
            tcx, tcy = comp["thumb_center"]
            cx_t, cy_t = gx(tcx), gy(tcy)
            r = int(cell * 4.1)
            draw.ellipse([cx_t - r, cy_t - r, cx_t + r, cy_t + r],
                         fill=(38, 44, 52), outline=(190, 205, 220), width=3)
            r2 = int(cell * 3.1)
            draw.ellipse([cx_t - r2, cy_t - r2, cx_t + r2, cy_t + r2],
                         outline=(95, 108, 122), width=2)
            # 标出摇杆排针连向 PCB 的塑料座带
            p_xs = sorted(gx(p[0]) for p in comp["pins"])
            p_y = gy(comp["pins"][0][1])
            draw.rounded_rectangle([p_xs[0] - 16, py2 + pad, p_xs[-1] + 16, p_y - 16],
                                   radius=4, fill=(55, 62, 72), outline=(220, 226, 232), width=1)
        elif nm == "BUZZER" and not mirror:
            # 标出竖立蜂鸣器喇叭筒朝左（占 ~3.5 格厚、~4.6 格宽示意）
            draw.rounded_rectangle([px1 - 8, py1 - 10, px2 - 22, py2 + 10],
                                   radius=8, fill=(32, 36, 44), outline=(150, 195, 240), width=2)
            t = "喇叭←"
            draw.text(((px1 - 8 + px2 - 22) / 2 - draw.textlength(t, font=f_pin) / 2, (py1 + py2) / 2 - 7),
                      t, fill=(220, 235, 250), font=f_pin)

    # 背面单层拖锡走线（背面加亮银锡外描边，正面细透视辅助）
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

    # 正面图绘制 4 根绝缘飞线（醒目虚线 + 白色外描边 + 中点编号徽章）
    if not mirror:
        for jid, a, b, n, _note in jumpers:
            p1 = (gx(pidx[a][0]), gy(pidx[a][1]))
            p2 = (gx(pidx[b][0]), gy(pidx[b][1]))
            col = NET_COLORS[n]
            draw_dashed_line(draw, p1, p2, (255, 255, 255), width=10, dash=18, gap=14)
            draw_dashed_line(draw, p1, p2, col, width=6, dash=18, gap=14)
            # 错开 J1/J2/J4 标签避免压住焊盘或走线
            frac = {"J1": 0.62, "J2": 0.28, "J3": 0.48, "J4": 0.62}.get(jid, 0.5)
            mx_j = p1[0] + (p2[0] - p1[0]) * frac
            my_j = p1[1] + (p2[1] - p1[1]) * frac
            lbl_j = f"{jid}:{n}"
            tw = draw.textlength(lbl_j, font=f_tag)
            draw.rounded_rectangle([mx_j - tw / 2 - 6, my_j - 12, mx_j + tw / 2 + 6, my_j + 12],
                                   radius=6, fill=(255, 255, 255), outline=col, width=3)
            draw.text((mx_j - tw / 2, my_j - 8), lbl_j, fill=col, font=f_tag)

    # 焊盘与丝印文字
    for (x, y), (_cname, lbl, net) in pins.items():
        cx, cy = gx(x), gy(y)
        if net:
            col = NET_COLORS[net]
            draw.rectangle([cx - 15, cy - 15, cx + 15, cy + 15], fill=(255, 255, 255), outline=col, width=3)
        else:
            draw.rectangle([cx - 12, cy - 12, cx + 12, cy + 12], fill=(176, 192, 182), outline=(80, 96, 86), width=2)
        tw = draw.textlength(lbl, font=f_pin)
        draw.text((cx - tw / 2, cy - 7), lbl, fill=(10, 12, 18) if net else (48, 58, 50), font=f_pin)

    # 背面图高亮标出所有紧邻防连锡点（绘制在焊盘之上，醒目无遮挡！）
    if mirror and adj_pairs:
        for (x1, y1), _n1, (x2, y2), _n2, _is_root in adj_pairs:
            p1, p2 = (gx(x1), gy(y1)), (gx(x2), gy(y2))
            mx_p, my_p = (p1[0] + p2[0]) // 2, (p1[1] + p2[1]) // 2
            draw.ellipse([mx_p - 7, my_p - 7, mx_p + 7, my_p + 7], fill=(255, 228, 0), outline=(180, 25, 0), width=2)

    # 背面图在飞线起止焊盘旁打 J1~J4 小角标（方便翻面焊飞线）
    if mirror:
        for jid, a, b, n, _note in jumpers:
            col = NET_COLORS[n]
            for sk in (a, b):
                px, py = gx(pidx[sk][0]), gy(pidx[sk][1])
                tw = draw.textlength(jid, font=f_pin)
                bx_t, by_t = px + 11, py - 24
                draw.rounded_rectangle([bx_t - 3, by_t - 2, bx_t + tw + 3, by_t + 14],
                                       radius=3, fill=(255, 255, 255), outline=col, width=2)
                draw.text((bx_t, by_t), jid, fill=col, font=f_pin)

    # OLED 正立文字提示与 MCU 按键提示（放在透视线之后并带深色底衬，清晰不被走线切字！）
    for comp in components:
        if comp["name"] == "OLED" and not mirror:
            x1, y1, x2, y2 = comp["body"]
            px1, px2 = sorted([gx(x1), gx(x2)])
            py1, py2 = gy(y1), gy(y2)
            t1, t2 = "OLED 128×64", "文字水平正立 ↑"
            mx_c = (px1 + px2) // 2
            my_c = (py1 + 26 + py2 + 6) // 2
            w_box = max(draw.textlength(t1, font=f_comp), draw.textlength(t2, font=f_comp)) / 2 + 12
            draw.rounded_rectangle([mx_c - w_box, my_c - 28, mx_c + w_box, my_c + 28],
                                   radius=6, fill=(18, 28, 42), outline=(100, 180, 240), width=1)
            draw.text((mx_c - draw.textlength(t1, font=f_comp) / 2, my_c - 22), t1, fill=(130, 225, 255), font=f_comp)
            draw.text((mx_c - draw.textlength(t2, font=f_comp) / 2, my_c + 4), t2, fill=(235, 245, 255), font=f_comp)
        elif comp["name"] == "MCU" and not mirror:
            x1, y1, x2, y2 = comp["body"]
            px1, px2 = sorted([gx(x1), gx(x2)])
            py1 = gy(y1)
            ax = (px1 + px2) // 2
            t_btn = "RST / PA0 (K0)"
            draw.rounded_rectangle([ax - 56, py1 - 15, ax + 56, py1 + 7],
                                   radius=4, fill=(40, 52, 68), outline=(185, 200, 220), width=1)
            draw.text((ax - draw.textlength(t_btn, font=f_pin) / 2, py1 - 11),
                      t_btn, fill=(235, 242, 250), font=f_pin)

    # 元件标题标签（最后绘制防遮挡）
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
            ly = py1 - pad - 36
        elif nm in ("J1_LEFT", "J2_RIGHT"):
            ly = py1 - pad - 30
        elif nm == "BT_CTRL":
            ly = (py1 + py2) // 2 - 12
        else:
            ly = py2 + pad + 4
        tw = draw.textlength(comp["title"], font=f_comp)
        # 防止标签伸出板边缘裁剪
        lx = max(bx1 + tw / 2 + 10, min(bx2 - tw / 2 - 10, lx))
        draw.rounded_rectangle([lx - tw / 2 - 6, ly - 3, lx + tw / 2 + 6, ly + 22], radius=4, fill=(16, 52, 30))
        draw.text((lx - tw / 2, ly), comp["title"], fill=(255, 255, 200), font=f_comp)

    # 右侧图例与核对表
    lx = bx2 + 52
    ly = margin_t
    draw.text((lx, ly), "网络配色与连接表（共 13 条）", fill=(20, 30, 45), font=f_leg_t)
    ly += 36
    for net_name, desc in NET_DESC.items():
        col = NET_COLORS[net_name]
        draw.rounded_rectangle([lx, ly + 3, lx + 28, ly + 22], radius=4, fill=col, outline=(30, 30, 30), width=1)
        draw.text((lx + 38, ly), f"{net_name:<6s} {desc}", fill=(25, 35, 45), font=f_leg)
        ly += 31

    ly += 14
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 12
    draw.text((lx, ly), f"绝缘飞线清单（共 {len(jumpers)} 条，限 < 5 条）", fill=(20, 62, 130), font=f_leg_t)
    ly += 33
    for jid, a, b, n, _note in jumpers:
        pa, pb = pidx[a], pidx[b]
        mm = math.hypot(pa[0] - pb[0], pa[1] - pb[1]) * 2.54
        col = NET_COLORS[n]
        draw.line([(lx, ly + 11), (lx + 28, ly + 11)], fill=col, width=4)
        draw.text((lx + 36, ly), f"{jid} ({n}): ({pa[0]+1:02d},{pa[1]+1:02d})→({pb[0]+1:02d},{pb[1]+1:02d}) ≈{mm:.0f}mm",
                  fill=(30, 40, 52), font=f_note)
        ly += 25

    ly += 14
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 12
    draw.text((lx, ly), f"DRC 审计结果（焊点格 = {total_len}）", fill=(18, 115, 58), font=f_leg_t)
    ly += 33
    for line in [
        "✓ 13/13 网络 100% 连通（含全部 3V3/GND）",
        f"✓ 0 背面交叉 · {len(jumpers)} 根飞线(<5) · 0 暗线桥",
        "✓ 0 误踩空焊盘 · 0 模块实体碰撞",
        f"⚠ 紧邻防连锡点：{len(adj_pairs)} 处（背面黄点标注）",
        f"  对角贴邻：{diag_cnt} 处 | 拐点：{bends}",
    ]:
        col_t = (175, 95, 0) if line.startswith("⚠") else (20, 95, 50)
        draw.text((lx, ly), line, fill=col_t, font=f_note)
        ly += 25

    ly += 14
    draw.line([(lx, ly), (img_w - 28, ly)], fill=(195, 205, 215), width=2)
    ly += 12
    draw.text((lx, ly), "焊前与通电必查清单（防烧板！）", fill=(180, 32, 32), font=f_leg_t)
    ly += 33
    for line in [
        "1. 严禁焊死任何模块！全部只焊排母/排针",
        f"2. PY_YSU_F411 旋转180°(USB-C朝下!)，先",
        f"   套入 2×20P 排母确认排距={mcu_dx}格再焊四角",
        "3. OLED/蓝牙/摇杆焊前务必逐脚核对丝印：",
        "   · OLED: 左→右 GND-VCC-SCL-SDA",
        "   · 蓝牙: 天线朝上, 下左→右 STA..GND-3.3V",
        "   · HW-504: 左→右 GND/+5V/VRx/VRy/SW",
        "     ⚠️ HW-504 的 +5V 必须接 3V3，禁接 5V!",
        "4. 摇杆 J1/J2 建议配 5P 弯排母平放(或短",
        "   杜邦线+M3铜柱)，保证操作受力稳固可拆",
        "5. MPU-6500 配弯排母(或掰直针)平放；",
        "   蜂鸣器用直 3P 排母竖插(上GND/中BEEP/下VCC)",
        "6. J1/J2 飞线建议用细绝缘线走背面贴板固定",
        "   （避免主控排母被顶高），J3/J4 正背面均可",
        "7. 空板焊完不插模块，万用表蜂鸣档全测：",
        "   3V3-GND不短路、黄圈不连锡、13网全导通！",
    ]:
        draw.text((lx, ly), line, fill=(45, 55, 70), font=f_note)
        ly += 24

    img.save(out_path)
    print(f"[PNG] 已输出图纸: {out_path} ({img_w}x{img_h})")


def write_coords_md(components, pidx, nets, jumpers, adj_pairs, gw, gh, mcu_dx, diag_cnt, total_len, bends, out_path):
    lines = [
        "# Switch-Lite 双手手柄洞洞板精确坐标与焊接核对表",
        "",
        f"- **板材**：`PY-9X15CM-2.54` 绿油双面洞洞板（**`{gw} 列 × {gh} 行`** = `{gw*0.254:.2f} × {gh*0.254:.2f} cm`）",
        "- **布局特点**：真·双手手柄对称人体工学（左摇杆 `J1` 最左、右摇杆 `J2` 最右，均 `0°` 正装对称居中；`OLED` 顶部居中正立；蓝牙天线朝上；`USB-C` 底边正中朝下）",
        "- **固件兼容**：100% 原样兼容已实测通过的 `firmware/12_remote_controller/main.py`（共享 I2C `B6=SCL / B7=SDA`，零代码改动）",
        f"- **主控排母间距**：`MCU_DX = {mcu_dx}` 格（`{mcu_dx*2.54:.2f} mm`，经照片单应性测算，焊前请套板复测）",
        f"- **DRC 结果**：`13/13` 网络 100% 连通｜**`0` 背面交叉 · `{len(jumpers)}` 根绝缘飞线（限 `< 5` 条）· `0` 暗线桥**｜紧邻防连锡点 `{len(adj_pairs)}` 处（背面黄圈标注）｜对角贴邻 `{diag_cnt}` 处｜拐点 `{bends}`｜总焊点格 `{total_len}`",
        f"- **坐标约定**：正面元件面俯视，列 `01..{gw}` 自左向右，行 `01..{gh}` 自上向下；背面镜像图列号跟随物理孔号（从右向左标 `01..{gw}`），正反面孔号严格一一对应。",
        "",
        "## 一、7 个可拆卸模块 / 排母接口总表",
        "",
        "| 模块 | 规格 | 正面焊孔列范围 | 正面焊孔行范围 | 安装朝向与实物防呆提示 |",
        "| :--- | :--- | :---: | :---: | :--- |",
    ]
    for c in components:
        xs = [p[0] + 1 for p in c["pins"]]
        ys = [p[1] + 1 for p in c["pins"]]
        lines.append(
            f"| `{c['name']}` | {c['title']} | {min(xs):02d}..{max(xs):02d} | {min(ys):02d}..{max(ys):02d} | {c['orient']} |"
        )

    lines += [
        "",
        f"## 二、绝缘飞线清单（共 `{len(jumpers)}` 条，严格 `< 5` 条）",
        "",
        "| 编号 | 网络 | 起点（模块.脚） | 起点 (列, 行) | 终点（模块.脚） | 终点 (列, 行) | 直线距离 | 建议走线面 |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |",
    ]
    sk_to_label = {}
    for c in components:
        for x, y, lbl, _net, _sk in c["pins"]:
            sk_to_label[(x, y)] = f"{c['name']}.{lbl}"
    for jid, a, b, n, note in jumpers:
        pa, pb = pidx[a], pidx[b]
        mm = math.hypot(pa[0] - pb[0], pa[1] - pb[1]) * 2.54
        lines.append(
            f"| **`{jid}`** | `{n}` | `{sk_to_label[pa]}` | `({pa[0]+1:02d}, {pa[1]+1:02d})` "
            f"| `{sk_to_label[pb]}` | `({pb[0]+1:02d}, {pb[1]+1:02d})` | `≈{mm:.1f} mm` | {note} |"
        )

    lines += ["", "## 三、外设排母逐脚坐标表", ""]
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
        "> 绿油阻焊板相邻孔间距为 2.54mm（铜环边间距约 0.9mm），走细锡丝即可安全隔离；焊完请用万用表蜂鸣档逐对确认 **不导通**。",
        "",
        "| # | 孔位 A (列, 行) | 网络 A | 孔位 B (列, 行) | 网络 B | 类型 |",
        "| :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for idx, (p1, n1, p2, n2, is_root) in enumerate(sorted(adj_pairs), 1):
        typ = "封装脚根" if is_root else "相邻走线"
        lines.append(f"| {idx} | `({p1[0]+1:02d}, {p1[1]+1:02d})` | `{n1}` | `({p2[0]+1:02d}, {p2[1]+1:02d})` | `{n2}` | {typ} |")

    lines += [
        "",
        "## 六、焊前 6 项实物必核（防止极性反插或烧板）",
        "",
        f"1. **`PY_YSU_F411` 180° 倒装与排距**：**`USB-C` 口务必朝下（底边正中）**，焊前先把主板套入 2×20P 排母确认排距为 **`{mcu_dx}` 格（`{mcu_dx*2.54:.2f} mm`）**再点焊四角；板载 `RST`/`PA0` 按键位于 `OLED` 正下方。",
        "2. **`HW-504` 双摇杆丝印与 3.3V 供电**：本图按 `GND / +5V(接3V3!) / VRx / VRy / SW`（左→右）排布。插前务必对照实物丝印核对，**绝不可接 `5V`**（防止超 STM32 ADC 3.3V 耐压）！受力建议配 5P 弯排母平放，或用短杜邦线+M3 铜柱固定。",
        "3. **`OLED 0.96` 脚序**：本图按 **`GND - VCC - SCL - SDA`**（左→右）排布；务必看屏幕背面丝印核对！",
        "4. **蓝牙 `YSU_CTRL` 朝向**：模块 **正面朝上、天线朝上伸出顶边**（排母在下，左→右 **`STA - KEY - RXD - TXD - GND - 3.3V`**），双手握持无手掌遮挡。插前务必核对丝印！",
        "5. **`MPU-6500` 与 `BUZZER` 安装**：`MPU-6500` 配弯排母（或将针小心掰直）平放，确保 `X/Y` 轴平行手柄板面；`BUZZER` 配直 3P 排母竖立，**`GND` 在上、`BEEP` 在中、`VCC` 在下**（喇叭筒朝左空隙，距主板有 6 格充裕间隙）。",
        "6. **飞线建议**：`J1`、`J2` 两根飞线跨过主控区域，强烈建议用细绝缘导线贴 **背面** 固定（再用一点热熔胶/透明胶带压平），避免顶高主控 2×20P 排母；`J3`、`J4` 正背面均可。",
        "7. **首次通电校验方向**：`main.py` 无需改引脚；插上摇杆后若推前/推左方向相反，只需微调 `firmware/12_remote_controller/main.py` 顶部的 `LX_SIGN / LY_SIGN / RX_SIGN / RY_SIGN` 正负号即可。",
        "",
    ]

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[MD ] 已输出坐标表: {out_path}")


def main():
    ap = argparse.ArgumentParser(description="Switch-Lite 双手手柄单层洞洞板布线求解器")
    ap.add_argument("--mcu-dx", type=int, default=11, help="PY_YSU_F411 左右排母格距（实拍单应性推算为 11 格=27.94mm）")
    ap.add_argument("--grid-w", type=int, default=54, help="洞洞板列数（默认 54，对应 PY-9X15CM-2.54）")
    ap.add_argument("--grid-h", type=int, default=33, help="洞洞板行数（默认 33，对应 PY-9X15CM-2.54）")
    ap.add_argument("--max-iters", type=int, default=220, help="PathFinder 最大迭代轮数")
    ap.add_argument("--out-prefix", default="remote_perfboard", help="输出文件名前缀")
    ap.add_argument("--no-render", action="store_true", help="仅求解验证 DRC，不生成图纸")
    args = ap.parse_args()

    print(f"[1/4] 构建 Switch-Lite 双手手柄物理封装与拓扑 (MCU_DX={args.mcu_dx}, {args.grid_w}x{args.grid_h})...")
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
        raise RuntimeError(f"DRC 未通过，共 {len(errors)} 项致命错误！")
    n_root = sum(1 for item in adj_pairs if item[4])
    n_trace = len(adj_pairs) - n_root
    print(
        f"  [DRC PASS] 13/13 网络 100% 连通！0 背面交叉！{len(jumpers)} 根飞线(<5)！0 暗线桥！0 误踩空盘！0 实体碰撞！"
        f"\n             紧邻防连锡点={len(adj_pairs)} 处（封装脚根 {n_root} + 相邻走线 {n_trace}），"
        f"对角贴邻={diag_cnt} 处，拐点={bends}，焊点格={total_len}"
    )

    if not args.no_render:
        print("[4/4] 渲染正面布局图、背面镜像连焊图与精确坐标表...")
        render_board_png(components, pins, pidx, routed, jumpers, adj_pairs, gw, gh, args.mcu_dx,
                         diag_cnt, total_len, bends, mirror=False,
                         out_path=os.path.join(OUT_DIR, f"{args.out_prefix}_top.png"))
        render_board_png(components, pins, pidx, routed, jumpers, adj_pairs, gw, gh, args.mcu_dx,
                         diag_cnt, total_len, bends, mirror=True,
                         out_path=os.path.join(OUT_DIR, f"{args.out_prefix}_bottom.png"))
        write_coords_md(components, pidx, nets, jumpers, adj_pairs, gw, gh, args.mcu_dx,
                        diag_cnt, total_len, bends,
                        os.path.join(OUT_DIR, f"{args.out_prefix}_coords.md"))

    print("\n=== 模块排母精确坐标（正面俯视，1-based）===")
    for c in components:
        xs = [p[0] + 1 for p in c["pins"]]
        ys = [p[1] + 1 for p in c["pins"]]
        print(f"  {c['title']:<32s} | 列 {min(xs):02d}..{max(xs):02d}, 行 {min(ys):02d}..{max(ys):02d}")


if __name__ == "__main__":
    main()
