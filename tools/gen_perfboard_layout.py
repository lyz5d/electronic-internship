#!/usr/bin/env python3
"""
Generate 1:1 hole-by-hole LANDSCAPE (54x33) LITERAL ZERO-FRONT-JUMPER,
ZERO-BACK-CROSSING perfboard design diagrams ("Ding-Dong + 10-LED 5-Pointed Star + CHV31").

FINAL REAL-HARDWARE EDITION (ALL USER & TEACHER REQUIREMENTS SATISFIED SIMULTANEOUSLY):
  1. Two NE555s: U1 in TOP-LEFT (cols 6..9, rows 5..8), U2 in BOTTOM-RIGHT (cols 43..46, rows 25..28)!
  2. 10-LED Compact 5-Pointed Star in CENTER with BUZZER1 (4x4 front / diag-adj 2 pins) DEAD-CENTER!
  3. U3 (CD4017BE) + P1 (CHV31 8P female header, pin 1 GND top..pin 8 SPK- bottom, CHV31 PCB extends
     right cols 48..54 with ZERO collision with U3; speaker plugs directly into CHV31 white 2P socket).
  4. SW1 = real 3x4 tactile switch (4x3 rotated 90 deg: vertical 4-hole pairs internally shorted!).
  5. LITERALLY 0 EXTRA FRONT JUMPERS & 0 BACK CROSSINGS (66 real components ONLY!):
     - Vertical D1, D2 bridge VCC(y=2) & U1 GND(y=3); vertical D3, D4 bridge bottom GND(y=31) over KEY_OUT(y=32);
     - SW1's built-in 1-2 metal bridge lets BUZ_P pass cleanly underneath SW1;
     - Nested Double-Arch (GND x=32, OUT555 x=33) passes under all 10 base resistors R18..R27;
     - 10 collector resistors R8..R17 (4-hole horiz/vert) act as natural bridges with 5mm LED dome clearance!
  6. Verified by strict independent DRC: 0 back crossings, 0 front overlaps, 56/56 active nets connected!
"""

from pathlib import Path
import heapq
import math
import random
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.lines import Line2D


COLS = 54  # x = 0..53 -> A1..Z1, A2..Z2, A3, B3
ROWS = 33  # y = 0..32 -> 1..33


def col_letter(x: int) -> str:
    return chr(ord("A") + (x % 26))


def col_tag(x: int) -> str:
    return f"{col_letter(x)}{x // 26 + 1}"


def row_label(y: int) -> str:
    return str(y + 1)


def coord_str(x: int, y: int) -> str:
    return f"({col_tag(x)}/C{x+1}, {row_label(y)})"


def expand_ortho(pts):
    nodes = []
    for a, b in zip(pts, pts[1:]):
        x1, y1 = a
        x2, y2 = b
        if x1 != x2 and y1 != y2:
            raise ValueError(f"Non-orthogonal segment: {a} -> {b}")
        if x1 == x2:
            step = 1 if y2 >= y1 else -1
            seg = [(x1, y) for y in range(y1, y2 + step, step)]
        else:
            step = 1 if x2 >= x1 else -1
            seg = [(x, y1) for x in range(x1, x2 + step, step)]
        nodes.extend(seg[1:] if nodes and seg[0] == nodes[-1] else seg)
    return nodes


def net_color(net: str) -> str:
    if net == "VCC":
        return "#D32F2F"
    if net == "GND":
        return "#212121"
    if net in ("KEY_OUT", "BUZ_P", "U1_N1", "U1_DIS", "U1_TRG", "U1_CNT", "U1_RST"):
        return "#EF6C00"
    if net in ("OUT555", "LED11_K", "U2_DIS", "U2_TRG", "U2_CNT", "U2_RST"):
        return "#8E24AA"
    if net in ("JINWEI", "SPK_P", "SPK_N"):
        return "#00897B"
    if net.startswith("A") or net.endswith("_B"):
        return "#1565C0"
    return "#00838F"


def build_base_components(start_slot=8, cw=True):
    """Build the 56 fixed components (the 10 collector resistors R8..R17 are placed by the router!)."""
    components = []

    # ------------------------------------------------------------------
    # 1. TOP-LEFT: U1 (NE555N 叮咚) + SW1 (real 3x4 vertical tactile switch) + Vertical D1, D2
    # ------------------------------------------------------------------
    components.append(dict(
        id="SW1", kind="SW4", value="轻触开关(3×4)",
        pins={"4": (1, 11, "KEY_OUT"), "3": (1, 14, "KEY_OUT"),
              "2": (3, 11, "VCC"),     "1": (3, 14, "VCC")},
    ))
    components.append(dict(
        id="U1", kind="DIP8", value="NE555N",
        pins={"1": (5, 4, "GND"), "2": (5, 5, "U1_TRG"),
              "3": (5, 6, "BUZ_P"), "4": (5, 7, "U1_RST"),
              "8": (8, 4, "VCC"), "7": (8, 5, "U1_DIS"),
              "6": (8, 6, "U1_TRG"), "5": (8, 7, "U1_CNT")},
    ))
    components.append(dict(id="R1", kind="RES", value="47k", pins={"1": (14, 3, "U1_N1"), "2": (17, 3, "VCC")}))
    components.append(dict(id="R2", kind="RES", value="47k", pins={"1": (11, 4, "U1_DIS"), "2": (14, 4, "U1_N1")}))
    components.append(dict(id="R3", kind="RES", value="47k", pins={"1": (10, 6, "U1_DIS"), "2": (13, 6, "U1_TRG")}))
    components.append(dict(id="C3", kind="CAP", value="10nF", pins={"1": (9, 8, "U1_CNT"), "2": (11, 8, "GND")}))
    components.append(dict(id="C2", kind="CAP", value="10nF", pins={"1": (12, 8, "U1_TRG"), "2": (14, 8, "GND")}))
    components.append(dict(id="R4", kind="RES", value="47k", pins={"1": (12, 10, "U1_RST"), "2": (15, 10, "GND")}))
    components.append(dict(id="C1", kind="ECAP", value="10uF", pins={"+": (16, 10, "U1_RST"), "-": (18, 10, "GND")}))
    components.append(dict(id="D2", kind="DIODE", value="1N4148", pins={"A": (18, 1, "KEY_OUT"), "K": (18, 4, "U1_N1")}))
    components.append(dict(id="D1", kind="DIODE", value="1N4148", pins={"A": (20, 1, "KEY_OUT"), "K": (20, 4, "U1_RST")}))

    # ------------------------------------------------------------------
    # 2. TOP-RIGHT: U3 (CD4017BE) + P1 (CHV31, 1:GND TOP..8:SPK- BOTTOM, PCB right x=47..53!)
    #    + 10x(Q + Rb) stacked at y=6..25 in U3's EXACT physical pin order!
    # ------------------------------------------------------------------
    pin_nets = {
        1: "A5", 2: "A1", 3: "A0", 4: "A2", 5: "A6", 6: "A7", 7: "A3", 8: "GND",
        9: "A8", 10: "A4", 11: "A9", 12: "JINWEI", 13: "GND", 14: "OUT555", 15: "GND", 16: "VCC",
    }
    u3_pins = {}
    for i in range(8):
        u3_pins[str(i+1)] = (40, 8 + i, pin_nets[i+1])
        u3_pins[str(16-i)] = (43, 8 + i, pin_nets[16-i])
    components.append(dict(id="U3", kind="DIP16_V", value="CD4017BE", pins=u3_pins))

    components.append(dict(
        id="P1", kind="HEADER8", value="CHV31 8P排母",
        pins={"1": (47, 9, "GND"), "2": (47, 10, "NC_P1_2"), "3": (47, 11, "NC_P1_3"),
              "4": (47, 12, "JINWEI"), "5": (47, 13, "NC_P1_5"), "6": (47, 14, "VCC"),
              "7": (47, 15, "NC_SPK_P"), "8": (47, 16, "NC_SPK_N")},
    ))

    u3_order = [5, 1, 0, 2, 6, 7, 3, 8, 4, 9]
    for row_idx, k in enumerate(u3_order):
        idx = k + 1
        y0 = 6 + row_idx * 2  # y = 6, 8, ..., 24; tight 2x2 right-triangle (3 adjacent holes!)
        # S9014 flat face toward NE (右上45°): C=(29, y0) top-left, B=(30, y0) top-right corner, E=(30, y0+1) bottom-right
        components.append(dict(
            id=f"Q{idx}", kind="NPN", value="S9014",
            pins={"C": (29, y0, f"Q{idx}_C"), "B": (30, y0, f"Q{idx}_B"),
                  "E": (30, y0 + 1, "GND")},
            meta={"flat": "NE"},
        ))
        components.append(dict(
            id=f"R{17+idx}", kind="RES", value="1k",
            pins={"1": (31, y0, f"Q{idx}_B"), "2": (34, y0, f"A{k}")},
        ))

    # ------------------------------------------------------------------
    # 3. BOTTOM-RIGHT: U2 (NE555N 10Hz 时钟!) + R5..R7 + C4..C6 + Vertical D3, D4 + LED11 + R28 + PWR
    # ------------------------------------------------------------------
    components.append(dict(
        id="U2", kind="DIP8", value="NE555N",
        pins={"1": (42, 24, "GND"), "2": (42, 25, "U2_TRG"),
              "3": (42, 26, "OUT555"), "4": (42, 27, "U2_RST"),
              "8": (45, 24, "VCC"), "7": (45, 25, "U2_DIS"),
              "6": (45, 26, "U2_TRG"), "5": (45, 27, "U2_CNT")},
    ))
    components.append(dict(id="R5", kind="RES", value="1M", pins={"1": (47, 23, "U2_DIS"), "2": (50, 23, "VCC")}))
    components.append(dict(id="R6", kind="RES", value="1M", pins={"1": (47, 25, "U2_DIS"), "2": (50, 25, "U2_TRG")}))
    components.append(dict(id="C6", kind="CAP", value="47nF", pins={"1": (50, 27, "U2_TRG"), "2": (52, 27, "GND")}))
    components.append(dict(id="C5", kind="CAP", value="10nF", pins={"1": (46, 27, "U2_CNT"), "2": (48, 27, "GND")}))
    components.append(dict(id="D4", kind="DIODE", value="1N4148", pins={"A": (50, 32, "KEY_OUT"), "K": (50, 29, "U2_TRG")}))
    components.append(dict(id="D3", kind="DIODE", value="1N4148", pins={"A": (38, 32, "KEY_OUT"), "K": (38, 29, "U2_RST")}))
    components.append(dict(id="R7", kind="RES", value="47k", pins={"1": (34, 29, "GND"), "2": (37, 29, "U2_RST")}))
    components.append(dict(id="C4", kind="ECAP", value="10uF", pins={"+": (41, 29, "U2_RST"), "-": (43, 29, "GND")}))
    components.append(dict(
        id="LED11", kind="LED", value="时钟",
        pins={"+": (39, 26, "OUT555"), "-": (39, 27, "LED11_K")},
        meta={"color_hex": "#FF7043", "color_zh": "时钟", "cx": 39, "cy": 26.5},
    ))
    components.append(dict(id="R28", kind="RES", value="1k", pins={"1": (35, 28, "GND"), "2": (38, 28, "LED11_K")}))
    components.append(dict(id="PWR", kind="HEADER2", value="5V IN", pins={"GND": (52, 30, "GND"), "VCC": (53, 30, "VCC")}))

    # ------------------------------------------------------------------
    # 4. CENTER: Compact 10-LED 5-Pointed Star (center=(14, 20), R_out=8, R_in=4.6)
    #    with BUZZER1 (4x4 front, diag-adj 2 pins) DEAD-CENTER!
    # ------------------------------------------------------------------
    xc, yc = 14, 20
    bx0, by0 = xc - 1, yc - 1
    components.append(dict(
        id="BUZZER1", kind="BUZZER", value="2.7kHz",
        pins={"+": (xc + 1, yc, "BUZ_P"), "-": (xc, yc + 1, "GND")},
        meta={"cx": xc + 0.5, "cy": yc + 0.5, "r": 2.0,
              "x0": bx0, "x1": bx0 + 3, "y0": by0, "y1": by0 + 3},
    ))

    names = ["外顶", "内右上", "外右上", "内右下", "外右下", "内下", "外左下", "内左下", "外左上", "内左上"]
    colors = [
        ("红", "#E53935"), ("黄", "#FBC02D"), ("绿", "#43A047"), ("蓝", "#1E88E5"), ("白", "#CFD8DC"),
        ("红", "#E53935"), ("黄", "#FBC02D"), ("绿", "#43A047"), ("蓝", "#1E88E5"), ("白", "#CFD8DC"),
    ]
    slot_to_k = {((start_slot + k) % 10 if cw else (start_slot - k) % 10): k for k in range(10)}
    for s in range(10):
        ang = -math.pi / 2 + s * (math.pi / 5)
        r = 8.0 if s % 2 == 0 else 4.6
        lx = round(xc + r * math.cos(ang))
        ly_p = round(yc + r * math.sin(ang))
        k = slot_to_k[s]
        idx = k + 1
        components.append(dict(
            id=f"LED{idx}", kind="LED", value=colors[s][0],
            pins={"+": (lx, ly_p, "VCC"), "-": (lx, ly_p + 1, f"LED{idx}_K")},
            meta={"color_hex": colors[s][1], "color_zh": colors[s][0], "pos_name": names[s],
                  "cx": lx, "cy": ly_p + 0.5, "slot": s},
        ))

    return components


def solve_zero_front_wire(components, gap_after=6, max_iters=80, seed=7):
    """
    Solve ALL 66 real components with LITERALLY 0 EXTRA FRONT JUMPERS and 0 BACK CROSSINGS,
    U1 in TOP-LEFT, U2 in BOTTOM-RIGHT, BUZZER1 dead-center inside compact 5-pointed star,
    SW1=3x4 real tactile switch, CHV31 PCB right clearance, and 5mm LED dome halo clearance!
    """
    pin_net = {}
    front_blocked = set()
    for c in components:
        xs = [p[0] for p in c["pins"].values()]
        ys = [p[1] for p in c["pins"].values()]
        for k, (x, y, net) in c["pins"].items():
            assert (x, y) not in pin_net, f"PIN COLLISION at {(x,y)}"
            pin_net[(x, y)] = net
            front_blocked.add((x, y))
        if c["kind"] in ("DIP8", "DIP16_V", "SW4", "HEADER8", "HEADER2", "RES", "DIODE", "CAP", "ECAP", "NPN"):
            for x in range(min(xs), max(xs) + 1):
                for y in range(min(ys), max(ys) + 1):
                    front_blocked.add((x, y))
        elif c["kind"] == "BUZZER":
            for x in range(c["meta"]["x0"], c["meta"]["x1"] + 1):
                for y in range(c["meta"]["y0"], c["meta"]["y1"] + 1):
                    front_blocked.add((x, y))
        elif c["kind"] == "LED" and c["id"] != "LED11":
            lx = xs[0]
            for gx in (lx - 1, lx, lx + 1):
                for gy in range(min(ys), max(ys) + 1):
                    front_blocked.add((gx, gy))

    # Reserve CHV31 voice module PCB footprint on the front (x=47..53, y=9..16)
    for x in range(47, 54):
        for y in range(9, 17):
            front_blocked.add((x, y))

    def p(cid, k):
        c = next(x for x in components if x["id"] == cid)
        return c["pins"][k][:2]

    fixed_back = {}
    fixed_polys = []

    def add_fixed(net, pts):
        nodes = expand_ortho(pts)
        for pt in nodes:
            if pt in fixed_back and fixed_back[pt] != net:
                raise ValueError(f"FIXED SHORT at {pt}: {fixed_back[pt]} vs {net}")
            if pt in pin_net and pin_net[pt] != net:
                raise ValueError(f"FIXED HITS PIN at {pt}: {net} hits {pin_net[pt]}")
            fixed_back[pt] = net
        fixed_polys.append((net, nodes))

    for net, poly in [
        # KEY_OUT: OUTERMOST perimeter (y=1 top-left -> x=0 left -> y=32 bottom -> D3.A(38,32) & D4.A(50,32)!)
        ("KEY_OUT", [(20, 1), (0, 1), (0, 32), (50, 32)]),
        ("KEY_OUT", [(0, 11), (1, 11), (1, 14), (0, 14)]),
        # VCC: top y=0 (21..53) + right x=53 (0..30) + inner y=2 (3..21, under D1 & D2!) -> SW1.2(3,11)
        #      SW1's built-in internal metal bridge carries VCC on the front from (3,11) to (3,14)!
        ("VCC",     [(53, 30), (53, 0), (21, 0), (21, 2), (3, 2), (3, 11)]),
        ("VCC",     [(3, 14), (3, 15)]),
        ("VCC",     [(8, 2), (8, 4)]),
        ("VCC",     [(17, 2), (17, 3)]),
        ("VCC",     [(53, 7), (43, 7), (43, 8)]),                     # U3.16
        ("VCC",     [(53, 14), (47, 14)]),                            # P1.6
        ("VCC",     [(53, 23), (50, 23), (50, 22), (45, 22), (45, 24)]),  # R5.2 + U2.8
        # GND:
        #   - U1 GND -> UP x=19 -> under D1(20,3) -> (22, 3) -> (22, 1) -> (32, 1)!
        ("GND",     [(5, 4), (6, 4), (6, 9), (19, 9), (19, 3), (22, 3), (22, 1), (32, 1)]),
        ("GND",     [(11, 8), (11, 9)]),
        ("GND",     [(14, 8), (14, 9)]),
        ("GND",     [(15, 10), (15, 9)]),
        ("GND",     [(18, 10), (18, 9)]),
        #   - Right vertical Q.E GND rail x=32 (y=1..31, under R18..R27) + OUTER ARCH -> U3.15/13/8 & P1.1!
        ("GND",     [(32, 31), (32, 1), (42, 1), (42, 9), (47, 9)]),
        ("GND",     [(44, 9), (44, 11), (42, 11), (42, 15), (40, 15)]),
        #   - CONTINUOUS BOTTOM GND RAIL y=31 (x=4..52, passes UNDER D3(38,31) & D4(50,31)!)
        ("GND",     [(4, 31), (52, 31), (52, 27)]),
        ("GND",     [(34, 29), (34, 31)]),
        ("GND",     [(35, 28), (32, 28)]),
        ("GND",     [(42, 24), (43, 24), (43, 31)]),
        ("GND",     [(48, 27), (48, 31)]),
        # U1 local (BUZ_P passes cleanly under SW1's internal 1-2 metal bridge at (3, 12)!)
        ("BUZ_P",   [(5, 6), (4, 6), (4, 12), (2, 12)]),
        ("U1_TRG",  [(5, 5), (4, 5), (4, 3), (7, 3), (7, 6), (9, 6), (9, 7), (13, 7), (13, 6)]),
        ("U1_TRG",  [(12, 7), (12, 8)]),
        ("U1_DIS",  [(8, 5), (10, 5), (10, 6)]),
        ("U1_DIS",  [(10, 5), (11, 5), (11, 4)]),
        ("U1_N1",   [(14, 3), (14, 4), (18, 4)]),
        ("U1_CNT",  [(8, 7), (8, 8), (9, 8)]),
        ("U1_RST",  [(5, 7), (5, 11), (20, 11), (20, 4)]),
        ("U1_RST",  [(12, 10), (12, 11)]),
        ("U1_RST",  [(16, 10), (16, 11)]),
        # U2 local (BOTTOM-RIGHT, 100% planar!)
        ("U2_TRG",  [(50, 29), (50, 25)]),
        ("U2_TRG",  [(50, 26), (44, 26), (44, 23), (41, 23), (41, 25), (42, 25)]),
        ("U2_DIS",  [(45, 25), (47, 25), (47, 23)]),
        ("U2_CNT",  [(45, 27), (46, 27)]),
        ("U2_RST",  [(37, 29), (41, 29), (41, 27), (42, 27)]),
        # OUT555 INNER ARCH: U2.3(42,26) -> LED11.+ -> x=33 (under R18..R27!) -> y=2 -> x=41 -> U3.14(43,10)!
        ("OUT555",  [(42, 26), (33, 26), (33, 2), (41, 2), (41, 10), (43, 10)]),
        ("LED11_K", [(39, 27), (39, 28), (38, 28)]),
        # JINWEI (straight horizontal line U3.12 -> P1.4!)
        ("JINWEI",  [(43, 12), (47, 12)]),
        # U3 (y=8..15) -> 10 Rb (y=6, 8, ..., 24) — ZERO crossings!
        ("A5", [(40, 8),  (39, 8),  (39, 6),  (34, 6)]),
        ("A1", [(40, 9),  (38, 9),  (38, 8),  (34, 8)]),
        ("A0", [(40, 10), (34, 10)]),
        ("A2", [(40, 11), (35, 11), (35, 12), (34, 12)]),
        ("A6", [(40, 12), (36, 12), (36, 14), (34, 14)]),
        ("A7", [(40, 13), (37, 13), (37, 16), (34, 16)]),
        ("A3", [(40, 14), (38, 14), (38, 18), (34, 18)]),
        ("A8", [(43, 15), (44, 15), (44, 18), (40, 18), (40, 20), (34, 20)]),
        ("A4", [(43, 14), (45, 14), (45, 19), (41, 19), (41, 21), (39, 21), (39, 22), (34, 22)]),
        ("A9", [(43, 13), (46, 13), (46, 20), (42, 20), (42, 22), (40, 22), (40, 24), (34, 24)]),
    ]:
        add_fixed(net, poly)

    for idx in range(1, 11):
        add_fixed(f"Q{idx}_B", [p(f"Q{idx}", "B"), p(f"R{17+idx}", "1")])
        ex, ey = p(f"Q{idx}", "E")
        add_fixed("GND", [(ex, ey), (32, ey)])

    # Dynamic jobs: BUZ_P, BUZZER1.- GND, Star VCC open horseshoe + 10 Collector Resistor-As-Bridge channels!
    slot_leds = sorted([c for c in components if c["id"].startswith("LED") and c["id"] != "LED11"],
                       key=lambda c: c["meta"]["slot"])
    gnd_targets = [(x, 31) for x in range(4, 33)] + [(x, 1) for x in range(22, 33)]
    vcc_spine = [(3, 14), (3, 15)]
    chain = [(gap_after + 1 + i) % 10 for i in range(10)]
    anchor_s = min(chain, key=lambda s: slot_leds[s]["pins"]["+"][0])
    jobs = [
        ("wire", "BUZ_P", [(2, 12)], [p("BUZZER1", "+")]),
        ("wire", "GND",   [p("BUZZER1", "-")], gnd_targets),
        ("wire", "VCC",   [slot_leds[anchor_s]["pins"]["+"][:2]], vcc_spine),
    ]
    for a_s, b_s in zip(chain, chain[1:]):
        jobs.append(("wire", "VCC", [slot_leds[b_s]["pins"]["+"][:2]], [slot_leds[a_s]["pins"]["+"][:2]]))
    for k in range(10):
        idx = k + 1
        jobs.append(("res", f"CH{idx}", [p(f"Q{idx}", "C")], [p(f"LED{idx}", "-")]))

    occ = {(x, y, 0): {net: 1} for (x, y), net in fixed_back.items()}
    hist = {}
    job_cells = [None] * len(jobs)
    job_data = [None] * len(jobs)  # stores exact path segments & resistor placement!

    def rm_job(j):
        if job_cells[j]:
            net = jobs[j][1]
            for cell in job_cells[j]:
                d = occ.get(cell)
                if d and net in d:
                    d[net] -= 1
                    if d[net] <= 0:
                        del d[net]
                    if not d:
                        del occ[cell]
            job_cells[j] = None
            job_data[j] = None

    def add_job(j, cells, data):
        net = jobs[j][1]
        job_cells[j] = cells
        job_data[j] = data
        for cell in cells:
            d = occ.setdefault(cell, {})
            d[net] = d.get(net, 0) + 1

    DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1)]

    def route_job(j, pres):
        rm_job(j)
        kind, net, starts, tgts = jobs[j]
        tset = set(tgts)
        txs = [t[0] for t in tgts]
        tys = [t[1] for t in tgts]
        tx_lo, tx_hi, ty_lo, ty_hi = min(txs), max(txs), min(tys), max(tys)

        def h(x, y):
            dx = 0 if tx_lo <= x <= tx_hi else min(abs(x - tx_lo), abs(x - tx_hi))
            dy = 0 if ty_lo <= y <= ty_hi else min(abs(y - ty_lo), abs(y - ty_hi))
            return dx + dy

        def bcost(x, y):
            if (x, y) in fixed_back and fixed_back[(x, y)] != net:
                return 1e9
            d = occ.get((x, y, 0), {})
            others = sum(1 for k in d if k != net)
            if net in d and others == 0:
                return 0.05
            return 1.0 + others * pres + hist.get((x, y, 0), 0.0) * (1.0 + others * 3.0)

        def fcost(x, y):
            d = occ.get((x, y, 1), {})
            others = sum(d.values())
            return 2.0 + others * pres + hist.get((x, y, 1), 0.0) * (1.0 + others * 3.0)

        r0 = 0 if kind == "res" else 1
        pq = []
        best = {}
        parent = {}
        for s in starts:
            st = (s[0], s[1], r0)
            best[st] = 0.0
            heapq.heappush(pq, (h(s[0], s[1]), 0.0, st))

        found = None
        while pq:
            _f, g, st = heapq.heappop(pq)
            if g > best.get(st, 1e18):
                continue
            x, y, ru = st
            if ru == 1 and (x, y) in tset:
                found = st
                break

            for dx, dy in DIRS:
                nx, ny = x + dx, y + dy
                if not (0 <= nx < COLS and 0 <= ny < ROWS):
                    continue
                if (nx, ny) in pin_net and (nx, ny) not in tset and pin_net[(nx, ny)] != net:
                    continue
                cc = bcost(nx, ny)
                if cc >= 1e8:
                    continue
                ng = g + cc
                nst = (nx, ny, ru)
                if ng < best.get(nst, 1e18):
                    best[nst] = ng
                    parent[nst] = (st, None)
                    heapq.heappush(pq, (ng + h(nx, ny), ng, nst))

            # Place 4-hole collector resistor R_c (span=3, horiz OR vert!) as a natural bridge!
            if ru == 0 and (x, y) not in front_blocked and (x, y) not in pin_net:
                for dx, dy in DIRS:
                    ex, ey = x + 3 * dx, y + 3 * dy
                    if not (0 <= ex < COLS and 0 <= ey < ROWS):
                        continue
                    if (ex, ey) in front_blocked or (ex, ey) in pin_net:
                        continue
                    m1 = (x + dx, y + dy)
                    m2 = (x + 2 * dx, y + 2 * dy)
                    if m1 in front_blocked or m2 in front_blocked:
                        continue
                    ec = bcost(ex, ey)
                    if ec >= 1e8:
                        continue
                    rc = fcost(x, y) + fcost(*m1) + fcost(*m2) + fcost(ex, ey) + ec
                    ng = g + rc
                    nst = (ex, ey, 1)
                    if ng < best.get(nst, 1e18):
                        best[nst] = ng
                        parent[nst] = (st, ((x, y), (ex, ey), m1, m2))
                        heapq.heappush(pq, (ng + h(ex, ey), ng, nst))

        if found is None:
            raise RuntimeError(f"Blocked job {j}: {net}")

        # Reconstruct exact back segments & resistor placement!
        b_cells = set()
        f_cells = []
        seg_after = []   # after resistor (LED_K net)
        seg_before = []  # before resistor (Q_C net)
        r_pos = None
        cur = found
        cur_seg = [(cur[0], cur[1])]
        b_cells.add((cur[0], cur[1], 0))
        while cur in parent:
            prev, rinfo = parent[cur]
            if rinfo is not None:
                p1, p2, m1, m2 = rinfo
                r_pos = (p1, p2)
                seg_after = list(reversed(cur_seg))
                cur_seg = [p1]
                for fp in (p1, m1, m2, p2):
                    f_cells.append((fp[0], fp[1], 1))
                b_cells.add((p1[0], p1[1], 0))
                b_cells.add((p2[0], p2[1], 0))
            else:
                cur_seg.append((prev[0], prev[1]))
                b_cells.add((prev[0], prev[1], 0))
            cur = prev
        seg_before = list(reversed(cur_seg))
        add_job(j, list(b_cells) + f_cells, (seg_before, r_pos, seg_after))

    rng = random.Random(seed)
    for j in range(len(jobs)):
        route_job(j, 4.0)

    for it in range(1, max_iters + 1):
        ov = [c for c, d in occ.items() if len(d) > 1 or (c[2] == 1 and sum(d.values()) > 1)]
        if not ov:
            # Build complete component list (add R8..R17!) and complete back polylines!
            all_components = list(components)
            back_polys = list(fixed_polys)
            for j, (kind, net, _, _) in enumerate(jobs):
                seg_before, r_pos, seg_after = job_data[j]
                if kind == "wire":
                    if len(seg_before) >= 2:
                        back_polys.append((net, seg_before))
                else:
                    idx = int(net[2:])  # 1..10 -> R8..R17
                    p1, p2 = r_pos
                    all_components.append(dict(
                        id=f"R{7+idx}", kind="RES", value="1k",
                        pins={"1": (p1[0], p1[1], f"Q{idx}_C"), "2": (p2[0], p2[1], f"LED{idx}_K")},
                    ))
                    if len(seg_before) >= 2:
                        back_polys.append((f"Q{idx}_C", seg_before))
                    if len(seg_after) >= 2:
                        back_polys.append((f"LED{idx}_K", seg_after))
            return all_components, back_polys, it

        for c in ov:
            hist[c] = hist.get(c, 0.0) + 2.5
        bad_j = [j for j in range(len(jobs)) if any(len(occ.get(c, {})) > 1 or (c[2] == 1 and sum(occ.get(c, {}).values()) > 1) for c in job_cells[j])]
        rng.shuffle(bad_j)
        for j in bad_j:
            route_job(j, 4.0 + it * 4.0)

    raise RuntimeError("Failed to converge to 0 front jumpers & 0 back crossings")


def verify_strict_0j_drc(components, back_polys):
    """Independent mathematical DRC: 0 front jumpers, 0 back crossings, 0 front overlaps,
    SW1=4x3, CHV31 8-col PCB clearance, 5mm LED dome halo clearance, 56/56 nets connected!"""
    assert len(components) == 66, f"Expected 66 components, got {len(components)}"
    pin_net = {}
    nets = {}
    front_bodies = {}

    for c in components:
        cid = c["id"]
        xs = [p[0] for p in c["pins"].values()]
        ys = [p[1] for p in c["pins"].values()]
        if c["kind"] == "RES":
            pts = list(c["pins"].values())
            (x1, y1, _), (x2, y2, _) = pts[0], pts[1]
            span = abs(x2 - x1) + abs(y2 - y1)
            assert (x1 == x2 or y1 == y2) and span == 3, f"{cid} not 4-hole (span=3): {pts}"
        elif c["kind"] == "SW4":
            assert (max(xs) - min(xs), max(ys) - min(ys)) == (2, 3), f"SW1 not 3x4: {xs}, {ys}"
        for k, (x, y, net) in c["pins"].items():
            assert 0 <= x < COLS and 0 <= y < ROWS, f"{cid}.{k} OOB"
            assert (x, y) not in pin_net, f"Pin collision at {(x,y)}"
            pin_net[(x, y)] = net
            if not net.startswith("NC_"):
                nets.setdefault(net, []).append((cid, k, x, y))
        # Verify ZERO front-side physical component body overlaps (including CHV31 PCB & LED dome guard!)
        if c["kind"] == "BUZZER":
            body = [(x, y) for x in range(c["meta"]["x0"], c["meta"]["x1"] + 1)
                    for y in range(c["meta"]["y0"], c["meta"]["y1"] + 1)]
        elif c["kind"] == "NPN":
            # Tight 2x2 right-triangle: literally just its 3 adjacent pin holes!
            body = [(x, y) for (x, y, _) in c["pins"].values()]
        elif c["kind"] == "HEADER8":
            # P1 at x=47 + CHV31 green PCB overhang extending right to x=53 (y=9..16)
            body = [(x, y) for x in range(47, 54) for y in range(9, 17)]
        elif c["kind"] == "LED" and cid != "LED11":
            lx = xs[0]
            body = [(gx, gy) for gx in (lx - 1, lx, lx + 1) for gy in range(min(ys), max(ys) + 1)]
        else:
            body = [(x, y) for x in range(min(xs), max(xs) + 1)
                    for y in range(min(ys), max(ys) + 1)]
        for pt in body:
            assert pt not in front_bodies, f"FRONT BODY COLLISION at {pt}: {front_bodies[pt]} vs {cid}"
            front_bodies[pt] = cid

    # Verify BACK SIDE has LITERALLY ZERO CROSSINGS (every grid hole <= 1 net!)
    back_owner = dict(pin_net)
    adj = {}
    for net, nodes in back_polys:
        for a, b in zip(nodes, nodes[1:]):
            assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1, f"Non-unit step {a}->{b}"
            for pt in (a, b):
                if pt in back_owner and back_owner[pt] != net:
                    raise AssertionError(f"BACK CROSSING/SHORT at {pt}: {back_owner[pt]} vs {net}")
                back_owner[pt] = net
            adj.setdefault(net, {}).setdefault(a, set()).add(b)
            adj.setdefault(net, {}).setdefault(b, set()).add(a)

    # Account for SW1's built-in internal copper strips (1-2 shorted for VCC, 3-4 shorted for KEY_OUT)
    sw = next(c for c in components if c["id"] == "SW1")
    for p_a, p_b, net in [("1", "2", "VCC"), ("3", "4", "KEY_OUT")]:
        a = sw["pins"][p_a][:2]
        b = sw["pins"][p_b][:2]
        adj.setdefault(net, {}).setdefault(a, set()).add(b)
        adj.setdefault(net, {}).setdefault(b, set()).add(a)

    # Verify 100% BFS electrical connectivity across ALL 58 active nets!
    for net, members in nets.items():
        assert len(members) >= 2, f"Floating net {net}"
        pts = [(x, y) for (_, _, x, y) in members]
        seen = {pts[0]}
        st = [pts[0]]
        g = adj.get(net, {})
        while st:
            u = st.pop()
            for v in g.get(u, ()):
                if v not in seen:
                    seen.add(v)
                    st.append(v)
        missing = [m for m in members if (m[2], m[3]) not in seen]
        if missing:
            raise AssertionError(f"UNCONNECTED NET {net}: missing {missing}")

    return len(back_owner), len(nets)


def setup_landscape_axes(ax, title: str, mirrored: bool = False):
    ax.set_xlim(-1.4, COLS + 0.9)
    ax.set_ylim(ROWS + 0.8, -1.6)
    ax.set_aspect("equal")
    ax.axis("off")

    bg_col = "#FFFFFF" if not mirrored else "#F1F8E9"
    edge_col = "#2E7D32" if not mirrored else "#1B5E20"
    board = patches.FancyBboxPatch(
        (-0.65, -0.65), COLS + 0.3, ROWS + 0.3,
        boxstyle="round,pad=0.1,rounding_size=0.4",
        linewidth=1.8, edgecolor=edge_col, facecolor=bg_col, zorder=0
    )
    ax.add_patch(board)

    def mx(x):
        return (COLS - 1 - x) if mirrored else x

    for x in range(0, COLS, 5):
        ax.plot([mx(x), mx(x)], [-0.4, ROWS - 0.6], color="#E0E0E0", lw=0.55, ls="--", zorder=1)
    for y in range(0, ROWS, 5):
        ax.plot([-0.4, COLS - 0.6], [y, y], color="#E0E0E0", lw=0.55, ls="--", zorder=1)

    xs = [x for x in range(COLS) for _ in range(ROWS)]
    ys = [y for x in range(COLS) for y in range(ROWS)]
    ax.scatter(xs, ys, s=9, color="#B0BEC5", zorder=2, linewidths=0)

    for x in range(COLS):
        px = mx(x)
        blk_col = "#263238" if x < 26 else ("#1565C0" if x < 52 else "#C62828")
        ax.text(px, -1.02, col_letter(x), ha="center", va="center",
                fontsize=6.8, fontweight="bold", color=blk_col)

    for x in range(COLS):
        if (x + 1) % 2 == 1 or x in (0, 25, 26, 51, 52, 53):
            ax.text(mx(x), ROWS + 0.25, str(x + 1), ha="center", va="center",
                    fontsize=5.8, color="#78909C")

    for y in range(ROWS):
        ax.text(-0.95, y, row_label(y), ha="right", va="center",
                fontsize=6.8, fontweight="bold", color="#263238")
        ax.text(COLS - 0.05, y, row_label(y), ha="left", va="center",
                fontsize=6.0, color="#78909C")

    ax.set_title(title, fontsize=13.2, fontweight="bold", pad=12, color="#1A237E")


def draw_back_tracks(ax, back_polys, mirrored=False):
    def mx(x):
        return (COLS - 1 - x) if mirrored else x

    for net, nodes in back_polys:
        col = net_color(net)
        lw = 2.3 if net in ("VCC", "GND") else 1.8
        xs = [mx(x) for x, _ in nodes]
        ys = [y for _, y in nodes]
        ax.plot(xs, ys, color=col, lw=lw, alpha=0.92, zorder=3.6,
                solid_capstyle="round", solid_joinstyle="round")
        ax.scatter(xs, ys, s=11 if mirrored else 7, color=col, alpha=0.88, zorder=3.9, linewidths=0)


def draw_components_landscape(ax, components, mirrored=False, alpha=1.0, show_values=True):
    def mx(x):
        return (COLS - 1 - x) if mirrored else x

    # Five-pointed star outline (spatial order)
    leds = sorted([c for c in components if c["id"].startswith("LED") and c["id"] != "LED11"],
                  key=lambda c: c["meta"]["slot"])
    star_x = [mx(c["meta"]["cx"]) for c in leds] + [mx(leds[0]["meta"]["cx"])]
    star_y = [c["meta"]["cy"] for c in leds] + [leds[0]["meta"]["cy"]]
    ax.plot(star_x, star_y, color="#FF8F00", lw=1.5, ls="--", alpha=0.6 * alpha, zorder=2.5)

    for c in components:
        cid = c["id"]
        kind = c["kind"]
        val = c["value"]
        pins = c["pins"]

        for pname, (px0, py, net) in pins.items():
            px = mx(px0)
            pad_col = "#D32F2F" if net == "VCC" else ("#212121" if net == "GND" else "#1976D2")
            ax.scatter([px], [py], s=28, color=pad_col, edgecolor="white",
                       linewidths=0.6, alpha=alpha, zorder=6.5)

        if kind == "RES":
            (x1, y1, _), (x2, y2, _) = list(pins.values())
            x1, x2 = mx(x1), mx(x2)
            xm, ym = (x1 + x2) / 2, (y1 + y2) / 2
            ax.plot([x1, x2], [y1, y2], color="#795548", lw=1.3, alpha=alpha, zorder=5.2)
            if y1 == y2:
                rect = patches.FancyBboxPatch(
                    (min(x1, x2) + 0.55, y1 - 0.34), 1.9, 0.68,
                    boxstyle="round,pad=0.04,rounding_size=0.18",
                    facecolor="#FFE0B2", edgecolor="#E65100", lw=0.95, alpha=alpha, zorder=5.5
                )
                rot = 0
            else:
                rect = patches.FancyBboxPatch(
                    (x1 - 0.34, min(y1, y2) + 0.55), 0.68, 1.9,
                    boxstyle="round,pad=0.04,rounding_size=0.18",
                    facecolor="#FFE0B2", edgecolor="#E65100", lw=0.95, alpha=alpha, zorder=5.5
                )
                rot = 90
            ax.add_patch(rect)
            if show_values:
                num = int(cid[1:])
                lbl = f"{cid}" if 8 <= num <= 27 else f"{cid} {val}"
                ax.text(xm, ym, lbl, ha="center", va="center", rotation=rot,
                        fontsize=5.1, fontweight="bold", color="#4E342E", alpha=alpha, zorder=7)

        elif kind == "DIODE":
            ax0, ay_, _ = pins["A"]
            kx0, ky, _ = pins["K"]
            ax_, kx = mx(ax0), mx(kx0)
            xm, ym = (ax_ + kx) / 2, (ay_ + ky) / 2
            ax.plot([ax_, kx], [ay_, ky], color="#5D4037", lw=1.3, alpha=alpha, zorder=5.2)
            if ay_ == ky:
                rect = patches.Rectangle(
                    (min(ax_, kx) + 0.65, ay_ - 0.32), 1.7, 0.64,
                    facecolor="#FFCCBC", edgecolor="#BF360C", lw=0.95, alpha=alpha, zorder=5.5
                )
                ax.add_patch(rect)
                band_x = (kx - 0.9) if kx > ax_ else (kx + 0.65)
                ax.add_patch(patches.Rectangle(
                    (band_x, ay_ - 0.32), 0.25, 0.64,
                    facecolor="#212121", edgecolor="none", alpha=alpha, zorder=5.8
                ))
                if show_values:
                    arrow = "←K" if kx < ax_ else "K→"
                    ax.text(xm, ay_ - 0.5, f"{cid}({arrow})", ha="center", va="bottom",
                            fontsize=5.1, fontweight="bold", color="#BF360C", alpha=alpha, zorder=7)
            else:
                rect = patches.Rectangle(
                    (ax_ - 0.32, min(ay_, ky) + 0.65), 0.64, 1.7,
                    facecolor="#FFCCBC", edgecolor="#BF360C", lw=0.95, alpha=alpha, zorder=5.5
                )
                ax.add_patch(rect)
                band_y = (ky - 0.9) if ky > ay_ else (ky + 0.65)
                ax.add_patch(patches.Rectangle(
                    (ax_ - 0.32, band_y), 0.64, 0.25,
                    facecolor="#212121", edgecolor="none", alpha=alpha, zorder=5.8
                ))
                if show_values:
                    arrow = "↓K" if ky > ay_ else "↑K"
                    ax.text(xm, ym, f"{cid}{arrow}", ha="center", va="center", rotation=90,
                            fontsize=4.6, fontweight="bold", color="#BF360C", alpha=alpha, zorder=7)

        elif kind in ("DIP8", "DIP16_V"):
            xs = [mx(p[0]) for p in pins.values()]
            ys = [p[1] for p in pins.values()]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            rect = patches.Rectangle(
                (x0 + 0.25, y0 - 0.35), (x1 - x0) - 0.5, (y1 - y0) + 0.7,
                facecolor="#37474F", edgecolor="#102027", lw=1.2, alpha=0.82 * alpha, zorder=5.5
            )
            ax.add_patch(rect)
            notch = patches.Arc(((x0 + x1) / 2, y0 - 0.35), 0.9, 0.6,
                                theta1=0, theta2=180, color="white", lw=1.2, zorder=6)
            ax.add_patch(notch)
            if show_values:
                ax.text((x0 + x1) / 2, (y0 + y1) / 2, f"{cid}\n{val}",
                        ha="center", va="center", fontsize=5.8, fontweight="bold",
                        color="white", alpha=alpha, zorder=7)
                p1x, p1y, _ = pins["1"]
                top_r_k = "8" if kind == "DIP8" else "16"
                prx, pry, _ = pins[top_r_k]
                in_off = -0.55 if mirrored else 0.55
                ax.text(mx(p1x) + in_off, p1y, "1",
                        ha="center", va="center", fontsize=4.8, fontweight="bold",
                        color="#CFD8DC", alpha=alpha, zorder=7)
                ax.text(mx(prx) - in_off, pry, top_r_k,
                        ha="center", va="center", fontsize=4.8, fontweight="bold",
                        color="#CFD8DC", alpha=alpha, zorder=7)

        elif kind == "NPN":
            ex, ey, _ = pins["E"]
            bx, by, _ = pins["B"]
            cx, cy, _ = pins["C"]
            ex, bx, cx = mx(ex), mx(bx), mx(cx)
            tri = patches.Polygon(
                [(cx, cy), (bx, by), (ex, ey)],
                closed=True, facecolor="#90A4AE", edgecolor="#263238",
                lw=1.0, alpha=0.84 * alpha, zorder=5.3
            )
            ax.add_patch(tri)
            # Thick black bar indicating S9014 flat face toward NE (右上45°, on the B corner side!)
            dx_f = -0.22 if mirrored else 0.22
            ax.plot([cx + dx_f * 0.4, ex + dx_f * 1.1], [cy - 0.28, ey - 0.12],
                    color="#000000", lw=1.7, alpha=alpha, zorder=5.8)
            if show_values:
                ax.text(cx, cy - 0.28, "C", ha="center", va="bottom", fontsize=4.3, color="#C62828", alpha=alpha, zorder=7)
                ax.text(bx, by - 0.28, "B", ha="center", va="bottom", fontsize=4.3, color="#1565C0", alpha=alpha, zorder=7)
                ax.text(ex, ey + 0.28, "E", ha="center", va="top", fontsize=4.3, color="#212121", alpha=alpha, zorder=7)
                lbl_x = cx + (0.45 if mirrored else -0.45)
                ax.text(lbl_x, (cy + ey) / 2 + 0.15, cid,
                        ha="left" if mirrored else "right", va="center",
                        fontsize=4.5, fontweight="bold", color="#1A237E", alpha=alpha, zorder=7,
                        bbox=dict(boxstyle="round,pad=0.04", fc="white", ec="none", alpha=0.78 * alpha))

        elif kind == "LED":
            px, py, _ = pins["+"]
            nx, ny, _ = pins["-"]
            px, nx = mx(px), mx(nx)
            cx, cy = mx(c["meta"]["cx"]), c["meta"]["cy"]
            col = c["meta"]["color_hex"]
            circ = patches.Circle((cx, cy), 0.9, facecolor=col, edgecolor="#37474F",
                                  lw=1.1, alpha=0.88 * alpha, zorder=5.5)
            ax.add_patch(circ)
            if show_values:
                ax.text(px + 0.55, py + 0.05, "+", ha="left", va="center",
                        fontsize=5.4, fontweight="bold", color="#D32F2F", alpha=alpha, zorder=7)
                ax.text(nx + 0.55, ny - 0.05, "-", ha="left", va="center",
                        fontsize=5.8, fontweight="bold", color="#212121", alpha=alpha, zorder=7)
                lbl = f"{cid}({c['meta']['color_zh']})" if cid != "LED11" else "LED11"
                if cid in ("LED5", "LED7"):
                    ax.text(cx, cy + 1.15, lbl, ha="center", va="top",
                            fontsize=5.6, fontweight="bold", color="#1A237E", alpha=alpha, zorder=7,
                            bbox=dict(boxstyle="round,pad=0.07", fc="white", ec="none", alpha=0.88 * alpha))
                else:
                    ax.text(cx, cy - 1.18, lbl, ha="center", va="bottom",
                            fontsize=5.6, fontweight="bold", color="#1A237E", alpha=alpha, zorder=7,
                            bbox=dict(boxstyle="round,pad=0.07", fc="white", ec="none", alpha=0.85 * alpha))

        elif kind == "BUZZER":
            cx, cy, r = mx(c["meta"]["cx"]), c["meta"]["cy"], c["meta"]["r"]
            x0m = min(mx(c["meta"]["x0"]), mx(c["meta"]["x1"]))
            y0m = c["meta"]["y0"]
            px, py, _ = pins["+"]
            nx, ny, _ = pins["-"]
            px, nx = mx(px), mx(nx)
            box = patches.Rectangle((x0m - 0.45, y0m - 0.45), 3.9, 3.9,
                                    facecolor="none", edgecolor="#616161", lw=0.9, ls=":", alpha=alpha, zorder=5.0)
            ax.add_patch(box)
            circ = patches.Circle((cx, cy), r, facecolor="#212121", edgecolor="#000000",
                                  lw=1.4, alpha=0.82 * alpha, zorder=5.2)
            ax.add_patch(circ)
            if show_values:
                ax.text(px + (0.45 if mirrored else -0.45), py - 0.35, "+",
                        ha="left" if mirrored else "right", va="bottom",
                        fontsize=7.2, fontweight="bold", color="#FF5252", alpha=alpha, zorder=7)
                ax.text(nx + (-0.45 if mirrored else 0.45), ny + 0.35, "-",
                        ha="right" if mirrored else "left", va="top",
                        fontsize=7.8, fontweight="bold", color="#FFFFFF", alpha=alpha, zorder=7)
                ax.text(cx, y0m + 3.6, "BUZZER1(4×4/斜紧挨2孔)", ha="center", va="top",
                        fontsize=5.2, fontweight="bold", color="#212121", alpha=alpha, zorder=7,
                        bbox=dict(boxstyle="round,pad=0.07", fc="white", ec="none", alpha=0.85 * alpha))

        elif kind == "ECAP":
            px, py, _ = pins["+"]
            nx, ny, _ = pins["-"]
            px, nx = mx(px), mx(nx)
            cx, cy = (px + nx) / 2, (py + ny) / 2
            circ = patches.Circle((cx, cy), 0.92, facecolor="#1565C0", edgecolor="#0D47A1",
                                  lw=1.0, alpha=0.84 * alpha, zorder=5.5)
            ax.add_patch(circ)
            if show_values:
                ax.text(px + (0.35 if not mirrored else -0.35), py - 0.55, "+",
                        ha="left" if not mirrored else "right",
                        fontsize=6.0, fontweight="bold", color="#D32F2F", alpha=alpha, zorder=7)
                ax.text(cx, cy, f"{cid}\n{val}", ha="center", va="center",
                        fontsize=4.6, fontweight="bold", color="white", alpha=alpha, zorder=7)

        elif kind == "CAP":
            (x1, y1, _), (x2, y2, _) = list(pins.values())
            x1, x2 = mx(x1), mx(x2)
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
            ax.plot([x1, x2], [y1, y2], color="#8D6E63", lw=1.3, alpha=alpha, zorder=5.2)
            ell = patches.Ellipse((cx, cy), 1.4, 0.7, facecolor="#D7CCC8", edgecolor="#5D4037",
                                  lw=0.95, alpha=alpha, zorder=5.5)
            ax.add_patch(ell)
            if show_values:
                ax.text(cx, cy - 0.5, f"{cid} {val}", ha="center", va="bottom",
                        fontsize=4.8, fontweight="bold", color="#4E342E", alpha=alpha, zorder=7)

        elif kind == "SW4":
            xs = [mx(p[0]) for p in pins.values()]
            ys = [p[1] for p in pins.values()]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            rect = patches.Rectangle((x0 - 0.25, y0 - 0.25), (x1 - x0) + 0.5, (y1 - y0) + 0.5,
                                     facecolor="#ECEFF1", edgecolor="#455A64", lw=1.1, alpha=alpha, zorder=5.3)
            ax.add_patch(rect)
            # Show internal vertical copper bridges (1-2 VCC, 3-4 KEY_OUT) inside 3x4 tactile switch
            p1x, p1y, _ = pins["1"]
            p2x, p2y, _ = pins["2"]
            p3x, p3y, _ = pins["3"]
            p4x, p4y, _ = pins["4"]
            ax.plot([mx(p1x), mx(p2x)], [p1y, p2y], color="#D32F2F", lw=1.4, ls="--", alpha=0.8 * alpha, zorder=5.45)
            ax.plot([mx(p3x), mx(p4x)], [p3y, p4y], color="#EF6C00", lw=1.4, ls="--", alpha=0.8 * alpha, zorder=5.45)
            btn = patches.Circle(((x0 + x1) / 2, (y0 + y1) / 2), 0.68, facecolor="#263238",
                                 edgecolor="#000000", lw=0.9, alpha=alpha, zorder=5.6)
            ax.add_patch(btn)
            if show_values:
                ax.text((x0 + x1) / 2, y0 - 0.5, "SW1(3×4,纵常通)", ha="center", va="bottom",
                        fontsize=5.0, fontweight="bold", color="#B71C1C", alpha=alpha, zorder=7,
                        bbox=dict(boxstyle="round,pad=0.06", fc="white", ec="none", alpha=0.85 * alpha))

        elif kind in ("HEADER8", "HEADER2"):
            xs = [mx(p[0]) for p in pins.values()]
            ys = [p[1] for p in pins.values()]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            rect = patches.Rectangle((x0 - 0.4, y0 - 0.4), (x1 - x0) + 0.8, (y1 - y0) + 0.8,
                                     facecolor="#424242", edgecolor="#000000", lw=1.1, alpha=0.85 * alpha, zorder=5.4)
            ax.add_patch(rect)
            if show_values:
                if kind == "HEADER8":
                    # Draw translucent dashed green outline for CHV31 voice module PCB (extends RIGHT x=47..53!)
                    bx_l = mx(53.2) if mirrored else mx(47.0)
                    bx_r = mx(47.0) if mirrored else mx(53.2)
                    pcb_box = patches.Rectangle(
                        (min(bx_l, bx_r) - 0.35, y0 - 0.45), abs(bx_r - bx_l) + 0.55, (y1 - y0) + 0.9,
                        facecolor="#C8E6C9", edgecolor="#2E7D32", lw=1.1, ls="--",
                        alpha=0.28 * alpha, zorder=4.8
                    )
                    ax.add_patch(pcb_box)
                    ax.text((bx_l + bx_r) / 2, y0 - 0.95, "CHV31语音小板(1上8下,喇叭直插白座)",
                            ha="center", va="bottom", fontsize=4.8, fontweight="bold",
                            color="#1B5E20", alpha=alpha, zorder=7,
                            bbox=dict(boxstyle="round,pad=0.07", fc="white", ec="none", alpha=0.88 * alpha))
                    pin_notes = {"1": "1:GND", "4": "4:JINWEI", "6": "6:VCC", "7": "7:SPK+", "8": "8:SPK-"}
                    for k, txt in pin_notes.items():
                        px, py, _ = pins[k]
                        pxm = mx(px)
                        ax.text(pxm + (-0.55 if mirrored else 0.55), py, txt,
                                ha="right" if mirrored else "left", va="center",
                                fontsize=4.5, fontweight="bold", color="#1B5E20", alpha=alpha, zorder=7,
                                bbox=dict(boxstyle="round,pad=0.04", fc="white", ec="none", alpha=0.82 * alpha))
                else:
                    ax.text((x0 + x1) / 2, y0 - 0.52, f"{cid}", ha="center", va="bottom",
                            fontsize=5.2, fontweight="bold", color="#C62828", alpha=alpha, zorder=7,
                            bbox=dict(boxstyle="round,pad=0.06", fc="white", ec="none", alpha=0.85 * alpha))


def render_sheets(components, back_polys, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    plt.rcParams["font.sans-serif"] = [
        "Noto Sans CJK SC", "WenQuanYi Zen Hei", "WenQuanYi Micro Hei",
        "SimHei", "DejaVu Sans"
    ]
    plt.rcParams["axes.unicode_minus"] = False

    legend_items = [
        Line2D([0], [0], color="#D32F2F", lw=2.3, label="红实线 = VCC (+5V)"),
        Line2D([0], [0], color="#212121", lw=2.3, label="黑实线 = GND (地)"),
        Line2D([0], [0], color="#EF6C00", lw=1.9, label="橙实线 = U1叮咚 / KEY_OUT / BUZ+"),
        Line2D([0], [0], color="#8E24AA", lw=1.9, label="紫实线 = U2时钟 / OUT555"),
        Line2D([0], [0], color="#00897B", lw=1.9, label="青绿实线 = JINWEI (触发CHV31播音)"),
        Line2D([0], [0], color="#1565C0", lw=1.8, label="蓝实线 = A0~A9 (U3→R18~R27)"),
        Line2D([0], [0], color="#00838F", lw=1.8, label="青实线 = Q.C→R8~R17→LED1~10 阴极"),
        Line2D([0], [0], color="#FF8F00", lw=1.5, ls="--", label="五角星顺时针顺序点亮 LED1(蓝)→…→LED10(绿) | U1左上 + U2右下 + 0跳线!"),
    ]

    # --- Sheet 1: Front Complete Design Sheet (0 FRONT WIRES, 0 BACK CROSSINGS!) ---
    fig, ax = plt.subplots(figsize=(19.2, 13.0), dpi=220)
    setup_landscape_axes(
        ax,
        "横板 9×15cm (54×33) 【U1左上 + U2右下 + 蜂鸣器居中 + 0跳线 + 0跨线】最终设计图（正面抄图版）\n"
        "(66个纯元器件无额外跳线 | SW1竖放3×4孔纵常通 | CHV31 1上8下不撞U3 | 蜂鸣器4×4居星中 | S9014紧挨3孔直角三角,平面朝右上45°: 左上C右上B右下E)",
        mirrored=False
    )
    draw_back_tracks(ax, back_polys, mirrored=False)
    draw_components_landscape(ax, components, mirrored=False, alpha=0.92, show_values=True)
    ax.legend(handles=legend_items, loc="lower center", bbox_to_anchor=(0.5, -0.115),
              ncol=2, fontsize=8.5, frameon=True, facecolor="white")

    p1 = out_dir / "perfboard_front_layout.png"
    fig.savefig(p1, bbox_inches="tight", dpi=220)
    plt.close(fig)

    # --- Sheet 2: Back-Side MIRRORED Pure Single-Layer Soldering Sheet ---
    fig, ax = plt.subplots(figsize=(19.2, 13.0), dpi=220)
    setup_landscape_axes(
        ax,
        "横板 9×15cm (54×33) 反面纯单层焊接图（已左右镜像！翻板直接全焊接，0跳线 + 0跨线！）\n"
        "(全图所有实线均在反面单层沿格点焊接，任意不同颜色线绝对0交叉；正面无需插任何额外跳线！)",
        mirrored=True
    )
    draw_back_tracks(ax, back_polys, mirrored=True)
    draw_components_landscape(ax, components, mirrored=True, alpha=0.25, show_values=True)
    ax.legend(handles=legend_items, loc="lower center", bbox_to_anchor=(0.5, -0.115),
              ncol=2, fontsize=8.5, frameon=True, facecolor="white")

    p2 = out_dir / "perfboard_back_solder.png"
    fig.savefig(p2, bbox_inches="tight", dpi=220)
    plt.close(fig)

    return p1, p2


def export_coord_table(components, out_md: Path):
    lines = [
        "# 横板 9×15 cm (54×33) 洞洞板逐孔坐标清单（U1 左上 + U2 右下 + 蜂鸣器居中 + 0 跳线终版）",
        "",
        "> * **全需求大满贯**：`U1` 在**左上**、`U2` 在**右下**、紧凑五角星与蜂鸣器居**正中**、`U3 + CHV31` 在**右上**且绝不撞机、**0 根额外正面跳线 + 0 处背面跨线**（全板仅 66 个真实元器件）。",
        "> * **关键实物细节**：`SW1`（实物 `4×3` 轻触开关）**竖放为 `3×4` 孔**，纵排 4 孔两脚内部常通（左排 `KEY_OUT`、右排 `VCC`），橙线 `BUZ_P` 从开关下方空孔 `(D1/4列, 13行)` 穿过；`P1` 为 **1 脚 GND 在上、8 脚 SPK- 在下**，CHV31 绿板向右伸出不撞 `U3`，喇叭直插模块白座。",
        "> * **坐标系**：横放绿板丝印正放（或打印纸逆时针转 90°），横列 `A1..B3`（1~54），纵行 `1..33`。",
        "",
        "| 编号 | 型号/参数 | 引脚坐标 `(列号/第几列, 行号)` | 备注 |",
        "| :--- | :--- | :--- | :--- |",
    ]
    for c in components:
        pin_desc = ", ".join(
            f"`{k}`:{coord_str(x, y)}[{net}]"
            for k, (x, y, net) in c["pins"].items()
        )
        note = ""
        if c["kind"] == "NPN":
            note = "S9014 紧挨3孔直角三角(2×2斜切一刀)，平面朝右上45°：左上C、右上直角B、右下E（E脚向右连至G2/33列GND干线）"
        elif c["kind"] == "DIP16_V":
            note = "缺口朝上(1行)：左排1~8、右排16~9（右侧距P1隔4列空气，CHV31机身向右不碰U3）"
        elif c["kind"] == "DIP8":
            note = "缺口朝上(1行)：左排1~4、右排8~5"
        elif c["kind"] == "SW4":
            note = "实物4×3轻触开关顺时针转90°竖放为3×4孔：纵排4孔两脚内部常通(右排1-2作VCC桥，BUZ_P从下方D1,13空孔穿过)"
        elif c["kind"] == "HEADER8":
            note = "1脚GND在上(10行)、8脚SPK-在下(17行)，插CHV31小板时1脚朝上、机身向右伸至板边，喇叭直插模块白座"
        elif c["kind"] == "BUZZER":
            note = "五角星正中央！正面占4×4孔(N1~Q1, 20~23行)，反面斜紧挨2孔"
        elif c["kind"] == "LED" and c["id"] != "LED11":
            note = f"五角星{c['meta']['pos_name']}（{c['meta']['color_zh']}色），上+下-"
        elif c["kind"] == "DIODE":
            note = "竖放4孔（兼作电源/地线天然跨桥，注意黑环在K端）"
        elif c["kind"] == "RES" and 8 <= int(c["id"][1:]) <= 17:
            pts = list(c["pins"].values())
            ori = "横4孔" if pts[0][1] == pts[1][1] else "竖4孔"
            note = f"集电极限流电阻({ori}，兼作天然跨线桥)"
        lines.append(f"| **{c['id']}** | {c['value']} | {pin_desc} | {note} |")

    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    repo_root = Path(__file__).resolve().parent.parent
    base = build_base_components(start_slot=8, cw=True)
    all_comps, back_polys, iters = solve_zero_front_wire(base, gap_after=6, max_iters=80, seed=7)
    n_back_holes, n_nets = verify_strict_0j_drc(all_comps, back_polys)
    p1, p2 = render_sheets(all_comps, back_polys, repo_root / "hardware")
    coord_md = repo_root / "hardware" / "perfboard_coords.md"
    export_coord_table(all_comps, coord_md)

    print(f"FINAL U1-TL + U2-BR + BUZZER-IN-STAR 0-JUMPER DRC PASSED! (converged in {iters} iters)")
    print(f"  Components: {len(all_comps)} | Front jumpers: 0 | Back crossings: 0")
    print(f"  Back occupied holes: {n_back_holes} | Active nets connected: {n_nets}/56")
    print(f"Generated:\n  - {p1}\n  - {p2}\n  - {coord_md}")


if __name__ == "__main__":
    main()
