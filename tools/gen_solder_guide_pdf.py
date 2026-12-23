"""
遥控器 + 智能小车 双板极简低认知负担焊接对照手册 PDF 生成器
======================================================================
直接复用已通过严格 DRC 校验的两个求解器：
  - tools/solve_perfboard_layout.py  （遥控器 · Switch-Lite 横板 54×33 · 0 背面交叉 · 4 飞线）
  - tools/solve_car_perfboard.py     （智能小车 · 竖板 33×54 · 0 背面交叉 · 4 飞线）

排版原则（专为人眼实操与 A4 打印优化）：
  - **纯白背景 + 极浅冷灰板面**（告别绿油油底色，省墨不伤眼，对比度极高）
  - **一张图占满整整一页**（横板用 A4 横版 3508×2480 @ 300DPI，竖板用 A4 竖版 2480×3508 @ 300DPI）
  - **锡线大幅加粗 + 白边描边**（粗壮饱满圆头连焊带，紧邻异网处红边黄点清晰预警）
  - **正面摆放图不画背面走线干扰**，仅突出元件框、朝向、起止坐标与排母孔位
  - **飞线示意单独占满一页**（淡化背景，只突出 4 根粗飞线与起止坐标/长度/走线面建议）
  - **8 页完整结构**：
      P1 遥控器 · 正面摆放坐标图（A4 横版）
      P2 遥控器 · 背面镜像焊接图（A4 横版）
      P3 遥控器 · 飞线示意大图（A4 横版）
      P4 遥控器 · 通断全测与防连锡表（A4 横版）
      P5 小车   · 正面摆放坐标图（A4 竖版）
      P6 小车   · 背面镜像焊接图（A4 竖版）
      P7 小车   · 飞线示意大图（A4 竖版）
      P8 小车   · 通断全测与防连锡表（A4 竖版）

输出：hardware/solder_guide_remote_and_car.pdf
"""

import math
import os
import sys
from PIL import Image, ImageDraw, ImageFont

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(TOOLS_DIR)
OUT_PDF = os.path.join(REPO_ROOT, "hardware", "solder_guide_remote_and_car.pdf")
sys.path.insert(0, TOOLS_DIR)

import solve_perfboard_layout as remote_mod
import solve_car_perfboard as car_mod

# 白底高对比度打印友好配色（保持语义与原图一致，压深过亮颜色）
PRINT_COLORS = {
    "5V":     (184, 0, 107),    # 深洋红
    "3V3":    (217, 38, 38),    # 鲜红
    "GND":    (24, 28, 36),     # 深炭黑
    "SCL":    (224, 118, 0),    # 深橙
    "SDA":    (138, 72, 16),    # 深棕
    "OL_SCL": (224, 118, 0),    # 深橙 (B6 -> OLED)
    "OL_SDA": (138, 72, 16),    # 深棕 (B7 -> OLED)
    "MP_SCL": (208, 92, 18),    # 焦橙 (B9 -> MPU)
    "MP_SDA": (110, 56, 22),    # 深咖啡 (B8 -> MPU)
    "BT_RX":  (0, 108, 210),    # 深亮蓝
    "BT_TX":  (0, 146, 158),    # 深青
    "J1_SW":  (122, 42, 196),   # 紫
    "J1_Y":   (22, 148, 62),    # 深翠绿
    "J1_X":   (78, 158, 18),    # 深草绿
    "J2_X":   (204, 28, 138),   # 玫红
    "J2_Y":   (228, 68, 108),   # 深粉红
    "J2_SW":  (72, 62, 206),    # 靛蓝
    "BEEP":   (168, 128, 0),    # 琥珀金
    "TRIG":   (12, 136, 98),    # 深孔雀绿
    "ECHO":   (32, 166, 98),    # 翠绿
    "RGB_R":  (222, 58, 36),    # 朱红
    "RGB_G":  (24, 154, 52),    # 绿
    "RGB_B":  (42, 74, 218),    # 宝蓝
    "ENA":    (134, 42, 196),   # 紫
    "ENB":    (178, 52, 198),   # 亮紫
    "IN1":    (104, 72, 36),    # 深褐
    "IN2":    (138, 98, 48),    # 褐黄
    "IN3":    (68, 96, 134),    # 钢蓝
    "IN4":    (96, 122, 164),   # 灰蓝
}

A4_LAND = (3508, 2480)  # 300 DPI A4 Landscape
A4_PORT = (2480, 3508)  # 300 DPI A4 Portrait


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


def tint(color, amount=0.86):
    return tuple(int(c + (255 - c) * amount) for c in color)


def draw_dashed_line(draw, p1, p2, color, width=8, dash=26, gap=18):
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


def draw_arrow_head(draw, p1, p2, color, size=24, width=6):
    x1, y1 = p1
    x2, y2 = p2
    ang = math.atan2(y2 - y1, x2 - x1)
    for da in (2.6, -2.6):
        ax = x2 + size * math.cos(ang + da)
        ay = y2 + size * math.sin(ang + da)
        draw.line([(x2, y2), (ax, ay)], fill=color, width=width)


def draw_legend_strip(draw, nets_order, net_desc, x1, y1, x2, y2):
    """在底部极窄色卡条内自动分列铺开全部网络色块，零额外占边。"""
    n = len(nets_order)
    cols = 5 if (x2 - x1) > 2600 else 3
    rows = math.ceil(n / cols)
    cw = (x2 - x1) / cols
    rh = (y2 - y1) / max(rows, 1)
    f_sz = max(18, min(28, int(rh * 0.54)))
    f_leg = load_font(f_sz, bold=True)
    draw.rounded_rectangle([x1 - 12, y1 - 8, x2 + 12, y2 + 8], radius=10,
                           fill=(248, 250, 252), outline=(203, 213, 225), width=2)
    for idx, net in enumerate(nets_order):
        r = idx // cols
        c = idx % cols
        px = x1 + c * cw + 8
        py = y1 + r * rh + rh / 2
        col = PRINT_COLORS[net]
        sw = max(24, int(f_sz * 1.25))
        sh = max(16, int(f_sz * 0.85))
        draw.rounded_rectangle([px, py - sh / 2, px + sw, py + sh / 2], radius=4, fill=col)
        # 简短描述，去掉括号里啰嗦尾巴以免截断
        desc = net_desc[net].replace("统一 ", "").replace("（严禁接 5V！）", "").replace("（与 L298N 共地）", "")
        txt = f"{net}  {desc}"
        draw.text((px + sw + 10, py - f_sz * 0.62), txt, fill=(24, 30, 42), font=f_leg)


def compute_grid_box(img_w, img_h, gw, gh, top_h, bot_h, side_m=66):
    # 为行列坐标留足呼吸空间
    coord_pad_x = 58
    coord_pad_y = 50
    avail_w = img_w - 2 * side_m - 2 * coord_pad_x
    avail_h = img_h - top_h - bot_h - 2 * coord_pad_y
    cell = int(min(avail_w / gw, avail_h / gh))
    board_w = gw * cell
    board_h = gh * cell
    left = (img_w - board_w) // 2
    top = top_h + coord_pad_y + (avail_h - board_h) // 2
    return cell, left, top, left + board_w, top + board_h


def draw_board_grid(draw, gw, gh, cell, ox, oy, mirror, dim=False):
    bx1, by1 = ox - int(cell * 0.42), oy - int(cell * 0.42)
    bx2, by2 = ox + gw * cell + int(cell * 0.42), oy + gh * cell + int(cell * 0.42)
    board_bg = (250, 251, 252) if dim else (243, 245, 248)
    border_c = (180, 190, 204) if dim else (30, 41, 59)
    draw.rounded_rectangle([bx1, by1, bx2, by2], radius=18, fill=board_bg,
                           outline=border_c, width=3 if dim else 5)

    def gx(x):
        col = (gw - 1 - x) if mirror else x
        return ox + col * cell + cell // 2

    def gy(y):
        return oy + y * cell + cell // 2

    # 5 格淡蓝灰辅助线
    for x in range(gw):
        if (x + 1) % 5 == 0:
            cx = gx(x)
            draw.line([(cx, by1 + 6), (cx, by2 - 6)],
                      fill=(218, 226, 236) if dim else (196, 208, 222), width=2)
    for y in range(gh):
        if (y + 1) % 5 == 0:
            cy = gy(y)
            draw.line([(bx1 + 6, cy), (bx2 - 6, cy)],
                      fill=(218, 226, 236) if dim else (196, 208, 222), width=2)

    # 孔环
    r_out = max(7, int(cell * 0.24))
    r_in = max(3, int(cell * 0.09))
    ring_fill = (232, 236, 241) if dim else (210, 217, 226)
    ring_out = (204, 212, 222) if dim else (152, 164, 178)
    hole_fill = (246, 248, 250) if dim else (255, 255, 255)
    for x in range(gw):
        for y in range(gh):
            cx, cy = gx(x), gy(y)
            draw.ellipse([cx - r_out, cy - r_out, cx + r_out, cy + r_out], fill=ring_fill, outline=ring_out, width=1)
            draw.ellipse([cx - r_in, cy - r_in, cx + r_in, cy + r_in], fill=hole_fill)

    # 清晰大号行列坐标（每逢 5 的倍数深黑加粗带淡底）
    f_ax = load_font(max(14, int(cell * 0.34)), bold=False)
    f_ax_b = load_font(max(15, int(cell * 0.37)), bold=True)
    for x in range(gw):
        cx = gx(x)
        num = x + 1
        is5 = (num % 5 == 0) or num == 1 or num == gw
        fn = f_ax_b if is5 else f_ax
        txt = str(num)
        tw = draw.textlength(txt, font=fn)
        fc = (15, 23, 42) if is5 else (100, 116, 139)
        if is5 and not dim:
            draw.rounded_rectangle([cx - tw / 2 - 4, by1 - cell * 0.62, cx + tw / 2 + 4, by1 - 6],
                                   radius=4, fill=(226, 232, 240))
            draw.rounded_rectangle([cx - tw / 2 - 4, by2 + 6, cx + tw / 2 + 4, by2 + cell * 0.62],
                                   radius=4, fill=(226, 232, 240))
        draw.text((cx - tw / 2, by1 - cell * 0.56), txt, fill=fc, font=fn)
        draw.text((cx - tw / 2, by2 + 10), txt, fill=fc, font=fn)

    for y in range(gh):
        cy = gy(y)
        num = y + 1
        is5 = (num % 5 == 0) or num == 1 or num == gh
        fn = f_ax_b if is5 else f_ax
        txt = f"{num:02d}"
        tw = draw.textlength(txt, font=fn)
        fc = (15, 23, 42) if is5 else (100, 116, 139)
        if is5 and not dim:
            draw.rounded_rectangle([bx1 - tw - 16, cy - cell * 0.25, bx1 - 6, cy + cell * 0.25],
                                   radius=4, fill=(226, 232, 240))
            draw.rounded_rectangle([bx2 + 6, cy - cell * 0.25, bx2 + tw + 16, cy + cell * 0.25],
                                   radius=4, fill=(226, 232, 240))
        draw.text((bx1 - tw - 12, cy - cell * 0.21), txt, fill=fc, font=fn)
        draw.text((bx2 + 10, cy - cell * 0.21), txt, fill=fc, font=fn)

    return bx1, by1, bx2, by2, gx, gy


def draw_comp_boxes(draw, components, gx, gy, cell, board_kind, mode):
    """mode: 'front' | 'back' | 'jumper'"""
    f_comp = load_font(max(18, int(cell * 0.42)), bold=True)
    f_small = load_font(max(15, int(cell * 0.34)), bold=True)
    f_feat = load_font(max(14, int(cell * 0.30)), bold=True)
    pad = int(cell * 0.43)

    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        nm = comp["name"]
        if mode == "front":
            outline = (30, 41, 59)
            fill = (255, 255, 255)
            w = 4
        elif mode == "back":
            outline = (100, 116, 139)
            fill = None
            w = 3
        else:  # jumper
            outline = (160, 174, 192)
            fill = (248, 250, 252)
            w = 2

        if fill is not None:
            draw.rounded_rectangle([px1 - pad, py1 - pad, px2 + pad, py2 + pad],
                                   radius=12, fill=fill, outline=outline, width=w)
        else:
            draw.rounded_rectangle([px1 - pad, py1 - pad, px2 + pad, py2 + pad],
                                   radius=12, outline=outline, width=w)

        # 关键朝向特征（只画正面与飞线页，背面尽量简洁不干扰锡线！）
        if nm == "MCU":
            ax = (px1 + px2) // 2
            draw.rounded_rectangle([ax - int(cell * 1.1), py2 + pad - int(cell * 0.3),
                                    ax + int(cell * 1.1), py2 + pad + int(cell * 0.32)],
                                   radius=6, fill=(226, 232, 240), outline=(51, 65, 85), width=2)
            t = "USB-C ↓"
            draw.text((ax - draw.textlength(t, font=f_feat) / 2, py2 + pad - int(cell * 0.2)),
                      t, fill=(15, 23, 42), font=f_feat)
            if mode == "front" and board_kind == "remote":
                t_b = "RST / PA0 (K0)"
                draw.rounded_rectangle([ax - int(cell * 1.45), py1 + int(cell * 0.40),
                                        ax + int(cell * 1.45), py1 + int(cell * 0.96)],
                                       radius=6, fill=(241, 245, 249), outline=(71, 85, 105), width=2)
                draw.text((ax - draw.textlength(t_b, font=f_feat) / 2, py1 + int(cell * 0.49)),
                          t_b, fill=(30, 41, 59), font=f_feat)
        elif nm in ("BT_CTRL", "BT_CAR"):
            ax = (px1 + px2) // 2
            ay = py1 - pad + int(cell * 0.38)
            draw.rounded_rectangle([ax - int(cell * 1.0), ay - int(cell * 0.34),
                                    ax + int(cell * 1.0), ay + int(cell * 0.28)],
                                   radius=6, fill=(254, 240, 138), outline=(161, 98, 7), width=2)
            t = "天线 ↑"
            draw.text((ax - draw.textlength(t, font=f_feat) / 2, ay - int(cell * 0.22)),
                      t, fill=(113, 63, 18), font=f_feat)
        elif nm == "OLED" and mode != "back":
            draw.rounded_rectangle([px1 - 4, py1 + int(cell * 0.6), px2 + 4, py2 + 4],
                                   radius=10, fill=(224, 242, 254), outline=(3, 105, 161), width=3)
            if mode == "front":
                t1 = "OLED 128×64"
                t2 = "文字水平正立 ↑" if board_kind == "remote" else "车速/倾角/距离"
                mx_c, my_c = (px1 + px2) // 2, (py1 + int(cell * 0.6) + py2 + 4) // 2
                draw.text((mx_c - draw.textlength(t1, font=f_comp) / 2, my_c - int(cell * 0.56)),
                          t1, fill=(12, 74, 110), font=f_comp)
                draw.text((mx_c - draw.textlength(t2, font=f_small) / 2, my_c + int(cell * 0.08)),
                          t2, fill=(3, 105, 161), font=f_small)
        elif nm in ("J1_LEFT", "J2_RIGHT") and mode != "back":
            tcx, tcy = comp["thumb_center"]
            cx_t, cy_t = gx(tcx), gy(tcy)
            r = int(cell * 3.9)
            draw.ellipse([cx_t - r, cy_t - r, cx_t + r, cy_t + r],
                         fill=(241, 245, 249) if mode == "jumper" else (226, 232, 240),
                         outline=(71, 85, 105) if mode == "front" else (160, 174, 192), width=3)
            r2 = int(cell * 2.8)
            draw.ellipse([cx_t - r2, cy_t - r2, cx_t + r2, cy_t + r2],
                         outline=(148, 163, 184), width=2)
            t = "左摇杆帽" if nm == "J1_LEFT" else "右摇杆帽"
            if mode == "front":
                draw.text((cx_t - draw.textlength(t, font=f_comp) / 2, cy_t - int(cell * 0.25)),
                          t, fill=(30, 41, 59), font=f_comp)
        elif nm == "US100" and mode != "back":
            for off in (-4.4, 4.4):
                ex = (px1 + px2) // 2 + int(off * cell)
                draw.rounded_rectangle([ex - int(cell * 2.0), py1 - pad - int(cell * 0.25),
                                        ex + int(cell * 2.0), py1 - pad + int(cell * 0.34)],
                                       radius=8, fill=(226, 232, 240), outline=(51, 65, 85), width=2)
                t = "探头 ↑"
                draw.text((ex - draw.textlength(t, font=f_feat) / 2, py1 - pad - int(cell * 0.14)),
                          t, fill=(15, 23, 42), font=f_feat)
        elif nm == "BUZZER" and mode == "front":
            if board_kind == "remote":
                draw.rounded_rectangle([px1 - 6, py1 - 8, px2 - int(cell * 0.55), py2 + 8],
                                       radius=10, fill=(226, 232, 240), outline=(51, 65, 85), width=2)
                t = "喇叭←"
                cx_b = (px1 - 6 + px2 - int(cell * 0.55)) // 2
            else:
                draw.rounded_rectangle([px1 + int(cell * 0.55), py1 - 8, px2 + 6, py2 + 8],
                                       radius=10, fill=(226, 232, 240), outline=(51, 65, 85), width=2)
                t = "喇叭→"
                cx_b = (px1 + int(cell * 0.55) + px2 + 6) // 2
            draw.text((cx_b - draw.textlength(t, font=f_feat) / 2, (py1 + py2) // 2 - int(cell * 0.18)),
                      t, fill=(15, 23, 42), font=f_feat)


def draw_comp_labels(draw, components, gx, gy, cell, bx1, bx2, mode):
    f_t = load_font(max(17, int(cell * 0.40)), bold=True)
    f_c = load_font(max(14, int(cell * 0.30)), bold=True)
    pad = int(cell * 0.43)

    for comp in components:
        x1, y1, x2, y2 = comp["body"]
        px1, px2 = sorted([gx(x1), gx(x2)])
        py1, py2 = gy(y1), gy(y2)
        lx = (px1 + px2) // 2
        nm = comp["name"]
        xs = [p[0] + 1 for p in comp["pins"]]
        ys = [p[1] + 1 for p in comp["pins"]]
        coord_txt = f"列{min(xs):02d}..{max(xs):02d}  行{min(ys):02d}" if min(ys) == max(ys) else f"列{min(xs):02d}  行{min(ys):02d}..{max(ys):02d}"
        if nm == "MCU":
            coord_txt = f"列{min(xs):02d}/{max(xs):02d}  行{min(ys):02d}..{max(ys):02d}"

        title = comp["title"].split(" (")[0].split("(")[0].strip()
        if nm == "MCU":
            title = "PY_YSU_F411 (180°倒装)"
            ly = (py1 + py2) // 2 - int(cell * 0.6)
        elif nm in ("BT_CTRL", "BT_CAR"):
            ly = (py1 + py2) // 2 - int(cell * 0.45)
        elif nm == "OLED":
            ly = py2 - int(cell * 0.55) if mode == "front" else py2 + 4
        elif nm == "MPU6500":
            ly = py1 - pad - int(cell * 0.96) if mode == "front" else py2 + pad + 6
        elif nm in ("BUZZER", "L298N_HDR", "J1_LEFT", "J2_RIGHT"):
            ly = py1 - pad - int(cell * 0.96)
        else:
            ly = py2 + pad + 6

        if mode == "back":
            tw = draw.textlength(title, font=f_c)
            lx_c = max(bx1 + tw / 2 + 8, min(bx2 - tw / 2 - 8, lx))
            draw.rounded_rectangle([lx_c - tw / 2 - 6, ly - 2, lx_c + tw / 2 + 6, ly + int(cell * 0.44)],
                                   radius=5, fill=(255, 255, 255), outline=(148, 163, 184), width=2)
            draw.text((lx_c - tw / 2, ly + 1), title, fill=(30, 41, 59), font=f_c)
        else:
            tw = max(draw.textlength(title, font=f_t), draw.textlength(coord_txt, font=f_c))
            h_box = int(cell * 0.92) if mode == "front" else int(cell * 0.50)
            lx_c = max(bx1 + tw / 2 + 12, min(bx2 - tw / 2 - 12, lx))
            bg_c = (15, 23, 42) if mode == "front" else (241, 245, 249)
            fg_t = (255, 255, 255) if mode == "front" else (71, 85, 105)
            fg_c = (254, 240, 138)
            draw.rounded_rectangle([lx_c - tw / 2 - 9, ly - 4, lx_c + tw / 2 + 9, ly + h_box],
                                   radius=7, fill=bg_c, outline=(148, 163, 184) if mode != "front" else None, width=1)
            draw.text((lx_c - draw.textlength(title, font=f_t) / 2, ly), title, fill=fg_t, font=f_t)
            if mode == "front":
                draw.text((lx_c - draw.textlength(coord_txt, font=f_c) / 2, ly + int(cell * 0.48)),
                          coord_txt, fill=fg_c, font=f_c)


def draw_pins(draw, pins, gx, gy, cell, highlight_set=None, dim_others=False):
    f_pin = load_font(max(11, int(cell * 0.25)), bold=True)
    hs_active = int(cell * 0.37)
    hs_nc = int(cell * 0.28)
    for (x, y), (_cname, lbl, net) in pins.items():
        cx, cy = gx(x), gy(y)
        is_hl = (highlight_set is not None) and ((x, y) in highlight_set)
        if dim_others and not is_hl:
            draw.rectangle([cx - hs_nc, cy - hs_nc, cx + hs_nc, cy + hs_nc],
                           fill=(241, 245, 249), outline=(203, 213, 225), width=2)
            continue
        if net:
            col = PRINT_COLORS[net]
            hs = int(cell * 0.44) if is_hl else hs_active
            fill_c = tint(col, 0.78) if is_hl else (255, 255, 255)
            draw.rectangle([cx - hs, cy - hs, cx + hs, cy + hs],
                           fill=fill_c, outline=col, width=5 if is_hl else 4)
            tw = draw.textlength(lbl, font=f_pin)
            draw.text((cx - tw / 2, cy - int(cell * 0.16)), lbl, fill=(10, 15, 25), font=f_pin)
        else:
            draw.rectangle([cx - hs_nc, cy - hs_nc, cx + hs_nc, cy + hs_nc],
                           fill=(226, 232, 240), outline=(148, 163, 184), width=2)
            tw = draw.textlength(lbl, font=f_pin)
            draw.text((cx - tw / 2, cy - int(cell * 0.16)), lbl, fill=(100, 116, 139), font=f_pin)


def render_front_page(page_size, title, sub, components, pins, gw, gh, nets_order, net_desc, board_kind, page_no, total_pages):
    img_w, img_h = page_size
    img = Image.new("RGB", page_size, (255, 255, 255))
    draw = ImageDraw.Draw(img)
    f_title = load_font(54, bold=True)
    f_sub = load_font(28)
    f_pg = load_font(26, bold=True)
    draw.text((58, 30), title, fill=(15, 23, 42), font=f_title)
    draw.text((58, 98), sub, fill=(71, 85, 105), font=f_sub)
    pg_txt = f"{page_no} / {total_pages}"
    draw.text((img_w - 60 - draw.textlength(pg_txt, font=f_pg), 42), pg_txt, fill=(100, 116, 139), font=f_pg)
    draw.line([(56, 148), (img_w - 56, 148)], fill=(203, 213, 225), width=3)

    bot_h = 190 if page_size == A4_LAND else 290
    cell, ox, oy, _, _ = compute_grid_box(img_w, img_h, gw, gh, top_h=168, bot_h=bot_h, side_m=56)
    bx1, by1, bx2, by2, gx, gy = draw_board_grid(draw, gw, gh, cell, ox, oy, mirror=False, dim=False)
    draw_comp_boxes(draw, components, gx, gy, cell, board_kind, mode="front")
    draw_pins(draw, pins, gx, gy, cell)
    draw_comp_labels(draw, components, gx, gy, cell, bx1, bx2, mode="front")

    draw_legend_strip(draw, nets_order, net_desc, 68, img_h - bot_h + 26, img_w - 68, img_h - 32)
    return img


def render_back_page(page_size, title, sub, components, pins, pidx, routed, jumpers, adj_pairs,
                     gw, gh, nets_order, net_desc, board_kind, page_no, total_pages):
    img_w, img_h = page_size
    img = Image.new("RGB", page_size, (255, 255, 255))
    draw = ImageDraw.Draw(img)
    f_title = load_font(54, bold=True)
    f_sub = load_font(28, bold=True)
    f_pg = load_font(26, bold=True)
    draw.text((58, 30), title, fill=(15, 23, 42), font=f_title)
    draw.text((58, 98), sub, fill=(185, 28, 28), font=f_sub)
    pg_txt = f"{page_no} / {total_pages}"
    draw.text((img_w - 60 - draw.textlength(pg_txt, font=f_pg), 42), pg_txt, fill=(100, 116, 139), font=f_pg)
    draw.line([(56, 148), (img_w - 56, 148)], fill=(203, 213, 225), width=3)

    bot_h = 190 if page_size == A4_LAND else 290
    cell, ox, oy, _, _ = compute_grid_box(img_w, img_h, gw, gh, top_h=168, bot_h=bot_h, side_m=56)
    bx1, by1, bx2, by2, gx, gy = draw_board_grid(draw, gw, gh, cell, ox, oy, mirror=True, dim=False)
    draw_comp_boxes(draw, components, gx, gy, cell, board_kind, mode="back")

    # **粗壮饱满连焊锡线（加白边光晕，打印超级醒目！）**
    w_line = max(14, int(cell * 0.44))
    w_halo = w_line + max(6, int(cell * 0.14))
    rc = w_line // 2 + 1
    rc_h = w_halo // 2 + 1
    for net_name, cells in routed.items():
        col = PRINT_COLORS[net_name]
        drawn = set()
        for (x, y) in cells:
            for dx, dy in ((1, 0), (0, 1)):
                nb = (x + dx, y + dy)
                if nb in cells and ((x, y), nb) not in drawn:
                    drawn.add(((x, y), nb))
                    p1, p2 = (gx(x), gy(y)), (gx(nb[0]), gy(nb[1]))
                    draw.line([p1, p2], fill=(255, 255, 255), width=w_halo)
        for (x, y) in cells:
            cx, cy = gx(x), gy(y)
            draw.ellipse([cx - rc_h, cy - rc_h, cx + rc_h, cy + rc_h], fill=(255, 255, 255))
        for (x, y) in cells:
            for dx, dy in ((1, 0), (0, 1)):
                nb = (x + dx, y + dy)
                if nb in cells:
                    draw.line([(gx(x), gy(y)), (gx(nb[0]), gy(nb[1]))], fill=col, width=w_line)
        for (x, y) in cells:
            cx, cy = gx(x), gy(y)
            draw.ellipse([cx - rc, cy - rc, cx + rc, cy + rc], fill=col)

    draw_pins(draw, pins, gx, gy, cell)

    # 紧邻防连锡点：亮黄圆 + 粗深红描边，夹缝中极度醒目！
    rj = max(9, int(cell * 0.21))
    for (x1, y1), _n1, (x2, y2), _n2, _is_root in adj_pairs:
        mx_p = (gx(x1) + gx(x2)) // 2
        my_p = (gy(y1) + gy(y2)) // 2
        draw.ellipse([mx_p - rj, my_p - rj, mx_p + rj, my_p + rj],
                     fill=(255, 230, 0), outline=(185, 28, 28), width=4)

    # 飞线落点小角标 J1..J4
    f_j = load_font(max(13, int(cell * 0.28)), bold=True)
    for jid, a, b, n, _note in jumpers:
        col = PRINT_COLORS[n]
        for sk in (a, b):
            px, py = gx(pidx[sk][0]), gy(pidx[sk][1])
            tw = draw.textlength(jid, font=f_j)
            bx_t, by_t = px + int(cell * 0.22), py - int(cell * 0.62)
            draw.rounded_rectangle([bx_t - 4, by_t - 2, bx_t + tw + 4, by_t + int(cell * 0.34)],
                                   radius=4, fill=(255, 255, 255), outline=col, width=3)
            draw.text((bx_t, by_t), jid, fill=col, font=f_j)

    draw_comp_labels(draw, components, gx, gy, cell, bx1, bx2, mode="back")
    draw_legend_strip(draw, nets_order, net_desc, 68, img_h - bot_h + 26, img_w - 68, img_h - 32)
    return img


def render_jumper_page(page_size, title, sub, components, pins, pidx, jumpers, gw, gh, board_kind, page_no, total_pages):
    img_w, img_h = page_size
    img = Image.new("RGB", page_size, (255, 255, 255))
    draw = ImageDraw.Draw(img)
    f_title = load_font(54, bold=True)
    f_sub = load_font(28)
    f_pg = load_font(26, bold=True)
    draw.text((58, 30), title, fill=(15, 23, 42), font=f_title)
    draw.text((58, 98), sub, fill=(71, 85, 105), font=f_sub)
    pg_txt = f"{page_no} / {total_pages}"
    draw.text((img_w - 60 - draw.textlength(pg_txt, font=f_pg), 42), pg_txt, fill=(100, 116, 139), font=f_pg)
    draw.line([(56, 148), (img_w - 56, 148)], fill=(203, 213, 225), width=3)

    bot_h = 310 if page_size == A4_LAND else 360
    cell, ox, oy, _, _ = compute_grid_box(img_w, img_h, gw, gh, top_h=168, bot_h=bot_h, side_m=56)
    bx1, by1, bx2, by2, gx, gy = draw_board_grid(draw, gw, gh, cell, ox, oy, mirror=False, dim=True)
    draw_comp_boxes(draw, components, gx, gy, cell, board_kind, mode="jumper")

    hl_set = {pidx[sk] for _jid, a, b, _n, _note in jumpers for sk in (a, b)}

    # 超粗飞线示意图（先画虚线，再画高亮起止焊盘，保证脚名文字不被虚线切断！）
    sk_to_label = {(x, y): f"{c['name']}.{lbl}" for c in components for x, y, lbl, _n, _s in c["pins"]}
    f_jb = load_font(max(22, int(cell * 0.48)), bold=True)
    fracs = {"J1": 0.34, "J2": 0.62, "J3": 0.50, "J4": 0.50}
    for jid, a, b, n, _note in jumpers:
        pa, pb = pidx[a], pidx[b]
        p1, p2 = (gx(pa[0]), gy(pa[1])), (gx(pb[0]), gy(pb[1]))
        col = PRINT_COLORS[n]
        draw_dashed_line(draw, p1, p2, (255, 255, 255), width=max(16, int(cell * 0.34)), dash=34, gap=22)
        draw_dashed_line(draw, p1, p2, col, width=max(10, int(cell * 0.21)), dash=34, gap=22)
        for p in (p1, p2):
            rr = int(cell * 0.58)
            draw.ellipse([p[0] - rr, p[1] - rr, p[0] + rr, p[1] + rr], outline=col, width=5)

    draw_pins(draw, pins, gx, gy, cell, highlight_set=hl_set, dim_others=True)

    for jid, a, b, n, _note in jumpers:
        pa, pb = pidx[a], pidx[b]
        p1, p2 = (gx(pa[0]), gy(pa[1])), (gx(pb[0]), gy(pb[1]))
        col = PRINT_COLORS[n]
        frac = fracs.get(jid, 0.5)
        mx_j = p1[0] + (p2[0] - p1[0]) * frac
        my_j = p1[1] + (p2[1] - p1[1]) * frac
        mm = math.hypot(pa[0] - pb[0], pa[1] - pb[1]) * 2.54
        badge = f"{jid} · {n} (≈{mm:.0f}mm)"
        tw = draw.textlength(badge, font=f_jb)
        draw.rounded_rectangle([mx_j - tw / 2 - 14, my_j - int(cell * 0.42),
                                mx_j + tw / 2 + 14, my_j + int(cell * 0.42)],
                               radius=12, fill=(255, 255, 255), outline=col, width=5)
        draw.text((mx_j, my_j), badge, fill=col, font=f_jb, anchor="mm")

    draw_comp_labels(draw, components, gx, gy, cell, bx1, bx2, mode="jumper")

    # 底部飞线清单卡片（大字号，居中对齐，一秒照焊！）
    tx1, ty1, tx2, ty2 = 68, img_h - bot_h + 22, img_w - 68, img_h - 30
    draw.rounded_rectangle([tx1, ty1, tx2, ty2], radius=14,
                           fill=(248, 250, 252), outline=(148, 163, 184), width=3)
    f_hdr = load_font(28, bold=True)
    f_row = load_font(26, bold=True)
    f_note = load_font(24)
    cols = [tx1 + 26, tx1 + 170, tx1 + 360, tx1 + 940, tx1 + 1500, tx1 + 1730] if page_size == A4_LAND else [
        tx1 + 22, tx1 + 148, tx1 + 306, tx1 + 838, tx1 + 1370, tx1 + 1560
    ]
    rh = (ty2 - ty1 - 16) / (len(jumpers) + 1)
    hy = ty1 + 8
    h_cy = hy + rh * 0.5
    for cx_h, ht in zip(cols, ["编号", "网络", "起点（模块.脚 @ 列,行）", "终点（模块.脚 @ 列,行）", "直线长", "走线面建议"]):
        draw.text((cx_h, h_cy), ht, fill=(71, 85, 105), font=f_hdr, anchor="lm")
    for i, (jid, a, b, n, note) in enumerate(jumpers, 1):
        ry = hy + i * rh
        r_cy = ry + rh * 0.5
        draw.line([(tx1 + 16, ry), (tx2 - 16, ry)], fill=(226, 232, 240), width=2)
        pa, pb = pidx[a], pidx[b]
        mm = math.hypot(pa[0] - pb[0], pa[1] - pb[1]) * 2.54
        col = PRINT_COLORS[n]
        draw.rounded_rectangle([cols[0], ry + rh * 0.16, cols[0] + 82, ry + rh * 0.84], radius=7, fill=col)
        draw.text((cols[0] + 41, r_cy), jid, fill=(255, 255, 255), font=f_row, anchor="mm")
        draw.text((cols[1], r_cy), n, fill=col, font=f_row, anchor="lm")
        draw.text((cols[2], r_cy), f"{sk_to_label[pa]}  ({pa[0]+1:02d}, {pa[1]+1:02d})", fill=(15, 23, 42), font=f_row, anchor="lm")
        draw.text((cols[3], r_cy), f"{sk_to_label[pb]}  ({pb[0]+1:02d}, {pb[1]+1:02d})", fill=(15, 23, 42), font=f_row, anchor="lm")
        draw.text((cols[4], r_cy), f"≈{mm:.0f}mm", fill=(15, 23, 42), font=f_row, anchor="lm")
        note_short = note if page_size == A4_LAND else note.replace("细绝缘线（建议贴背面固定，避开 USB-C）", "背面贴板固定")
        draw.text((cols[5], r_cy), note_short, fill=(51, 65, 85), font=f_note, anchor="lm")
    return img


def render_table_page(page_size, title, sub, components, nets, nets_order, adj_pairs, checklist, page_no, total_pages):
    img_w, img_h = page_size
    img = Image.new("RGB", page_size, (255, 255, 255))
    draw = ImageDraw.Draw(img)
    f_title = load_font(52, bold=True)
    f_sub = load_font(26)
    f_pg = load_font(26, bold=True)
    f_sec = load_font(34, bold=True)
    f_hdr = load_font(24, bold=True)
    f_cell = load_font(22)
    f_cell_b = load_font(22, bold=True)

    draw.text((58, 30), title, fill=(15, 23, 42), font=f_title)
    draw.text((58, 96), sub, fill=(71, 85, 105), font=f_sub)
    pg_txt = f"{page_no} / {total_pages}"
    draw.text((img_w - 60 - draw.textlength(pg_txt, font=f_pg), 42), pg_txt, fill=(100, 116, 139), font=f_pg)
    draw.line([(56, 148), (img_w - 56, 148)], fill=(203, 213, 225), width=3)

    is_land = page_size == A4_LAND
    if is_land:
        # 两栏布局：左 = 万用表通断全测表 + 焊前必查；右 = 黄圈防连锡复查表
        lx1, lx2 = 64, img_w // 2 - 28
        rx1, rx2 = img_w // 2 + 28, img_w - 64
        # 左上：通断全测
        y = 178
        draw.text((lx1, y), "一、空板万用表通断全测表（焊完先别插模块！）", fill=(15, 23, 42), font=f_sec)
        y += 58
        draw.rectangle([lx1, y, lx2, y + 44], fill=(241, 245, 249), outline=(203, 213, 225), width=2)
        draw.text((lx1 + 14, y + 8), "网络", fill=(51, 65, 85), font=f_hdr)
        draw.text((lx1 + 165, y + 8), "点数", fill=(51, 65, 85), font=f_hdr)
        draw.text((lx1 + 255, y + 8), "全部应导通孔位 (正面列,行)", fill=(51, 65, 85), font=f_hdr)
        y += 44
        for idx, net_name in enumerate(nets_order):
            row_h_t = 40
            if net_name == "GND" and len(nets[net_name]) == 8 and (21, 30) in nets[net_name]:
                pts = "左4点:(22,31)(05,26)(17,07)(26,01) | 右4点:(33,31)(37,04)(40,18)(46,26)"
            else:
                pts = ", ".join(f"({x+1:02d},{y_+1:02d})" for x, y_ in nets[net_name])
            if idx % 2 == 1:
                draw.rectangle([lx1, y, lx2, y + row_h_t], fill=(248, 250, 252))
            draw.line([(lx1, y + row_h_t), (lx2, y + row_h_t)], fill=(226, 232, 240), width=1)
            col = PRINT_COLORS[net_name]
            draw.rounded_rectangle([lx1 + 12, y + 8, lx1 + 34, y + 30], radius=4, fill=col)
            draw.text((lx1 + 44, y + 7), net_name, fill=col, font=load_font(20, bold=True))
            draw.text((lx1 + 178, y + 7), str(len(nets[net_name])), fill=(15, 23, 42), font=load_font(20, bold=True))
            draw.text((lx1 + 250, y + 7), pts, fill=(30, 41, 59), font=load_font(19))
            y += row_h_t

        # 左下：焊前与通电必查（紧致框体 + 矢量空心勾选框，打印笔勾超舒服！）
        y += 26
        draw.text((lx1, y), "二、焊前与通电必查清单（防烧板！）", fill=(185, 28, 28), font=f_sec)
        y += 50
        box_h = 34 + len(checklist) * 56
        draw.rounded_rectangle([lx1, y, lx2, min(img_h - 46, y + box_h)], radius=14,
                               fill=(254, 242, 242), outline=(252, 165, 165), width=3)
        cy = y + 24
        f_chk = load_font(24)
        for line in checklist:
            draw.rounded_rectangle([lx1 + 26, cy + 4, lx1 + 50, cy + 28], radius=4,
                                   fill=(255, 255, 255), outline=(185, 28, 28), width=3)
            draw.text((lx1 + 64, cy), line, fill=(69, 10, 10), font=f_chk)
            cy += 56

        # 右栏：黄圈紧邻防连锡表
        ry = 178
        draw.text((rx1, ry), f"三、黄圈紧邻防连锡复查表（共 {len(adj_pairs)} 处，测不导通！）", fill=(161, 98, 7), font=f_sec)
        ry += 58
        draw.rectangle([rx1, ry, rx2, ry + 44], fill=(254, 249, 195), outline=(234, 179, 8), width=2)
        for ox_t, ht in [(14, "#"), (82, "孔位 A"), (240, "网络 A"), (400, "孔位 B"), (558, "网络 B"), (730, "类型")]:
            draw.text((rx1 + ox_t, ry + 8), ht, fill=(113, 63, 18), font=f_hdr)
        ry += 44
        row_h = min(48, (img_h - 80 - ry) / max(len(adj_pairs), 1))
        for idx, (p1, n1, p2, n2, is_root) in enumerate(sorted(adj_pairs), 1):
            if idx % 2 == 0:
                draw.rectangle([rx1, ry, rx2, ry + row_h], fill=(255, 253, 240))
            draw.line([(rx1, ry + row_h), (rx2, ry + row_h)], fill=(226, 232, 240), width=1)
            draw.text((rx1 + 14, ry + row_h * 0.2), str(idx), fill=(71, 85, 105), font=f_cell)
            draw.text((rx1 + 82, ry + row_h * 0.2), f"({p1[0]+1:02d},{p1[1]+1:02d})", fill=(15, 23, 42), font=f_cell_b)
            draw.text((rx1 + 240, ry + row_h * 0.2), n1, fill=PRINT_COLORS[n1], font=f_cell_b)
            draw.text((rx1 + 400, ry + row_h * 0.2), f"({p2[0]+1:02d},{p2[1]+1:02d})", fill=(15, 23, 42), font=f_cell_b)
            draw.text((rx1 + 558, ry + row_h * 0.2), n2, fill=PRINT_COLORS[n2], font=f_cell_b)
            draw.text((rx1 + 730, ry + row_h * 0.2), "封装脚根" if is_root else "相邻走线", fill=(71, 85, 105), font=f_cell)
            ry += row_h
    else:
        # 竖版：上 = 通断全测表；中 = 黄圈防连锡表（双栏排开超清爽！）；下 = 安全必查
        x1, x2 = 64, img_w - 64
        y = 178
        draw.text((x1, y), "一、空板万用表通断全测表（焊完先别插模块！）", fill=(15, 23, 42), font=f_sec)
        y += 56
        draw.rectangle([x1, y, x2, y + 44], fill=(241, 245, 249), outline=(203, 213, 225), width=2)
        draw.text((x1 + 16, y + 8), "网络", fill=(51, 65, 85), font=f_hdr)
        draw.text((x1 + 200, y + 8), "点数", fill=(51, 65, 85), font=f_hdr)
        draw.text((x1 + 300, y + 8), "全部应导通孔位 (正面列,行)", fill=(51, 65, 85), font=f_hdr)
        y += 44
        for idx, net_name in enumerate(nets_order):
            pts = ", ".join(f"({x+1:02d},{y_+1:02d})" for x, y_ in nets[net_name])
            if idx % 2 == 1:
                draw.rectangle([x1, y, x2, y + 44], fill=(248, 250, 252))
            draw.line([(x1, y + 44), (x2, y + 44)], fill=(226, 232, 240), width=1)
            col = PRINT_COLORS[net_name]
            draw.rounded_rectangle([x1 + 14, y + 9, x1 + 38, y + 33], radius=4, fill=col)
            draw.text((x1 + 48, y + 8), net_name, fill=col, font=f_cell_b)
            draw.text((x1 + 215, y + 8), str(len(nets[net_name])), fill=(15, 23, 42), font=f_cell_b)
            draw.text((x1 + 300, y + 8), pts, fill=(30, 41, 59), font=f_cell)
            y += 44

        y += 38
        draw.text((x1, y), f"二、黄圈紧邻防连锡复查表（共 {len(adj_pairs)} 处，蜂鸣档逐对确认不导通！）", fill=(161, 98, 7), font=f_sec)
        y += 56
        sorted_adj = sorted(adj_pairs)
        half = math.ceil(len(sorted_adj) / 2)
        col_w = (x2 - x1 - 36) // 2
        for ci in range(2):
            cx1 = x1 + ci * (col_w + 36)
            cx2 = cx1 + col_w
            cy = y
            draw.rectangle([cx1, cy, cx2, cy + 42], fill=(254, 249, 195), outline=(234, 179, 8), width=2)
            for ox_t, ht in [(10, "#"), (64, "孔位 A"), (198, "网络"), (320, "孔位 B"), (454, "网络"), (585, "类型")]:
                draw.text((cx1 + ox_t, cy + 7), ht, fill=(113, 63, 18), font=load_font(21, bold=True))
            cy += 42
            subset = sorted_adj[ci * half:(ci + 1) * half]
            for j, (p1, n1, p2, n2, is_root) in enumerate(subset):
                idx = ci * half + j + 1
                if j % 2 == 1:
                    draw.rectangle([cx1, cy, cx2, cy + 40], fill=(255, 253, 240))
                draw.line([(cx1, cy + 40), (cx2, cy + 40)], fill=(226, 232, 240), width=1)
                f_sm = load_font(20)
                f_smb = load_font(20, bold=True)
                draw.text((cx1 + 10, cy + 8), str(idx), fill=(71, 85, 105), font=f_sm)
                draw.text((cx1 + 64, cy + 8), f"({p1[0]+1:02d},{p1[1]+1:02d})", fill=(15, 23, 42), font=f_smb)
                draw.text((cx1 + 198, cy + 8), n1, fill=PRINT_COLORS[n1], font=f_smb)
                draw.text((cx1 + 320, cy + 8), f"({p2[0]+1:02d},{p2[1]+1:02d})", fill=(15, 23, 42), font=f_smb)
                draw.text((cx1 + 454, cy + 8), n2, fill=PRINT_COLORS[n2], font=f_smb)
                draw.text((cx1 + 585, cy + 8), "脚根" if is_root else "走线", fill=(71, 85, 105), font=f_sm)
                cy += 40
        y += 42 + half * 40 + 40

        draw.text((x1, y), "三、L298N 与车载安全必查清单（防烧主控！）", fill=(185, 28, 28), font=f_sec)
        y += 56
        box_h = 44 + len(checklist) * 64
        draw.rounded_rectangle([x1, y, x2, min(img_h - 56, y + box_h)], radius=14,
                               fill=(254, 242, 242), outline=(252, 165, 165), width=3)
        cy = y + 32
        f_chk = load_font(27)
        for line in checklist:
            draw.rounded_rectangle([x1 + 28, cy + 4, x1 + 54, cy + 30], radius=4,
                                   fill=(255, 255, 255), outline=(185, 28, 28), width=3)
            draw.text((x1 + 72, cy), line, fill=(69, 10, 10), font=f_chk)
            cy += 64

    return img


def main():
    print("[1/3] 求解遥控器 (横板 54×33, 4 飞线)...")
    r_comps, r_pins, r_pidx, r_nets, r_tree, r_jumpers, r_gw, r_gh = remote_mod.build_design(11, 54, 33)
    _, _, _, r_len, r_occ, r_routed, _ = remote_mod.route_pathfinder(
        r_pins, r_pidx, r_tree, r_jumpers, r_gw, r_gh, max_iters=220
    )
    r_errs, r_adj = remote_mod.verify_drc(r_comps, r_pins, r_pidx, r_nets, r_routed, r_occ, r_jumpers)
    assert not r_errs, f"遥控器 DRC 失败: {r_errs}"
    print(f"      [PASS] 遥控器 {len(r_nets)}/{len(r_nets)} 连通, 焊点格={r_len}, 黄圈={len(r_adj)}, 飞线={len(r_jumpers)}")

    print("[2/3] 求解智能小车 (竖板 33×54, 4 飞线)...")
    c_comps, c_pins, c_pidx, c_nets, c_tree, c_jumpers, c_gw, c_gh = car_mod.build_design(11, 33, 54)
    _, _, _, c_len, c_occ, c_routed, _ = car_mod.route_pathfinder(
        c_pins, c_pidx, c_tree, c_jumpers, c_gw, c_gh, max_iters=260
    )
    c_errs, c_adj = car_mod.verify_drc(c_comps, c_pins, c_pidx, c_nets, c_routed, c_occ, c_jumpers)
    assert not c_errs, f"小车 DRC 失败: {c_errs}"
    print(f"      [PASS] 小车 19/19 连通, 焊点格={c_len}, 黄圈={len(c_adj)}, 飞线={len(c_jumpers)}")

    print("[3/3] 渲染 8 页白底超清 A4 对照 PDF...")
    total_pages = 8
    r_order = list(remote_mod.NET_DESC.keys())
    c_order = list(car_mod.NET_DESC.keys())

    r_checklist = [
        "严禁焊死任何模块！全部只焊排母/排针（焊死 1 个焊点扣 1 分）。",
        "主控 180° 贴底行 14..33（总宽 12 列/空 10 孔），顶部 5P SWD 悬空不焊排母！",
        "OLED 顶置最上行 01（左→右 GND-VCC-SCL-SDA），与主控留 1 格空隙绝不打架！",
        "独立双 I2C：OLED=B6/B7，MPU-6500=B9/B8；蜂鸣器=B5（已同步更新 main.py）。",
        "蓝牙 YSU_CTRL 天线朝上：排母在下左→右 STA - KEY - RXD - TXD - GND - 3.3V。",
        "HW-504 摇杆：左→右 GND / +5V / VRx / VRy / SW（+5V 务必接 3V3，禁接 5V！）。",
        "蜂鸣器直 3P 排母竖插：上 GND / 中 BEEP / 下 VCC（喇叭朝左空隙）。",
        "空板测 GND 分左 4 点与右 4 点各自互通，插上主控即自动合为全板统一 GND！",
        "J1/J2 飞线贴背面胶带压平；空板测完 3V3-GND 不短路再插模块；纳米胶固摇杆。",
    ]
    c_checklist = [
        "严禁焊死任何模块！全部只焊排母/排针；US-100 探头朝车头 ↑，USB-C 朝车尾 ↓。",
        "通电前务必清理 L298N +5V / GND 螺丝柱上散落的细铜丝！",
        "L298N 的 +5V/GND 只进右缘 PWR_IN（上 GND / 下 5V）给 MCU.5V，绝不碰 3V3！",
        "插电脑 USB-C 调试烧录时，先拔掉 PWR_IN 的 5V 杜邦线防止倒灌！",
        "拔掉 L298N 上 ENA 与 ENB 跳帽（ENA=B5 / ENB=A8 做 PWM，IN1..4=B15/14/13/12）。",
        "4WD 四驱并联：左两轮并接 OUT1/OUT2，右两轮并接 OUT3/OUT4（反转对调该侧两线）。",
        "蓝牙/US-100/OLED/MPU-6500/蜂鸣器均仅接 3V3（严禁误接 5V）。",
        "RGB 旋 180° 灯头朝左（上→下 GND/B/G/R）；蜂鸣器竖插（上 VCC/中 BEEP/下 GND）。",
        "空板测通（含 4 根飞线）确认 5V-3V3-GND 互不短路后再插模块；纳米胶固定车板与电池盒。",
    ]

    pages = [
        render_front_page(
            A4_LAND,
            "遥控手柄 · 正面摆放与孔位图（Top View）",
            "PY-9X15CM-2.54 横板（54×33）| OLED 顶行 01 · 主控贴底行 14..33(宽12列) · 顶5P悬空不焊排母！",
            r_comps, r_pins, r_gw, r_gh, r_order, remote_mod.NET_DESC, "remote", 1, total_pages,
        ),
        render_back_page(
            A4_LAND,
            "遥控手柄 · 背面镜像连焊图（Bottom Mirror · 0 回环）",
            "★ 翻面照焊提示：实板左右翻过来后，左边是第 54 列，右边是第 1 列！黄红点处相邻异网严禁连锡！",
            r_comps, r_pins, r_pidx, r_routed, r_jumpers, r_adj, r_gw, r_gh, r_order, remote_mod.NET_DESC, "remote", 2, total_pages,
        ),
        render_jumper_page(
            A4_LAND,
            "遥控手柄 · 飞线示意大图（仅 4 根，限 < 5 条）",
            "正面视角（元件面朝你）：焊完背面 0 交叉锡线后，对照本页只补这 4 根绝缘飞线！",
            r_comps, r_pins, r_pidx, r_jumpers, r_gw, r_gh, "remote", 3, total_pages,
        ),
        render_table_page(
            A4_LAND,
            "遥控手柄 · 通断全测、防连锡与焊前必查表",
            "PY-9X15CM-2.54 横板（54×33） | 焊完空板 + 4 根飞线，不插任何模块，用万用表蜂鸣档逐项打勾！",
            r_comps, r_nets, r_order, r_adj, r_checklist, 4, total_pages,
        ),
        render_front_page(
            A4_PORT,
            "智能小车 · 正面摆放与孔位图（Top View）",
            "竖板（33列宽×54行长 = 8.4×13.7cm）| ↑车头(US-100) · ↓车尾(USB-C) | 按标插排母！",
            c_comps, c_pins, c_gw, c_gh, c_order, car_mod.NET_DESC, "car", 5, total_pages,
        ),
        render_back_page(
            A4_PORT,
            "智能小车 · 背面镜像连焊图（Bottom Mirror）",
            "★ 翻面照焊提示：实板左右翻转后，左边是第 33 列，右边是第 1 列！黄红点处严禁连锡！",
            c_comps, c_pins, c_pidx, c_routed, c_jumpers, c_adj, c_gw, c_gh, c_order, car_mod.NET_DESC, "car", 6, total_pages,
        ),
        render_jumper_page(
            A4_PORT,
            "智能小车 · 飞线示意大图（仅 4 根，限 < 5 条）",
            "正面视角（↑车头、↓车尾）：焊完背面连焊后，对照本页只补这 4 根绝缘飞线！",
            c_comps, c_pins, c_pidx, c_jumpers, c_gw, c_gh, "car", 7, total_pages,
        ),
        render_table_page(
            A4_PORT,
            "智能小车 · 通断全测、防连锡与 L298N 安全表",
            "竖板（33×54）| 焊完空板 + 4 根飞线，不插任何模块，用万用表蜂鸣档逐项打勾！",
            c_comps, c_nets, c_order, c_adj, c_checklist, 8, total_pages,
        ),
    ]

    pages[0].save(
        OUT_PDF,
        "PDF",
        resolution=300.0,
        save_all=True,
        append_images=pages[1:],
    )
    mb = os.path.getsize(OUT_PDF) / (1024 * 1024)
    print(f"[PDF] 已生成 8 页白底超清焊接对照手册: {OUT_PDF} ({mb:.2f} MiB)")


if __name__ == "__main__":
    main()
