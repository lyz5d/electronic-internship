"""
永雏塔菲（哭哭 -> 见钱眼开 $ $）GIF -> 0.96 寸 128x64 纯白 OLED 专用 CV 提取与打包工具

生成产物：
1. preview_oled_mockup.png : 128x64 全屏实机模拟预览（白底漫画 / 黑底反显 × 哭哭 / $眼）
2. taffy_frames.bin        : 61 帧全速动画压缩包（帧间 XOR + raw deflate wbits=-10，约 16 KB）
3. main.py                 : 自包含 MicroPython 播放脚本（可直接 mp.ps1 run 在线运行，支持 PA0 切换 3 种风格）
"""

from pathlib import Path
import base64
import struct
import zlib
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageSequence

GIF_PATH = Path(r"C:\Users\LXH\Downloads\pd-image.png")
REPO_ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = REPO_ROOT / "firmware" / "09_taffy_oled_gif"
PREVIEW_DIR = REPO_ROOT / "docs" / "oled_gif_previews"

BAYER_4X4 = (
    np.array(
        [
            [0, 8, 2, 10],
            [12, 4, 14, 6],
            [3, 11, 1, 9],
            [15, 7, 13, 5],
        ],
        dtype=np.float32,
    )
    + 0.5
) / 16.0


def load_gif_frames(path: Path):
    im = Image.open(path)
    frames = []
    durations = []
    for frame in ImageSequence.Iterator(im):
        dur = frame.info.get("duration", 60)
        if dur <= 0:
            dur = 60
        rgba = frame.convert("RGBA")
        bg = Image.new("RGBA", rgba.size, (15, 15, 15, 255))
        comp = Image.alpha_composite(bg, rgba).convert("RGB")
        frames.append(comp)
        durations.append(dur)
    return frames, durations


def crop_square(img: Image.Image, margin=(0.03, 0.05, 0.03, 0.02)):
    w, h = img.size
    left = int(w * margin[0])
    top = int(h * margin[1])
    right = int(w * (1.0 - margin[2]))
    bottom = int(h * (1.0 - margin[3]))
    cropped = img.crop((left, top, right, bottom))
    cw, ch = cropped.size
    if cw > ch:
        x0 = (cw - ch) // 2
        cropped = cropped.crop((x0, 0, x0 + ch, ch))
    else:
        y0 = (ch - cw) // 2
        cropped = cropped.crop((0, y0, cw, y0 + cw))
    return cropped


def extract_manga_clean(rgb_img: Image.Image, size: int = 64):
    """
    面向纯白 1-bit OLED 的 Q 版动漫专项 CV 提取：
    - 2x 高分辨率 DoG 暗沟线稿提取 + 2x2 最大池化保边（眉毛/睫毛/发丝/嘴轮廓 1px 清晰不糊）
    - 色彩感知：青蓝色眼泪用有序 Bayer 网点表现；金黄色 $ 眼睛高亮受保护，确保 $ 符号锐利不断裂
    返回: (bits[64,64] uint8, is_money bool)
    """
    cropped = crop_square(rgb_img)
    hi = cropped.resize((size * 2, size * 2), Image.Resampling.LANCZOS)
    arr_hi = np.asarray(hi, dtype=np.float32) / 255.0
    r_hi, g_hi, b_hi = arr_hi[..., 0], arr_hi[..., 1], arr_hi[..., 2]
    luma_hi = 0.299 * r_hi + 0.587 * g_hi + 0.114 * b_hi

    luma_pil = Image.fromarray(np.clip(luma_hi * 255, 0, 255).astype(np.uint8), mode="L")
    blur_s = np.asarray(luma_pil.filter(ImageFilter.GaussianBlur(radius=1.2)), dtype=np.float32) / 255.0
    blur_l = np.asarray(luma_pil.filter(ImageFilter.GaussianBlur(radius=3.5)), dtype=np.float32) / 255.0
    line_hi = np.maximum(np.clip(blur_l - luma_hi, 0, 1) * 1.1, np.clip(blur_s - luma_hi, 0, 1) * 1.5)

    lo = cropped.resize((size, size), Image.Resampling.LANCZOS)
    arr = np.asarray(lo, dtype=np.float32) / 255.0
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]
    luma = 0.299 * r + 0.587 * g + 0.114 * b

    line_lo = line_hi.reshape(size, 2, size, 2).max(axis=(1, 3))
    min_luma_lo = luma_hi.reshape(size, 2, size, 2).min(axis=(1, 3))

    blue_excess = np.clip(b - r, 0.0, 1.0)
    pink_chroma = np.clip(r - g, 0.0, 1.0) * (1.0 - blue_excess)

    # 检测是否为“$ 眼”状态
    gold_mask = (r > 0.65) & (g > 0.50) & (b < 0.45)
    is_money = bool(gold_mask[20:48, 6:58].mean() > 0.015)

    tone = luma - 0.55 * blue_excess - 0.12 * pink_chroma
    tone = np.clip((tone - 0.18) / (0.86 - 0.18), 0.0, 1.0)

    bayer = np.tile(BAYER_4X4, (size // 4 + 1, size // 4 + 1))[:size, :size]

    # 基础高对比二值化
    bits = (tone > 0.42).astype(np.uint8)

    # 眼泪区采用细腻的有序网点（时间稳定，绝不闪烁）
    tear_mask = (tone > 0.28) & (tone <= 0.64) & (blue_excess > 0.04)
    bits[tear_mask] = (tone[tear_mask] > (0.24 + 0.46 * bayer[tear_mask])).astype(np.uint8)

    # 暗线稿强制变黑
    strong_line = (line_lo > 0.11) | (min_luma_lo < 0.26)
    bits[strong_line] = 0

    # 保护眼睛里的金黄色 $ 符号核心像素，让 $ 在 64x64 屏上绝对清晰！
    gold_core = (r > 0.72) & (g > 0.55) & (b < 0.40) & (luma > 0.55)
    bits[gold_core] = 1

    return bits, is_money


def pack_bits_hlsb(bits: np.ndarray) -> bytes:
    return np.packbits(bits.astype(np.uint8), axis=1, bitorder="big").tobytes()


def encode_xor_deflate(raw_frames: list[bytes]) -> bytes:
    """帧间 XOR 差分 + raw deflate (1KB 窗口 wbits=-10，MicroPython 流式解压极省 RAM)"""
    chunks = [raw_frames[0]]
    for i in range(1, len(raw_frames)):
        prev = raw_frames[i - 1]
        curr = raw_frames[i]
        chunks.append(bytes(a ^ b for a, b in zip(prev, curr)))
    raw_xor = b"".join(chunks)
    co = zlib.compressobj(9, zlib.DEFLATED, -10)
    return co.compress(raw_xor) + co.flush()


def save_oled_mockup(bit_frames, money_flags, out_path: Path):
    """生成 128x64 全屏 OLED 效果预览图（4x 放大）"""
    samples = [
        ("Normal - CRY (F08)", 8, False),
        ("Normal - MONEY (F34)", 34, False),
        ("DarkInvert - CRY (F08)", 8, True),
        ("DarkInvert - MONEY (F34)", 34, True),
    ]
    scale = 4
    pad = 10
    hdr = 18
    W, H = 128, 64
    sheet = Image.new("RGB", (2 * (W * scale + pad) + pad, 2 * (H * scale + hdr + pad) + pad), (20, 24, 30))
    draw = ImageDraw.Draw(sheet)

    for idx, (title, fno, inv) in enumerate(samples):
        r_i, c_i = divmod(idx, 2)
        canvas = np.zeros((H, W), dtype=np.uint8)
        b64 = bit_frames[fno]
        canvas[:, :64] = (1 - b64) if inv else b64
        # 右侧画简单模拟框
        canvas[0, 64:] = 1
        canvas[63, 64:] = 1
        canvas[:, 127] = 1
        canvas[:, 64] = 1
        img = Image.fromarray((canvas * 255).astype(np.uint8), mode="L").convert("RGB")
        # 加上文字模拟
        d2 = ImageDraw.Draw(img)
        if money_flags[fno]:
            d2.rectangle([68, 4, 123, 18], fill=(255, 255, 255))
            d2.text((74, 7), "$$$!!", fill=(0, 0, 0))
            d2.text((70, 26), "TAFFY", fill=(255, 255, 255))
            d2.text((72, 40), "RICH!", fill=(255, 255, 255))
        else:
            d2.text((72, 6), "TAFFY", fill=(255, 255, 255))
            d2.text((76, 24), "QwQ", fill=(255, 255, 255))
            d2.text((70, 44), "NO $$$", fill=(255, 255, 255))

        img = img.resize((W * scale, H * scale), Image.Resampling.NEAREST)
        x = pad + c_i * (W * scale + pad)
        y = pad + r_i * (H * scale + hdr + pad)
        draw.text((x, y), title, fill=(160, 225, 255))
        draw.rectangle([x - 1, y + hdr - 1, x + W * scale, y + hdr + H * scale], outline=(80, 100, 120))
        sheet.paste(img, (x, y + hdr))

    sheet.save(out_path)
    print(f"模拟预览图已保存: {out_path}")


def generate_micropython_player(z_data: bytes, n_frames: int, frame_ms: int, money_start: int, out_py: Path):
    """生成自包含的 MicroPython 播放器脚本（单文件直接 mp.ps1 run 即可畅玩）"""
    b64_str = base64.b64encode(z_data).decode("ascii")
    # 每 80 字符折行，方便阅读且 MicroPython 编译无压力
    lines = [f'    b"{b64_str[i:i+80]}"' for i in range(0, len(b64_str), 80)]
    b64_block = "\n".join(lines)

    code = f'''"""
永雏塔菲（哭哭 -> 见钱眼开 $ $）0.96 寸纯白 OLED 动画播放器
由 convert_gif.py 自动提取生成（{n_frames} 帧全速 64x64 动漫线稿 + 同步动态 HUD）

接线（PY_YSU_F411 SoftI2C）：
    OLED GND -> G
    OLED VCC -> 3V3
    OLED SCL -> B6
    OLED SDA -> B7

按键交互（板载 K0 / PA0）：
    单击切换 3 种显示风格：
      0: 漫画双栏模式（左侧白底黑线塔菲 + 右侧同步情绪动效）
      1: 暗黑霓虹模式（左侧黑底白线塔菲 + 右侧同步情绪动效，纯白屏最护眼）
      2: 居中纯净影院模式（塔菲居中 + 两侧同步泪滴 / $$$ 粒子特效）
"""

import binascii
import deflate
import framebuf
import gc
import io
import time
from machine import Pin, SoftI2C
from ssd1306 import SSD1306_I2C

N_FRAMES = {n_frames}
FRAME_MS = {frame_ms}
MONEY_START = {money_start}

# 帧间 XOR + raw deflate (wbits=-10) 压缩数据（{len(z_data)} bytes）
_DATA_B64 = (
{b64_block}
)


def _load_compressed():
    raw = binascii.a2b_base64(_DATA_B64)
    gc.collect()
    return raw


def draw_big_dollar(oled, cx, cy):
    """在 (cx, cy) 画一个可爱的 11x15 像素加粗 $ 符号"""
    # 竖杠
    oled.vline(cx, cy - 7, 15, 1)
    oled.vline(cx + 1, cy - 7, 15, 1)
    # S 形状
    oled.hline(cx - 4, cy - 5, 10, 1)
    oled.hline(cx - 4, cy - 4, 10, 1)
    oled.vline(cx - 4, cy - 4, 5, 1)
    oled.vline(cx - 3, cy - 4, 5, 1)
    oled.hline(cx - 4, cy, 10, 1)
    oled.hline(cx - 4, cy + 1, 10, 1)
    oled.vline(cx + 4, cy + 1, 5, 1)
    oled.vline(cx + 5, cy + 1, 5, 1)
    oled.hline(cx - 4, cy + 5, 10, 1)
    oled.hline(cx - 4, cy + 6, 10, 1)


def draw_tear_drop(oled, x, y):
    """画一个小像素泪滴"""
    oled.pixel(x, y, 1)
    oled.hline(x - 1, y + 1, 3, 1)
    oled.hline(x - 1, y + 2, 3, 1)
    oled.pixel(x, y + 3, 1)


def draw_sparkle(oled, x, y, phase):
    """画闪烁十字星"""
    if phase & 1:
        oled.hline(x - 2, y, 5, 1)
        oled.vline(x, y - 2, 5, 1)
    else:
        oled.pixel(x, y, 1)
        oled.pixel(x - 1, y - 1, 1)
        oled.pixel(x + 1, y - 1, 1)
        oled.pixel(x - 1, y + 1, 1)
        oled.pixel(x + 1, y + 1, 1)


def draw_right_hud(oled, fidx, tick):
    """在右半屏 x=64..127 绘制与塔菲表情严格同步的趣味动效"""
    is_money = fidx >= MONEY_START
    oled.rect(65, 0, 63, 64, 1)

    if not is_money:
        # 哭哭状态
        oled.text("TAFFY", 76, 5, 1)
        oled.hline(67, 15, 59, 1)

        # 颤抖的 QwQ / T_T
        dx = 1 if (tick & 2) else -1
        face = "QwQ" if (tick // 6) & 1 else "T_T"
        oled.text(face, 84 + dx, 24, 1)

        # 下落泪滴动画
        ty1 = 18 + (tick * 3) % 28
        ty2 = 18 + (tick * 3 + 14) % 28
        draw_tear_drop(oled, 73, ty1)
        draw_tear_drop(oled, 120, ty2)

        # 底部文字
        oled.hline(67, 49, 59, 1)
        oled.text("NO $$$", 72, 53, 1)
    else:
        # 见钱眼开 $ $ 状态！
        flash = (tick >> 1) & 1
        if flash:
            oled.fill_rect(67, 2, 59, 13, 1)
            oled.text("$$$!!", 76, 5, 0)
        else:
            oled.rect(67, 2, 59, 13, 1)
            oled.text("$$$!!", 76, 5, 1)

        # 弹跳大号像素 $
        dy = -2 if (tick & 2) else 2
        draw_big_dollar(oled, 96, 31 + dy)

        # 四角闪耀星星
        draw_sparkle(oled, 74, 24, tick)
        draw_sparkle(oled, 118, 26, tick + 1)
        draw_sparkle(oled, 76, 42, tick + 1)
        draw_sparkle(oled, 117, 41, tick)

        # 底部滚动/交替文字
        oled.hline(67, 49, 59, 1)
        label = "MIAO~!" if (tick // 5) & 1 else "RICH!!"
        oled.text(label, 72, 53, 1)


def draw_cinema_fx(oled, fidx, tick):
    """居中纯净影院模式两侧的粒子特效（左侧 0..31，右侧 96..127）"""
    is_money = fidx >= MONEY_START
    oled.rect(31, 0, 66, 64, 1)
    if not is_money:
        for i in range(3):
            y1 = (tick * 3 + i * 21) % 60
            y2 = (tick * 3 + i * 21 + 10) % 60
            draw_tear_drop(oled, 8 + i * 9, y1)
            draw_tear_drop(oled, 102 + i * 9, y2)
        oled.text("QwQ", 4, 28, 1)
        oled.text("QwQ", 100, 28, 1)
    else:
        # 两侧疯狂冒 $ 和星星
        dy = -2 if (tick & 2) else 2
        draw_big_dollar(oled, 15, 32 + dy)
        draw_big_dollar(oled, 112, 32 - dy)
        draw_sparkle(oled, 8, 10, tick)
        draw_sparkle(oled, 23, 52, tick + 1)
        draw_sparkle(oled, 105, 12, tick + 1)
        draw_sparkle(oled, 120, 50, tick)


def main():
    i2c = SoftI2C(scl=Pin("B6"), sda=Pin("B7"), freq=400_000)
    devs = i2c.scan()
    if 0x3C not in devs:
        raise OSError("未检测到 OLED (0x3C)，扫描结果: " + str([hex(d) for d in devs]))

    oled = SSD1306_I2C(128, 64, i2c, addr=0x3C)
    btn = Pin("A0", Pin.IN, Pin.PULL_UP)

    z_data = _load_compressed()
    print("永雏塔菲 OLED 动画启动！总帧数:", N_FRAMES, "压缩体积:", len(z_data), "B, 空闲RAM:", gc.mem_free(), "B")
    print("按板载按键 K0 (PA0) 可切换 3 种显示风格！")

    # 预分配固定缓冲区（全程零额外分配，超稳！）
    cur_buf = bytearray(512)
    diff_buf = bytearray(512)
    disp_buf = bytearray(512)
    fb_taffy = framebuf.FrameBuffer(disp_buf, 64, 64, framebuf.MONO_HLSB)

    style = 0  # 0=白底漫画双栏, 1=暗黑霓虹双栏, 2=居中影院模式
    last_btn = 1
    last_btn_ms = 0
    tick = 0

    while True:
        # 每轮循环从头流式解压，仅占 ~1.5KB RAM！
        stream = deflate.DeflateIO(io.BytesIO(z_data), deflate.RAW, 10)
        for fidx in range(N_FRAMES):
            t0 = time.ticks_ms()

            # 读取 512 字节 XOR 差分并还原当前帧
            n = stream.readinto(diff_buf)
            if n != 512:
                break
            if fidx == 0:
                cur_buf[:] = diff_buf
            else:
                for i in range(512):
                    cur_buf[i] ^= diff_buf[i]

            # 轮询按键切换风格（带 220ms 消抖）
            b = btn.value()
            if last_btn == 1 and b == 0 and time.ticks_diff(t0, last_btn_ms) > 220:
                style = (style + 1) % 3
                last_btn_ms = t0
                print("切换显示风格 ->", style)
            last_btn = b

            # 准备渲染帧（暗黑模式直接按位取反，黑底白线在纯白 OLED 上超爽）
            if style == 1:
                for i in range(512):
                    disp_buf[i] = cur_buf[i] ^ 0xFF
            else:
                disp_buf[:] = cur_buf

            oled.fill(0)
            if style == 2:
                oled.blit(fb_taffy, 32, 0)
                draw_cinema_fx(oled, fidx, tick)
            else:
                oled.blit(fb_taffy, 0, 0)
                draw_right_hud(oled, fidx, tick)
            oled.show()

            tick += 1
            elapsed = time.ticks_diff(time.ticks_ms(), t0)
            if elapsed < FRAME_MS:
                time.sleep_ms(FRAME_MS - elapsed)

        stream.close()


if __name__ == "__main__":
    main()
'''
    out_py.write_text(code, encoding="utf-8")
    print(f"MicroPython 播放器已生成: {out_py} ({out_py.stat().st_size} bytes)")


def main():
    frames, durations = load_gif_frames(GIF_PATH)
    avg_ms = int(round(sum(durations) / len(durations)))
    print(f"读取 GIF: {len(frames)} 帧, 尺寸 {frames[0].size}, 平均帧间隔 {avg_ms} ms")

    bit_frames = []
    raw_frames = []
    money_flags = []
    for f in frames:
        bits, is_money = extract_manga_clean(f, size=64)
        bit_frames.append(bits)
        raw_frames.append(pack_bits_hlsb(bits))
        money_flags.append(is_money)

    money_start = next((i for i, m in enumerate(money_flags) if m), len(frames) // 2)
    print(f"自动检测到表情切换点: 第 {money_start} 帧起进入 $ $ 眼状态")

    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    save_oled_mockup(bit_frames, money_flags, PREVIEW_DIR / "preview_oled_mockup.png")

    z_data = encode_xor_deflate(raw_frames)
    bin_path = OUT_DIR / "taffy_frames.bin"
    bin_path.write_bytes(z_data)
    print(f"压缩包已保存: {bin_path} ({len(z_data)} bytes, 原始 {len(frames) * 512} bytes, 压缩率 {len(z_data) / (len(frames) * 512) * 100:.1f}%)")

    generate_micropython_player(
        z_data=z_data,
        n_frames=len(frames),
        frame_ms=avg_ms,
        money_start=money_start,
        out_py=OUT_DIR / "main.py",
    )


if __name__ == "__main__":
    main()
