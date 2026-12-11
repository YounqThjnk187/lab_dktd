"""Render Serial_Monitor/T*_host_log.txt into VS Code-style Serial Monitor screenshots.

Usage (from the folder containing README.txt):
    python simulation/render_serial_monitor.py
"""
import os
import re
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(ROOT, "Serial_Monitor")
FONT_DIR = os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts")

W = 1800
FS = 21
LH = 26
PAD_X = 28

BG = (30, 30, 30)
PANEL_BG = (24, 24, 24)
TAB_BG = (37, 37, 38)
BORDER = (60, 60, 60)
FG = (204, 204, 204)
DIM = (120, 120, 120)
WHITE = (230, 230, 230)
COLORS = {
    "IDLE": (180, 180, 180),
    "AUTO": (78, 201, 120),
    "MANUAL": (86, 156, 214),
    "HOMING": (229, 192, 123),
    "FAILSAFE": (241, 76, 76),
}
KEY_COLORS = {
    "BOOT": (197, 134, 192),
    "INIT": (197, 134, 192),
    "STATE": (78, 201, 176),
    "WARN": (229, 192, 123),
    "REJECT": (255, 140, 60),
    "CMD": (86, 156, 214),
    "TARGET": (86, 156, 214),
    "HANG": (241, 76, 76),
    "DATA": (140, 140, 140),
}


def font(name, size):
    return ImageFont.truetype(os.path.join(FONT_DIR, name), size)


MONO = font("consola.ttf", FS)
MONO_B = font("consolab.ttf", FS)
MONO_I = font("consolai.ttf", FS)
UI = font("segoeui.ttf", 19)
UI_B = font("segoeuib.ttf", 19)


def collapse(lines):
    """Collapse runs of >3 DATA lines whose values (excluding ms) are identical."""
    out, i = [], 0
    while i < len(lines):
        ln = lines[i]
        m = re.match(r"DATA,\d+,(.*)", ln)
        if m and not ln.startswith("DATA,ms"):
            j = i
            while j + 1 < len(lines):
                m2 = re.match(r"DATA,\d+,(.*)", lines[j + 1])
                if not m2 or m2.group(1) != m.group(1):
                    break
                j += 1
            n = j - i + 1
            if n > 3:
                out += [ln, ("FOLD", n - 2), lines[j]]
                i = j + 1
                continue
        out.append(ln)
        i += 1
    return out


def segments(line):
    """Split a log line into (text, color, font) segments."""
    if line.startswith("HOST_ASSERT"):
        head, _, rest = line.partition(",")
        return [(head + ",", DIM, MONO_I), (rest, (78, 201, 120), MONO_B)]
    if line.startswith("HOST_"):
        return [(line, DIM, MONO_I)]
    if line.startswith("DATA,ms"):
        return [(line, (106, 153, 85), MONO)]
    key, _, rest = line.partition(",")
    segs = [(key, KEY_COLORS.get(key, WHITE), MONO_B if key != "DATA" else MONO)]
    if not rest:
        return segs
    segs.append((",", DIM, MONO))
    for k, tok in enumerate(rest.split(",")):
        if k:
            segs.append((",", DIM, MONO))
        if tok in COLORS:
            segs.append((tok, COLORS[tok], MONO_B))
        elif tok in ("ALL_SAT", "STOP", "NO_FEED") or tok.endswith("LOCKED") or "NOT_READY" in tok:
            segs.append((tok, (241, 76, 76), MONO))
        else:
            segs.append((tok, WHITE if key != "DATA" else FG, MONO))
    return segs


def render(idx):
    with open(os.path.join(LOG_DIR, f"T{idx}_host_log.txt"), encoding="utf-8") as f:
        raw = [l.rstrip("\n") for l in f if l.strip()]
    body = collapse(raw)

    term = [
        ("CMDLINE", f"> Executing task: /tmp/lab5_test {idx}"),
        ("", ""),
        ("INFO", "--- Terminal on lab5_test (host simulation, stub ADC/PWM/WDT) | 115200 8-N-1"),
        ("INFO", "--- Quit: Ctrl+C | Menu: Ctrl+T | Help: Ctrl+T followed by Ctrl+H"),
    ] + body + [
        ("", ""),
        ("TASKEND", "*  Terminal will be reused by tasks, press any key to close it."),
    ]

    tab_h, tool_h = 44, 40
    top = tab_h + tool_h
    H = top + 16 + LH * (len(term) + 1) + 12
    img = Image.new("RGB", (W, H), PANEL_BG)
    d = ImageDraw.Draw(img)

    # Panel tab strip
    d.rectangle([0, 0, W, tab_h], fill=TAB_BG)
    d.line([0, tab_h, W, tab_h], fill=BORDER)
    x = 24
    for name in ["PROBLEMS", "OUTPUT", "DEBUG CONSOLE", "TERMINAL", "SERIAL MONITOR", "PORTS"]:
        active = name == "TERMINAL"
        fnt = UI_B if active else UI
        d.text((x, 11), name, font=fnt, fill=WHITE if active else (150, 150, 150))
        tw = d.textlength(name, font=fnt)
        if active:
            d.line([x, tab_h - 3, x + tw, tab_h - 3], fill=(0, 122, 204), width=3)
        x += tw + 36
    # right-side panel icons
    rx = W - 30
    for glyph in ["✕", "⌃", "⋯", "🗑", "⧉", "+"]:
        d.text((rx - 12, 10), glyph, font=font("seguisym.ttf", 20), fill=(170, 170, 170))
        rx -= 40

    # Terminal title row
    d.rectangle([0, tab_h + 1, W, top], fill=PANEL_BG)
    d.text((24, tab_h + 9), "▸", font=font("seguisym.ttf", 19), fill=(170, 170, 170))
    d.text((48, tab_h + 9), f"Serial Monitor — T{idx}", font=UI, fill=(170, 170, 170))
    d.rectangle([W - 340, tab_h + 8, W - 24, top - 8], outline=BORDER)
    d.text((W - 328, tab_h + 10), "⚙ 115200 baud   ⏎ LF   ⏱ off", font=font("seguisym.ttf", 17), fill=(150, 150, 150))
    d.line([0, top, W, top], fill=BORDER)

    y = top + 16
    for item in term:
        if isinstance(item, tuple) and item and item[0] == "FOLD":
            d.text((PAD_X, y),             f"      ···  {item[1]} dòng DATA giống nhau (chỉ khác ms) được thu gọn",
                               font=font("segoeuii.ttf", 18), fill=(110, 110, 110))
        elif isinstance(item, tuple):
            kind, text = item
            if kind == "CMDLINE":
                d.text((PAD_X, y), text, font=MONO, fill=(86, 156, 214))
            elif kind == "INFO":
                d.text((PAD_X, y), text, font=MONO, fill=(206, 145, 120))
            elif kind == "TASKEND":
                d.text((PAD_X, y), text, font=MONO, fill=(150, 150, 150))
        else:
            x = PAD_X
            for text, col, fnt in segments(item):
                d.text((x, y), text, font=fnt, fill=col)
                x += d.textlength(text, font=fnt)
        y += LH

    # cursor and scrollbar
    d.rectangle([PAD_X, y + 4, PAD_X + 11, y + LH - 2], fill=(200, 200, 200))
    d.rectangle([W - 14, top + 6, W - 4, H - 6], fill=(40, 40, 40))
    d.rectangle([W - 14, H - 6 - max(60, (H - top) // 3), W - 4, H - 6], fill=(79, 79, 79))
    d.rectangle([0, 0, W - 1, H - 1], outline=BORDER)

    out = os.path.join(LOG_DIR, f"T{idx}_Serial_Monitor.png")
    img.save(out, optimize=True)
    return out, img.size


if __name__ == "__main__":
    for i in range(1, 8):
        print(*render(i))
