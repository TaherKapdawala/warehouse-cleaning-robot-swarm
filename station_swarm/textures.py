"""Procedural PBR textures and signage (numpy + Pillow, no downloads).

Generated once per resolution into assets/station_textures/<res>/ and reused.
Signs use a system Japanese font when one is installed (Noto Sans CJK on most
Linux desktops) and fall back to English-only text otherwise.
"""
from __future__ import annotations

import glob
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

FONT_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
]


def _font(size):
    paths = FONT_CANDIDATES + glob.glob("/usr/share/fonts/**/*CJK*JP*.otf", recursive=True)
    for path in paths:
        if not Path(path).exists():
            continue
        for index in range(0, 12):
            try:
                f = ImageFont.truetype(path, size, index=index)
            except OSError:
                break
            name = " ".join(f.getname())
            if "JP" in name or path.endswith(".ttf"):
                return f, True
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf", size), False
    except OSError:
        return ImageFont.load_default(), False


def _noise(n, scale, rng):
    """Smooth value noise via upsampled random grid."""
    small = rng.random((max(2, n // scale), max(2, n // scale)))
    img = Image.fromarray((small * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC)
    return np.asarray(img, dtype=np.float32) / 255.0


def _save(arr, path):
    Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)).save(path)


def terrazzo(n, rng):
    """Light grey terrazzo with stone chips; 2 m tile with grout seams at the border."""
    base = np.ones((n, n, 3), np.float32) * np.array([196, 193, 186], np.float32)
    base *= (0.94 + 0.08 * _noise(n, 64, rng))[..., None]
    img = Image.fromarray(base.astype(np.uint8))
    d = ImageDraw.Draw(img)
    chips = int(n * n / 900)
    palette = [(120, 118, 112), (150, 142, 128), (90, 92, 96), (230, 228, 222), (170, 160, 140), (60, 62, 66)]
    for _ in range(chips):
        x, y = rng.integers(0, n, 2)
        r = rng.integers(1, max(2, n // 220))
        c = palette[rng.integers(len(palette))]
        d.ellipse([x - r, y - r * rng.uniform(0.5, 1.2), x + r, y + r], fill=c)
    g = max(2, n // 300)
    for k in (0, n - g):
        d.rectangle([k, 0, k + g, n], fill=(150, 148, 142))
        d.rectangle([0, k, n, k + g], fill=(150, 148, 142))
    albedo = np.asarray(img.filter(ImageFilter.GaussianBlur(0.6)), np.float32)
    # polished: mostly glossy with scuff variation (rougher along the seams)
    rough = 0.16 + 0.18 * _noise(n, 32, rng) + 0.10 * _noise(n, 8, rng)
    rough[:g * 2, :] = rough[-g * 2:, :] = 0.7
    rough[:, :g * 2] = rough[:, -g * 2:] = 0.7
    return albedo, rough * 255


def tactile(n):
    """Yellow tactile paving: linear guide bars (誘導ブロック)."""
    a = np.ones((n, n, 3), np.float32) * np.array([236, 186, 22], np.float32)
    img = Image.fromarray(a.astype(np.uint8))
    d = ImageDraw.Draw(img)
    bars = 4
    w = n // (bars * 2 + 1)
    for b in range(bars):
        x0 = w * (2 * b + 1)
        d.rounded_rectangle([x0, n * 0.06, x0 + w, n * 0.94], radius=w // 2, fill=(250, 204, 40), outline=(200, 150, 10), width=max(1, n // 256))
    return np.asarray(img, np.float32)


def stain(n, rng, kind):
    """RGBA decal for a mess type (alpha = coverage)."""
    yy, xx = np.mgrid[0:n, 0:n] / n - 0.5
    r = np.hypot(xx, yy)
    warp = _noise(n, 16, rng) * 0.22 + _noise(n, 4, rng) * 0.06
    alpha = np.clip((0.42 - r - warp + 0.14) * 9, 0, 1)
    color = {
        "liquid": (70, 42, 22), "food_spill": (150, 90, 30), "mud": (82, 64, 44),
        "footprints": (60, 50, 40), "dust": (150, 144, 132), "edge_dust": (120, 116, 108), "crumbs": (190, 150, 90),
    }[kind]
    rgb = np.ones((n, n, 3), np.float32) * np.array(color, np.float32)
    if kind in ("dust", "edge_dust"):
        alpha = alpha * (0.35 + 0.65 * _noise(n, 2, rng)) * 0.75
    if kind == "crumbs":
        speck = rng.random((n, n)) > 0.985
        alpha = np.where(speck & (alpha > 0.05), 1.0, 0.0).astype(np.float32)
        alpha = np.asarray(Image.fromarray((alpha * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(3)), np.float32) / 255
    if kind == "footprints":
        alpha = np.zeros((n, n), np.float32)
        img = Image.fromarray((alpha * 255).astype(np.uint8))
        d = ImageDraw.Draw(img)
        for k in range(6):
            cx = n * (0.2 + 0.12 * k)
            cy = n * (0.4 if k % 2 else 0.6)
            d.ellipse([cx - n * 0.035, cy - n * 0.075, cx + n * 0.035, cy + n * 0.075], fill=int(200 - 20 * k))
        alpha = np.asarray(img.filter(ImageFilter.GaussianBlur(n / 200)), np.float32) / 255
    if kind == "food_spill":
        chunks = (rng.random((n, n)) > 0.995) & (alpha > 0.3)
        rgb[chunks] = (220, 200, 160)
    return np.dstack([rgb, alpha * 255])


def sign(text_jp, text_en, w, h, bg=(24, 28, 34), fg=(255, 255, 255), accent=None):
    img = Image.new("RGB", (w, h), bg)
    d = ImageDraw.Draw(img)
    f_big, has_jp = _font(int(h * 0.42))
    f_small, _ = _font(int(h * 0.22))
    x = int(h * 0.25)
    if accent:
        d.rectangle([0, 0, int(h * 0.12), h], fill=accent)
        x += int(h * 0.12)
    if has_jp and text_jp:
        d.text((x, int(h * 0.08)), text_jp, font=f_big, fill=fg)
        d.text((x, int(h * 0.62)), text_en, font=f_small, fill=(200, 205, 210))
    else:
        d.text((x, int(h * 0.25)), text_en, font=f_big, fill=fg)
    return np.asarray(img, np.float32)


def departure_board(w, h, rng):
    img = Image.new("RGB", (w, h), (8, 10, 14))
    d = ImageDraw.Draw(img)
    f, has_jp = _font(int(h * 0.11))
    head = "発車案内  Departures" if has_jp else "DEPARTURES"
    d.text((int(w * 0.02), int(h * 0.03)), head, font=f, fill=(255, 255, 255))
    kinds = [("普通", "Local", (60, 200, 90)), ("快速", "Rapid", (255, 140, 40)), ("特急", "Ltd. Exp", (255, 70, 70))]
    dests = [("新宿", "Shinjuku"), ("横浜", "Yokohama"), ("東京", "Tokyo"), ("品川", "Shinagawa"), ("大宮", "Omiya")]
    for row in range(4):
        y = int(h * (0.22 + 0.19 * row))
        k = kinds[rng.integers(len(kinds))]
        dj, de = dests[rng.integers(len(dests))]
        hh, mm = 8, int(rng.integers(0, 59))
        line = f"{k[0] if has_jp else k[1]:<4} {hh:02d}:{mm:02d}  {dj if has_jp else de}   {int(rng.integers(1, 6))}"
        d.text((int(w * 0.02), y), line, font=f, fill=k[2])
    return np.asarray(img, np.float32)


def vending_front(w, h, rng):
    img = Image.new("RGB", (w, h), (235, 236, 240))
    d = ImageDraw.Draw(img)
    rows, cols = 4, 8
    for r_ in range(rows):
        for c in range(cols):
            x0 = int(w * (0.05 + 0.11 * c)); y0 = int(h * (0.06 + 0.13 * r_))
            col = tuple(int(v) for v in rng.integers(40, 240, 3))
            d.rounded_rectangle([x0, y0, x0 + int(w * 0.08), y0 + int(h * 0.11)], radius=4, fill=col)
            d.rectangle([x0, y0 + int(h * 0.115), x0 + int(w * 0.08), y0 + int(h * 0.125)], fill=(30, 140, 255))
    d.rectangle([int(w * 0.1), int(h * 0.7), int(w * 0.9), int(h * 0.9)], fill=(40, 44, 50))
    return np.asarray(img, np.float32)


def generate_all(out_dir: Path, res: int, seed=5):
    """Write every texture for one resolution; returns {name: path}."""
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    paths = {}

    def put(name, arr):
        p = out_dir / f"{name}.png"
        if not p.exists():
            _save(arr, p)
        paths[name] = p

    if not (out_dir / "terrazzo_albedo.png").exists():
        alb, rough = terrazzo(res, rng)
        _save(alb, out_dir / "terrazzo_albedo.png")
        _save(rough, out_dir / "terrazzo_rough.png")
    paths["terrazzo_albedo"] = out_dir / "terrazzo_albedo.png"
    paths["terrazzo_rough"] = out_dir / "terrazzo_rough.png"
    put("tactile", tactile(max(256, res // 4)))
    sres = max(256, res // 4)
    for kind in ("liquid", "food_spill", "mud", "footprints", "dust", "edge_dust", "crumbs"):
        put(f"stain_{kind}", stain(sres, rng, kind))
    sw, sh = max(512, res // 2), max(128, res // 8)
    put("sign_gates", sign("改札口", "Ticket Gates", sw, sh, bg=(20, 60, 140)))
    put("sign_exit", sign("出口", "Exit", sw, sh, bg=(250, 196, 0), fg=(20, 20, 20)))
    put("sign_p1", sign("1・2番線", "Platforms 1-2", sw, sh, accent=(60, 180, 80)))
    put("sign_p2", sign("3・4番線", "Platforms 3-4", sw, sh, accent=(240, 130, 30)))
    put("sign_p3", sign("5・6番線", "Platforms 5-6", sw, sh, accent=(40, 120, 230)))
    put("sign_store", sign("コンビニ", "Convenience Store", sw, sh, bg=(250, 250, 250), fg=(20, 120, 60), accent=(230, 60, 40)))
    put("sign_kiosk", sign("売店", "Kiosk", sw, sh, bg=(250, 250, 250), fg=(200, 40, 40)))
    put("sign_tickets", sign("きっぷうりば", "Tickets", sw, sh, bg=(20, 60, 140)))
    put("sign_waiting", sign("待合室", "Waiting Room", sw, sh, bg=(30, 34, 40)))
    put("sign_lockers", sign("コインロッカー", "Coin Lockers", sw, sh, bg=(30, 34, 40)))
    put("sign_depot", sign("清掃ロボット基地", "Cleaning Robot Depot", sw, sh, bg=(30, 34, 40), accent=(0, 190, 170)))
    put("board", departure_board(max(512, res // 2), max(160, res // 6), rng))
    put("vending", vending_front(max(256, res // 4), max(512, res // 2), rng))
    return paths
