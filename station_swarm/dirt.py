"""Realistic mess decals (procedural RGBA textures) and 3D litter models.

Every stain kind has three variants so the floor never shows the same decal
twice in a row. Liquids get a coffee-ring rim, satellite droplets and splash
streaks (direction +X, so the decal can be rotated to the spill direction);
footprints are shoe soles with tread, laid along +X to follow the walker;
dust is fibrous fuzz; edge dust is a long strip that hugs walls.
Decals use alpha cutout, so the alpha fields are built with noisy edges.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from pxr import Gf, UsdGeom

from .isaac_scene import _clean, bind, box, cyl, material, sphere

KINDS = ("liquid", "food_spill", "mud", "footprints", "dust", "edge_dust", "crumbs")
VARIANTS = 3
LITTER_TYPES = ("bottle", "can", "cup", "paper", "wrapper", "receipt")


# ------------------------------------------------------------------ noise
def _vnoise(h, w, cell, rng):
    small = rng.random((max(2, h // cell + 2), max(2, w // cell + 2)))
    img = Image.fromarray((small * 255).astype(np.uint8)).resize((w, h), Image.BICUBIC)
    return np.asarray(img, np.float32) / 255.0


def _fbm(h, w, rng, base=64, octaves=4):
    out = np.zeros((h, w), np.float32)
    amp, tot = 1.0, 0.0
    cell = base
    for _ in range(octaves):
        out += amp * _vnoise(h, w, max(2, cell), rng)
        tot += amp
        amp *= 0.5
        cell = max(2, cell // 2)
    return out / tot


def _smooth(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def _rgba(rgb, alpha):
    return np.dstack([np.clip(rgb, 0, 255), np.clip(alpha * 255, 0, 255)]).astype(np.uint8)


# ------------------------------------------------------------------ stains
def liquid(n, rng, color=(62, 36, 18)):
    yy, xx = np.mgrid[0:n, 0:n].astype(np.float32) / n - 0.5
    warp = (_fbm(n, n, rng, n // 6) - 0.5) * 0.34
    # pool stretched a little along the splash direction (+X)
    r = np.hypot(xx * 0.85, yy * 1.05) + warp
    pool = _smooth(-r, -0.33, -0.28)
    rim = np.exp(-((r - 0.305) / 0.018) ** 2) * pool
    alpha = pool.copy()
    img = Image.fromarray((alpha * 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    # satellite droplets and splash streaks thrown forward
    for _ in range(int(rng.integers(18, 34))):
        a = rng.normal(0.0, 0.9)
        dist = rng.uniform(0.3, 0.47)
        cx, cy = n * (0.5 + dist * math.cos(a)), n * (0.5 + dist * math.sin(a) * 0.8)
        rr = n * rng.uniform(0.004, 0.018)
        if rng.random() < 0.35:
            ex = rr * rng.uniform(2, 4)
            d.ellipse([cx - ex, cy - rr, cx + ex, cy + rr], fill=255)
        else:
            d.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], fill=255)
    alpha = np.maximum(alpha, np.asarray(img.filter(ImageFilter.GaussianBlur(n / 400)), np.float32) / 255)
    thick = 0.55 + 0.45 * _fbm(n, n, rng, n // 10)
    base = np.array(color, np.float32)
    rgb = base[None, None, :] * (0.75 + 0.5 * thick[..., None])
    rgb = rgb * (1 - 0.45 * rim[..., None])           # darker coffee ring
    return _rgba(rgb, alpha * (0.85 + 0.15 * thick))


def mud(n, rng):
    yy, xx = np.mgrid[0:n, 0:n].astype(np.float32) / n - 0.5
    warp = (_fbm(n, n, rng, n // 5) - 0.5) * 0.45
    r = np.hypot(xx * 0.7, yy * 1.3) + warp
    alpha = _smooth(-r, -0.36, -0.22) * (0.55 + 0.45 * _fbm(n, n, rng, n // 16))
    img = Image.fromarray((alpha * 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    for k in range(4):  # tread prints dragged through the mud
        cx = n * (0.2 + 0.2 * k); cy = n * (0.42 if k % 2 else 0.58)
        _sole(d, cx, cy, n * 0.16, 230, rng)
    alpha = np.asarray(img, np.float32) / 255
    grit = (rng.random((n, n)) > 0.97) * 0.4
    rgb = np.array((78, 60, 40), np.float32)[None, None, :] * (0.7 + 0.5 * _fbm(n, n, rng, n // 12))[..., None]
    rgb = rgb * (1 - grit[..., None])
    return _rgba(rgb, alpha)


def _sole(d, cx, cy, length, fill, rng, left=True):
    """Shoe sole (pointing +X) with tread gaps, drawn into an alpha image."""
    w = length * 0.36
    d.ellipse([cx - length * 0.1, cy - w * 0.55, cx + length * 0.5, cy + w * 0.55], fill=fill)   # forefoot
    d.ellipse([cx - length * 0.5, cy - w * 0.42, cx - length * 0.12, cy + w * 0.42], fill=fill)  # heel
    d.rectangle([cx - length * 0.2, cy - w * 0.3, cx + 0.0, cy + w * 0.3], fill=int(fill * 0.7))  # arch
    for k in range(7):  # tread grooves
        x = cx - length * 0.45 + k * length * 0.14
        d.line([x, cy - w * 0.5, x + length * 0.03, cy + w * 0.5], fill=0, width=max(1, int(length * 0.025)))


def footprints(n, rng):
    img = Image.new("L", (n, n), 0)
    d = ImageDraw.Draw(img)
    steps = 4
    for k in range(steps):
        cx = n * (0.16 + 0.22 * k)
        cy = n * (0.4 if k % 2 else 0.6)
        _sole(d, cx, cy, n * 0.2, int(235 - 45 * k), rng)
    alpha = np.asarray(img.filter(ImageFilter.GaussianBlur(n / 500)), np.float32) / 255
    alpha *= 0.6 + 0.4 * _fbm(n, n, rng, n // 20)
    rgb = np.array((55, 45, 36), np.float32)[None, None, :] * np.ones((n, n, 1), np.float32)
    return _rgba(rgb, alpha)


def dust(n, rng, w=None, edge=False):
    w = w or n
    yy, xx = np.mgrid[0:n, 0:w].astype(np.float32)
    yy /= n; xx /= w
    if edge:   # long strip, thicker along the wall side (top edge)
        base = _smooth(-yy, -0.55, -0.05) * _smooth(xx, 0.0, 0.08) * _smooth(1 - xx, 0.0, 0.08)
    else:
        r = np.hypot(xx - 0.5, yy - 0.5) + (_fbm(n, w, rng, n // 4) - 0.5) * 0.4
        base = _smooth(-r, -0.45, -0.18)
    fuzz = _fbm(n, w, rng, max(4, n // 24), 5)
    alpha = base * _smooth(fuzz, 0.35, 0.75)
    img = Image.fromarray((alpha * 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    for _ in range(int(rng.integers(8, 20))):   # hair and fibres
        x, y = rng.random() * w, rng.random() * n * (0.6 if edge else 1)
        pts = [(x, y)]
        a = rng.uniform(0, 2 * math.pi)
        for _s in range(8):
            a += rng.normal(0, 0.5)
            x += math.cos(a) * n * 0.03; y += math.sin(a) * n * 0.03
            pts.append((x, y))
        d.line(pts, fill=int(rng.integers(150, 255)), width=max(1, n // 400))
    alpha = np.asarray(img, np.float32) / 255
    tone = 0.8 + 0.4 * _fbm(n, w, rng, n // 8)
    rgb = np.array((128, 122, 112), np.float32)[None, None, :] * tone[..., None]
    return _rgba(rgb, alpha)


def crumbs(n, rng, food=False):
    img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    if food:   # sauce smear under the food
        yy, xx = np.mgrid[0:n, 0:n].astype(np.float32) / n - 0.5
        r = np.hypot(xx, yy * 1.3) + (_fbm(n, n, rng, n // 6) - 0.5) * 0.4
        sauce = _smooth(-r, -0.3, -0.22)
        s_rgb = np.array((120, 62, 22), np.float32)[None, None, :] * (0.7 + 0.5 * _fbm(n, n, rng, n // 10))[..., None]
        img = Image.fromarray(_rgba(s_rgb, sauce), "RGBA")
        d = ImageDraw.Draw(img)
    count = int(n * n / (2200 if food else 1400))
    for _ in range(count):
        a = rng.uniform(0, 2 * math.pi)
        rad = abs(rng.normal(0, 0.18)) * n
        cx, cy = n / 2 + rad * math.cos(a), n / 2 + rad * math.sin(a)
        kind = rng.random()
        if kind < 0.55:   # rice grain
            L = n * rng.uniform(0.012, 0.02)
            ang = rng.uniform(0, math.pi)
            dx, dy = math.cos(ang) * L / 2, math.sin(ang) * L / 2
            d.line([cx - dx, cy - dy, cx + dx, cy + dy], fill=(245, 242, 232, 255), width=max(2, int(L * 0.45)))
        elif kind < 0.85:  # bread / cracker crumb
            r = n * rng.uniform(0.004, 0.012)
            col = tuple(int(c) for c in rng.integers((170, 120, 60), (220, 170, 100)))
            d.polygon([(cx + r * math.cos(t) * rng.uniform(0.6, 1.2), cy + r * math.sin(t) * rng.uniform(0.6, 1.2))
                       for t in np.linspace(0, 2 * math.pi, 6, endpoint=False)], fill=col + (255,))
        else:              # nori / vegetable bits
            r = n * rng.uniform(0.006, 0.014)
            col = (25, 40, 25) if rng.random() < 0.5 else ((230, 120, 30) if food else (60, 110, 40))
            d.rectangle([cx - r, cy - r * 0.6, cx + r, cy + r * 0.6], fill=col + (255,))
    return np.asarray(img)


def generate(out_dir: Path, res: int, seed=11):
    """Write 3 variants of every stain; returns {(kind, variant): path}."""
    out_dir.mkdir(parents=True, exist_ok=True)
    n = max(256, res // 2)
    paths = {}
    makers = {
        "liquid": [lambda r: liquid(n, r), lambda r: liquid(n, r, (150, 82, 20)), lambda r: liquid(n, r, (40, 26, 14))],
        "food_spill": [lambda r: crumbs(n, r, food=True)] * 3,
        "mud": [lambda r: mud(n, r)] * 3,
        "footprints": [lambda r: footprints(n, r)] * 3,
        "dust": [lambda r: dust(n, r)] * 3,
        "edge_dust": [lambda r: dust(n // 4, r, w=n, edge=True)] * 3,
        "crumbs": [lambda r: crumbs(n, r)] * 3,
    }
    for kind in KINDS:
        for v in range(VARIANTS):
            p = out_dir / f"{kind}_{v}.png"
            if not p.exists():
                rng = np.random.default_rng(seed + 97 * v + hash(kind) % 1000)
                Image.fromarray(makers[kind][v](rng), "RGBA").save(p)
            paths[(kind, v)] = p
    return paths


# ------------------------------------------------------------------ 3D litter
class LitterFactory:
    def __init__(self, stage):
        st = stage
        self.stage = stage
        self.m = {
            "pet": material(st, "LPet", (0.80, 0.92, 0.96), rough=0.04, opacity=0.5),
            "cap_white": material(st, "LCapWhite", (0.95, 0.95, 0.95), rough=0.4),
            "cap_blue": material(st, "LCapBlue", (0.1, 0.3, 0.8), rough=0.4),
            "label_green": material(st, "LLabelGreen", (0.1, 0.55, 0.25), rough=0.4),
            "label_red": material(st, "LLabelRed", (0.85, 0.12, 0.1), rough=0.4),
            "can_red": material(st, "LCanRed", (0.8, 0.08, 0.08), rough=0.25, metal=0.9),
            "can_blue": material(st, "LCanBlue", (0.1, 0.25, 0.75), rough=0.25, metal=0.9),
            "can_silver": material(st, "LCanSilver", (0.8, 0.8, 0.82), rough=0.2, metal=1.0),
            "cup": material(st, "LCup", (0.93, 0.92, 0.88), rough=0.4),
            "sleeve": material(st, "LSleeve", (0.45, 0.28, 0.15), rough=0.7),
            "lid": material(st, "LLid", (0.15, 0.12, 0.10), rough=0.3),
            "paper": material(st, "LPaper", (0.93, 0.92, 0.88), rough=0.95),
            "film": material(st, "LFilm", (0.85, 0.88, 0.9), rough=0.1, opacity=0.6),
            "film_red": material(st, "LFilmRed", (0.85, 0.1, 0.1), rough=0.3),
            "nori": material(st, "LNori", (0.05, 0.08, 0.05), rough=0.6),
            "crumb": material(st, "LCrumb", (0.80, 0.62, 0.38), rough=0.8),
            "rice": material(st, "LRice", (0.96, 0.95, 0.9), rough=0.6),
            "droplet": material(st, "LDroplet", (0.25, 0.14, 0.06), rough=0.05, clearcoat=1.0),
        }

    def build(self, root, kind, seed):
        st, m = self.stage, self.m
        rnd = np.random.default_rng(seed)
        if kind == "bottle":
            cyl(st, root + "/Body", (0, 0, 0.033), 0.033, 0.2, m["pet"], axis="X")
            cyl(st, root + "/Label", (0, 0, 0.033), 0.0345, 0.07, m["label_green" if seed % 2 else "label_red"], axis="X")
            cyl(st, root + "/Neck", (0.115, 0, 0.033), 0.016, 0.04, m["pet"], axis="X")
            cyl(st, root + "/Cap", (0.14, 0, 0.033), 0.016, 0.018, m["cap_white" if seed % 3 else "cap_blue"], axis="X")
        elif kind == "can":
            c = cyl(st, root + "/Body", (0, 0, 0.022), 0.033, 0.12, m[("can_red", "can_blue", "can_silver")[seed % 3]], axis="Y")
            UsdGeom.Xformable(c).AddScaleOp().Set(Gf.Vec3f(1.0, 0.75, 0.62))  # crushed
        elif kind == "cup":
            cyl(st, root + "/Body", (0, 0, 0.04), 0.04, 0.12, m["cup"], axis="X")
            cyl(st, root + "/Sleeve", (0, 0, 0.04), 0.0415, 0.045, m["sleeve"], axis="X")
            cyl(st, root + "/Lid", (0.065, 0, 0.04), 0.042, 0.012, m["lid"], axis="X")
        elif kind == "paper":
            for k in range(3):
                sphere(st, f"{root}/Crumple_{k}", (rnd.uniform(-0.02, 0.02), rnd.uniform(-0.02, 0.02), 0.03),
                       0.035, m["paper"], scale=tuple(rnd.uniform(0.7, 1.3, 3)))
        elif kind == "wrapper":   # onigiri film with the red pull strip
            box(st, root + "/Film", (0, 0, 0.003), (0.11, 0.1, 0.004), m["film"], rot_z=float(rnd.uniform(0, 90)))
            box(st, root + "/Strip", (0, 0, 0.006), (0.11, 0.012, 0.004), m["film_red"], rot_z=float(rnd.uniform(0, 90)))
            box(st, root + "/Nori", (0.03, 0.02, 0.005), (0.04, 0.03, 0.003), m["nori"])
        else:  # receipt
            box(st, root + "/Slip", (0, 0, 0.002), (0.075, 0.22, 0.002), m["paper"], rot_z=float(rnd.uniform(0, 180)))

    def crumbs3d(self, root, radius, seed, food=False, count=8):
        rnd = np.random.default_rng(seed)
        for k in range(count):
            a = rnd.uniform(0, 2 * math.pi)
            d = abs(rnd.normal(0, radius * 0.35))
            r = rnd.uniform(0.006, 0.013)
            mat = self.m["rice"] if (food or k % 2) else self.m["crumb"]
            sphere(self.stage, f"{root}/Crumb_{k}", (d * math.cos(a), d * math.sin(a), r * 0.6), r, mat,
                   scale=(1.6 if mat is self.m["rice"] else 1.0, 1.0, 0.7))

    def splash(self, root, count=12):
        """Droplets for the spill animation; returns their translate ops."""
        ops = []
        for k in range(count):
            s = UsdGeom.Sphere.Define(self.stage, _clean(f"{root}/Drop_{k}"))
            s.GetRadiusAttr().Set(0.012 + 0.008 * (k % 3))
            op = UsdGeom.Xformable(s).AddTranslateOp()
            bind(s, self.m["droplet"])
            ops.append(op)
        return ops
