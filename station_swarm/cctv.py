"""Japanese station security-camera look for rendered CCTV frames (numpy + Pillow).

Mimics a typical ceiling-mounted dome camera in a Japanese station (Full-HD or
HD sensor behind a wide-angle lens, recorded on an NVR):
  * barrel distortion and corner vignetting from the wide-angle lens
  * slightly flat, cool, desaturated colour with a lifted black level
  * soft optics, sensor noise and H.264 / JPEG-style compression blocking
  * on-screen display in the usual Japanese format, e.g.
        2026/12/17(水) 08:15:03        CAM-01
        改札口  Ticket Gates                ● REC
  * reduced frame rate (10-15 fps) chosen by the caller
"""
from __future__ import annotations

import datetime as _dt
import glob
import io
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

WEEKDAYS_JA = "月火水木金土日"
SIM_EPOCH = _dt.datetime(2026, 12, 17, 8, 0, 0)   # sim t = 0 is 08:00, morning rush

_FONT_CACHE: dict = {}


def _font(size):
    if size in _FONT_CACHE:
        return _FONT_CACHE[size]
    for path in ["/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
                 *glob.glob("/usr/share/fonts/**/*CJK*JP*.otf", recursive=True),
                 "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"]:
        if Path(path).exists():
            try:
                for idx in range(0, 10):
                    f = ImageFont.truetype(path, size, index=idx)
                    if "JP" in " ".join(f.getname()) or not path.endswith(".ttc"):
                        _FONT_CACHE[size] = f
                        return f
            except OSError:
                continue
    f = ImageFont.load_default()
    _FONT_CACHE[size] = f
    return f


def osd_clock(sim_t: float) -> str:
    t = SIM_EPOCH + _dt.timedelta(seconds=sim_t)
    return f"{t:%Y/%m/%d}({WEEKDAYS_JA[t.weekday()]}) {t:%H:%M:%S}"


class CCTVLook:
    def __init__(self, width: int, height: int, distortion: float = 0.16, seed: int = 0):
        self.w, self.h = width, height
        self.rng = np.random.default_rng(seed)
        yy, xx = np.mgrid[0:height, 0:width].astype(np.float32)
        cx, cy = (width - 1) / 2, (height - 1) / 2
        nx, ny = (xx - cx) / cx, (yy - cy) / cx          # normalised by half-width (keeps aspect)
        r2 = nx * nx + ny * ny
        r2max = 1.0 + (cy / cx) ** 2
        scale = (1 + distortion * r2) / (1 + distortion * r2max)   # barrel: sample further out, fit corners
        self.map_y = cy + ny * scale * cx
        self.map_x = cx + nx * scale * cx
        self.vignette = (1.0 - 0.38 * (r2 / r2max) ** 1.3).astype(np.float32)[..., None]
        # precomputed integer lookup for the lens remap (fast enough for the live CCTV wall)
        self.iy = np.clip(np.rint(self.map_y), 0, height - 1).astype(np.int32)
        self.ix = np.clip(np.rint(self.map_x), 0, width - 1).astype(np.int32)
        # a small bank of sensor-noise frames, cycled instead of drawing new noise each frame
        self.noise = [(self.rng.normal(0, 3.2, (height, width, 1)) + self.rng.normal(0, 1.2, (height, width, 3)))
                      .astype(np.float32) for _ in range(6)]
        self._k = 0

    def apply(self, rgb: np.ndarray, sim_t: float, cam_id: str, label_ja: str, label_en: str = "",
              rec: bool = True) -> np.ndarray:
        img = np.asarray(Image.fromarray(rgb[..., :3].astype(np.uint8)).resize((self.w, self.h), Image.BILINEAR),
                         np.float32)
        # wide-angle lens: barrel distortion
        out = img[self.iy, self.ix]
        # flat, cool, slightly desaturated security-camera colour with lifted blacks
        luma = out @ np.array([0.299, 0.587, 0.114], np.float32)
        out = luma[..., None] + (out - luma[..., None]) * 0.68
        out = out * np.array([0.96, 1.0, 1.04], np.float32)
        out = 14 + out * 0.9
        out = 255.0 * (np.clip(out, 0, 255) / 255.0) ** 1.08
        out *= self.vignette
        # soft optics, then sensor noise (luma + a little chroma)
        pil = Image.fromarray(np.clip(out, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(0.7))
        out = np.asarray(pil, np.float32)
        self._k = (self._k + 1) % len(self.noise)
        out += self.noise[self._k]
        pil = Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))
        # recorder compression artefacts
        buf = io.BytesIO()
        pil.save(buf, "JPEG", quality=38)
        pil = Image.open(io.BytesIO(buf.getvalue())).convert("RGB")
        # on-screen display, white text with a dark outline like an NVR overlay
        d = ImageDraw.Draw(pil)
        fs = max(12, self.h // 20)
        f = _font(fs)
        pad = max(6, self.h // 60)
        kw = dict(font=f, fill=(245, 245, 245), stroke_width=max(1, fs // 10), stroke_fill=(10, 10, 10))
        d.text((pad, pad), osd_clock(sim_t), **kw)
        tw = d.textlength(cam_id, font=f)
        d.text((self.w - tw - pad, pad), cam_id, **kw)
        d.text((pad, self.h - fs - pad * 1.5), f"{label_ja}  {label_en}".strip(), **kw)
        if rec and int(sim_t * 2) % 2 == 0:  # blinking record indicator
            rt = "● REC"
            rw = d.textlength(rt, font=f)
            d.text((self.w - rw - pad, self.h - fs - pad * 1.5), rt, font=f, fill=(235, 40, 40),
                   stroke_width=max(1, fs // 10), stroke_fill=(10, 10, 10))
        return np.asarray(pil)


CCTV_LABELS = {
    "CCTV_01": ("CAM-01", "改札口", "Ticket Gates"),
    "CCTV_02": ("CAM-02", "東口コンコース", "East Concourse"),
    "CCTV_03": ("CAM-03", "ホーム階段", "Platform Stairs"),
    "CCTV_04": ("CAM-04", "売店・待合室", "Kiosk & Waiting Room"),
}


def monitor_wall(frames: list, width=1280, height=720, title="駅防犯カメラ  Station Security Monitor") -> np.ndarray:
    """2x2 grid of processed feeds in a dark NVR monitor layout."""
    wall = Image.new("RGB", (width, height), (12, 14, 16))
    head = max(20, height // 26)
    cw, ch = (width - 6) // 2, (height - head - 6) // 2
    d = ImageDraw.Draw(wall)
    d.text((8, 3), title, font=_font(head - 6), fill=(200, 205, 210))
    for k, fr in enumerate(frames[:4]):
        im = Image.fromarray(fr).resize((cw, ch), Image.BILINEAR)
        wall.paste(im, (2 + (k % 2) * (cw + 2), head + 2 + (k // 2) * (ch + 2)))
    return np.asarray(wall)
