"""Live sanding state shared by the task and the sanding-map camera (same module process).

The task writes `LIVE`; the camera renders it as a top-down picture of the hull: dark antifouling
where grime remains, white gelcoat where it's sanded, the pad coloured by force, and the score.
"""
import io
import random

import numpy as np
from PIL import Image, ImageDraw, ImageFont

LIVE = {
    "hull": None,       # hull name
    "dirt0": None,      # bool grid at reset
    "dirt": None,       # bool grid now (True = still dirty)
    "pad": None,        # (iu, iv) in grid cells, or None when the pad is off the hull
    "pad_r": 2.2,       # pad radius in cells
    "force": 0.0,       # current contact force (N)
    "peak": 0.0,
    "in_band_pct": None,
    "state": "idle",    # idle | ready | sanding | PASS | FAIL
    "summary": "",
    "band": (5.0, 20.0, 30.0),
}

W, H = 800, 600
DULL = (196, 192, 176)      # weathered gelcoat, not yet sanded
SANDED = (240, 240, 236)    # freshly sanded
ANTIFOUL = (28, 44, 92)
BG = (36, 38, 44)
_font_cache = {}


def _font(size):
    if size not in _font_cache:
        for name in ("DejaVuSans.ttf", "/System/Library/Fonts/Supplemental/Arial.ttf", "Arial.ttf"):
            try:
                _font_cache[size] = ImageFont.truetype(name, size)
                break
            except OSError:
                continue
        else:
            _font_cache[size] = ImageFont.load_default()
    return _font_cache[size]


def _force_colour(f, band):
    lo, hi, mx = band
    if f < 2:
        return (150, 150, 150)
    if lo <= f <= hi:
        return (40, 200, 90)
    if f >= mx:
        return (230, 40, 40)
    return (240, 190, 30)


def _speckle(shape, seed=7):
    """Fixed per-cell brightness jitter, so grime looks like worn paint, not flat squares."""
    rng = random.Random(seed)
    return np.array([[rng.uniform(-18, 18) for _ in range(shape[1])] for _ in range(shape[0])])


def render():
    """The current state as JPEG bytes."""
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    dirt, dirt0 = LIVE["dirt"], LIVE["dirt0"]
    d.text((20, 14), "Hull sanding: top view", fill=(230, 230, 230), font=_font(26))
    d.text((330, 20), "blue = grime   white = sanded   ring = pad (green 5-20 N, yellow out, red >30)",
           fill=(170, 170, 170), font=_font(13))
    if dirt is None:
        d.text((20, 80), "Send {\"command\": \"reset\"} to the simjam-test service.", fill=(200, 200, 200), font=_font(20))
        return _jpeg(img)

    nu, nv = dirt.shape
    cell = min((W - 80) / nu, (H - 200) / nv)
    x0, y0 = (W - nu * cell) / 2, 70
    # the hull patch: gelcoat everywhere, antifouling grime where dirty (u along x, v along y)
    jitter = _speckle(dirt.shape)
    sanded = LIVE.get("sanded")
    d.rectangle([x0 - 8, y0 - 8, x0 + nu * cell + 8, y0 + nv * cell + 8], fill=(120, 118, 110))
    for i in range(nu):
        for j in range(nv):
            if dirt[i, j]:
                c = tuple(int(max(0, min(255, ch + jitter[i, j]))) for ch in ANTIFOUL)
            elif sanded is not None and sanded[i, j]:
                c = tuple(int(min(255, ch + 12 + jitter[i, j] * 0.15)) for ch in SANDED)
            else:
                c = tuple(int(ch + jitter[i, j] * 0.2) for ch in DULL)
            x, y = x0 + i * cell, y0 + (nv - 1 - j) * cell
            d.rectangle([x, y, x + cell, y + cell], fill=c)
    # the pad
    if LIVE["pad"] is not None:
        iu, iv = LIVE["pad"]
        cx, cy = x0 + (iu + 0.5) * cell, y0 + (nv - 1 - iv + 0.5) * cell
        r = LIVE["pad_r"] * cell
        col = _force_colour(LIVE["force"], LIVE["band"])
        d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=col, width=5)
        d.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=col)

    # score panel
    removed = 0.0
    if dirt0 is not None and dirt0.sum():
        removed = 100.0 * (1 - dirt.sum() / dirt0.sum())
    ty = y0 + nv * cell + 24
    lo, hi, mx = LIVE["band"]
    band = LIVE["in_band_pct"]
    lines = [
        (f"{LIVE['hull']}   grime removed {removed:5.1f}%  (need 90%)", (230, 230, 230)),
        (f"force {LIVE['force']:5.1f} N   in {lo:.0f}-{hi:.0f} N band "
         f"{'-' if band is None else f'{band:.0f}%'}  (need 90%)   peak {LIVE['peak']:.1f} N  (limit {mx:.0f})",
         _force_colour(LIVE["force"], LIVE["band"]) if LIVE["state"] == "sanding" else (230, 230, 230)),
    ]
    for text, col in lines:
        d.text((40, ty), text, fill=col, font=_font(20))
        ty += 30
    state = LIVE["state"]
    col = {"PASS": (40, 200, 90), "FAIL": (230, 60, 60)}.get(state, (200, 200, 200))
    d.text((40, ty + 4), state if state not in ("PASS", "FAIL") else f"{state}: {LIVE['summary']}"[:90],
           fill=col, font=_font(22))
    return _jpeg(img)


def _jpeg(img):
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=85)
    return buf.getvalue()
