"""Colour-to-depth alignment of the Ferret.

The colour image comes with the same size as the depth image and is used
pixel-for-pixel (the colour of a point = the colour pixel at the same (u, v)).
It is NOT the same picture geometrically: measured 2026-11-18 from 52 frame
pairs of 4 scans (texture-only joins against the robot displacement), the
colour content is ~11% narrower horizontally and ~1.7% vertically than the
depth image -- close to a 16:9 colour frame squeezed into the 16:10 depth one.
Depth (and so every map / plan) is unaffected; only the colour on the points
is off, which pulled texture-based joins of neighbouring scans by up to ~5 mm.

fix_color() resamples the colour image so its content lines up with the
depth pixels (scale about the image centre; a constant offset would not
matter for the joins and isn't modelled).
"""
import json
import os

import numpy as np

COLOR_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_color.json")
_cache = {}


def load_scale(path: str = COLOR_FILE):
    if path not in _cache:
        sx = sy = 1.0
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as f:
                d = json.load(f)
            sx, sy = float(d.get("sx", 1.0)), float(d.get("sy", 1.0))
        _cache[path] = (sx, sy)
    return _cache[path]


def fix_color(color_bgr, path: str = COLOR_FILE):
    """Colour image resampled onto the depth pixel grid; unchanged if no calibration."""
    if color_bgr is None:
        return None
    sx, sy = load_scale(path)
    if abs(sx - 1.0) < 1e-4 and abs(sy - 1.0) < 1e-4:
        return color_bgr
    import cv2
    h, w = color_bgr.shape[:2]
    cx, cy = (w - 1) / 2.0, (h - 1) / 2.0
    xs = (cx + (np.arange(w) - cx) * sx).astype(np.float32)
    ys = (cy + (np.arange(h) - cy) * sy).astype(np.float32)
    mx, my = np.meshgrid(xs, ys)
    return cv2.remap(color_bgr, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
