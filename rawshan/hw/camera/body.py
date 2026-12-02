"""What hangs on the flange, as capsules in the FLANGE frame (mm): for keeping it off the table and the part.

A capsule = segment a -> b + radius r: everything within r of the segment. The default is built around the
depth camera's place from the hand-eye calibration (T_flange_depth) and is deliberately on the big side --
nobody has measured the real thing yet:

  * крепление камеры  flange centre -> depth camera, r MOUNT_R_MM (bracket, cables);
  * камера            the Ferret's body: along the image x (the stereo baseline = the long side) through the
                      depth camera, +-CAM_HALF_LEN_MM, r CAM_R_MM, centre CAM_BACK_MM behind the lens;
  * запястье          the arm's last link behind the flange (-z of the flange), WRIST_LEN_MM, r WRIST_R_MM.

Why the camera body matters (2026-12-02, on the robot): the old check was only the flange -> camera axis
with 70 mm around it. Turned to look at a side of a part, the 16 cm long camera body hangs down past that
-- the corner of the camera, not the axis, is what hits the table.

Measured / other things on the flange (a second camera, a tool on the QuickLink): calib/camera_body.json
    {"segments": [{"name": "камера", "a": [x, y, z], "b": [x, y, z], "r": 40}, ...]}
replaces the default whole (flange frame, mm; z = out of the flange, as the controller's tool frame).
"""
import json

import numpy as np

from rawshan.core.paths import calib_file

BODY_FILE = calib_file("camera_body.json")

MOUNT_R_MM = 70.0
CAM_HALF_LEN_MM = 100.0      # Ferret ~16.5 cm long, where on it the depth camera sits is not measured
CAM_R_MM = 40.0              # ~4 x 3 cm cross-section + margin
CAM_BACK_MM = 15.0
WRIST_LEN_MM = 130.0
WRIST_R_MM = 60.0


def default(T_flange_depth) -> list:
    X = np.asarray(T_flange_depth, dtype=float)
    c, along, axis = X[:3, 3], X[:3, 0], X[:3, 2]
    cc = c - axis * CAM_BACK_MM
    return [dict(name="крепление камеры", a=[0.0, 0.0, 0.0], b=c.tolist(), r=MOUNT_R_MM),
            dict(name="камера", a=(cc - along * CAM_HALF_LEN_MM).tolist(), b=(cc + along * CAM_HALF_LEN_MM).tolist(),
                 r=CAM_R_MM),
            dict(name="запястье", a=[0.0, 0.0, 0.0], b=[0.0, 0.0, -WRIST_LEN_MM], r=WRIST_R_MM)]


def load(T_flange_depth, path: str = None) -> list:
    """The segments of this robot: calib/camera_body.json if there is one, else default(T_flange_depth)."""
    try:
        with open(path or BODY_FILE, encoding="utf-8") as f:
            segs = json.load(f)["segments"]
    except FileNotFoundError:
        return default(T_flange_depth)
    out = []
    for s in segs:
        a, b, r = np.asarray(s["a"], dtype=float), np.asarray(s["b"], dtype=float), float(s["r"])
        if a.shape != (3,) or b.shape != (3,) or not r > 0:
            raise ValueError(f"camera_body.json: плохой отрезок {s}")
        out.append(dict(name=str(s.get("name", "")), a=a.tolist(), b=b.tolist(), r=r))
    if not out:
        raise ValueError("camera_body.json: нет ни одного отрезка")
    return out


class Body:
    """The segments sampled into spheres (every step_mm along each segment) -- fast to place in the base."""

    def __init__(self, segments: list, step_mm: float = 20.0):
        self.segments = segments
        pts, r, idx = [], [], []
        for i, s in enumerate(segments):
            a, b = np.asarray(s["a"], dtype=float), np.asarray(s["b"], dtype=float)
            n = max(2, int(np.ceil(np.linalg.norm(b - a) / step_mm)) + 1)
            pts.append(a[None, :] + (b - a)[None, :] * np.linspace(0.0, 1.0, n)[:, None])
            r += [float(s["r"])] * n
            idx += [i] * n
        self.pts = np.vstack(pts)              # (N, 3) flange frame
        self.r = np.asarray(r)                 # (N,)
        self.seg = np.asarray(idx)             # (N,) which segment
        self.r_max = float(self.r.max())

    def in_base(self, T_base_flange) -> np.ndarray:
        T = np.asarray(T_base_flange, dtype=float)
        return self.pts @ T[:3, :3].T + T[:3, 3]

    def name(self, i: int) -> str:
        return self.segments[int(self.seg[i])]["name"]
