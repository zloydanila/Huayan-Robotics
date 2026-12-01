"""The table the object lies on: a plane in the robot base, taught once per robot place ("Запомнить стол":
the camera ~26 cm over an empty bit of the table). The scan of an object needs it: from above a part
the camera usually does not see the table at all (the Ferret's depth ends at ~34 cm; a part taller than
~7 cm puts the table out of range), yet the arm must know where it is -- never lower than the table +
clearance, and table points are not the part.
"""
import json
import os
import time

import numpy as np

from rawshan.core.paths import calib_file

TABLE_FILE = calib_file("object_table.json")      # this robot place: not in git
MIN_UP = 0.85                                      # the table's normal within ~30 deg of the base's +Z


def fit_table(pts_base_mm: np.ndarray, center_hint=None) -> dict:
    """The table plane from a frame of it (base, mm): dict(n (unit, up), d, center, rms_mm, inliers)."""
    import open3d as o3d
    pts = np.asarray(pts_base_mm, dtype=float)
    if len(pts) < 2000:
        raise ValueError("камера почти ничего не видит -- поставьте её ~26 см над пустым местом стола")
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    pc = pc.voxel_down_sample(3.0)
    (a, b, c, d), inl = pc.segment_plane(distance_threshold=3.0, ransac_n=3, num_iterations=500)
    n = np.array([a, b, c], dtype=float)
    k = np.linalg.norm(n)
    n, d = n / k, d / k
    if n[2] < 0:
        n, d = -n, -d
    if n[2] < MIN_UP:
        raise ValueError(f"плоскость наклонена на {np.degrees(np.arccos(n[2])):.0f}° -- это не стол? "
                         "Камера должна смотреть сверху на пустое место стола")
    q = np.asarray(pc.points)[inl]
    if len(inl) < 0.6 * len(pc.points):
        raise ValueError("в кадре не только стол -- уберите деталь из кадра или сдвиньте камеру на пустое место")
    rms = float(np.sqrt(np.mean((q @ n + d) ** 2)))
    center = q.mean(axis=0) if center_hint is None else np.asarray(center_hint, dtype=float)
    center = center - n * (center @ n + d)                   # onto the plane
    return dict(n=n.tolist(), d=float(d), center=center.tolist(), rms_mm=round(rms, 2), inliers=int(len(inl)))


def height(table: dict, pts) -> np.ndarray:
    """Signed height above the table (mm) of points (N, 3) or one point."""
    n = np.asarray(table["n"], dtype=float)
    return np.asarray(pts, dtype=float) @ n + float(table["d"])


def save(table: dict, path: str = None):
    with open(path or TABLE_FILE, "w", encoding="utf-8") as f:
        json.dump(dict(table, saved_at=time.strftime("%Y-%m-%d %H:%M:%S")), f, indent=2)


def load(path: str = None):
    p = path or TABLE_FILE
    if not os.path.isfile(p):
        return None
    with open(p, encoding="utf-8") as f:
        return json.load(f)
