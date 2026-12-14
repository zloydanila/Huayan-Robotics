"""Does what hangs on the flange while painting (the gun's body, the camera, the wrist) hit the part or the
table anywhere along the run? The spray planner only keeps the NOZZLE off the part (min_clear_mm); the review
of 2026-12-04 (P0, item 3): the gun's body, its bracket and the wrist were not checked at all.

Everything on the flange is capsules in the FLANGE frame (mm), sampled into spheres (hw/camera/body.Body):
  * the camera (camera_body.json or the default around the hand-eye place, with the wrist): it stays on the
    flange when the gun is on the QuickLink;
  * the gun: calib/paint.json "gun_body" [{"name", "a", "b", "r"}, ...]; without it a default from the
    nozzle's place (gun_tcp): one capsule from the flange to NOZZLE_FREE_MM short of the nozzle, GUN_R_MM
    round, and the nozzle's tip as a small sphere (the tip itself is the planner's min_clear_mm).
Not measured: the real gun, its hose. Put the measured shape into paint.json before the first real paint.

What is checked, every STEP_MM of travel of the farthest point, along each MoveL as the controller drives it
(position along the line, orientation along the shortest turn -- scan/object/geometry.interp_T):
  * every sphere at least part_gap_mm of air from the part (its scanned cloud, the plan's points);
  * every sphere at least table_gap_mm above the table (the taught plane);
the nozzle's own tip only against the table (it is meant to be near the part).
Pure numpy + open3d's nearest-point distance (C++): ~1 s for a few metres of path.
"""
import math

import numpy as np

from rawshan.calib.collect import pose_to_T
from rawshan.hw.camera import body as flange_body
from rawshan.scan.object.geometry import interp_T, rot_log

GUN_R_MM = 45.0              # the gun's body round its axis (HVLP gun ~ 6-8 cm wide + margin)
NOZZLE_FREE_MM = 40.0        # the last bit before the nozzle: the planner's min_clear_mm covers it
NOZZLE_R_MM = 15.0
PART_GAP_MM = 20.0           # air between anything on the flange (but the nozzle tip) and the part
TABLE_GAP_MM = 20.0          # ... and the table
STEP_MM = 15.0


def gun_default(gun_tcp) -> list:
    """The gun as capsules from where its nozzle is on the flange (paint.json gun_tcp: x, y, z mm, angles)."""
    T = pose_to_T(gun_tcp)
    tip, axis = T[:3, 3], T[:3, 2]
    end = tip - axis * NOZZLE_FREE_MM
    if float(np.linalg.norm(end)) < 1.0 or float(end @ axis) <= 0:      # a nozzle right at the flange
        end = tip * 0.5
    return [dict(name="пистолет", a=[0.0, 0.0, 0.0], b=end.tolist(), r=GUN_R_MM),
            dict(name="сопло", a=tip.tolist(), b=tip.tolist(), r=NOZZLE_R_MM, tip=True)]


def gun_segments(store: dict) -> list:
    segs = store.get("gun_body")
    if not segs:
        return gun_default(store["gun_tcp"])
    out = []
    for s in segs:
        a, b, r = np.asarray(s["a"], float), np.asarray(s["b"], float), float(s["r"])
        if a.shape != (3,) or b.shape != (3,) or not r > 0:
            raise ValueError(f"paint.json gun_body: плохой отрезок {s}")
        out.append(dict(name=str(s.get("name", "пистолет")), a=a.tolist(), b=b.tolist(), r=r, tip=bool(s.get("tip"))))
    return out


def flange_segments(store: dict, T_flange_depth=None) -> list:
    """The gun + the camera (+ the wrist). T_flange_depth None (no hand-eye): the camera's default can't be
    placed -- only the gun and the wrist (a camera_body.json still counts, it is in the flange frame)."""
    cam = []
    try:
        if T_flange_depth is not None:
            cam = flange_body.load(T_flange_depth)
        else:
            cam = flange_body.load(np.eye(4))
            if not _has_body_file():
                cam = [s for s in cam if s["name"] == "запястье"]
    except (OSError, ValueError, KeyError):
        cam = []
    return [dict(s, tip=False) for s in cam] + gun_segments(store)


def _has_body_file() -> bool:
    import os
    return os.path.isfile(flange_body.BODY_FILE)


def _poses_along(Ta, Tb, reach):
    turn = float(np.linalg.norm(rot_log(Ta[:3, :3].T @ Tb[:3, :3])))
    travel = float(np.linalg.norm(Tb[:3, 3] - Ta[:3, 3])) + turn * reach
    n = max(2, int(math.ceil(travel / STEP_MM)) + 1)
    return [interp_T(Ta, Tb, t) for t in np.linspace(0.0, 1.0, n)]


class Checker:
    def __init__(self, segments: list, part_pts_mm, table: dict = None, part_gap_mm: float = PART_GAP_MM,
                 table_gap_mm: float = TABLE_GAP_MM):
        import open3d as o3d
        self.body = flange_body.Body(segments, step_mm=15.0)
        self.tip = np.asarray([bool(segments[i].get("tip")) for i in self.body.seg])
        self.reach = float(np.linalg.norm(self.body.pts, axis=1).max() + self.body.r_max)
        self.table = table
        self.part_gap, self.table_gap = float(part_gap_mm), float(table_gap_mm)
        P = np.asarray(part_pts_mm, float)
        self._part = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)) if len(P) else None

    def check_route(self, start_pose, poses, labels=None) -> dict:
        """start_pose and poses: flange poses [x, y, z, rx, ry, rz]; one MoveL to each in turn. -> dict(ok,
        issues=[(move index, text)], min_part_mm, min_table_mm, samples)."""
        import open3d as o3d
        Ts, owner = [], []
        prev = pose_to_T(start_pose)
        for k, p in enumerate(poses):
            cur = pose_to_T(p)
            for T in _poses_along(prev, cur, self.reach):
                Ts.append(T)
                owner.append(k)
            prev = cur
        if not Ts:
            return dict(ok=True, issues=[], min_part_mm=None, min_table_mm=None, samples=0)
        nb = len(self.body.pts)
        pts = np.concatenate([self.body.in_base(T) for T in Ts])
        r = np.tile(self.body.r, len(Ts))
        tip = np.tile(self.tip, len(Ts))
        own = np.repeat(np.asarray(owner), nb)
        names = np.tile(np.arange(nb), len(Ts))
        bad = np.zeros(len(pts), bool)
        why = np.full(len(pts), "", dtype=object)
        min_part = min_table = None
        if self._part is not None:
            d = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts)).compute_point_cloud_distance(
                self._part)) - r
            d = np.where(tip, np.inf, d)
            hit = d < self.part_gap
            bad |= hit
            why[hit] = "близко к детали"
            min_part = float(d.min()) if np.isfinite(d).any() else None
        if self.table is not None:
            from rawshan.scan.object import table as TBL
            h = TBL.height(self.table, pts) - r
            low = h < self.table_gap
            why[low & ~bad] = "близко к столу"
            bad |= low
            min_table = float(h.min())
        issues = []
        seen = set()
        for i in np.flatnonzero(bad):
            k = int(own[i])
            if k in seen:
                continue
            seen.add(k)
            what = self.body.name(int(names[i]))
            lab = f" ({labels[k]})" if labels is not None and k < len(labels) else ""
            issues.append((k, f"команда {k + 1}{lab}: {what} {why[i]}"))
            if len(issues) >= 20:
                break
        return dict(ok=not issues, issues=issues, samples=len(Ts),
                    min_part_mm=None if min_part is None else round(min_part, 1),
                    min_table_mm=None if min_table is None else round(min_table, 1))


FIT_SLACK_MM = 5.0           # the planner keeps this much more than the check: the moves between waypoints
                             # (position and turn interpolated) may dip a little below the waypoints' own


class Fit:
    """What the spray PLANNER asks while choosing how to hold the gun (spray_path.plan_spray(fit=...)): how
    much air the body on the flange has at a gun pose, against the table and the part -- the same capsules,
    gaps and frames as Checker, only at the poses themselves (no moves in between) and for many poses at
    once. margins() < 0: that pose would be red in the check."""

    def __init__(self, segments: list, T_flange_gun, table: dict = None, part_gap_mm: float = PART_GAP_MM,
                 table_gap_mm: float = TABLE_GAP_MM, slack_mm: float = FIT_SLACK_MM):
        self.body = flange_body.Body(segments, step_mm=15.0)
        self.tip = np.asarray([bool(segments[i].get("tip")) for i in self.body.seg])
        self.X = np.asarray(T_flange_gun, float)
        self.X_inv = np.linalg.inv(self.X)
        self.reach = float(np.linalg.norm(self.body.pts, axis=1).max() + self.body.r_max)
        self.table = table
        self.part_gap, self.table_gap = float(part_gap_mm) + slack_mm, float(table_gap_mm) + slack_mm
        self._part = None

    def set_part(self, pts_mm):
        import open3d as o3d
        P = np.asarray(pts_mm, float)
        self._part = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)) if len(P) else None

    def transit_clear(self, a, b, nozzle_gap):
        """Check the swept body and tip on a flange MoveL between two gun poses."""
        import open3d as o3d
        poses = np.asarray(_poses_along(a @ self.X_inv, b @ self.X_inv, self.reach)) @ self.X
        if np.any(self.margins(poses) < 0):
            return False
        if self._part is None:
            return True
        tips = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(poses[:, :3, 3]))
        return min(tips.compute_point_cloud_distance(self._part)) >= nozzle_gap

    def margins(self, T_base_gun) -> np.ndarray:
        """T_base_gun (K, 4, 4) -> (K,) the least air over the gap of any sphere of the body (mm)."""
        import open3d as o3d
        Tg = np.asarray(T_base_gun, float).reshape(-1, 4, 4)
        K, nb = len(Tg), len(self.body.pts)
        Tf = Tg @ self.X_inv
        pts = (np.einsum("kij,nj->kni", Tf[:, :3, :3], self.body.pts) + Tf[:, None, :3, 3]).reshape(-1, 3)
        r = np.tile(self.body.r, K)
        out = np.full(K * nb, np.inf)
        if self.table is not None:
            from rawshan.scan.object import table as TBL
            out = np.minimum(out, TBL.height(self.table, pts) - r - self.table_gap)
        if self._part is not None:
            d = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts)).compute_point_cloud_distance(
                self._part)) - r - self.part_gap
            out = np.minimum(out, np.where(np.tile(self.tip, K), np.inf, d))
        return out.reshape(K, nb).min(axis=1)


def planner_fit(store: dict, T_flange_depth, table: dict = None) -> Fit:
    """The Fit for the gun in paint.json (gun_tcp, gun_body) + the camera of this hand-eye."""
    return Fit(flange_segments(store, T_flange_depth), pose_to_T(store["gun_tcp"]), table)
