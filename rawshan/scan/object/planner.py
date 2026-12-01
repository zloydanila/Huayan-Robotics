"""Where to look next (next best view) and how to get there safely.

Every step: the frontier of the voxel grid (voxels.py) is grouped into patches; around every patch camera
poses are tried from a fixed set of directions at the scan distance (the same 26 cm as the wall scan:
best depth accuracy); each pose is scored by how many frontier voxels it would see (rays through the grid,
stopping at the part / table) against how far the arm has to go. The best ones go to the station, which
checks them through the controller's inverse kinematics and drives to the first that passes.

Safety of a pose -- the camera + flange as a capsule (flange origin -> camera, radius CAPSULE_R_MM) must be:
  * inside the work volume (a box around where the scan started, above the table);
  * at least TABLE_CLEAR_MM above the table;
  * at least PART_CLEAR_MM from the part as seen so far, and out of the "column" under every seen bit of
    it: per cell of the table, nothing lower than the part's highest point there (+ clearance) -- what is
    under a seen surface is unknown and may be part of it. Per cell, not the part's overall top: over the
    low step of an L-shaped part the camera has to come down to see it (the Ferret sees 34 cm at most);
and every move between views goes up to a safe height, over, and down (transit()), checked the same way.
What this does NOT protect against: things beside the part that the camera never saw (the Ferret sees
17-34 cm only) -- keep the table around the part clear, start with low speed, STOP at hand.
"""
import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from rawshan.scan.object import table as TBL
from rawshan.scan.object.geometry import look_at, flange_pose_for, pixel_rays, rotation_deg
from rawshan.scan.object.voxels import PART, dilate_box


@dataclass
class Settings:
    standoff_mm: float = 260.0        # camera -> the surface it looks at
    min_range_mm: float = 170.0       # Ferret depth: nothing closer ...
    max_range_mm: float = 330.0       # ... nor farther (at the precision the scan uses)
    cluster_mm: float = 60.0          # frontier patches
    rays: tuple = (16, 10)            # rays per candidate for the score
    table_clear_mm: float = 80.0      # capsule above the table
    part_clear_mm: float = 60.0       # capsule from the part
    capsule_r_mm: float = 70.0        # camera + flange + cable around the flange -> camera segment
    work_half_mm: float = 600.0       # work volume: this far around the scan's start, horizontally
    work_top_mm: float = 900.0        # ... and up to this high above the table
    max_views: int = 60
    min_gain: int = 12                # a view must show at least this many frontier voxels (10 mm each)
    max_candidates: int = 15          # best views handed to the IK check per step
    move_mm_cost: float = 400.0       # score = gain / (1 + move / this + turn / turn_cost)
    turn_deg_cost: float = 90.0
    revisit_mm: float = 40.0          # a view this close to a shot already taken ...
    revisit_deg: float = 10.0         # ... and turned less than this is not taken again


# view directions (from the patch towards the camera): the 26 neighbours of a cube, not from below
_DIRS = [np.array(d, dtype=float) / np.linalg.norm(d) for d in itertools.product((-1, 0, 1), repeat=3)
         if any(d) and d[2] >= 0]


@dataclass
class View:
    T_cam: np.ndarray
    flange: list
    gain: int
    score: float
    targets: np.ndarray = field(repr=False)
    route: list = field(default_factory=list)      # flange poses to drive through (the last = this view)


class Planner:
    def __init__(self, model, T_flange_depth, intr: dict, start_cam_T, settings: Settings = None):
        self.m, self.X, self.intr = model, np.asarray(T_flange_depth, dtype=float), intr
        self.s = settings or Settings()
        c = np.asarray(start_cam_T)[:3, 3]
        self.work_center = c - np.asarray(model.table["n"]) * TBL.height(model.table, c)   # on the table under it
        self._forbidden = None
        self._column = None
        self.visited = []                 # camera poses of the shots taken (no second shot from the same place)
        self.blocked = []                 # camera poses the arm cannot reach (IK said no) -- not offered again

    # --- safety -------------------------------------------------------------------------------

    def refresh(self):
        """Recompute what the capsule must not touch (after the model changed)."""
        g, s = self.m.grid, self.s
        part = g.s == PART
        r = int(math.ceil((s.part_clear_mm + s.capsule_r_mm) / g.res))
        self._forbidden = dilate_box(part, r)
        # the column: per XY cell, the highest part voxel there (spread r cells around), as a height above the table
        nz = part.shape[2]
        top_k = np.where(part.any(axis=2), nz - 1 - np.argmax(part[:, :, ::-1], axis=2), -1)
        col = top_k.copy()
        for axis in (0, 1):                                              # max filter, r cells each way
            for _ in range(r):
                col = np.maximum(col, np.maximum(np.roll(col, 1, axis), np.roll(col, -1, axis)))
        z_top = np.where(col >= 0, g.lo[2] + (col + 1) * g.res, -np.inf)           # base Z of that top
        self._column = z_top + s.part_clear_mm + s.capsule_r_mm

    def unsafe(self, pts) -> str:
        """'' if every point is a safe place for the capsule's axis, else why not."""
        s, g = self.s, self.m.grid
        pts = np.atleast_2d(np.asarray(pts, dtype=float))
        h = TBL.height(self.m.table, pts)
        if (h < s.table_clear_mm + s.capsule_r_mm).any():
            return "ниже стола + запас"
        if (h > s.work_top_mm).any():
            return "выше рабочей зоны"
        if (np.abs(pts[:, :2] - self.work_center[:2]) > s.work_half_mm).any():
            return "вне рабочей зоны"
        ijk, inside = g.index(pts)
        q = ijk[inside]
        if len(q) and self._forbidden[q[:, 0], q[:, 1], q[:, 2]].any():
            return "близко к детали"
        if len(q) and (pts[inside, 2] < self._column[q[:, 0], q[:, 1]]).any():
            return "над деталью ниже её верха"
        return ""

    def capsule(self, T_cam, n: int = 6):
        """Points along the flange -> camera axis for a camera pose."""
        f = (np.asarray(T_cam) @ np.linalg.inv(self.X))[:3, 3]
        c = np.asarray(T_cam)[:3, 3]
        return f[None, :] + (c - f)[None, :] * np.linspace(0, 1, n)[:, None]

    def segment_unsafe(self, Ta, Tb, step_mm: float = 20.0) -> str:
        """A straight move of the camera from Ta to Tb (flange and camera interpolated linearly)."""
        pa, pb = self.capsule(Ta), self.capsule(Tb)
        n = max(2, int(math.ceil(np.abs(pb - pa).max() / step_mm)) + 1)
        for t in np.linspace(0, 1, n):
            why = self.unsafe(pa + (pb - pa) * t)
            if why:
                return why
        return ""

    # --- the next view ------------------------------------------------------------------------

    def patches(self, frontier):
        """Frontier grouped in cluster_mm cells: [(centre (3,), outward (3,), n)]; outward = from the part's
        voxels nearby towards the patch."""
        g = self.m.grid
        idx = np.argwhere(frontier)
        if len(idx) == 0:
            return []
        c = g.center(idx)
        key = np.floor(c / self.s.cluster_mm).astype(np.int64)
        _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
        inv = inv.reshape(-1)
        out = []
        part = np.argwhere(g.s == PART)
        part_c = g.center(part) if len(part) else np.zeros((0, 3))
        for k in np.argsort(-cnt)[:60]:
            ctr = c[inv == k].mean(axis=0)
            near = part_c[np.linalg.norm(part_c - ctr, axis=1) < 3 * self.s.cluster_mm] if len(part_c) else part_c
            o = ctr - near.mean(axis=0) if len(near) else np.array([0.0, 0.0, 1.0])
            o = o / (np.linalg.norm(o) or 1.0)
            out.append((ctr, o, int(cnt[k])))
        return out

    def candidates(self, cur_T_cam, frontier) -> list:
        """Ranked views (best first), each safe and with its transit route, at most max_candidates."""
        s, g = self.s, self.m.grid
        rays = pixel_rays(self.intr, *s.rays)
        x_hint = np.asarray(cur_T_cam)[:3, 0]
        cur_c = np.asarray(cur_T_cam)[:3, 3]
        views = []
        for ctr, o, _n in self.patches(frontier):
            for d in _DIRS:
                if float(d @ o) < -0.2:                       # look at a patch from its open side
                    continue
                pos = ctr + d * s.standoff_mm
                T = look_at(pos, ctr, x_hint)
                if self.unsafe(self.capsule(T)) or self._visited(T) or self._blocked(T):
                    continue
                tg = g.visible(T, rays, s.min_range_mm, s.max_range_mm, frontier)
                if len(tg) < s.min_gain:
                    continue
                move = float(np.linalg.norm(pos - cur_c))
                turn = rotation_deg(np.asarray(cur_T_cam)[:3, :3], T[:3, :3])
                score = len(tg) / (1.0 + move / s.move_mm_cost + turn / s.turn_deg_cost)
                views.append(View(T, flange_pose_for(T, self.X), len(tg), score, tg))
        views.sort(key=lambda v: -v.score)
        out = []
        for v in views:
            route = self.transit(cur_T_cam, v.T_cam)
            if route is None:
                continue
            v.route = route
            out.append(v)
            if len(out) >= s.max_candidates:
                break
        return out

    def _near(self, T, poses) -> bool:
        return any(np.linalg.norm(V[:3, 3] - T[:3, 3]) < self.s.revisit_mm and
                   rotation_deg(V[:3, :3], T[:3, :3]) < self.s.revisit_deg for V in poses)

    def _visited(self, T) -> bool:
        return self._near(T, self.visited)

    def _blocked(self, T) -> bool:
        return self._near(T, self.blocked)

    def transit(self, Ta, Tb):
        """Flange poses from the camera at Ta to the camera at Tb: straight if that is safe, else up to a
        safe height, over, down. None if no such way is safe."""
        if not self.segment_unsafe(Ta, Tb):
            return [flange_pose_for(Tb, self.X)]
        n = np.asarray(self.m.table["n"], dtype=float)
        safe_h = max(TBL.height(self.m.table, np.asarray(Ta)[:3, 3]), TBL.height(self.m.table, np.asarray(Tb)[:3, 3]),
                     self.m.top_height() + self.s.standoff_mm)
        up_a, up_b = np.array(Ta, dtype=float), np.array(Tb, dtype=float)
        up_a[:3, 3] += n * (safe_h - TBL.height(self.m.table, up_a[:3, 3]))
        up_b[:3, 3] += n * (safe_h - TBL.height(self.m.table, up_b[:3, 3]))
        legs = [(Ta, up_a), (up_a, up_b), (up_b, Tb)]
        if any(self.segment_unsafe(a, b) for a, b in legs):
            return None
        return [flange_pose_for(T, self.X) for T in (up_a, up_b, Tb)]

    def frontier(self):
        return self.m.grid.frontier()
