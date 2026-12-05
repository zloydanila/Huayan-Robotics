"""Where to look next (next best view) and how to get there safely.

Every step: the frontier of the voxel grid (voxels.py) is grouped into patches; around every patch camera
poses are tried from a fixed set of directions at the scan distance (the same 26 cm as the wall scan:
best depth accuracy); each pose is scored by how many frontier voxels it would see (rays through the grid,
stopping at the part / table) against how far the arm has to go. The best ones go to the station, which
checks them through the controller's inverse kinematics and drives to the first that passes.

Safety of a pose and of every move (safety.py): everything on the flange -- the camera BODY, its bracket,
the wrist (rawshan/hw/camera/body.py) -- kept table_gap_mm off the table, part_gap_mm off the part seen so far
and out of the "column" under it, inside the work volume; moves checked along the real MoveL (the turn swings
the camera's ends along an arc). Every view is tried with the camera turned about its axis three ways (the
smallest wrist turn; the long side of the camera level, bracket up or down) and the first safe one is taken:
low side views need the camera lying flat, its corner would hit the table otherwise. Moves between views go
up to a safe height, over, and down (transit()) when the straight way is not safe.
Low walls (a 4-6 cm wall next to the table, the edge of a hood; 2026-12-05): level and 45 deg views of them
bring the camera body within table_gap_mm of the table, so a low patch also gets steep views (60 deg down),
a lower bar for the gain and a third try; the score's rays are dense enough to see such a thin strip.
Simulator coverage per face: experiments/object_scan/coverage.py.
What this does NOT protect against: things beside the part that the camera never saw (the Ferret sees
17-34 cm only) -- keep the table around the part clear, start with low speed, STOP at hand.
"""
import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from rawshan.scan.object import table as TBL
from rawshan.scan.object.geometry import look_at, flange_pose_for, pixel_rays, rotation_deg
from rawshan.scan.object.safety import Safety
from rawshan.scan.object.voxels import PART


@dataclass
class Settings:
    standoff_mm: float = 260.0        # camera -> the surface it looks at
    min_standoff_mm: float = 200.0    # ... nearer only to keep the table in range:
    table_view_mm: float = 300.0      # looking down, the table on the camera axis no farther than this (beyond the
                                      # range the Ferret invents surfaces: 02.12) -- when the standoff allows
    min_range_mm: float = 170.0       # Ferret depth: nothing closer ...
    max_range_mm: float = 310.0       # ... nor farther than is believed (31-34 cm: islands 1-3 cm off, 02.12)
    cluster_mm: float = 60.0          # frontier patches
    rays: tuple = (32, 20)            # rays per candidate for the score (16 x 10 until 05.12: ~2 cm apart at 26 cm,
                                      # a 5 cm wall seen at 45 deg got 1-2 rows of them -- too few to be worth a view)
    min_gain_low: int = 6             # ... at a low patch (LOW_PATCH_MM): a 4-6 cm wall has few voxels to show
    table_gap_mm: float = 100.0       # air between anything on the flange (camera body, bracket, wrist) and the table
                                      # (60 -> 100 on 02.12: the robot's CV camera under ours is not in the body model)
    part_gap_mm: float = 60.0         # ... and the part as seen so far
    work_half_mm: float = 600.0       # work volume: this far around the scan's start, horizontally
    work_top_mm: float = 900.0        # ... and up to this high above the table
    max_views: int = 60
    min_gain: int = 12                # a view must show at least this many frontier voxels (10 mm each)
    max_candidates: int = 15          # best views handed to the IK check per step
    move_mm_cost: float = 400.0       # score = gain / (1 + move / this + turn / turn_cost)
    turn_deg_cost: float = 90.0
    revisit_mm: float = 40.0          # a view this close to a shot already taken ...
    revisit_deg: float = 10.0         # ... and turned less than this is not taken again


ROLL_KEEP_MM = 15.0     # the smallest wrist turn is kept unless another turn is this much farther from the table

# view directions (from the patch towards the camera): the 26 neighbours of a cube, not from below. (8 steeper
# ones, ~63 deg, tried 02.12 for reach: in the simulation they only added views -- 31 -> 60 on the box)
_DIRS = [np.array(d, dtype=float) / np.linalg.norm(d) for d in itertools.product((-1, 0, 1), repeat=3)
         if any(d) and d[2] >= 0]
# ... and for a LOW patch (a wall next to the table, e.g. the 5 cm edge of a hood) also 8 steep ones, 60 deg
# down: level and 45 deg views of it bring the camera body within table_gap_mm of the table, and the steep one
# also keeps the camera farther from the robot's base (reach) for the wall facing the robot
LOW_PATCH_MM = 90.0     # a frontier patch this low above the table is "low"
LOW_TRIES = 3           # ... its voxels get a third try (frontier()), others are given up after two
_STEEP = [np.array([math.cos(a) * 0.5, math.sin(a) * 0.5, math.sqrt(3) / 2]) for a in np.radians(np.arange(0, 360, 45))]


@dataclass
class View:
    T_cam: np.ndarray
    flange: list
    gain: int
    score: float
    targets: np.ndarray = field(repr=False)
    route: list = field(default_factory=list)      # flange poses to drive through (the last = this view)


class Planner:
    def __init__(self, model, T_flange_depth, intr: dict, start_cam_T, settings: Settings = None, safety: Safety = None):
        self.m, self.X, self.intr = model, np.asarray(T_flange_depth, dtype=float), intr
        self.s = settings or Settings()
        self.safety = safety or Safety(model.table, self.X, self.s)
        self.safety.set_work_center(np.asarray(start_cam_T)[:3, 3])
        f = np.linalg.inv(self.X)[:3, 3]                 # where the flange is, seen from the camera
        self._flange_dir = float(np.arctan2(f[1], f[0]))  # ... its direction in the image plane
        self.visited = []                 # camera poses of the shots taken (no second shot from the same place)
        self.blocked = []                 # camera poses the arm cannot reach (IK said no) -- not offered again
        self.n_unreachable = 0            # views left out (last planning) only because the arm cannot reach them

    # --- safety (safety.py) -------------------------------------------------------------------

    def refresh(self):
        """The model changed: what the things on the flange must keep off."""
        self.safety.set_part(self.m.grid, self.m.solid_mask)

    def unsafe(self, T_cam) -> str:
        return self.safety.cam_pose_unsafe(T_cam)

    def segment_unsafe(self, Ta, Tb) -> str:
        """A straight move (MoveL) of the camera from Ta to Tb."""
        return self.safety.cam_move_unsafe(Ta, Tb)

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
        part = np.argwhere(self.m.main_mask if self.m.main_mask is not None else g.s == PART)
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
        self.n_unreachable = 0
        for ctr, o, _n in self.patches(frontier):
            low = TBL.height(self.m.table, ctr) < LOW_PATCH_MM
            for d in (_DIRS + _STEEP) if low else _DIRS:
                if float(d @ o) < -0.2:                       # look at a patch from its open side
                    continue
                off = s.standoff_mm
                if d[2] > 0.5:                                # from above: keep the table in range if it can be
                    off = float(np.clip(s.table_view_mm - TBL.height(self.m.table, ctr) / d[2],
                                        s.min_standoff_mm, s.standoff_mm))
                pos = ctr + d * off
                rolls = self._safe_rolls(pos, ctr, x_hint)
                if not rolls or self._visited(rolls[0]):
                    continue
                if all(self._blocked(T) for T in rolls):
                    self.n_unreachable += 1                   # safe, but the arm cannot get there (IK said no)
                    continue
                tg = g.visible(rolls[0], rays, s.min_range_mm, s.max_range_mm, frontier)
                if len(tg) < (s.min_gain_low if low else s.min_gain):
                    continue
                move = float(np.linalg.norm(pos - cur_c))
                score = len(tg) / (1.0 + move / s.move_mm_cost)
                views.append((score, len(tg), tg, rolls))
        views.sort(key=lambda v: -v[0])
        out = []
        for score, gain, tg, rolls in views:
            for T in rolls:                                  # farthest from the table first; the first with a way
                if self._blocked(T):
                    continue
                route = self.transit(cur_T_cam, T)
                if route is None:
                    continue
                turn = rotation_deg(np.asarray(cur_T_cam)[:3, :3], T[:3, :3])
                v = View(T, flange_pose_for(T, self.X), gain, score / (1.0 + turn / s.turn_deg_cost), tg)
                v.route = route
                out.append(v)
                break
            if len(out) >= s.max_candidates:
                break
        return out

    def _safe_rolls(self, pos, target, x_hint) -> list:
        """The camera at pos looking at target, turned about its axis: the smallest wrist turn from now, the
        long side of the camera level (two ways), the flange side of the camera up -- the safe ones, farthest
        from the table first (the smallest turn first if it is within ROLL_KEEP_MM of the best). The caller
        takes the first one it has a safe way to (a turn of the wrist near the part may not be).
        Why farthest (2026-12-02, an emergency stop on the robot): looking down at 45 deg with the flange side
        of the camera towards the table, what hangs there (the bracket, the robot's own CV camera -- not in the
        body model) came down to the table; the turn that keeps the flange side up keeps all of it up."""
        z = np.asarray(target, dtype=float) - pos
        z /= np.linalg.norm(z)
        hints = [x_hint]
        level = np.cross(z, [0.0, 0.0, 1.0])
        if np.linalg.norm(level) > 0.2:
            hints += [level, -level]
        up = np.array([0.0, 0.0, 1.0]) - z * z[2]
        if np.linalg.norm(up) > 0.2:                      # the flange side (in the image plane) straight up
            e1 = up / np.linalg.norm(up)
            e2 = np.cross(z, e1)
            hints.append(np.cos(self._flange_dir) * e1 - np.sin(self._flange_dir) * e2)
        safe = []
        for k, h in enumerate(hints):
            T = look_at(pos, target, h)
            if self.unsafe(T):
                continue
            gap = self.safety.table_gap(self.safety.flange_of(T))[0]
            safe.append((gap + (ROLL_KEEP_MM if k == 0 else 0.0), T))
        safe.sort(key=lambda r: -r[0])
        return [T for _, T in safe]

    def _near(self, T, poses) -> bool:
        """Same place, looking the same way -- the turn about the camera's own axis does not change the view."""
        cos = np.cos(np.radians(self.s.revisit_deg))
        return any(np.linalg.norm(V[:3, 3] - T[:3, 3]) < self.s.revisit_mm and
                   float(V[:3, 2] @ T[:3, 2]) > cos for V in poses)

    def _visited(self, T) -> bool:
        return self._near(T, self.visited)

    def _blocked(self, T) -> bool:
        """The arm could not reach this pose -- with this turn about the camera axis: another turn of the same
        view may be reachable (the wrist joints), so unlike _visited the turn counts here."""
        return any(np.linalg.norm(V[:3, 3] - T[:3, 3]) < self.s.revisit_mm and
                   rotation_deg(V[:3, :3], T[:3, :3]) < self.s.revisit_deg for V in self.blocked)

    def transit(self, Ta, Tb):
        """Flange poses from the camera at Ta to the camera at Tb: straight if that is safe, else up to a
        safe height, over, down. None if no such way is safe. Where the camera is now may itself be closer than
        the gaps (the operator left it there, the part turned out bigger than first seen): then only the way
        straight up away from the table is allowed out of it."""
        start_bad = bool(self.unsafe(Ta))
        if not start_bad and not self.segment_unsafe(Ta, Tb):
            return [flange_pose_for(Tb, self.X)]
        n = np.asarray(self.m.table["n"], dtype=float)
        safe_h = max(TBL.height(self.m.table, np.asarray(Ta)[:3, 3]), TBL.height(self.m.table, np.asarray(Tb)[:3, 3]),
                     self.safety.solid_top + self.s.standoff_mm)
        up_a, up_b = np.array(Ta, dtype=float), np.array(Tb, dtype=float)
        up_a[:3, 3] += n * (safe_h - TBL.height(self.m.table, up_a[:3, 3]))
        up_b[:3, 3] += n * (safe_h - TBL.height(self.m.table, up_b[:3, 3]))
        legs = ([] if start_bad else [(Ta, up_a)]) + [(up_a, up_b), (up_b, Tb)]
        if any(self.segment_unsafe(a, b) for a, b in legs):
            return None
        return [flange_pose_for(T, self.X) for T in (up_a, up_b, Tb)]

    def frontier(self):
        """Unknown space at THE part + its voxels seen only once (one more look: real or a phantom)."""
        g = self.m.grid
        f = g.frontier(part=self.m.main_mask, max_tries=LOW_TRIES)
        k = np.flatnonzero((f & (g.tries >= 2)).reshape(-1))     # given up after 2 tries -- except low by the
        if len(k):                                               # table: the steep views of it come late
            h = TBL.height(self.m.table, g.center(np.array(np.unravel_index(k, f.shape)).T))
            f.reshape(-1)[k[h >= LOW_PATCH_MM]] = False
        if self.m.tentative_mask is not None:
            f |= self.m.tentative_mask & (g.tries < 1)          # one more look is enough to confirm
        return f
