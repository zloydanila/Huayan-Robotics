"""Is a pose / a move of the arm safe for what hangs on the flange (camera body, bracket, wrist)?

Everything on the flange is a set of capsules (rawshan/hw/camera/body.py), sampled into spheres. A pose is
safe when every sphere is
  * at least table_gap_mm of air above the table (the taught plane, scan/object/table.py);
  * inside the work volume (work_half_mm around where the scan started, up to work_top_mm above the table)
    -- once a scan has started;
  * at least part_gap_mm of air from the part as seen so far (voxels dilated), and not in the "column" under
    any seen bit of it: per cell of the table, not lower than the part's highest point there -- what is under
    a seen surface is unknown and may be part of it;
and a move is checked at poses along it the way the controller drives a MoveL: the flange along a straight
line, the orientation along the shortest turn (geometry.interp_T) -- a turn swings the camera's ends out
along an arc, a straight line between the end poses' points would cut the corner.

What this does NOT protect against: things the camera never saw (it sees 17-34 cm only), the arm's links
above the wrist, a tool on the QuickLink unless it is put into calib/camera_body.json.
"""
import math

import numpy as np

from rawshan.calib.collect import pose_to_T
from rawshan.hw.camera import body as flange_body
from rawshan.scan.object import table as TBL
from rawshan.scan.object.geometry import interp_T, rot_log
from rawshan.scan.object.voxels import PART, dilate_box


class Safety:
    def __init__(self, table: dict, T_flange_depth, settings, body: flange_body.Body = None):
        self.table, self.s = table, settings
        self.X = np.asarray(T_flange_depth, dtype=float)
        self.Xi = np.linalg.inv(self.X)
        self.body = body or flange_body.Body(flange_body.load(self.X))
        self.reach = float(np.linalg.norm(self.body.pts, axis=1).max() + self.body.r_max)   # for the step of a turn
        self.work_center = None
        self.grid = self._forbidden = self._column = None
        self.solid_top = 0.0                  # height of the highest solid voxel above the table (transit height)

    # --- what to keep off ---------------------------------------------------------------------

    def set_work_center(self, cam_pos):
        """The work volume is around the table point under where the scan started."""
        c = np.asarray(cam_pos, dtype=float)
        self.work_center = c - np.asarray(self.table["n"], dtype=float) * TBL.height(self.table, c)

    def set_part(self, grid, solid=None):
        """What was seen so far (after the model changed): every PART voxel is kept part_gap_mm off; the column
        under a surface only under `solid` (THE part + other confirmed pieces; None = every PART voxel) -- a
        phantom seen once must not close the space under it."""
        g, s = grid, self.s
        part = g.s == PART
        r = int(math.ceil((s.part_gap_mm + self.body.r_max) / g.res))
        self.grid = g
        self._forbidden = dilate_box(part, r)
        part = part if solid is None else solid
        top = TBL.height(self.table, g.center(np.argwhere(part))) if part.any() else np.zeros(0)
        self.solid_top = float(top.max()) if len(top) else 0.0
        # the column: per XY cell, the highest part voxel there (spread r cells around), as a base Z
        nz = part.shape[2]
        top_k = np.where(part.any(axis=2), nz - 1 - np.argmax(part[:, :, ::-1], axis=2), -1)
        col = top_k.copy()
        for axis in (0, 1):                                              # max filter, r cells each way
            for _ in range(r):
                col = np.maximum(col, np.maximum(np.roll(col, 1, axis), np.roll(col, -1, axis)))
        self._column = np.where(col >= 0, g.lo[2] + (col + 1) * g.res, -np.inf) + s.part_gap_mm

    # --- checks -------------------------------------------------------------------------------

    def flange_of(self, T_cam) -> np.ndarray:
        return np.asarray(T_cam, dtype=float) @ self.Xi

    def table_gap(self, T_flange):
        """(air between the lowest thing on the flange and the table, mm; what it is)."""
        h = TBL.height(self.table, self.body.in_base(T_flange)) - self.body.r
        i = int(np.argmin(h))
        return float(h[i]), self.body.name(i)

    def pose_unsafe(self, T_flange) -> str:
        """'' if the flange pose is safe, else why not (Russian, for the operator)."""
        s, b = self.s, self.body
        pts = b.in_base(T_flange)
        h = TBL.height(self.table, pts)
        low = h - b.r
        if (low < s.table_gap_mm).any():
            return f"{b.name(int(np.argmin(low)))} ближе {s.table_gap_mm / 10:.0f} см к столу"
        if self.work_center is not None:
            if (h > s.work_top_mm).any():
                return "выше рабочей зоны"
            if (np.abs(pts[:, :2] - self.work_center[:2]) > s.work_half_mm).any():
                return "вне рабочей зоны"
        if self.grid is not None:
            ijk, inside = self.grid.index(pts)
            q = ijk[inside]
            if len(q):
                hit = self._forbidden[q[:, 0], q[:, 1], q[:, 2]]
                if hit.any():
                    return f"{b.name(int(np.flatnonzero(inside)[np.argmax(hit)]))} близко к детали"
                under = pts[inside, 2] - b.r[inside] < self._column[q[:, 0], q[:, 1]]
                if under.any():
                    return f"{b.name(int(np.flatnonzero(inside)[np.argmax(under)]))} над деталью ниже её верха"
        return ""

    def move_unsafe(self, Ta_flange, Tb_flange, step_mm: float = 15.0) -> str:
        """A MoveL of the flange from Ta to Tb, checked every step_mm of travel of the farthest point."""
        Ta, Tb = np.asarray(Ta_flange, dtype=float), np.asarray(Tb_flange, dtype=float)
        turn = float(np.linalg.norm(rot_log(Ta[:3, :3].T @ Tb[:3, :3])))
        travel = float(np.linalg.norm(Tb[:3, 3] - Ta[:3, 3])) + turn * self.reach
        n = max(2, int(math.ceil(travel / step_mm)) + 1)
        for t in np.linspace(0.0, 1.0, n):
            why = self.pose_unsafe(interp_T(Ta, Tb, t))
            if why:
                return why
        return ""

    def cam_pose_unsafe(self, T_cam) -> str:
        return self.pose_unsafe(self.flange_of(T_cam))

    def cam_move_unsafe(self, Ta_cam, Tb_cam) -> str:
        return self.move_unsafe(self.flange_of(Ta_cam), self.flange_of(Tb_cam))

    def route_unsafe(self, start_flange_pose, poses) -> str:
        """A route of flange poses [x, y, z, rx, ry, rz] driven one MoveL after another from start."""
        prev = pose_to_T(start_flange_pose)
        for p in poses:
            cur = pose_to_T(p)
            why = self.move_unsafe(prev, cur)
            if why:
                return why
            prev = cur
        return ""
