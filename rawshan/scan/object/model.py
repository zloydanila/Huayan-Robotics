"""The object as scanned so far: every frame placed in the robot base (robot pose x hand-eye), refined
against what is already there (ICP, a few mm), split into the object and the table, merged into one cloud
(the result) and into the voxel grid (what is still to be seen, where the arm may move).

Placing frames by the robot pose, not by stitching frame to frame: the frames of a 3D object overlap in all
directions (top, sides, corners), there is no grid to stitch along; the robot pose + hand-eye already puts
a frame within a few mm (point checks on the wall: 2-4 mm), ICP against the model takes the rest. A frame
whose ICP does not agree well stays where the robot pose put it.

THE part = the connected piece first seen (2026-12-02, the first real scan: a box on a table, 60 views spent
on the table around it). Above the part the table is ~35 cm away -- at the very edge of the Ferret's range,
where it gives islands measured 1-3 cm too high: they passed for "part". And a table has other things on it
(a cable, the robot's own base, the table's edge). So:
  * surface points only up to max_range (31 cm: beyond it the depth is not believed);
  * the table band is TABLE_BAND_MM;
  * a PART voxel counts once CONFIRM_FRAMES frames saw it: the phantoms (blobs the Ferret invents where the
    surface behind is out of range) move from frame to frame -- on the real scan 95 % of them were seen by
    one frame only, none by three; 64 % of the box's voxels by three or more. Seen once next to the part =
    "tentative": the planner looks there again (frontier), what is real gets confirmed;
  * confirmed PART voxels are grouped into connected pieces (gaps up to ~1 voxel bridged); the biggest one
    is THE part (a bigger piece found later takes over from a speck), every piece touching it later joins.
    Only THE part is explored, measured and saved; everything else stays PART in the grid -- obstacles for
    the arm (the "column" under a surface only for THE part and other confirmed pieces).
"""
import numpy as np

from rawshan.scan.object import table as TBL
from rawshan.scan.object.geometry import transform, pixel_rays, rotation_deg, sample_pixels
from rawshan.scan.object.voxels import VoxelGrid, PART, TABLE

TABLE_BAND_MM = 12.0         # this close to the table plane = the table (the table seen at an angle /
                             # far: +-5..10 mm; real scans 02.12)
CONNECT_MM = 25.0            # confirmed voxels this close (centre to centre) are one piece: 1-voxel gaps bridged
GROW_STEPS = 4               # the part grows this many voxels out of its confirmed core through unconfirmed ones
LOOK_AGAIN_STEPS = 20        # ... and is looked at again this far (unconfirmed voxels joined to it)
CONFIRM_FRAMES = 2           # a part voxel is believed once this many frames saw it
MIN_CONFIRMED = 30           # until this many voxels are confirmed, THE part is picked from all PART voxels
GRID_RES_MM = 10.0
FUSE_VOXEL_MM = 1.5          # the merged cloud (the result)
ICP_VOXEL_MM = 4.0
ICP_MAX_DIST_MM = 8.0
ICP_MAX_SHIFT_MM = 8.0       # a correction bigger than this is not believed (keep the robot-pose placement)
ICP_MAX_TURN_DEG = 2.0
ICP_MIN_FITNESS = 0.3
ICP_MIN_GAIN_MM = 0.15       # ignore subpixel improvements on already aligned frames
ICP_MIN_GAIN_RATIO = 0.2     # improvement required relative to both initial error and motion
GRID_MARGIN_MM = 450.0       # the grid reaches this far around the part (where the camera will be)


class ObjectModel:
    def __init__(self, table: dict, min_range_mm: float = 170.0, max_range_mm: float = 310.0):
        self.table = table
        self.min_range, self.max_range = min_range_mm, max_range_mm
        self.grid = None
        self.pts = np.zeros((0, 3))          # everything above the table (base, mm), merged: the part + other things
        self.cols = np.zeros((0, 3))
        self.main_mask = None                # grid-shaped: THE part's voxels (see the module doc)
        self.tentative_mask = None           # part voxels seen once, next to THE part: to look at again
        self.solid_mask = None               # THE part + other confirmed pieces: the arm keeps out from under them
        self._main_xyz = None                # centres of THE part's voxels (survive the grid growing)
        self.others = 0                      # voxels of other pieces (not the part) -- for the operator
        self.frames = 0
        self.icp = []                        # per frame: dict(used, shift_mm, turn_deg, fitness)
        self.placements = []                 # per frame: its final T_base_depth (mm), ICP included (mesh.py)

    # --- the part's size -------------------------------------------------------------------------

    def part_sel(self) -> np.ndarray:
        """Which of self.pts belong to THE part (bool, len(pts))."""
        if len(self.pts) == 0 or self.main_mask is None:
            return np.zeros(len(self.pts), bool)
        m = self.main_mask
        ijk, inside = self.grid.index(self.pts)
        sel = np.zeros(len(self.pts), bool)
        q = ijk[inside]
        sel[np.flatnonzero(inside)] = m[q[:, 0], q[:, 1], q[:, 2]]
        return sel

    def part_pts(self) -> np.ndarray:
        return self.pts[self.part_sel()]

    def part_box(self):
        """(lo, hi) of THE part seen so far, or None."""
        p = self.part_pts()
        if len(p) == 0:
            return None
        return p.min(axis=0), p.max(axis=0)

    def top_height(self, part_only: bool = False) -> float:
        """Highest point above the table (mm): of anything seen (for safe heights), or of THE part only."""
        p = self.part_pts() if part_only else self.pts
        return float(TBL.height(self.table, p).max()) if len(p) else 0.0

    # --- a frame ---------------------------------------------------------------------------------

    def split(self, pts_base):
        h = TBL.height(self.table, pts_base)
        return pts_base[h > TABLE_BAND_MM], pts_base[np.abs(h) <= TABLE_BAND_MM], h > TABLE_BAND_MM

    def _icp(self, part_pts):
        """Correction (4x4) of a frame's object points against the model, or identity with why not."""
        import open3d as o3d
        info = dict(used=False, reason="few_points", shift_mm=0.0, turn_deg=0.0, fitness=0.0)
        target = self.part_pts()
        if len(target) < 3000 or len(part_pts) < 1000:
            return np.eye(4), info
        src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(part_pts)).voxel_down_sample(ICP_VOXEL_MM)
        dst = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(target)).voxel_down_sample(ICP_VOXEL_MM)
        dst.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3 * ICP_VOXEL_MM, max_nn=30))
        registration = o3d.pipelines.registration
        initial = registration.evaluate_registration(src, dst, ICP_MAX_DIST_MM)
        if initial.fitness < ICP_MIN_FITNESS:
            info.update(reason="overlap", fitness=round(float(initial.fitness), 3))
            return np.eye(4), info
        reg = registration.registration_icp(
            src, dst, ICP_MAX_DIST_MM, np.eye(4), registration.TransformationEstimationPointToPlane(),
            registration.ICPConvergenceCriteria(max_iteration=30))
        T = np.asarray(reg.transformation)
        if not np.isfinite(T).all() or not np.isfinite(reg.fitness):
            info.update(reason="invalid")
            return np.eye(4), info
        # A small translation at the base origin can still swing the observed wall several mm.
        shift = float(np.linalg.norm(T[:3, 3]))
        turn = rotation_deg(np.eye(3), T[:3, :3])
        motion = float(np.linalg.norm(transform(T, part_pts) - part_pts, axis=1).max())
        if not np.isfinite([shift, motion, turn]).all():
            info.update(reason="invalid")
            return np.eye(4), info
        info.update(shift_mm=round(shift, 2), turn_deg=round(turn, 2), motion_mm=round(motion, 2),
                    fitness=round(float(reg.fitness), 3))
        if reg.fitness < ICP_MIN_FITNESS or max(shift, motion) > ICP_MAX_SHIFT_MM or turn > ICP_MAX_TURN_DEG:
            info.update(reason="limits")
            return np.eye(4), info

        # Score BOTH placements against the original correspondences. Otherwise sliding along
        # a flat top can win new matches while displacing a newly visible side of the part.
        i, j = np.asarray(initial.correspondence_set).T
        a, b, normals = np.asarray(src.points)[i], np.asarray(dst.points)[j], np.asarray(dst.normals)[j]

        def error(points):
            return float(np.median(np.abs(np.einsum("ij,ij->i", points - b, normals))))

        before = error(a)
        gain = before - error(transform(T, a))
        if not np.isfinite(gain):
            info.update(reason="invalid")
            return np.eye(4), info
        info.update(gain_mm=round(gain, 3))
        if gain < max(ICP_MIN_GAIN_MM, ICP_MIN_GAIN_RATIO * max(before, motion)):
            info.update(reason="weak_gain")
            return np.eye(4), info
        info.update(used=True, reason="accepted")
        return T, info

    def integrate(self, T_base_depth, depth_mm, intr: dict, pts_cam_m, cols=None) -> dict:
        """One frame: depth image (raw, mm: free / empty space) + its processed cloud (camera frame, m: the
        surface). Returns dict(part_points, table_points, icp, T) -- T is the frame's final placement."""
        pc = np.asarray(pts_cam_m, dtype=float) * 1000.0
        keep = (pc[:, 2] >= self.min_range) & (pc[:, 2] <= self.max_range) if len(pc) else np.zeros(0, bool)
        pc = pc[keep]
        if cols is not None:
            cols = np.asarray(cols, dtype=float)[keep]
        pts = transform(T_base_depth, pc) if len(pc) else np.zeros((0, 3))
        part, tab, is_part = self.split(pts)
        C, info = self._icp(part)
        T = C @ np.asarray(T_base_depth, dtype=float)
        if info["used"]:
            pts = transform(C, pts)
            part, tab, is_part = self.split(pts)
        self.icp.append(info)
        self.placements.append(T)
        self._grow(part)
        if self.grid is None:
            return dict(part_points=0, table_points=len(tab), icp=info, T=T)
        self._spaces(T, depth_mm, intr)
        self.grid.mark_surface(tab, TABLE)
        self.grid.mark_surface(part, PART)
        self._update_main()
        if len(part):
            c = np.zeros((len(part), 3)) if cols is None else np.asarray(cols, dtype=float)[is_part]
            self._fuse(part, c)
        self.frames += 1
        return dict(part_points=int(len(part)), table_points=int(len(tab)), icp=info, T=T)

    def _update_main(self):
        """THE part: a core of confirmed voxels (seen by CONFIRM_FRAMES frames), connected pieces with ~1-voxel
        gaps bridged -- the biggest at first, then the pieces touching it (a bigger one found later takes over
        from a speck) -- grown a few voxels through PART voxels seen once and not yet looked at again."""
        from rawshan.scan.object.voxels import dilate26
        g = self.grid
        part = g.s == PART
        conf = part & (g.hit >= CONFIRM_FRAMES)
        base = conf if int(conf.sum()) >= MIN_CONFIRMED else part
        self.main_mask = np.zeros(g.s.shape, bool)
        self.tentative_mask = np.zeros(g.s.shape, bool)
        self.solid_mask = conf
        idx = np.argwhere(base)
        if len(idx) == 0:
            return
        c = g.center(idx)
        labels = _pieces(c, CONNECT_MM)
        if self._main_xyz is None or len(self._main_xyz) == 0:
            keep = [int(np.bincount(labels).argmax())]
        else:
            ijk, inside = g.index(self._main_xyz)
            was = np.zeros(g.s.shape, bool)
            q = ijk[inside]
            was[q[:, 0], q[:, 1], q[:, 2]] = True
            keep = [int(k) for k in np.unique(labels[was[idx[:, 0], idx[:, 1], idx[:, 2]]])]
            sizes = np.bincount(labels)
            big = int(sizes.argmax())
            if big not in keep and sizes[big] > sum(sizes[k] for k in keep):
                keep = [big]             # the first "part" was a speck (noise, a cable end): the real one took over
        core = np.zeros(g.s.shape, bool)
        sel = np.isin(labels, keep)
        core[idx[sel, 0], idx[sel, 1], idx[sel, 2]] = True
        self._main_xyz = c[sel]
        # grow the core through PART voxels touching it, at most GROW_STEPS voxels out, through unconfirmed ones
        # only while nobody looked again (tries == 0): a real wall is confirmed by the second look, a phantom
        # is not there the second time and falls out
        grow = part & (conf | (g.tries == 0))
        lo = np.maximum(idx[sel].min(axis=0) - LOOK_AGAIN_STEPS - 1, 0)        # work on the box around the core
        hi = np.minimum(idx[sel].max(axis=0) + LOOK_AGAIN_STEPS + 2, g.s.shape)
        box = tuple(slice(a, b) for a, b in zip(lo, hi))
        gb, main = grow[box], core[box]
        for _ in range(GROW_STEPS):
            main = main | (dilate26(main) & gb)
        # to look at again: seen once, not looked at again yet, joined to the part through such voxels (a wall
        # seen by one view: the second look confirms it and the core grows over it)
        reach = main
        for _ in range(LOOK_AGAIN_STEPS):
            nxt = reach | (dilate26(reach) & gb)
            if (nxt == reach).all():
                break
            reach = nxt
        self.main_mask[box] = main
        self.tentative_mask[box] = reach & ~conf[box]
        self.others = int(part.sum()) - int(main.sum())
        self.solid_mask = conf | self.main_mask

    def _grow(self, part):
        if len(part) == 0 and self.grid is None:
            return
        allp = part if len(self.pts) == 0 else np.vstack([self.pts, part]) if len(part) else self.pts
        lo, hi = allp.min(axis=0), allp.max(axis=0)
        n = np.asarray(self.table["n"], dtype=float)
        floor = (lo + hi) / 2 - n * (TBL.height(self.table, (lo + hi) / 2))     # under the part, on the table
        lo = np.minimum(lo - GRID_MARGIN_MM, floor - 30.0)
        hi = hi + GRID_MARGIN_MM
        lo[2] = min(lo[2], floor[2] - 30.0)
        if self.grid is None:
            self.grid = VoxelGrid(lo, hi, GRID_RES_MM)
        else:
            self.grid.grow_to(lo, hi)

    def _spaces(self, T, depth_mm, intr, nu: int = 64, nv: int = 40):
        """Free space along rays that came back, 'looked at, nothing' along those that did not."""
        d = np.asarray(depth_mm, dtype=np.float64)
        dirs = pixel_rays(intr, nu, nv)
        uu, vv = sample_pixels(intr, nu, nv)
        z = d[np.clip(vv.reshape(-1), 0, d.shape[0] - 1), np.clip(uu.reshape(-1), 0, d.shape[1] - 1)]
        hit = (z >= self.min_range) & (z <= self.max_range)
        R, o = T[:3, :3], T[:3, 3]
        ends_cam = dirs[hit] * (z[hit] / dirs[hit, 2])[:, None]          # depth is along the optical axis
        self.grid.mark_free(o, transform(T, ends_cam))
        self.grid.mark_empty(o, dirs[~hit] @ R.T, self.min_range, self.max_range)

    def _fuse(self, part, cols):
        import open3d as o3d
        self.pts = np.vstack([self.pts, part])
        self.cols = np.vstack([self.cols, cols])
        if len(self.pts) > 400000 or self.frames % 4 == 3:
            pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.pts))
            pc.colors = o3d.utility.Vector3dVector(np.clip(self.cols, 0, 1))
            pc = pc.voxel_down_sample(FUSE_VOXEL_MM)
            self.pts, self.cols = np.asarray(pc.points), np.asarray(pc.colors)

    def cloud(self):
        """THE part, merged, as an Open3D cloud in METRES (robot base) -- the scan's result."""
        import open3d as o3d
        sel = self.part_sel()
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.pts[sel] / 1000.0))
        pc.colors = o3d.utility.Vector3dVector(np.clip(self.cols[sel], 0, 1))
        return pc.voxel_down_sample(FUSE_VOXEL_MM / 1000.0) if sel.any() else pc


def _pieces(centres, eps_mm: float) -> np.ndarray:
    """Connected pieces of voxel centres (DBSCAN, every voxel its own core): a label per centre, all >= 0."""
    import open3d as o3d
    return np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(centres)).cluster_dbscan(
        eps=eps_mm, min_points=1))
