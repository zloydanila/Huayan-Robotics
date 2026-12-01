"""The object as scanned so far: every frame placed in the robot base (robot pose x hand-eye), refined
against what is already there (ICP, a few mm), split into the object and the table, merged into one cloud
(the result) and into the voxel grid (what is still to be seen, where the arm may move).

Placing frames by the robot pose, not by stitching frame to frame: the frames of a 3D object overlap in all
directions (top, sides, corners), there is no grid to stitch along; the robot pose + hand-eye already puts
a frame within a few mm (point checks on the wall: 2-4 mm), ICP against the model takes the rest. A frame
whose ICP does not agree well stays where the robot pose put it.
"""
import numpy as np

from rawshan.scan.object import table as TBL
from rawshan.scan.object.geometry import transform, pixel_rays, rotation_deg
from rawshan.scan.object.voxels import VoxelGrid, PART, TABLE

TABLE_BAND_MM = 8.0          # this close to the table plane = the table
GRID_RES_MM = 10.0
FUSE_VOXEL_MM = 1.5          # the merged cloud (the result)
ICP_VOXEL_MM = 4.0
ICP_MAX_DIST_MM = 8.0
ICP_MAX_SHIFT_MM = 8.0       # a correction bigger than this is not believed (keep the robot-pose placement)
ICP_MAX_TURN_DEG = 2.0
ICP_MIN_FITNESS = 0.3
GRID_MARGIN_MM = 450.0       # the grid reaches this far around the part (where the camera will be)


class ObjectModel:
    def __init__(self, table: dict, min_range_mm: float = 170.0, max_range_mm: float = 330.0):
        self.table = table
        self.min_range, self.max_range = min_range_mm, max_range_mm
        self.grid = None
        self.pts = np.zeros((0, 3))          # the object (base, mm), merged
        self.cols = np.zeros((0, 3))
        self.frames = 0
        self.icp = []                        # per frame: dict(used, shift_mm, turn_deg, fitness)

    # --- the part's size -------------------------------------------------------------------------

    def part_box(self):
        """(lo, hi) of the object seen so far, or None."""
        if len(self.pts) == 0:
            return None
        return self.pts.min(axis=0), self.pts.max(axis=0)

    def top_height(self) -> float:
        """Highest point of the object above the table (mm); 0 before anything is seen."""
        return float(TBL.height(self.table, self.pts).max()) if len(self.pts) else 0.0

    # --- a frame ---------------------------------------------------------------------------------

    def split(self, pts_base):
        h = TBL.height(self.table, pts_base)
        return pts_base[h > TABLE_BAND_MM], pts_base[np.abs(h) <= TABLE_BAND_MM], h > TABLE_BAND_MM

    def _icp(self, part_pts):
        """Correction (4x4) of a frame's object points against the model, or identity with why not."""
        import open3d as o3d
        info = dict(used=False, shift_mm=0.0, turn_deg=0.0, fitness=0.0)
        if len(self.pts) < 3000 or len(part_pts) < 1000:
            return np.eye(4), info
        src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(part_pts)).voxel_down_sample(ICP_VOXEL_MM)
        dst = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.pts)).voxel_down_sample(ICP_VOXEL_MM)
        dst.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3 * ICP_VOXEL_MM, max_nn=30))
        reg = o3d.pipelines.registration.registration_icp(
            src, dst, ICP_MAX_DIST_MM, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=30))
        T = np.asarray(reg.transformation)
        info.update(shift_mm=round(float(np.linalg.norm(T[:3, 3])), 2),
                    turn_deg=round(rotation_deg(np.eye(3), T[:3, :3]), 2), fitness=round(float(reg.fitness), 3))
        if reg.fitness >= ICP_MIN_FITNESS and info["shift_mm"] <= ICP_MAX_SHIFT_MM and info["turn_deg"] <= ICP_MAX_TURN_DEG:
            info["used"] = True
            return T, info
        return np.eye(4), info

    def integrate(self, T_base_depth, depth_mm, intr: dict, pts_cam_m, cols=None) -> dict:
        """One frame: depth image (raw, mm: free / empty space) + its processed cloud (camera frame, m: the
        surface). Returns dict(part_points, table_points, icp, T) -- T is the frame's final placement."""
        pts = transform(T_base_depth, np.asarray(pts_cam_m, dtype=float) * 1000.0)
        part, tab, is_part = self.split(pts)
        C, info = self._icp(part)
        T = C @ np.asarray(T_base_depth, dtype=float)
        if info["used"]:
            pts = transform(C, pts)
            part, tab, is_part = self.split(pts)
        self.icp.append(info)
        self._grow(part)
        if self.grid is None:
            return dict(part_points=0, table_points=len(tab), icp=info, T=T)
        self._spaces(T, depth_mm, intr)
        self.grid.mark_surface(tab, TABLE)
        self.grid.mark_surface(part, PART)
        if len(part):
            c = np.zeros((len(part), 3)) if cols is None else np.asarray(cols, dtype=float)[is_part]
            self._fuse(part, c)
        self.frames += 1
        return dict(part_points=int(len(part)), table_points=int(len(tab)), icp=info, T=T)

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
        u = ((np.arange(nu) + 0.5) * intr["width"] / nu).astype(int)
        v = ((np.arange(nv) + 0.5) * intr["height"] / nv).astype(int)
        uu, vv = np.meshgrid(u, v)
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
        """The merged object as an Open3D cloud in METRES (robot base) -- the scan's result."""
        import open3d as o3d
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.pts / 1000.0))
        pc.colors = o3d.utility.Vector3dVector(np.clip(self.cols, 0, 1))
        return pc.voxel_down_sample(FUSE_VOXEL_MM / 1000.0) if len(self.pts) else pc
