"""A simulated robot place for scanning objects without the robot: a table and a part as meshes, a depth
camera that sees them like the Ferret (depth along the optical axis, nothing closer than 17 cm or farther
than ~33 cm), an arm that is where it is told to be. For tests and for trying the exploration offline:

    world = SimWorld.box_on_table(size=(400, 250, 120), at=(550, 0))
    io = SimIO(world)
    job = ObjectScanJob(io, world.table, io.T_flange_depth, folder)
    while not job.done: job.tick()

Robot base frame, mm; the table top is the plane z = 0.
"""
import numpy as np

from rawshan.scan.object.geometry import camera_T, depth_to_points, look_at, flange_pose_for

# like the real calibration (calib/hand_eye.json): camera axis = flange axis, ~7 cm off to the side
SIM_T_FLANGE_DEPTH = np.array([[1, 0, 0, -16.0], [0, 1, 0, -71.0], [0, 0, 1, 46.0], [0, 0, 0, 1]], dtype=float)
# the Ferret depth image scaled down 4x (1280x800 -> 320x200) to keep the simulation quick
SIM_INTR = dict(width=320, height=200, fx=956.29 / 4, fy=956.29 / 4, cx=635.47 / 4, cy=395.57 / 4)


class SimWorld:
    def __init__(self, meshes, min_range_mm: float = 170.0, max_range_mm: float = 335.0):
        import open3d as o3d
        self.scene = o3d.t.geometry.RaycastingScene()
        self.part_ids = []
        for m, is_part in meshes:
            gid = self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
            if is_part:
                self.part_ids.append(gid)
        self.meshes = meshes
        self.min_range, self.max_range = min_range_mm, max_range_mm
        self.table = dict(n=[0.0, 0.0, 1.0], d=0.0, center=[550.0, 0.0, 0.0])

    @staticmethod
    def _box(size, at_xy, z0=0.0):
        import open3d as o3d
        sx, sy, sz = size
        m = o3d.geometry.TriangleMesh.create_box(sx, sy, sz)
        m.translate((at_xy[0] - sx / 2, at_xy[1] - sy / 2, z0))
        return m

    @classmethod
    def table_mesh(cls):
        return cls._box((1600.0, 1600.0, 20.0), (550.0, 0.0), z0=-20.0)

    @classmethod
    def box_on_table(cls, size=(400.0, 250.0, 120.0), at=(550.0, 0.0)):
        return cls([(cls.table_mesh(), False), (cls._box(size, at), True)])

    @classmethod
    def step_on_table(cls, at=(550.0, 0.0)):
        """An L-shaped part (a step): a low slab with a taller block on one end -- the top is not one plane."""
        lo = cls._box((420.0, 260.0, 60.0), at)
        hi = cls._box((160.0, 260.0, 90.0), (at[0] + 130.0, at[1]), z0=60.0)
        return cls([(cls.table_mesh(), False), (lo, True), (hi, True)])

    @classmethod
    def hood_on_table(cls, size=(460.0, 320.0), edge_mm=50.0, crown_mm=130.0, at=(550.0, 0.0)):
        """A curved part like a small hood / fender: a solid whose top is a dome, crown_mm in the middle and
        edge_mm at the sides (curved across y, less along x), straight walls down to the table."""
        import open3d as o3d
        L, W = size
        nx, ny = 47, 33
        xs, ys = np.linspace(-L / 2, L / 2, nx), np.linspace(-W / 2, W / 2, ny)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        Z = edge_mm + (crown_mm - edge_mm) * (1 - (Y / (W / 2)) ** 2) * (1 - 0.35 * (X / (L / 2)) ** 2)
        top = np.c_[X.ravel() + at[0], Y.ravel() + at[1], Z.ravel()]
        bot = np.c_[X.ravel() + at[0], Y.ravel() + at[1], np.zeros(nx * ny)]
        V = np.vstack([top, bot])
        off = nx * ny
        idx = lambda i, j: i * ny + j
        F = []
        for i in range(nx - 1):
            for j in range(ny - 1):
                a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
                F += [(a, b, c), (a, c, d), (a + off, c + off, b + off), (a + off, d + off, c + off)]
        ring = [idx(i, 0) for i in range(nx)] + [idx(nx - 1, j) for j in range(1, ny)] + \
               [idx(i, ny - 1) for i in range(nx - 2, -1, -1)] + [idx(0, j) for j in range(ny - 2, 0, -1)]
        for a, b in zip(ring, ring[1:] + ring[:1]):
            F += [(a, b + off, b), (a, a + off, b + off)]       # outward
        m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(np.array(F)))
        m.compute_triangle_normals()
        return cls([(cls.table_mesh(), False), (m, True)])

    def render(self, T_base_depth, intr=SIM_INTR) -> np.ndarray:
        """Depth image (mm along the optical axis, 0 = nothing) seen by a camera at T_base_depth."""
        import open3d as o3d
        from rawshan.scan.object.geometry import pixel_rays
        w, h = intr["width"], intr["height"]
        d_cam = pixel_rays(intr, w, h)                       # one ray per pixel, row-major
        R, o = np.asarray(T_base_depth)[:3, :3], np.asarray(T_base_depth)[:3, 3]
        rays = np.hstack([np.broadcast_to(o, d_cam.shape), d_cam @ R.T]).astype(np.float32)
        t = self.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        z = t * d_cam[:, 2]                                  # distance along the ray -> along the axis
        z[~np.isfinite(z) | (z < self.min_range) | (z > self.max_range)] = 0.0
        return z.reshape(h, w).astype(np.float32)

    def part_surface_points(self, n: int = 20000) -> np.ndarray:
        """Points on the part's surfaces that can be seen at all (not lying on the table), for coverage."""
        pts = []
        for m, is_part in self.meshes:
            if is_part:
                pts.append(np.asarray(m.sample_points_uniformly(n).points))
        p = np.vstack(pts)
        return p[p[:, 2] > 2.0]


class _Done:
    def __init__(self, v):
        self.v = v

    def done(self):
        return True

    def result(self):
        return self.v


class SimIO:
    """The station's side of ObjectScanJob, simulated: moves are instant, IK = a reach envelope."""
    REACH_MM = (250.0, 950.0)

    def __init__(self, world: SimWorld, start_cam_pos=(550.0, 60.0, 430.0), look_at_pt=(550.0, 0.0, 120.0)):
        self.world = world
        self.T_flange_depth = SIM_T_FLANGE_DEPTH
        T = look_at(np.array(start_cam_pos), np.array(look_at_pt))
        self._pose = flange_pose_for(T, self.T_flange_depth)
        self.messages, self.routes, self.refused = [], [], 0

    def pose(self):
        return tuple(self._pose)

    def capture(self) -> dict:
        T = camera_T(self._pose, self.T_flange_depth)
        d = self.world.render(T)
        g = np.full(d.shape, 128, np.uint8)
        return dict(depth_mm=d, color_bgr=np.dstack([g, g, g]), ir_gray=g, intr=dict(SIM_INTR))

    def to_cloud(self, cap):
        return _Done((depth_to_points(cap["depth_mm"], cap["intr"]) / 1000.0, None))

    def move_step(self, pose, speed) -> bool:
        self._pose = list(pose)
        return True

    def route_ok(self, route):
        for pose, _, _ in route:
            r = float(np.linalg.norm(np.asarray(pose[:2])))
            if not (self.REACH_MM[0] <= r <= self.REACH_MM[1]):
                self.refused += 1
                return False, f"вне досягаемости ({r:.0f} мм)"
        self.routes.append(route)
        return True, ""

    def msg(self, text, level="info"):
        self.messages.append((level, text))


def sim_process_job(depth_avg, color_bgr, ir_avg, intr: dict, depth_trunc_m: float):
    """Drop-in for scan/capture._process_job on simulated frames (no projector speckle for the IR-guided
    denoise to work on): plain back-projection. Module level so a worker process can import it."""
    pts = depth_to_points(depth_avg, intr, step=2) / 1000.0
    return pts.astype(np.float32), None
