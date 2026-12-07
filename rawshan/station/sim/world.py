"""What the simulated camera looks at: meshes in the robot base frame (mm) + a texture on them.

Scenes (SCENES; the panel and the tests pick one by name):
  wall   a plaster wall: plane x = WALL_X_MM facing the robot, uneven by a few mm (a wide bulge, a dip,
         small waves) -- the wall scan, the heightmap and the plaster plan have something to find;
  box    a box 400 x 250 x 120 mm on the table (z = 0)        -- object scan + painting
  hood   a curved part like a small hood, 50..130 mm high       -- object scan + painting
  step   an L-shaped part (a low slab + a taller block)         -- object scan + painting
  panel  a flat panel 500 x 350 x 25 mm (a door skin, a lid)      -- object scan + painting

Every scene also has the start pose of the arm: the camera ~26 cm from the surface, looking at it.
The colour is a grey noise texture fixed to the surfaces (projected along the surface's main axis), so
image matching and the texture joins of the wall scan see a real-looking, moving picture.
"""
import numpy as np

WALL_X_MM = 1000.0             # the wall plane, in front of the robot along +X. Was 700 until the arm got the
                               # Elfin's kinematics (2026-12-07): from 70 cm the start view needs J3 = 159 deg
                               # (limit 153) -- the robot stands too close; from 1 m the start is J3 132, J5 -50
WALL_Y_MM = (-1000.0, 1000.0)
WALL_Z_MM = (-300.0, 1300.0)
TEX_MM_PX = 0.5                # texture: mm per texel
TEX_SIZE = 2048                # texels (tiles every ~1 m)
SCENES = ("wall", "box", "hood", "step", "panel")
START_STANDOFF_MM = 260.0      # the Ferret's best distance (experiments/ferret)


def wall_relief(y, z):
    """How far the wall surface stands out of the plane x = WALL_X_MM towards the robot (mm, + = closer)."""
    y, z = np.asarray(y, dtype=float), np.asarray(z, dtype=float)
    bulge = 6.0 * np.exp(-(((y - 150.0) / 260.0) ** 2 + ((z - 450.0) / 220.0) ** 2))
    dip = -4.0 * np.exp(-(((y + 300.0) / 180.0) ** 2 + ((z - 250.0) / 160.0) ** 2))
    waves = 0.8 * np.sin(y / 45.0) * np.cos(z / 60.0)
    lean = 0.004 * (z - 500.0)                     # 4 mm per metre: the wall is not plumb
    return bulge + dip + waves + lean


def _wall_mesh(step_mm=10.0):
    import open3d as o3d
    ys = np.arange(WALL_Y_MM[0], WALL_Y_MM[1] + step_mm / 2, step_mm)
    zs = np.arange(WALL_Z_MM[0], WALL_Z_MM[1] + step_mm / 2, step_mm)
    Y, Z = np.meshgrid(ys, zs, indexing="ij")
    X = WALL_X_MM - wall_relief(Y, Z)
    V = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
    ny, nz = len(ys), len(zs)
    i, j = np.meshgrid(np.arange(ny - 1), np.arange(nz - 1), indexing="ij")
    a = (i * nz + j).ravel()
    b, c, d = a + nz, a + nz + 1, a + 1
    F = np.vstack([np.c_[a, b, c], np.c_[a, c, d]])
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    m.compute_triangle_normals()
    return m


def _texture(seed=7):
    import cv2
    rng = np.random.default_rng(seed)
    t = rng.random((TEX_SIZE, TEX_SIZE)).astype(np.float32)
    t = cv2.GaussianBlur(t, (0, 0), 3) * 0.6 + cv2.GaussianBlur(t, (0, 0), 12) * 0.4
    t = (t - t.min()) / max(1e-6, float(t.max() - t.min()))
    return (60 + 160 * t).astype(np.uint8)


class SimScene:
    """Meshes + texture; render(T_base_depth, intr, step) -> (depth mm along the axis, colour BGR, hit mask)."""

    def __init__(self, name, meshes, start_cam, look_at_pt, min_range_mm=170.0, max_range_mm=335.0):
        import open3d as o3d
        self.name = name
        self.meshes = meshes                       # [(legacy TriangleMesh, kind)] kind: wall | table | part
        self.scene = o3d.t.geometry.RaycastingScene()
        for m, _ in meshes:
            self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
        self.start_cam = np.asarray(start_cam, dtype=float)
        self.look_at = np.asarray(look_at_pt, dtype=float)
        self.min_range, self.max_range = min_range_mm, max_range_mm
        self.tex = _texture()

    def render(self, T_base_depth, intr: dict, step: int = 1):
        """The picture of a camera with intrinsics intr (dict) at T_base_depth; step > 1: every step-th
        pixel each way (a smaller image of the same view -- quicker)."""
        import open3d as o3d
        from rawshan.scan.object.geometry import pixel_rays
        w, h = int(intr["width"]) // step, int(intr["height"]) // step
        d_cam = pixel_rays(intr, w, h)
        T = np.asarray(T_base_depth, dtype=float)
        R, o = T[:3, :3], T[:3, 3]
        dirs = d_cam @ R.T
        rays = np.hstack([np.broadcast_to(o, d_cam.shape), dirs]).astype(np.float32)
        hit = self.scene.cast_rays(o3d.core.Tensor(rays))
        t = hit["t_hit"].numpy()
        n = hit["primitive_normals"].numpy()
        z = t * d_cam[:, 2]
        ok = np.isfinite(z) & (z >= self.min_range) & (z <= self.max_range)
        z[~ok] = 0.0
        # colour: the texture at the hit point, projected along the surface's main axis
        p = o + dirs * np.where(np.isfinite(t), t, 0.0)[:, None]
        ax = np.argmax(np.abs(n), axis=1)
        u = np.where(ax == 0, p[:, 1], p[:, 0])
        v = np.where(ax == 2, p[:, 1], p[:, 2])
        iu = (np.floor(u / TEX_MM_PX).astype(np.int64)) % TEX_SIZE
        iv = (np.floor(v / TEX_MM_PX).astype(np.int64)) % TEX_SIZE
        g = self.tex[iv, iu]
        shade = np.clip(np.abs(np.sum(n * dirs, axis=1)), 0.3, 1.0)       # surfaces seen at a slant: darker
        g = np.where(np.isfinite(t), g * shade, 20).astype(np.uint8)
        return z.reshape(h, w).astype(np.float32), g.reshape(h, w), ok.reshape(h, w)

    def part_points(self, n=20000):
        """Points on the part (object scenes) -- for checking a scan against the truth."""
        pts = [np.asarray(m.sample_points_uniformly(n).points) for m, kind in self.meshes if kind == "part"]
        return np.vstack(pts) if pts else np.zeros((0, 3))


def make_scene(name: str) -> SimScene:
    from rawshan.scan.object.sim import SimWorld
    if name == "wall":
        mid_z = 450.0
        return SimScene("wall", [(_wall_mesh(), "wall")],
                        start_cam=(WALL_X_MM - START_STANDOFF_MM, 0.0, mid_z), look_at_pt=(WALL_X_MM, 0.0, mid_z))
    makers = dict(box=SimWorld.box_on_table, hood=SimWorld.hood_on_table, step=SimWorld.step_on_table,
                  panel=lambda: SimWorld.box_on_table(size=(500.0, 350.0, 25.0)))
    if name not in makers:
        raise ValueError(f"нет сцены {name!r}: {', '.join(SCENES)}")
    w = makers[name]()
    meshes = [(m, "part" if is_part else "table") for m, is_part in w.meshes]
    top = max(float(np.asarray(m.vertices)[:, 2].max()) for m, kind in meshes if kind == "part")
    return SimScene(name, meshes, start_cam=(550.0, 60.0, top + START_STANDOFF_MM),
                    look_at_pt=(550.0, 0.0, top))
