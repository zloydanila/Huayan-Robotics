"""Spray paths over a scanned part: the cloud of a scan (data/objects/<time>/model.ply, robot base) -> the
gun's moves: where the nozzle is, where it points, which way the fan lies, when the gun sprays, how fast.

    plan = plan_spray(points_mm, SpraySettings(), table=table, grid=grid)
    plan.waypoints      -> [Waypoint(pos, axis, fan, spray, speed, ...)]   base, mm
    plan.flange_poses(T_flange_gun)  -> controller poses [x, y, z, rx, ry, rz] (the gun's TCP on the flange)
    simulate_film(plan, pts, normals, s)  -> wet film per point (um): does the plan cover the part evenly?

How it is built (the usual robot painting raster, "zigzag" over each face):
  1. the cloud is thinned (voxel_mm), normals estimated and turned OUTWARD -- by the scan's voxel grid when
     there is one (out = towards the free space the camera looked through), else away from the part's middle;
     points that face the table (the underside) cannot be sprayed and are only counted;
  2. PATCHES: region growing over neighbours whose normals bend gently (smooth_deg) and stay within
     patch_angle_deg of where the patch started -- a box gives its top and four sides, a gently curved hood
     stays one patch, a sharp edge splits;
  3. per patch: its main direction n0, the long axis u of its outline (strokes along it: fewer turns), and
     STRIPES across v every pitch = fan_width * (1 - overlap), one more than needed and centred, so the
     outer stripes reach half a fan past the edges (the edges get the same film as the middle);
  4. along a stripe every point_step_mm: the AIM point = the stripe's line hits the local surface (plane
     through the nearest scanned points; beyond the part's edge the plane is extrapolated); the gun's axis =
     against the local normal (smoothed along the stripe, at most max_tilt_deg off n0 -- the wrist stays
     calm on a wavy surface), the nozzle standoff_mm back along it, the fan across the stroke (along v).
     A nozzle lower than gun_min_height_mm over the table is tilted down to stay above it (the bottom of
     a side wall); more than max_incidence_deg off the normal is a warning (thin paint there);
  5. spray on from spray_past_edge_mm before the scanned part to as far after it, lead_mm more on both
     ends with the gun off (the arm reaches speed before the paint starts), zigzag through the stripes,
     retract_mm back along the axis between patches;
  6. speed: the AIM point moves at speed_mm_s (that is what sets the film); the nozzle on a curve moves
     faster or slower, its speed is given per waypoint.

The film: Q = flow_ml_min * transfer_eff (what lands on the part), over a stripe pitch p at speed v the
mean wet film is Q / (v p) -- wet_film_um(); speed_for_film() solves it for v. simulate_film() lays the
fan (Gaussian across W/4 and along L/4, spreading with distance, cos of the incidence) along the real path.

With fit (collide.Fit: the gun's body + the camera on the flange) the planner also chooses how to hold the gun
over each patch -- flipped about its axis, leaned down, strokes turned -- so that what hangs on the flange keeps
off the table and the part (_fit_patch); the station's «Проверить» still checks every move.
NOT here yet: whether the arm can drive it (IK, joint limits) -- the station's route check does that; the gun's tool frame on the flange (T_flange_gun) is not measured;
self-shadowing in the film model (a point behind another bit of the part still gets paint).
"""
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from rawshan.scan.object.geometry import flange_pose_for

_UP = np.array([0.0, 0.0, 1.0])


@dataclass
class SpraySettings:
    standoff_mm: float = 180.0          # nozzle -> surface along the gun's axis (HVLP: 150-230 mm)
    fan_width_mm: float = 180.0         # the fan's width on the surface at standoff (a test stripe on a panel)
    fan_length_mm: float = 50.0         # ... and its length along the stroke
    overlap: float = 0.5                # of the fan width, stripe over stripe (50 % is the usual)
    speed_mm_s: float = 250.0           # of the aim point on the surface
    flow_ml_min: float = 150.0          # paint out of the gun
    transfer_eff: float = 0.5           # the part of it that lands on the part (HVLP ~ 0.5-0.65)
    max_tilt_deg: float = 30.0          # gun axis off the patch's main direction at most this
    max_incidence_deg: float = 45.0     # gun axis off the local normal: more = warning (thin, runs)
    smooth_deg: float = 12.0            # region growing: neighbour normals this close ...
    patch_angle_deg: float = 40.0       # ... and within this of the patch's first normal
    min_patch_mm2: float = 2500.0       # smaller patches get no stripes of their own (edges, noise)
    voxel_mm: float = 5.0               # the cloud thinned to this
    point_step_mm: float = 20.0         # waypoints along a stripe
    spray_past_edge_mm: float = 30.0    # gun on this far before / after the part along a stroke
    lead_mm: float = 60.0               # and this much more with the gun off (to reach speed)
    sharp_edge_inset: float = 0.0       # at a corner with another face the outer stripe is this many pitches
                                        # inside the edge (0 = on it; 0.25 gave the box's corners 30 % less)
    max_gap_mm: float = 60.0            # a hole in a stripe longer than this -> gun off over it
    retract_mm: float = 100.0           # back along the axis before / after a patch
    gun_min_height_mm: float = 60.0     # nozzle over the table at least this
    min_clear_mm: float = 90.0          # nozzle from any scanned point at least this (else warning)
    smooth_window: int = 2              # normals averaged over +-this many waypoints along a stripe
    balance_iters: int = 3              # stripe speeds evened out by the film model this many times (0 = off)
    min_speed_mm_s: float = 100.0       # stripe speeds stay within these (the arm, the paint: slower runs)
    max_speed_mm_s: float = 600.0

    @property
    def pitch_mm(self) -> float:
        return self.fan_width_mm * (1.0 - self.overlap)

    @property
    def landed_mm3_s(self) -> float:
        return self.flow_ml_min * 1000.0 / 60.0 * self.transfer_eff

    def wet_film_um(self) -> float:
        """Mean wet film over a flat face (um)."""
        return self.landed_mm3_s / (self.speed_mm_s * self.pitch_mm) * 1000.0

    def speed_for_film(self, film_um: float) -> float:
        """The aim speed (mm/s) that lays film_um of wet paint."""
        return self.landed_mm3_s / (film_um / 1000.0 * self.pitch_mm)


@dataclass
class Waypoint:
    pos: np.ndarray            # nozzle, base mm
    axis: np.ndarray           # spray direction (unit, from the nozzle towards the part)
    fan: np.ndarray            # the fan's long axis (unit, across the stroke)
    spray: bool                # gun open on the way TO this waypoint
    speed: float               # nozzle speed on the way to it, mm/s
    patch: int
    stripe: int                # -1: approach / retract, -2: transit between patches
    aim: np.ndarray = None     # the surface point it aims at
    incidence_deg: float = 0.0
    normal: np.ndarray = None  # the local surface normal there (raw)

    def T(self) -> np.ndarray:
        """T_base_gun: z = spray axis, x = fan, origin = nozzle."""
        z = self.axis / np.linalg.norm(self.axis)
        x = self.fan - z * float(self.fan @ z)
        x /= np.linalg.norm(x)
        T = np.eye(4)
        T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, self.pos
        return T


@dataclass
class Patch:
    normal: np.ndarray
    u: np.ndarray
    v: np.ndarray
    idx: np.ndarray = field(repr=False)     # its points in the prepared cloud
    area_mm2: float = 0.0
    stripes: int = 0
    edges: tuple = (None, None)             # (v-min, v-max) edges: None = free, else the angle to the next patch
    speed: float = 0.0                      # aim speed on it (film on target with its stripe spacing)
    hold: str = ""                          # how the gun is held over it when the planner had to choose (fit)


@dataclass
class SprayPlan:
    settings: SpraySettings
    waypoints: list
    patches: list
    points: np.ndarray = field(repr=False)      # the prepared cloud (mm) ...
    normals: np.ndarray = field(repr=False)     # ... and its outward normals
    unpaintable: int = 0                        # points facing the table
    paintable: np.ndarray = field(default=None, repr=False)
    warnings: dict = field(default_factory=dict)
    source: str = "cloud"                       # what it was planned over: "mesh" (mesh.ply) or "cloud" (model.ply)

    def flange_poses(self, T_flange_gun) -> list:
        return [flange_pose_for(w.T(), np.asarray(T_flange_gun, dtype=float)) for w in self.waypoints]

    def stats(self) -> dict:
        s, w = self.settings, self.waypoints
        length = spray_len = t = t_spray = 0.0
        for a, b in zip(w, w[1:]):
            d = float(np.linalg.norm(b.pos - a.pos))
            length += d
            t += d / max(b.speed, 1e-6)
            if b.spray:
                spray_len += d
                t_spray += d / max(b.speed, 1e-6)
        return dict(patches=len([p for p in self.patches if p.stripes]), stripes=sum(p.stripes for p in self.patches),
                    waypoints=len(w), path_m=round(length / 1000, 2), spray_path_m=round(spray_len / 1000, 2),
                    time_s=round(t, 1), spray_time_s=round(t_spray, 1),
                    paint_ml=round(s.flow_ml_min * t_spray / 60.0, 1), wet_film_um=round(s.wet_film_um(), 1),
                    area_m2=round(sum(p.area_mm2 for p in self.patches) / 1e6, 3),
                    unpaintable_points=int(self.unpaintable), warnings=dict(self.warnings))

    def to_json(self) -> dict:
        return dict(settings={k: getattr(self.settings, k) for k in self.settings.__dataclass_fields__},
                    stats=self.stats(),
                    waypoints=[dict(pos=[round(float(x), 2) for x in w.pos], axis=[round(float(x), 4) for x in w.axis],
                                    fan=[round(float(x), 4) for x in w.fan], spray=bool(w.spray),
                                    speed=round(float(w.speed), 1), patch=w.patch, stripe=w.stripe,
                                    incidence_deg=round(float(w.incidence_deg), 1)) for w in self.waypoints])


# --- the cloud ----------------------------------------------------------------------------------------

def _up(table):
    return _UP if table is None else np.asarray(table["n"], dtype=float)


def prepare(points_mm, s: SpraySettings, table=None, grid=None):
    """Thin, normals, turn them outward. (points, normals, facing_down mask)."""
    import open3d as o3d
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(points_mm, dtype=float)))
    pc = pc.voxel_down_sample(s.voxel_mm)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0 * s.voxel_mm, max_nn=30))
    P, N = np.asarray(pc.points).copy(), np.asarray(pc.normals).copy()
    N = orient_normals(P, N, table, grid)
    down = N @ _up(table) < -0.5
    return P, N, down


def orient_normals(P, N, table=None, grid=None):
    """Normals outward. 1) The scan's voxel grid, when there is one: out = the side where the camera saw
    through (free / looked-at space). 2) Where it cannot tell, or without it: march both ways from the point
    through the cloud itself -- out is the side that is not blocked by the part (the inner wall of a step,
    a hollow). 3) Neither tells (both open: a convex part, a plate): away from the part's middle; on a flat
    plate the middle does not tell either -> up (away from the table)."""
    N = N.copy()
    c = P.mean(axis=0)
    away = P - c
    dot = (N * away).sum(axis=1) / np.maximum(np.linalg.norm(away, axis=1), 1e-6)
    flip = dot < 0
    unsure = np.abs(dot) < 0.3
    flip[unsure] = (N[unsure] @ _up(table)) < 0
    blocked_p, blocked_m = _blocked(P, N)
    sure = blocked_p != blocked_m
    flip[sure] = blocked_p[sure]
    if grid is not None:
        from rawshan.scan.object.voxels import FREE, EMPTY
        plus = np.zeros(len(P))
        minus = np.zeros(len(P))
        for k in (1.5, 2.5):
            off = N * (k * grid.res)
            plus += np.isin(grid.state_at(P + off), (FREE, EMPTY))
            minus += np.isin(grid.state_at(P - off), (FREE, EMPTY))
        sure = plus != minus
        flip[sure] = (minus > plus)[sure]
    N[flip] *= -1
    return N


def _blocked(P, N, res: float = 8.0, reach: float = 250.0, skip: float = 20.0):
    """Does the cloud lie on the +n / -n ray from each point (from skip to reach mm)? Rays over an occupancy
    grid of the cloud itself (res mm)."""
    lo = P.min(axis=0) - res
    shape = np.ceil((P.max(axis=0) + res - lo) / res).astype(int) + 1
    occ = np.zeros(shape, dtype=bool)
    ijk = np.floor((P - lo) / res).astype(int)
    occ[ijk[:, 0], ijk[:, 1], ijk[:, 2]] = True
    out = []
    for sgn in (1.0, -1.0):
        hit = np.zeros(len(P), dtype=bool)
        for d in np.arange(skip, reach, res / 2):
            q = np.floor((P + sgn * d * N - lo) / res).astype(int)
            inside = np.all((q >= 0) & (q < shape), axis=1)
            h = np.zeros(len(P), dtype=bool)
            h[inside] = occ[q[inside, 0], q[inside, 1], q[inside, 2]]
            hit |= h
        out.append(hit)
    return out[0], out[1]


def load_grid(path):
    """data/objects/<scan>/grid.npz -> VoxelGrid (for orient_normals)."""
    from rawshan.scan.object.voxels import VoxelGrid
    z = np.load(path)
    g = VoxelGrid.__new__(VoxelGrid)
    g.s, g.lo, g.res = z["s"], np.asarray(z["lo"], dtype=float), float(z["res"])
    g.tries = np.zeros_like(g.s)
    return g


# --- patches ------------------------------------------------------------------------------------------

def segment(P, N, ok, s: SpraySettings) -> list:
    """Region growing -> [index arrays] (only points with ok), biggest first."""
    import open3d as o3d
    tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
    cos_s, cos_p = math.cos(math.radians(s.smooth_deg)), math.cos(math.radians(s.patch_angle_deg))
    label = np.full(len(P), -1)
    label[~ok] = -2
    r = 2.2 * s.voxel_mm
    flat = _flatness(P, N, tree, r)
    out = []
    for seed in np.argsort(flat):
        if label[seed] != -1:
            continue
        lab, n0, members = len(out), N[seed].copy(), [seed]
        label[seed] = lab
        q = deque([seed])
        while q:
            i = q.popleft()
            _, nb, _ = tree.search_radius_vector_3d(P[i], r)
            for j in nb:
                if label[j] != -1:
                    continue
                if N[j] @ N[i] >= cos_s and N[j] @ n0 >= cos_p:
                    label[j] = lab
                    members.append(j)
                    q.append(j)
            if len(members) % 400 == 0:                 # the patch's direction follows its middle
                m = N[members].mean(axis=0)
                n0 = m / np.linalg.norm(m)
        out.append(np.array(members))
    return sorted(out, key=len, reverse=True)


def _flatness(P, N, tree, r):
    """Seeds from the flattest places first: 1 - mean dot of a sample of neighbour normals."""
    f = np.zeros(len(P))
    for i in range(0, len(P)):
        _, nb, _ = tree.search_knn_vector_3d(P[i], 8)
        f[i] = 1.0 - float((N[np.asarray(nb)] @ N[i]).mean())
    return f


def _patch_frame(P, N, idx, up):
    n0 = N[idx].mean(axis=0)
    n0 /= np.linalg.norm(n0)
    Q = P[idx] - P[idx].mean(axis=0)
    Q2 = Q - np.outer(Q @ n0, n0)
    w, V = np.linalg.eigh(Q2.T @ Q2)
    u = V[:, np.argmax(w)]
    u = u - n0 * float(u @ n0)
    u /= np.linalg.norm(u)
    if abs(float(n0 @ up)) < 0.7:                       # a side wall: strokes horizontal when they can be
        h = np.cross(up, n0)
        if np.linalg.norm(h) > 1e-6:
            h /= np.linalg.norm(h)
            ext_u = np.ptp(Q2 @ u)
            if np.ptp(Q2 @ h) >= 0.6 * ext_u:
                u = h
    if float(u @ np.array([1.0, 1.0, 0.0])) < 0:        # a fixed sense (repeatable plans)
        u = -u
    return n0, u, np.cross(n0, u)


# --- the path -----------------------------------------------------------------------------------------

def plan_spray(points_mm, s: SpraySettings = None, table=None, grid=None, fit=None) -> SprayPlan:
    """fit: what hangs on the flange (collide.Fit) -- with it the planner holds the gun so that the body and
    the camera keep off the table and the part (_fit_patch); None: the nozzle alone, as before."""
    import open3d as o3d
    s = s or SpraySettings()
    P, N, down = prepare(points_mm, s, table, grid)
    up = _up(table)
    warn = dict(tilted_for_table=0, over_incidence=0, near_part=0)
    tree3 = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
    patches, wps = [], []
    groups = segment(P, N, ~down, s)
    label = np.full(len(P), -1)
    for k, idx in enumerate(groups):
        label[idx] = k
    pnorm = np.array([N[idx].mean(axis=0) / np.linalg.norm(N[idx].mean(axis=0)) for idx in groups]).reshape(-1, 3)
    if fit is not None:
        fit.set_part(P)
        warn.update(turned_for_body=0, tilted_for_body=0, body_blocked=0)
    for k, idx in enumerate(groups):
        area = len(idx) * s.voxel_mm ** 2
        n0, u, v = _patch_frame(P, N, idx, up)
        p = Patch(n0, u, v, idx, area)
        patches.append(p)
        if area < s.min_patch_mm2:
            continue
        if fit is None:
            strokes = _patch_strokes(P, N, p, s, table, up, warn, tree3, label, pnorm, k)
        else:
            p, strokes = _fit_patch(P, N, p, s, table, up, warn, tree3, label, pnorm, k, fit)
            patches[-1] = p
        if not strokes:
            continue
        p.stripes = len(strokes)
        wps.extend(_link(strokes, len(patches) - 1, s))
    plan = SprayPlan(s, _order_patches(wps, P, s, table, tree3, fit), patches, P, N, int(down.sum()), paintable=~down, warnings=warn)
    for _ in range(s.balance_iters):
        balance_speeds(plan, tree3)
    return plan


def balance_speeds(plan: SprayPlan, tree3=None):
    """One step of evening the film out: the film model over the plan's own cloud; every stripe's speed
    scaled by the film under it over the target (film ~ 1 / speed). Takes what geometry adds in: a narrow
    patch whose fan lands half on its neighbour, a corner painted from both faces, a curve."""
    import open3d as o3d
    s = plan.settings
    if tree3 is None:
        tree3 = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(plan.points)))
    film = simulate_film(plan, plan.points, plan.normals) / s.wet_film_um()
    ok = plan.paintable if plan.paintable is not None else np.ones(len(plan.points), dtype=bool)
    groups = {}
    for w in plan.waypoints:
        if w.stripe >= 0:
            groups.setdefault((w.patch, w.stripe), []).append(w)
    r = s.pitch_mm / 2
    for ws in groups.values():
        near = set()
        for w in ws:
            if w.spray:
                _, nb, _ = tree3.search_radius_vector_3d(w.aim, r)
                near.update(nb)
        near = np.array(sorted(near), dtype=int)
        near = near[ok[near]] if len(near) else near
        if len(near) < 5:
            continue
        k = float(np.clip(np.median(film[near]), 0.5, 2.0)) ** 0.8
        for w in ws:
            w.speed = float(np.clip(w.speed * k, s.min_speed_mm_s, s.max_speed_mm_s))


def edge_angle(P, idx, label, me, pnorm, tree3, r):
    """What is past one edge of patch `me` (idx = its points along that edge): None if nothing scanned (a free
    edge), else the angle (deg) between this patch's direction and the neighbour patch's there -- small: the
    same surface bending on (a hood split in two), ~90: a corner (a box's top and side)."""
    if len(idx) > 60:
        idx = idx[np.linspace(0, len(idx) - 1, 60).astype(int)]
    others = []
    for i in idx:
        _, nb, _ = tree3.search_radius_vector_3d(P[i], r)
        lab = label[np.asarray(nb)]
        lab = lab[(lab != me) & (lab >= 0)]
        if len(lab):
            others.append(np.bincount(lab).argmax())
    if len(others) <= 0.3 * max(len(idx), 1):
        return None
    o = np.bincount(others).argmax()
    return math.degrees(math.acos(float(np.clip(pnorm[o] @ pnorm[me], -1.0, 1.0))))


def edge_inset(angle, s) -> float:
    """Outer stripe's inset (pitches) for an edge: 0 on a free edge (half the fan past it -- the edge gets
    the film of the middle); 1/2 where the surface goes on into the next patch flat (the raster just
    continues, no double band), down to sharp_edge_inset at a 90 deg corner (each face paints its edge;
    past the corner the fan only grazes the other face)."""
    if angle is None:
        return 0.0
    k = float(np.clip(angle / 90.0, 0.0, 1.0))
    return 0.5 * (1 - k) + s.sharp_edge_inset * k


def stripe_offsets(v0, v1, pitch, inset0=0.0, inset1=0.0):
    """Where the stripes go across a patch [v0, v1]: the outer ones `inset` pitches inside the edges, the rest
    evenly between (spacing <= pitch). Inset 0 on a FREE edge -- the stripe runs along the edge, half the fan
    past it, and the edge gets the film of the middle; also on a SHARP corner (each face paints its own edge;
    past the corner the fan only grazes the other face). Inset 1/2 where the surface goes on into another
    patch at a gentle angle: the raster just continues there, no double band."""
    a = v0 + inset0 * pitch
    b = v1 - inset1 * pitch
    if b - a < 0.25 * pitch:
        return np.array([(v0 + v1) / 2])
    n = int(math.ceil((b - a) / pitch - 1e-6)) + 1
    return np.linspace(a, b, n)


def _film_scale(vs, v0, v1, s):
    """Mean film across the patch from its own stripes, over the flat-face film at pitch (1 = on target)."""
    sw = s.fan_width_mm / 4.0
    x = np.linspace(v0, v1, 50)
    prof = np.exp(-0.5 * ((x[:, None] - np.asarray(vs)[None, :]) / sw) ** 2).sum(axis=1)
    return float(prof.mean()) * s.pitch_mm / (sw * math.sqrt(2 * math.pi))


def _patch_strokes(P, N, p, s, table, up, warn, tree3, label, pnorm, me):
    import open3d as o3d
    Q = P[p.idx]
    o = Q.mean(axis=0)
    uu, vv = (Q - o) @ p.u, (Q - o) @ p.v
    tree2 = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.c_[uu, vv, np.zeros(len(uu))])))
    pitch = s.pitch_mm
    v0, v1 = vv.min(), vv.max()
    edge, r = 2.0 * s.voxel_mm, 3.0 * s.voxel_mm
    kinds = (edge_angle(P, p.idx[vv < v0 + edge], label, me, pnorm, tree3, r),
             edge_angle(P, p.idx[vv > v1 - edge], label, me, pnorm, tree3, r))
    vs = stripe_offsets(v0, v1, pitch, edge_inset(kinds[0], s), edge_inset(kinds[1], s))
    speed = s.speed_mm_s * float(np.clip(_film_scale(vs, v0, v1, s), 0.6, 1.6))   # film on target over the patch
    p.edges = kinds
    p.speed = speed
    strokes = []
    for k, vk in enumerate(vs):
        band = np.abs(vv - vk) <= pitch / 2
        if not band.any():
            continue
        us = np.sort(uu[band])
        cut = np.where(np.diff(us) > s.max_gap_mm)[0]
        segs = [(us[a], us[b]) for a, b in zip(np.r_[0, cut + 1], np.r_[cut, len(us) - 1])]
        a0 = segs[0][0] - s.spray_past_edge_mm - s.lead_mm
        a1 = segs[-1][1] + s.spray_past_edge_mm + s.lead_mm
        m = max(2, int(math.ceil((a1 - a0) / s.point_step_mm)) + 1)
        ul = np.linspace(a0, a1, m)
        on = np.zeros(m, dtype=bool)
        for lo, hi in segs:
            on |= (ul >= lo - s.spray_past_edge_mm) & (ul <= hi + s.spray_past_edge_mm)
        aims, nrm = [], []
        for uq in ul:
            _, nb, d2 = tree2.search_knn_vector_3d([uq, vk, 0.0], 20)
            nb = p.idx[np.asarray(nb)]
            nl = N[nb].mean(axis=0)
            nl /= np.linalg.norm(nl)
            if math.sqrt(d2[0]) > 2.0 * s.voxel_mm:       # past the outline: the edge's normals are bent
                nl = p.normal.copy()                       # (they see the corner) -> the patch's plane
            c = P[nb].mean(axis=0)
            x0 = o + uq * p.u + vk * p.v
            t = float((c - x0) @ nl) / max(float(p.normal @ nl), 0.2)
            aims.append(x0 + t * p.normal)
            nrm.append(nl)
        aims, raw = np.array(aims), np.array(nrm)
        sm = np.array([raw[max(0, i - s.smooth_window): i + s.smooth_window + 1].mean(axis=0) for i in range(m)])
        sm /= np.linalg.norm(sm, axis=1, keepdims=True)
        stroke = []
        for i in range(m):
            axis, inc = _gun_axis(aims[i], sm[i], raw[i], p.normal, s, table, up, warn if on[i] else None)
            pos = aims[i] - axis * s.standoff_mm
            if on[i]:
                _, _, d2 = tree3.search_knn_vector_3d(pos, 1)
                if d2 and math.sqrt(d2[0]) < s.min_clear_mm:
                    warn["near_part"] += 1
            stroke.append(Waypoint(pos, axis, p.v.copy(), bool(on[i]), speed, -1, k, aims[i], inc, raw[i]))
        for i, (a, b) in enumerate(zip(stroke, stroke[1:])):
            b.spray = bool(on[i] and on[i + 1])
        if table is not None:                             # a stroke across the table's edge (one running down a
            keep = [i for i, w in enumerate(stroke) if _height(table, w.aim) >= 0.0]    # side wall): it stops there
            if len(keep) < 2:
                continue
            stroke = stroke[keep[0]: keep[-1] + 1]
        _stroke_speeds(stroke, speed)
        stroke[0].spray = False
        strokes.append(stroke)
    return strokes


def _stroke_speeds(stroke, speed):
    """The aim moves at `speed`, the nozzle as it must."""
    for a, b in zip(stroke, stroke[1:]):
        da = float(np.linalg.norm(b.aim - a.aim))
        dg = float(np.linalg.norm(b.pos - a.pos))
        if da > 1e-6:
            b.speed = float(np.clip(speed * dg / da, 0.5 * speed, 2.0 * speed))


# --- how to hold the gun: the body on the flange off the table and the part --------------------------

BODY_TILT_STEP_DEG = 3.0
BODY_TILT_MAX_DEG = 45.0        # more than this on top of the plan's own tilt -> the pose stays red


def _fit_patch(P, N, p, s, table, up, warn, tree3, label, pnorm, me, fit):
    """The gun's roll about its own axis is not free: the fan lies across the stroke. What is free: which
    side of the fan is the gun's +x (180 deg about the axis -- the same fan, the camera on the other side),
    which way the strokes run (the patch's long axis u, or across it -- the fan and the whole flange turn
    90 deg with them), and how far down the gun leans. On a side wall with horizontal strokes the fan is
    vertical and so is the camera's long body hanging off the flange: at the bottom stripe it is in the
    table (2026-12-05, the simulation: -111 mm on the box).

    Per patch, holds in this order: strokes along u as planned, then flipped; each with the gun leaned
    further down where the body is still short of air (_body_tilt). The one with no red pose and the least
    extra lean wins. Strokes across u only when neither along-hold can be made clear (more, shorter strokes
    and a stroke that ends at the table's edge -- the film is a little less even). Neither clear: the one
    with the fewest red poses, and the check stays red there."""
    opts = []
    for turned, (u, v) in enumerate(((p.u, p.v), (p.v, -p.u))):
        if any(o[0] == 0 for o in opts):
            break
        q = Patch(p.normal, u, v, p.idx, p.area_mm2)
        w = dict(tilted_for_table=0, over_incidence=0, near_part=0)
        base = _patch_strokes(P, N, q, s, table, up, w, tree3, label, pnorm, me)
        if not base:
            continue
        for sign in (1.0, -1.0):
            strokes = [[_wp_copy(x, fan=sign * v) for x in st] for st in base]
            red, extra = _body_tilt(strokes, fit, s, table, up, q.speed)
            hold = ("полосы поперёк" if turned else "полосы вдоль") + (", пистолет перевёрнут" if sign < 0 else "")
            opts.append((red, extra, turned, sign, q, strokes, w, hold))
            if red == 0 and extra == 0.0:                 # clear as planned: nothing better to look for
                break
    if not opts:
        return p, []
    red, extra, turned, sign, q, strokes, w, hold = min(opts, key=lambda o: (o[0] > 0, o[0], o[2], o[1]))
    for key, n in w.items():
        warn[key] += n
    q.hold = hold
    if turned or sign < 0:
        warn["turned_for_body"] += 1
    warn["tilted_for_body"] += sum(1 for st in strokes for x in st if getattr(x, "_body_tilt", 0.0) > 0)
    warn["body_blocked"] += red
    return q, strokes


def _wp_copy(w, **kw):
    c = Waypoint(w.pos.copy(), w.axis.copy(), w.fan.copy(), w.spray, w.speed, w.patch, w.stripe,
                 None if w.aim is None else w.aim.copy(), w.incidence_deg,
                 None if w.normal is None else w.normal.copy())
    for k, v in kw.items():
        setattr(c, k, np.asarray(v, float).copy() if isinstance(v, np.ndarray) else v)
    return c


def _body_tilt(strokes, fit, s, table, up, speed):
    """Where the body on the flange is short of air: tilt the gun further towards the table (the nozzle stays
    on its aim at standoff, the flange behind it goes up), BODY_TILT_STEP_DEG at a time, until it is clear.
    -> (poses still red, sum of the extra tilt in deg / pose over the patch)."""
    red, total, n = 0, 0.0, 0
    down = -np.asarray(up, float)
    for st in strokes:
        T = np.array([x.T() for x in st])
        m = fit.margins(T)
        bad = np.flatnonzero(m < 0)
        n += len(st)
        if not len(bad):
            continue
        ax0 = {i: st[i].axis.copy() for i in bad}
        best = {i: (m[i], st[i].axis.copy()) for i in bad}
        todo = list(bad)
        for k in range(1, int(BODY_TILT_MAX_DEG / BODY_TILT_STEP_DEG) + 1):
            if not todo:
                break
            th = math.radians(k * BODY_TILT_STEP_DEG)
            cand = []
            for i in todo:
                a = ax0[i]
                e = down - a * float(down @ a)
                if np.linalg.norm(e) < 1e-6:                # the gun already straight down: nothing to tilt
                    cand.append(None)
                    continue
                e /= np.linalg.norm(e)
                cand.append(math.cos(th) * a + math.sin(th) * e)
            Ts = []
            for i, a in zip(todo, cand):
                if a is not None:
                    Ts.append(Waypoint(st[i].aim - a * s.standoff_mm, a, st[i].fan, False, 0, 0, 0).T())
            mm = iter(fit.margins(np.array(Ts)) if Ts else [])
            left = []
            for i, a in zip(todo, cand):
                if a is None:
                    continue
                mi = float(next(mm))
                if mi > best[i][0]:
                    best[i] = (mi, a)
                if mi < 0:
                    left.append(i)
            todo = left
        for i in bad:
            mi, a = best[i]
            if not np.allclose(a, st[i].axis):
                x = st[i]
                tilt = math.degrees(math.acos(float(np.clip(a @ ax0[i], -1, 1))))
                x.axis, x.pos = a, x.aim - a * s.standoff_mm
                if x.normal is not None:
                    x.incidence_deg = math.degrees(math.acos(float(np.clip(-a @ x.normal, -1, 1))))
                x._body_tilt = tilt
                total += tilt
            if mi < 0:
                red += 1
        _stroke_speeds(st, speed)
    return red, total / max(n, 1)


def _height(table, x):
    return float(x[2]) if table is None else float(np.asarray(table["n"]) @ x + table["d"])


def _gun_axis(aim, n_smooth, n_raw, n0, s, table, up, warn):
    """Spray direction for one aim point (and its incidence on the raw local normal, deg)."""
    n = n_smooth
    tilt = math.degrees(math.acos(float(np.clip(n @ n0, -1, 1))))
    if tilt > s.max_tilt_deg:                             # towards the patch's direction
        t = s.max_tilt_deg / tilt
        n = (1 - t) * n0 + t * n
        n /= np.linalg.norm(n)
    axis = -n
    if _height(table, aim - axis * s.standoff_mm) < s.gun_min_height_mm:
        e = -up - axis * float(-up @ axis)
        if np.linalg.norm(e) > 1e-6:
            e /= np.linalg.norm(e)
            for deg in range(1, 81):
                th = math.radians(deg)
                a2 = math.cos(th) * axis + math.sin(th) * e
                if _height(table, aim - a2 * s.standoff_mm) >= s.gun_min_height_mm:
                    break
            axis = a2 / np.linalg.norm(a2)
            if warn is not None:
                warn["tilted_for_table"] += 1
    inc = math.degrees(math.acos(float(np.clip(-axis @ n_raw, -1, 1))))
    if warn is not None and inc > s.max_incidence_deg:
        warn["over_incidence"] += 1
    return axis, inc


def _link(strokes, patch_no, s):
    """Zigzag through a patch's stripes, retract before and after it."""
    out = []
    for k, st in enumerate(strokes):
        st = st if k % 2 == 0 else _reverse(st)
        st[0].spray = False                              # the move from the last stripe: gun off
        out.extend(st)
    for w in out:
        w.patch = patch_no
    first, last = out[0], out[-1]
    a = Waypoint(first.pos - first.axis * s.retract_mm, first.axis, first.fan, False, s.speed_mm_s, patch_no, -1)
    b = Waypoint(last.pos - last.axis * s.retract_mm, last.axis, last.fan, False, s.speed_mm_s, patch_no, -1)
    return [a] + out + [b]


def _reverse(stroke):
    """The same stripe the other way: 'spray' and 'speed' belong to the move INTO a waypoint."""
    r = stroke[::-1]
    flags = [w.spray for w in stroke]
    speeds = [w.speed for w in stroke]
    m = len(stroke)
    for i, w in enumerate(r):                           # r[i] = stroke[m-1-i]; move r[i-1] -> r[i] = stroke[m-i] -> stroke[m-1-i]
        j = m - i
        w.spray = flags[j] if j < m else False
        w.speed = speeds[j] if j < m else stroke[0].speed
    return r


def _order_patches(wps, P, s, table, tree3, fit=None):
    """Patches one after the other, the next = nearest start to where the last one ended (biggest first);
    between two patches a straight move if it keeps min_clear_mm from the part, else up over the part
    (the highest point + standoff), over, down (stripe -2: transit)."""
    groups = {}
    for w in wps:
        groups.setdefault(w.patch, []).append(w)
    if not groups:
        return []
    order = [min(groups)]
    left = set(groups) - set(order)
    while left:
        end = groups[order[-1]][-1].pos
        nxt = min(left, key=lambda g: float(np.linalg.norm(groups[g][0].pos - end)))
        order.append(nxt)
        left.discard(nxt)
    out = list(groups[order[0]])
    top = float(max(_height(table, x) for x in P[np.argsort(P @ _up(table))[-1:]]))
    for g in order[1:]:
        a, b = out[-1], groups[g][0]
        if (_segment_clear(a.pos, b.pos, tree3, s.min_clear_mm)
                and (fit is None or fit.transit_clear(a.T(), b.T(), s.min_clear_mm))):
            out.extend(groups[g])
            continue
        h = top + s.standoff_mm
        up = _up(table)
        ua = a.pos + up * max(0.0, h - _height(table, a.pos))
        ub = b.pos + up * max(0.0, h - _height(table, b.pos))
        via = [Waypoint(ua, a.axis, a.fan, False, s.speed_mm_s, a.patch, -2),
               Waypoint(ub, b.axis, b.fan, False, s.speed_mm_s, b.patch, -2)]
        if fit is not None:
            route = [a, *via, b]
            if not all(fit.transit_clear(x.T(), y.T(), s.min_clear_mm) for x, y in zip(route, route[1:])):
                raise ValueError(f"нет свободного перехода между участками {a.patch + 1} и {b.patch + 1}")
        out.extend(via)
        out.extend(groups[g])
    return out


def _segment_clear(a, b, tree3, clear, step: float = 10.0) -> bool:
    n = max(2, int(math.ceil(np.linalg.norm(b - a) / step)) + 1)
    for t in np.linspace(0, 1, n):
        _, _, d2 = tree3.search_knn_vector_3d(a + (b - a) * t, 1)
        if d2 and math.sqrt(d2[0]) < clear:
            return False
    return True


# --- the film -----------------------------------------------------------------------------------------

def simulate_film(plan: SprayPlan, pts_mm, normals, s: SpraySettings = None, step_mm: float = None) -> np.ndarray:
    """Wet film (um) at points (N, 3) with outward normals (N, 3) after the whole plan: the fan as an
    elliptic Gaussian (sigma = width / 4 across, length / 4 along) at standoff, spreading with distance
    (1 / a^2), times the cos of the incidence on the point's normal; no shadowing."""
    s = s or plan.settings
    pts, nrm = np.asarray(pts_mm, dtype=float), np.asarray(normals, dtype=float)
    film = np.zeros(len(pts))
    sw, sl = s.fan_width_mm / 4.0, s.fan_length_mm / 4.0
    q = s.landed_mm3_s / (2 * math.pi * sw * sl)
    step = step_mm or s.fan_length_mm / 5.0
    reach2 = (2.5 * max(s.standoff_mm, s.fan_width_mm)) ** 2
    w = plan.waypoints
    for a, b in zip(w, w[1:]):
        if not b.spray:
            continue
        L = float(np.linalg.norm(b.pos - a.pos))
        n = max(1, int(math.ceil(L / step)))
        dt = L / max(b.speed, 1e-6) / n
        for t in (np.arange(n) + 0.5) / n:
            g = a.pos + (b.pos - a.pos) * t
            z = a.axis + (b.axis - a.axis) * t
            z /= np.linalg.norm(z)
            x = a.fan - z * float(a.fan @ z)
            x /= np.linalg.norm(x)
            y = np.cross(z, x)
            r = pts - g
            near = (r * r).sum(axis=1) < reach2
            if not near.any():
                continue
            rr = r[near]
            ax = rr @ z
            ok = ax > 10.0
            sc = np.where(ok, s.standoff_mm / np.maximum(ax, 10.0), 0.0)
            px, py = (rr @ x) * sc, (rr @ y) * sc
            dist = np.linalg.norm(rr, axis=1)
            cosi = np.clip(-(nrm[near] * rr).sum(axis=1) / np.maximum(dist, 1e-6), 0.0, 1.0)
            dens = q * np.exp(-0.5 * (px / sw) ** 2 - 0.5 * (py / sl) ** 2) * sc ** 2 * cosi
            film[near] += np.where(ok, dens, 0.0) * dt
    return film * 1000.0


# --- a scan's folder ----------------------------------------------------------------------------------

MESH_MAX_POINTS = 400000


def scan_points(folder: str, voxel_mm: float = 5.0, source: str = "auto"):
    """The part's surface points (mm) of a scan -> (points, "mesh" | "cloud").

    "auto": mesh.ply when there is one (the frames fused in a TSDF, scan/object/mesh.py: an averaged surface
    -- steadier normals, cleaner edges than the raw merged cloud; review 2026-12-04 item 13), sampled evenly
    over its triangles at about voxel_mm / 2; else model.ply."""
    import os
    import open3d as o3d
    mp = os.path.join(folder, "mesh.ply")
    if source in ("auto", "mesh") and os.path.isfile(mp):
        m = o3d.io.read_triangle_mesh(mp)
        if len(m.triangles):
            area = float(m.get_surface_area()) * 1e6          # m^2 -> mm^2
            n = int(min(MESH_MAX_POINTS, max(5000, area / (voxel_mm / 2.0) ** 2)))
            pts = np.asarray(m.sample_points_uniformly(number_of_points=n).points) * 1000.0
            if len(pts):
                return pts, "mesh"
        if source == "mesh":
            raise ValueError(f"в {folder} пустой mesh.ply")
    pts = np.asarray(o3d.io.read_point_cloud(os.path.join(folder, "model.ply")).points) * 1000.0
    return pts, "cloud"


def plan_for_scan(folder: str, s: SpraySettings = None, table=None, source: str = "auto", fit=None) -> SprayPlan:
    """data/objects/<scan>/ -> the plan over its surface (scan_points: mesh.ply, else model.ply; metres -> mm),
    normals turned by its grid.npz; table: the taught one (calib/object_table.json) unless given. Writes
    spray_plan.json there. plan.source says which surface it used."""
    import json
    import os
    from rawshan.scan.object import table as TBL
    pts, src = scan_points(folder, (s or SpraySettings()).voxel_mm, source)
    if len(pts) == 0:
        raise ValueError(f"в {folder} нет model.ply или он пустой")
    table = table if table is not None else TBL.load()
    if src == "mesh" and table is not None:     # the TSDF cut may keep a rim of the table at the part's foot
        from rawshan.scan.object.model import TABLE_BAND_MM
        pts = pts[TBL.height(table, pts) > TABLE_BAND_MM]
    g = os.path.join(folder, "grid.npz")
    plan = plan_spray(pts, s, table=table, grid=load_grid(g) if os.path.isfile(g) else None, fit=fit)
    plan.source = src
    js = plan.to_json()
    js["source"] = src
    with open(os.path.join(folder, "spray_plan.json"), "w", encoding="utf-8") as f:
        json.dump(js, f, indent=1)
    return plan
