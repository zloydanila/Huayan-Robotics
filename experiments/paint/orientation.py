"""Offline orientation and placement search for the E10-L SimWorld table.

Rank on one continuous IK branch, then audit the actual simulated MoveL queue separately.
A placement moves the entire virtual part, never a station scan or an executable plan.
"""
from copy import deepcopy
from dataclasses import dataclass, replace

import numpy as np
import open3d as o3d

from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.processes.paint import collide, run, spray_path as sp
from rawshan.scan.object.geometry import interp_T, rotation_deg
from rawshan.station.sim.arm import SimArm


def _unit(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


def branch(flange):
    """Vectorised elbow-up, positive J5 estimate for ranking only. Angles in degrees.
    The wrist is Z-Y-Z in the forearm frame. D outside the two-link annulus is unreachable.
    """
    R = flange[..., :3, :3]
    x, y, z = np.moveaxis(flange[..., :3, 3] - kin.D6 * R[..., 2], -1, 0)
    z = z - kin.D1
    radius = np.hypot(x, y)
    d = np.hypot(radius, z)
    q1 = np.arctan2(y, x)
    c3 = (d**2 - kin.A2**2 - kin.D4**2) / (2 * kin.A2 * kin.D4)
    q3 = np.arccos(np.clip(c3, -1, 1))
    q2 = np.arctan2(kin.D4 * np.sin(q3), kin.A2 + kin.D4 * np.cos(q3)) - np.arctan2(radius, z)
    a = q3 - q2
    c, s = np.cos(q1), np.sin(q1)
    k = np.stack([c * np.sin(a), s * np.sin(a), np.cos(a)], axis=-1)
    j = np.stack([-s, c, np.zeros_like(c)], axis=-1)
    i = np.cross(j, k)

    def dot(u, v):
        return (u * v).sum(axis=-1)

    q4 = np.arctan2(dot(j, R[..., 2]), dot(i, R[..., 2]))
    q5 = np.arccos(np.clip(dot(k, R[..., 2]), -1, 1))
    q6 = np.arctan2(dot(k, R[..., 1]), -dot(k, R[..., 0]))
    return np.degrees(np.stack([q1, q2, q3, q4, q5, q6], -1)), d, radius


def _axes(patch, points):
    """Whole-patch choices. Preserve the stroke order and direction of the fan."""
    original = np.array([w.axis for w in points])
    yield "original", original
    for b in (.25, .5, .75, 1.):
        yield f"normal {b:g}", _unit((1 - b) * original - b * patch.normal)
    if patch.normal[2] >= .7:
        # Smooth short curvature/noise-induced wrist reversals, bias along the stroke.
        stripe = np.array([w.stripe for w in points])
        steady = np.zeros_like(original)
        for group in np.unique(stripe):
            sel = stripe == group
            steady[sel] = _unit(np.median(original[sel], axis=0))
        for b in (.5, .8, 1.):
            for bias in (0., -.15, .15, -.25, .25, -.35, .35, -.45, .45, -.55, .55):
                yield f"stripe {b:g} bias {bias:g}", _unit((1 - b) * original + b * steady - bias * patch.u)
    else:
        normal = _unit(np.r_[patch.normal[:2], 0.])
        tangent = np.cross([0, 0, 1], normal)
        for down in range(10, 41, 5):
            for yaw in range(-40, 41, 5):
                a, b = np.radians([down, yaw])
                z = -(np.cos(a) * (normal * np.cos(b) + tangent * np.sin(b)) + [0, 0, np.sin(a)])
                yield f"down {down} yaw {yaw}", np.broadcast_to(z, original.shape)


@dataclass
class Choices:
    patch: int
    labels: list
    axes: np.ndarray
    incidence: np.ndarray
    flange: np.ndarray
    dt: np.ndarray


def candidates(plan, index, fit):
    patch = plan.patches[index]
    points = [w for w in plan.waypoints if w.patch == index and w.stripe >= 0]
    aims = np.array([w.aim for w in points])
    normals = np.array([w.normal for w in points])
    fan = np.array([w.fan for w in points])
    labels, axes = zip(*_axes(patch, points))
    z = np.array(axes)
    incidence = np.degrees(np.arccos(np.clip(-(normals * z).sum(-1), -1, 1)))
    pos = aims - plan.settings.standoff_mm * z
    x = fan - z * (fan * z).sum(-1, keepdims=True)
    valid = ((incidence.max(1) <= plan.settings.max_incidence_deg)
             & (pos[..., 2].min(1) >= plan.settings.gun_min_height_mm - 1e-6)
             & (np.linalg.norm(x, axis=2).min(1) > 1e-6))
    x = _unit(x[valid])
    gun = np.broadcast_to(np.eye(4), x.shape[:2] + (4, 4)).copy()
    gun[..., :3, :3] = np.stack([x, np.cross(z[valid], x), z[valid]], axis=-1)
    gun[..., :3, 3] = pos[valid]
    flange = gun @ fit.X_inv
    # The table is horizontal. Translating the part and the gun in XY leaves this test unchanged.
    gaps = (np.einsum("ijk,nk->ijn", flange[..., 2, :3], fit.body.pts)
            + flange[..., 2, 3, None] - fit.body.r)
    keep = gaps.min((1, 2)) >= fit.table_gap - 1e-6
    valid[valid] = keep
    if not valid.any():
        raise ValueError(f"Нет допустимых ориентаций для участка {index + 1}")
    length = np.linalg.norm(np.diff(pos[valid], axis=1), axis=-1)
    return Choices(index, np.array(labels)[valid].tolist(), z[valid], incidence[valid], flange[keep],
                   np.maximum(length, 1.) / [w.speed for w in points[1:]])


def _cost(options, shift):
    flange = options.flange.copy()
    flange[..., :3, 3] += shift
    q, d, radius = branch(flange)
    # Penalise poses near the ends of the arm's range or a singularity first.
    bad = ((d > kin.A2 + kin.D4 - 25) | (q[..., 2] > 147) | (q[..., 4] < 15)
           | (q[..., 4] > 169) | (abs(q[..., 1]) > 128) | (radius < 180))
    dq = np.abs(np.diff(np.unwrap(q, period=360, axis=1), axis=1))
    rate = (dq / SimArm.JOINT_VMAX).max(-1) / options.dt
    cost = (100 * bad.sum(1) + 3 * (np.maximum(rate - .72, 0)**2).sum(1)
            + .025 * options.incidence.mean(1) + .02 * np.maximum(d.max(1) - 1220, 0)
            + .02 * np.maximum(440 - d.min(1), 0))
    i = int(cost.argmin())
    return float(cost[i]), i


def placements(choices, relocate):
    """The three fixtures start at (550, 0). Try the front right quadrant of the simulated table."""
    locations = [(550, 0)]
    if relocate:
        locations += [(x, y) for x in range(380, 561, 10) for y in range(260, 521, 10)]
    trials = []
    for x, y in locations:
        costs, selected = zip(*[_cost(opts, [x - 550, y, 0]) for opts in choices])
        trials.append((sum(costs), (x, y), selected))
    return sorted(trials)


def _samples(a, b, fit):
    ta, tb = a.T() @ fit.X_inv, b.T() @ fit.X_inv
    count = int(np.ceil(max(np.linalg.norm(ta[:3, 3] - tb[:3, 3]) / 5,
                            rotation_deg(ta[:3, :3], tb[:3, :3]), 1)))
    return np.array([interp_T(ta, tb, t) for t in np.linspace(0, 1, count + 1)])


def _connect(plan, fit):
    """Test crossings between sections, trying a gun-down intermediate pose above the centre."""
    def clear(a, b):
        q, d, radius = branch(_samples(a, b, fit))
        return (np.all((d < 1280) & (q[:, 2] < 147.5) & (q[:, 4] > 13) & (q[:, 4] < 171) & (radius > 160))
                and fit.transit_clear(a.T(), b.T(), plan.settings.min_clear_mm))

    def bridge(a, b):
        xy = (plan.points.min(0) + plan.points.max(0))[:2] / 2
        for height in (300, 400, 480, 550):
            if height < plan.points[:, 2].max() + plan.settings.min_clear_mm:
                continue
            for fan in ([1., 0, 0], [0., 1, 0], [0., -1, 0], [-1., 0, 0]):
                v = sp.Waypoint(np.r_[xy, height], np.array([0., 0., -1.]), np.array(fan),
                                False, plan.settings.speed_mm_s, b.patch, -2)
                if clear(a, v) and clear(v, b):
                    return v
        return None

    out = []
    for w in plan.waypoints:
        if out and w.patch != out[-1].patch and not clear(out[-1], w):
            v = bridge(out[-1], w)
            if v is not None:
                out.append(v)
        out.append(w)
    plan.waypoints = out


def _idle_speeds(plan, fit):
    """Budget 70% of each joint's rated speed during transfers. Leave the wet strokes alone."""
    for a, b in zip(plan.waypoints, plan.waypoints[1:]):
        if b.spray:
            continue
        q, _, _ = branch(_samples(a, b, fit))
        dq = np.abs(np.diff(np.unwrap(q, period=360, axis=0), axis=0))
        seconds = float((dq / SimArm.JOINT_VMAX).max()) * len(dq) / .70
        if seconds > 0:
            b.speed = min(b.speed, np.linalg.norm(b.pos - a.pos) / seconds)


def _balance_local(plan):
    """Fit bounded travel time factors on the scan, never on the reference geometry.

    Film is linear in dwell time. A column of the design matrix is one move's
    contribution at the current speed. Regularise changes along each continuous
    spray run without coupling different runs over a dry transfer.
    """
    moves = [(i, a, b) for i, (a, b) in enumerate(zip(plan.waypoints, plan.waypoints[1:])) if b.spray]
    if not moves:
        raise ValueError("Нет отрезков с распылением")
    # Keep the dense least-squares problem bounded for the tabletop fixtures.
    if len(moves) > 1200:
        raise ValueError("Слишком много отрезков для подбора скорости в симуляторе")
    n = min(len(plan.points), 5000000 // len(moves))
    idx = np.linspace(0, len(plan.points) - 1, n, dtype=int)
    pts, normals = plan.points[idx], plan.normals[idx]
    s = plan.settings
    m = np.array([sp.simulate_film(replace(plan, waypoints=[a, b]), pts, normals)
                  for _, a, b in moves]) / s.wet_film_um()
    weight = np.clip(1. + 4. * (1. - m.sum(0)), 1., 2.)
    rhs = m @ weight
    identity = np.eye(len(moves))
    connected = np.diff([i for i, _, _ in moves]) == 1
    diff = np.diff(identity, axis=0)[connected]
    penalty = max(float(np.median(rhs)), 1e-6)
    lhs = (m * weight) @ m.T + penalty * (.06 * identity + .35 * diff.T @ diff)
    factors = np.clip(np.linalg.solve(lhs, rhs + .06 * penalty), .82, 1.22)
    for (_, _, move), factor in zip(moves, factors):
        move.speed = float(np.clip(move.speed / factor, s.min_speed_mm_s, s.max_speed_mm_s))


def assemble(original, choices, trial, fit):
    """Rebuild a virtual copy, maintaining all original aim points, spray flags and standoff."""
    _, (x, y), selected = trial
    shift = np.array([x - 550., y, 0.])
    plan = deepcopy(original)
    plan.points += shift
    fit.set_part(plan.points)
    s = plan.settings
    path = []
    for opts, idx in zip(choices, selected):
        patch = plan.patches[opts.patch]
        patch.hold = opts.labels[idx]
        points = [w for w in plan.waypoints if w.patch == opts.patch and w.stripe >= 0]
        for w, axis, incidence in zip(points, opts.axes[idx], opts.incidence[idx]):
            w.aim += shift
            w.axis = axis.copy()
            w.pos = w.aim - s.standoff_mm * w.axis
            w.incidence_deg = float(incidence)
        for stripe in range(patch.stripes):
            sp._stroke_speeds([w for w in points if w.stripe == stripe], patch.speed)

        def lift(w):
            return sp.Waypoint(w.pos + [0, 0, s.retract_mm], w.axis, w.fan, False, s.speed_mm_s, w.patch, -1)

        path.extend([lift(points[0]), *points, lift(points[-1])])
    tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(plan.points)))
    plan.waypoints = sp._order_patches(path, plan.points, s, fit.table, tree)
    _connect(plan, fit)
    for _ in range(s.balance_iters):
        sp.balance_speeds(plan, tree)
    _balance_local(plan)
    _idle_speeds(plan, fit)
    return plan


def _truth(world):
    # The supported fixtures have a single closed part above a horizontal table.
    mesh, = [m for m, is_part in world.meshes if is_part]
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    o3d.utility.random.seed(321)
    mesh.compute_triangle_normals()
    samples = mesh.sample_points_uniformly(30000, use_triangle_normal=True)
    p = np.asarray(samples.points)
    visible = p[:, 2] > 2.0
    return scene, p[visible], np.asarray(samples.normals)[visible]


def _verify_geometry(plan, fit, scene, shift):
    """Sample the entire flange path, including approach, over the known reference solid."""
    start = (550., 0., 600., 180., 0., 0.)
    cmds, _ = run.build(plan, fit.X, start, air=True)
    prev = kin.pose_to_T(start)
    poses = []
    for cmd in cmds:
        end = kin.pose_to_T(cmd["to"])
        angle = np.radians(rotation_deg(prev[:3, :3], end[:3, :3]))
        travel = np.linalg.norm(end[:3, 3] - prev[:3, 3]) + fit.reach * angle
        poses.extend(interp_T(prev, end, t) for t in np.linspace(0, 1, max(2, int(np.ceil(travel / 5)) + 1)))
        prev = end
    poses = np.asarray(poses)
    centres = np.einsum("kij,nj->kni", poses[:, :3, :3], fit.body.pts) + poses[:, None, :3, 3]
    distance = scene.compute_signed_distance(o3d.core.Tensor((centres - shift).astype(np.float32))).numpy()
    body = (distance - fit.body.r)[:, ~fit.tip].min()
    tip = scene.compute_signed_distance(o3d.core.Tensor(((poses @ fit.X)[:, :3, 3] - shift).astype(np.float32))).numpy()
    table = (centres[..., 2] - fit.body.r).min()
    return dict(ok=bool(body >= collide.PART_GAP_MM and table >= collide.TABLE_GAP_MM
                        and tip.min() >= plan.settings.min_clear_mm),
                body_mm=round(float(body), 2), tip_mm=round(float(tip.min()), 2),
                table_mm=round(float(table), 2), samples=len(poses))


def compare(plan, fit, world, check, plot=None):
    """Always retain the original audit. Report relocated geometry only as a separate what-if."""
    choices = [candidates(plan, i, fit) for i, patch in enumerate(plan.patches) if patch.stripes]
    scene, points, normals = _truth(world)
    trials = placements(choices, relocate=True)
    fixed = next(trial for trial in trials if trial[1] == (550, 0))
    result = dict(placements=len(trials), options_per_patch=[len(c.labels) for c in choices],
                  ik_step_mm=5., target_um=round(plan.settings.wet_film_um(), 2), film_band=[.7, 1.4])

    def measure(candidate, xy):
        shift = np.array([xy[0] - 550, xy[1], 0])
        film = sp.simulate_film(candidate, points + shift, normals) / candidate.settings.wet_film_um()
        speeds = [w.speed for w in candidate.waypoints if w.spray]
        metrics = dict(centre_xy_mm=xy, spray_speed_mm_s=[round(min(speeds), 1), round(max(speeds), 1)],
                       holds=[p.hold for p in candidate.patches if p.stripes],
                       reference_clearance=_verify_geometry(candidate, fit, scene, shift),
                       spray_segments=sum(bool(w.spray) for w in candidate.waypoints),
                       film_in_band_pct=round(float(((film > .7) & (film < 1.4)).mean() * 100), 2),
                       film_ratio_p05_p50_p95=np.percentile(film, [5, 50, 95]).round(3).tolist(),
                       path_time_s=candidate.stats()["time_s"])
        return metrics, film

    result["original"], before = measure(plan, fixed[1])
    for key, trial in (("fixed", fixed), ("best_ranked", trials[0])):
        candidate = assemble(plan, choices, trial, fit)
        metrics, after = measure(candidate, trial[1])
        metrics.update(check(candidate, world, step_mm=5.))
        metrics["blocked"] = (metrics["ik"]["worst"] == "bad" or not metrics["body"]["ok"]
                              or not metrics["reference_clearance"]["ok"])
        result[key] = metrics
    if plot:
        _plot(plot, points, before, after, result)
    return result


def _plot(path, points, before, after, result):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm

    fig = plt.figure(figsize=(12, 5.2))
    cmap = LinearSegmentedColormap.from_list("film", ["#3259ae", "#82bfde", "#f7f8e1", "#f6b55e", "#ae372f"])
    scale = TwoSlopeNorm(vmin=.5, vcenter=1., vmax=1.5)
    spans = np.ptp(points, axis=0)
    fig.text(.05, .9, "Мокрая плёнка на эталоне  /  симуляция E10-L", fontsize=18, weight="bold")
    for col, (title, key, film) in enumerate((("Исходный путь", "original", before),
                                               ("После подбора", "best_ranked", after))):
        ax = fig.add_axes([.02 + .49*col, .16, .46, .62], projection="3d")
        ax.view_init(elev=27, azim=-130)
        ax.set_box_aspect(spans, zoom=1.25)
        dots = ax.scatter(*points.T, c=film, norm=scale, cmap=cmap, s=6, linewidths=0, depthshade=False)
        ax.set_axis_off()
        pct = result[key]["film_in_band_pct"]
        fig.text(.25 + .49*col, .79, f"{title}   ·   {pct:.1f}% в диапазоне", ha="center", fontsize=13)
    fig.colorbar(dots, cax=fig.add_axes([.24, .12, .52, .035]), orientation="horizontal",
                 ticks=[.5, .7, 1, 1.4, 1.5], extend="both")
    fig.text(.5, .02, "Толщина относительно цели  ·  диапазон сравнения 0,7–1,4  ·  без учёта затенения",
             ha="center", color="#455467")
    with open(path, "xb") as f:
        fig.savefig(f, format="png", dpi=125)
    plt.close(fig)


def level_film(plan, dwell_floor=None):
    """Refine wet speeds using only the scan. Keep the existing route and target film.

    Mixed normals around sharp corners bias the predicted dose on both faces.
    Downweight these samples by angular spread, then apply one robust reweighting.
    Project at each iteration so neighbours account for saturated speed bounds.
    """
    moves = [(i, a, b) for i, (a, b) in enumerate(zip(plan.waypoints, plan.waypoints[1:])) if b.spray]
    if not moves or len(moves) > 1200 or not len(plan.points):
        raise ValueError("Нет подходящей траектории для выравнивания слоя")
    n = min(len(plan.points), 5000000 // len(moves))
    idx = np.linspace(0, len(plan.points)-1, n, dtype=int)
    pts, normals = plan.points[idx], plan.normals[idx]
    tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts)))
    near = np.array([tree.search_knn_vector_3d(p, min(16, n))[1] for p in pts])
    alignment = (normals * normals[near].mean(axis=1)).sum(axis=1).clip(0, 1)
    confidence = np.maximum(.01, np.exp(-50 * (1-alignment)))
    s = plan.settings
    m = np.stack([sp.simulate_film(replace(plan, waypoints=[a, b]), pts, normals)
                  for _, a, b in moves]) / s.wet_film_um()
    speeds = np.array([b.speed for _, _, b in moves])
    lo = np.maximum(.82, speeds/s.max_speed_mm_s)
    if dwell_floor:
        lo = np.maximum(lo, [dwell_floor.get(i+1, 0.) for i, _, _ in moves])
    hi = np.minimum(1.22, speeds/s.min_speed_mm_s)
    eye = np.eye(len(moves))
    diff = np.diff(eye, axis=0)[np.diff([i for i, _, _ in moves]) == 1]
    smooth = .008 * eye + .06 * diff.T @ diff
    x = np.ones(len(moves))
    before = m.sum(axis=0)
    for step in range(2):
        wt = confidence if step == 0 else confidence / np.maximum(1, np.abs(x @ m - 1)/.08)
        rhs = m @ wt
        scale = max(float(np.median(rhs)), 1e-6)
        H = (m * wt) @ m.T + scale * smooth
        rhs += scale * .008
        rate = 1/np.abs(H).sum(axis=1).max()
        for _ in range(150):
            x = np.clip(x-rate*(H @ x-rhs), lo, hi)
    loss = lambda film: float(np.average((film-1)**2, weights=confidence))
    if loss(x @ m) >= loss(before):
        return False
    for (_, _, move), speed in zip(moves, speeds/x):
        move.speed = float(speed)
    return True
