"""Experimental alternative stitcher for the wall-scan grid, built on top of
Open3D's pose graph optimization instead of wall_scan_checkpoint1.py's
sequential pairwise stitching. Deliberately a SEPARATE module, not a
replacement -- this is being validated offline against saved
debug_runs/<timestamp>/ captures (see tests/offline_pose_graph_test.py)
before anything here touches the real robot/UI flow. Nothing in
wall_scan_checkpoint1.py imports from this file (yet).

Two independent ideas from research/wall_scan_registration_approaches.md,
combined here:

1. **Adaptive GICP** (adaptive_gicp()): wall_scan_checkpoint1.py's
   translation-only ICP (rotation always discarded) is a blunt, global
   decision -- it assumes NO pair ever has real rotation, which throws away
   genuine signal whenever a pair's overlap actually has enough structure
   (an edge, a corner, enough curvature) to constrain rotation. Here, each
   pair runs Generalized ICP (Open3D's registration_generalized_icp --
   better than point-to-plane at handling near-planar regions since it uses
   both clouds' local covariance, not just the target's normal) TWICE: once
   full 6-DOF, once with rotation forced to the TCP seed's (translation
   only). The two are compared by RMSE; full 6-DOF is only kept if it beats
   translation-only's RMSE by more than ROTATION_RMSE_IMPROVEMENT_THRESHOLD
   -- a small, fixed margin, not just "lower is better", because on a truly
   degenerate (flat, featureless) patch, full 6-DOF's optimizer can report
   a marginally lower RMSE purely from overfitting noise while still having
   picked a physically wrong rotation; requiring a real margin filters that
   out. This makes the rotation-or-not decision per PAIR, not a single
   global policy for the whole scan.

2. **Pose graph with loop closure** (build_and_optimize()/stitch_serpentine_grid()):
   wall_scan_checkpoint1.py stitches strictly sequentially (frame i onto
   frame i-1, "odometry" edges only) -- registration error at each step
   compounds into the next, with nothing to correct it. In a serpentine
   grid, non-adjacent frames in SCAN ORDER can still physically overlap:
   because the serpentine reverses X direction every row, a row's FIRST
   capture physically neighbours (in Y) the PREVIOUS row's LAST capture,
   not its first (confirmed against real debug_runs/20261102_222608 data --
   see stitch_serpentine_grid()'s docstring for the exact mirrored
   indexing). Registering those mirrored pairs too and adding them as "loop
   closure" edges lets Open3D's global_optimization() distribute
   inconsistency across the whole graph instead of letting it accumulate
   one-directionally along the serpentine path -- the standard
   multiway-registration technique (see Open3D's own multiway_registration
   tutorial, and research/wall_scan_registration_approaches.md section 3).

3. **Physical bounds on the search space** (check_physical_bounds()): this
   isn't "a pair of depth clouds we have to somehow match" -- the robot's
   own TCP odometry already tells us, almost exactly, how far the camera
   could possibly have moved/rotated between two captures. GICP (full or
   translation-only) is currently free to converge to ANY transform with a
   good RMSE, including ones that are physically impossible given what the
   arm actually did -- e.g. a rotation around the camera's own optical axis
   (Z, pointing at the wall) between two frames of a pure X/Y sweep, which
   the robot never commanded and which the TCP pose confirms didn't happen.
   On a degenerate flat surface, GICP can "explain" noise with exactly this
   kind of physically-impossible motion and still report a competitive
   RMSE -- the margin-based RMSE comparison in adaptive_gicp() helps, but
   doesn't categorically rule out answers that are outside what's
   physically possible. check_physical_bounds() does that categorically:
   given the TCP-measured rotation delta between the two poses (which IS
   trustworthy -- it's encoder data, not a visual/depth estimate) and a
   tolerance for how far off the camera's rigid mount to the TCP could
   itself be, any GICP rotation result straying outside that band is
   rejected outright, regardless of its RMSE. Likewise translation is
   bounded to the TCP-seed shift plus a tolerance covering both TCP
   positioning slop and the sensor's own depth-reading error (the ~5-16mm
   mismatches logged by wall_scan_checkpoint1.py's
   _log_overlap_depth_diagnostics() set the scale for that tolerance).
"""
import logging
from dataclasses import dataclass
from typing import Optional

import numpy as np
import open3d as o3d

log = logging.getLogger("pose_graph_stitch")
if not log.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s", "%H:%M:%S"))
    log.addHandler(_handler)
    log.setLevel(logging.INFO)

# Same voxel/correspondence-distance scale as wall_scan_checkpoint1.py's
# ICP_* constants (ported from SL Sensor's config, see that module for the
# full reasoning) -- kept consistent so results are comparable.
VOXEL_SIZE_M = 0.005
COARSE_MAX_CORRESPONDENCE_DISTANCE_M = 0.030
FINE_MAX_CORRESPONDENCE_DISTANCE_M = 0.005
MAX_ITERATIONS = 100
NORMAL_ESTIMATION_RADIUS_M = 0.02

# How much lower full 6-DOF's RMSE must be than translation-only's RMSE to
# be trusted over it, as a FRACTION of translation-only's RMSE (not an
# absolute mm value -- overlap quality varies enough between pairs that a
# fixed mm threshold would be too strict for noisy pairs and too loose for
# clean ones). 0.15 = full 6-DOF must be at least 15% better to win; chosen
# as a conservative margin -- on a truly flat/degenerate patch, 6-DOF
# overfitting noise typically buys well under 5-10% RMSE improvement, so
# 15% should only trigger on pairs with genuine constraining structure.
# NOT yet validated against real data -- see offline_pose_graph_test.py's
# per-pair logging and tune this once there's evidence either way.
ROTATION_RMSE_IMPROVEMENT_THRESHOLD = 0.15

# Open3D's global_optimization down-weights edges whose RMSE exceeds this
# as outliers (pruned from the graph rather than trusted) -- see
# GlobalOptimizationOption's docstring. Generous relative to
# FINE_MAX_CORRESPONDENCE_DISTANCE_M since this operates on ALREADY-ICP'd
# edges (their reported inlier RMSE), not raw point distances.
EDGE_PRUNE_THRESHOLD_M = 0.01

# Physical bounds -- see this module's docstring, point 3. Deliberately a
# WIDE sanity check, not a tight filter: these bounds are themselves an
# unvalidated guess (no measured camera-to-TCP mounting tolerance exists
# yet -- see research/wall_scan_registration_approaches.md's hand-eye
# calibration section), so a tight bound risks rejecting a genuinely
# correct full-6-DOF result just because the guessed tolerance was too
# small. The RMSE-margin comparison in adaptive_gicp() remains the PRIMARY
# decision between full/translation-only; this check only catches results
# so far outside physical plausibility that no RMSE margin could justify
# them (e.g. the actual failure mode seen before this was added: free
# rotation around the camera's own optical axis between pure X/Y moves,
# where TCP confirms that axis barely moved at all). Every rejection is
# logged at WARNING so real-data runs show whether this ever actually
# fires, before considering tightening it.
MAX_ROTATION_SLACK_DEG = 15.0
MAX_TRANSLATION_SLACK_M = 0.050

# In-plane constraint (added 2026-11-13 after a real 7x5 scan collapsed from
# ~900mm wide to ~390mm): on a flat wall, depth geometry does NOT constrain
# translation ALONG the wall or rotation around the wall normal -- a plane
# matches a plane at any in-plane offset/twist, so GICP is free to slide
# frames on top of each other (it did: 100-120mm off the TCP seed per pair,
# and the old physical-bounds check only guarded the full-6-DOF branch, not
# the translation-only fallback that actually produced those results).
# The robot's TCP is far more accurate in-plane (+/-0.05mm repeatability)
# than anything a featureless wall can give. So: in-plane translation comes
# from the TCP seed; registration may only correct what the robot can't
# know -- the distance along the wall normal (sensor depth offsets, the
# ~5-16mm mismatches this stitching was introduced for) and tilt.
# MAX_INPLANE_CORRECTION_M > 0 lets registration nudge in-plane by up to
# that much (useful only on walls with real texture/geometry) -- keep at 0
# until a test with marked targets proves the nudges are real, not drift.
MAX_INPLANE_CORRECTION_M = 0.0
MAX_NORMAL_CORRECTION_M = 0.050  # a bigger depth correction than this is treated as a failed registration -> seed
MAX_TWIST_DEG = 0.5  # rotation around the wall normal allowed in a full-6-DOF result (unobservable on a flat wall)
PLANE_RANSAC_DISTANCE_M = 0.005


def _rotation_angle_deltas_deg(transform_a: np.ndarray, transform_b: np.ndarray) -> np.ndarray:
    """Per-axis rotation difference (degrees) between two 4x4 transforms'
    rotation blocks, via the relative rotation R_a^T @ R_b converted to
    Euler angles (XYZ, intrinsic) -- a simple, sufficient check here since
    we only need "how far apart", not a canonical decomposition; at the
    small angles expected (a few degrees at most for a legitimate camera
    mounting offset), Euler-angle gimbal issues don't come into play.
    """
    r_rel = transform_a[:3, :3].T @ transform_b[:3, :3]
    # Standard XYZ Euler extraction for a rotation matrix close to identity.
    sy = np.sqrt(r_rel[0, 0] ** 2 + r_rel[1, 0] ** 2)
    x = np.arctan2(r_rel[2, 1], r_rel[2, 2])
    y = np.arctan2(-r_rel[2, 0], sy)
    z = np.arctan2(r_rel[1, 0], r_rel[0, 0])
    return np.degrees(np.array([x, y, z]))


def check_physical_bounds(candidate_transform: np.ndarray, seed_transform: np.ndarray) -> Optional[str]:
    """Returns None if candidate_transform's rotation and translation,
    relative to seed_transform (the TCP-based initial guess), both stay
    within the MAX_ROTATION_SLACK_DEG / MAX_TRANSLATION_SLACK_M bounds --
    i.e. it's a physically plausible result given what the robot's
    encoders say it actually did, not just a locally-good ICP fit.
    Otherwise returns a human-readable reason string (for logging -- see
    this module's docstring, point 3, for why every rejection is logged:
    these bounds are an unvalidated guess, so seeing how often/by how much
    this actually fires on real data matters before trusting or tightening
    it).
    """
    rotation_deltas = _rotation_angle_deltas_deg(seed_transform, candidate_transform)
    worst_axis = np.argmax(np.abs(rotation_deltas))
    if np.abs(rotation_deltas[worst_axis]) > MAX_ROTATION_SLACK_DEG:
        axis_name = "xyz"[worst_axis]
        return (f"rotation delta {rotation_deltas[worst_axis]:+.1f}deg on axis {axis_name} "
                f"exceeds MAX_ROTATION_SLACK_DEG={MAX_ROTATION_SLACK_DEG}")
    translation_delta = np.linalg.norm(candidate_transform[:3, 3] - seed_transform[:3, 3])
    if translation_delta > MAX_TRANSLATION_SLACK_M:
        return (f"translation delta {translation_delta*1000:.1f}mm exceeds "
                f"MAX_TRANSLATION_SLACK_M={MAX_TRANSLATION_SLACK_M*1000:.0f}mm")
    return None


@dataclass
class PairwiseResult:
    """Result of registering `moving` onto `reference` for one pair."""
    transformation: np.ndarray  # 4x4, reference <- moving
    fitness: float
    rmse: float
    used_rotation: bool  # True if full 6-DOF beat translation-only by the threshold, False if translation-only was kept
    full_rmse: float  # diagnostics: what full 6-DOF scored, even if not used
    translation_only_rmse: float  # diagnostics: what translation-only scored


def _prep(pcd: o3d.geometry.PointCloud):
    """Voxel-downsample + estimate normals -- shared prep for both GICP
    passes. Returns a NEW cloud; never mutates the caller's.
    """
    down = pcd.voxel_down_sample(VOXEL_SIZE_M)
    down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=NORMAL_ESTIMATION_RADIUS_M, max_nn=30))
    return down


def _wall_normal(down: o3d.geometry.PointCloud) -> Optional[np.ndarray]:
    """Unit normal of the dominant plane (the wall) in this cloud's own
    camera frame, via RANSAC so objects in front of the wall don't skew it.
    None if there are too few points to fit."""
    if len(down.points) < 50:
        return None
    model, inliers = down.segment_plane(distance_threshold=PLANE_RANSAC_DISTANCE_M, ransac_n=3, num_iterations=200)
    if len(inliers) < 30:
        return None
    n = np.asarray(model[:3], dtype=float)
    return n / np.linalg.norm(n)


def _twist_deg(rotation: np.ndarray, normal: np.ndarray) -> float:
    """Rotation angle around `normal` contained in `rotation` (degrees):
    rotate a vector lying in the plane, project the result back onto the
    plane, measure the in-plane angle."""
    u = np.cross(normal, [1.0, 0.0, 0.0])
    if np.linalg.norm(u) < 1e-6:
        u = np.cross(normal, [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    w = rotation @ u
    w -= np.dot(w, normal) * normal
    if np.linalg.norm(w) < 1e-9:
        return 180.0
    w /= np.linalg.norm(w)
    return float(np.degrees(np.arctan2(np.dot(np.cross(u, w), normal), np.dot(u, w))))


def constrain_to_seed_inplane(candidate: np.ndarray, seed: np.ndarray, normal: Optional[np.ndarray],
                              pivot: Optional[np.ndarray] = None) -> tuple:
    """Keeps only the part of a registration result that a flat wall can
    actually measure (see MAX_INPLANE_CORRECTION_M's comment): the moving
    cloud's `pivot` point (its centroid -- a point ON the wall) lands where
    the seed puts it, plus a correction along the wall normal (+ an in-plane
    correction clamped to MAX_INPLANE_CORRECTION_M); rotation stays as the
    candidate has it (callers already reject twist). Constraining the pivot,
    not the raw translation, matters when the candidate keeps a small tilt:
    a rotation about the CAMERA origin also shifts wall points sideways
    (~4.5mm per degree at 260mm), which the raw translation compensates for.
    Returns (transform, note) -- note is a short log string, or "" if
    nothing noteworthy happened. Falls back to the seed placement entirely
    if the depth correction is implausibly large or no wall normal could be
    fitted."""
    result = candidate.copy()
    p = np.zeros(3) if pivot is None else np.asarray(pivot, dtype=float)
    seed_p = seed[:3, :3] @ p + seed[:3, 3]
    cand_p = candidate[:3, :3] @ p + candidate[:3, 3]
    correction = cand_p - seed_p
    if normal is None:
        result[:3, 3] = seed_p - result[:3, :3] @ p
        return result, "no wall plane found -> seed placement"
    along_n = float(np.dot(correction, normal))
    inplane = correction - along_n * normal
    note = ""
    if abs(along_n) > MAX_NORMAL_CORRECTION_M:
        note = f"depth correction {along_n*1000:+.1f}mm > {MAX_NORMAL_CORRECTION_M*1000:.0f}mm -> seed translation"
        along_n = 0.0
    inplane_len = float(np.linalg.norm(inplane))
    if inplane_len > MAX_INPLANE_CORRECTION_M:
        if inplane_len > 0.010:
            note = (note + "; " if note else "") + f"dropped in-plane slide {inplane_len*1000:.0f}mm"
        inplane = inplane * (MAX_INPLANE_CORRECTION_M / inplane_len) if inplane_len > 0 else inplane
    target_p = seed_p + along_n * normal + inplane
    result[:3, 3] = target_p - result[:3, :3] @ p
    return result, note


def _gicp_two_pass(mov_down, ref_down, init_transform: np.ndarray):
    """Coarse-then-fine GICP (same two-pass reasoning as
    wall_scan_checkpoint1.py's _run_icp() -- the TCP seed can be off by
    more than FINE_MAX_CORRESPONDENCE_DISTANCE_M, so a coarse pass closes
    the bulk of the gap before the fine pass refines). Returns the fine
    pass's RegistrationResult (has .transformation/.fitness/.inlier_rmse).
    """
    coarse = o3d.pipelines.registration.registration_generalized_icp(
        mov_down, ref_down,
        COARSE_MAX_CORRESPONDENCE_DISTANCE_M,
        init_transform,
        o3d.pipelines.registration.TransformationEstimationForGeneralizedICP(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=MAX_ITERATIONS),
    )
    fine = o3d.pipelines.registration.registration_generalized_icp(
        mov_down, ref_down,
        FINE_MAX_CORRESPONDENCE_DISTANCE_M,
        coarse.transformation,
        o3d.pipelines.registration.TransformationEstimationForGeneralizedICP(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=MAX_ITERATIONS),
    )
    return fine


def adaptive_gicp(reference_pcd: o3d.geometry.PointCloud, moving_pcd: o3d.geometry.PointCloud,
                   init_transform: np.ndarray) -> PairwiseResult:
    """Registers moving_pcd onto reference_pcd, choosing per-pair whether to
    trust GICP's full 6-DOF result or fall back to translation-only (seed's
    rotation kept, GICP only refines position) -- see this module's
    docstring for the reasoning.

    Runs GICP twice: once unconstrained, once with the moving cloud
    PRE-ROTATED into the seed's frame (so GICP effectively only has
    translation left to find, since starting already-aligned in rotation
    with a small max_correspondence_distance keeps the optimizer from
    introducing new rotation). Full 6-DOF is kept only if its RMSE beats
    translation-only's RMSE by more than
    ROTATION_RMSE_IMPROVEMENT_THRESHOLD (relative). Otherwise falls back to
    translation-only, exactly like wall_scan_checkpoint1.py's current
    approach -- but decided per pair instead of globally.
    """
    ref_down = _prep(reference_pcd)
    mov_down = _prep(moving_pcd)

    full = _gicp_two_pass(mov_down, ref_down, init_transform)

    # Translation-only pass: seed GICP with a cloud that's already been
    # rotated to the seed's orientation (rotation-only transform applied
    # up front), then run GICP with the SAME init_transform -- GICP then
    # only needs to find a small residual correction, and because the
    # moving cloud is already rotation-aligned, the correction it finds is
    # overwhelmingly translation (not exactly guaranteed to be pure
    # translation like wall_scan_checkpoint1.py's hard projection, but
    # empirically GICP with a good rotation-aligned start barely rotates
    # further -- confirmed informally, not yet proven on real data here).
    #
    # Simpler and more honest: run full 6-DOF GICP, then PROJECT its result
    # onto translation-only by discarding the rotation block and keeping
    # only the translation block -- same technique
    # wall_scan_checkpoint1.py already uses, just computed from this
    # module's own full-pass result instead of a separate GICP run (avoids
    # running GICP a third time).
    translation_only_transform = np.eye(4)
    translation_only_transform[:3, 3] = init_transform[:3, 3]
    translation_only_result = _gicp_two_pass(mov_down, ref_down, translation_only_transform)
    translation_only_final = np.eye(4)
    translation_only_final[:3, 3] = translation_only_result.transformation[:3, 3]
    # Re-score the translation-only-projected transform's actual RMSE
    # (translation_only_result.inlier_rmse was computed for the RAW GICP
    # result before projection, not the post-projection translation-only
    # matrix -- re-evaluate for an apples-to-apples comparison).
    translation_only_rmse = o3d.pipelines.registration.evaluate_registration(
        mov_down, ref_down, FINE_MAX_CORRESPONDENCE_DISTANCE_M, translation_only_final
    ).inlier_rmse

    full_rmse = full.inlier_rmse
    use_rotation = (
        full_rmse > 0
        and (translation_only_rmse - full_rmse) / max(translation_only_rmse, 1e-9) > ROTATION_RMSE_IMPROVEMENT_THRESHOLD
    )

    # Physical-bounds sanity check -- RMSE margin is still the PRIMARY
    # decision above; this only vetoes a full-6-DOF win that's outside what
    # the TCP's own odometry says was physically possible. See
    # check_physical_bounds()'s docstring and this module's docstring point
    # 3 for why the bounds are deliberately wide (not a tight filter) and
    # why every veto is logged.
    normal = _wall_normal(ref_down)
    if use_rotation:
        bounds_violation = check_physical_bounds(full.transformation, init_transform)
        if bounds_violation is None and normal is not None:
            twist = _twist_deg(init_transform[:3, :3].T @ full.transformation[:3, :3], normal)
            if abs(twist) > MAX_TWIST_DEG:
                bounds_violation = f"twist around wall normal {twist:+.1f}deg > {MAX_TWIST_DEG}deg (unobservable on a flat wall)"
        if bounds_violation is not None:
            log.warning("adaptive_gicp: full 6-DOF won on RMSE but FAILED physical bounds check "
                        "(%s) -- forcing translation-only instead", bounds_violation)
            use_rotation = False

    # Both branches go through the in-plane constraint -- previously only
    # the full-6-DOF branch was bounded, and the translation-only fallback
    # was free to slide frames along the wall (see MAX_INPLANE_CORRECTION_M).
    raw_transform = full.transformation if use_rotation else translation_only_final
    pivot = np.asarray(mov_down.points).mean(axis=0) if len(mov_down.points) else None
    chosen_transform, note = constrain_to_seed_inplane(raw_transform, init_transform, normal, pivot)
    chosen = o3d.pipelines.registration.evaluate_registration(
        mov_down, ref_down, FINE_MAX_CORRESPONDENCE_DISTANCE_M, chosen_transform
    )

    log.info("adaptive_gicp: full_rmse=%.4fm translation_only_rmse=%.4fm -> %s (fitness=%.3f rmse=%.4fm)%s",
              full_rmse, translation_only_rmse, "FULL 6-DOF" if use_rotation else "translation-only",
              chosen.fitness, chosen.inlier_rmse, f" [{note}]" if note else "")

    return PairwiseResult(
        transformation=chosen_transform, fitness=chosen.fitness, rmse=chosen.inlier_rmse,
        used_rotation=use_rotation, full_rmse=full_rmse, translation_only_rmse=translation_only_rmse,
    )


@dataclass
class Edge:
    """One pairwise registration result to feed into the pose graph.
    source/target are indices into the clouds list passed to
    build_and_optimize(). is_loop_closure follows Open3D's own convention
    (PoseGraphEdge.uncertain): odometry edges (sequential, scan-order
    neighbours) are trusted more than loop-closure edges (non-adjacent in
    scan order, found only because they happen to physically overlap).
    """
    source: int
    target: int
    transformation: np.ndarray  # 4x4, target <- source (Open3D's convention: transforms source into target's frame)
    information: np.ndarray  # 6x6, from get_information_matrix_from_point_clouds
    is_loop_closure: bool


def register_pair(clouds, poses_mm, source: int, target: int, x_axis, x_sign, y_axis, dist_axis, dist_sign,
                  cam_R=None) -> Edge:
    """Registers clouds[source] onto clouds[target] (TCP-seeded adaptive
    GICP, see adaptive_gicp()), and packages the result as a pose graph
    Edge with its information matrix. Sign conventions for the TCP-based
    seed match wall_scan_checkpoint1.py's _stitch() exactly -- see that
    method's docstring for why each sign is what it is.
    """
    pose_s = poses_mm[source]
    pose_t = poses_mm[target]
    dx_tcp = pose_s[x_axis] - pose_t[x_axis]
    dy_tcp = pose_s[y_axis] - pose_t[y_axis]
    d_dist_tcp = pose_s[dist_axis] - pose_t[dist_axis]
    moved_towards_wall_mm = -dist_sign * d_dist_tcp
    shift_camera_frame = np.array([-dx_tcp, -dy_tcp, moved_towards_wall_mm]) / 1000.0
    if cam_R is not None:
        # the camera's real axes (hand-eye: base -> depth camera rotation) instead of "camera axes = base
        # axes up to signs": the camera is turned ~5 deg (yaw) and ~1 deg (roll) to the base -- the formula
        # sheared the map by 6-9 mm over a 45 cm scan (found 2026-11-26 by locating frames on their own map)
        shift_camera_frame = np.asarray(cam_R, dtype=float) @ (np.asarray(pose_s[:3], float) - np.asarray(pose_t[:3], float)) / 1000.0

    init_transform = np.eye(4)
    init_transform[:3, 3] = shift_camera_frame

    result = adaptive_gicp(clouds[target], clouds[source], init_transform)

    info = o3d.pipelines.registration.get_information_matrix_from_point_clouds(
        clouds[source], clouds[target], FINE_MAX_CORRESPONDENCE_DISTANCE_M, result.transformation)

    return Edge(source=source, target=target, transformation=result.transformation,
                information=info, is_loop_closure=(abs(source - target) != 1))


def build_and_optimize(clouds: list, edges: list) -> list:
    """Builds an Open3D PoseGraph from the given clouds (used only for
    .points count in logging -- the graph itself is built purely from
    edges) and Edge list, runs global_optimization(), and returns the
    optimized ABSOLUTE pose (4x4, world <- node) for each cloud index.
    Node 0 is pinned as the reference frame (identity pose) -- same
    convention Open3D's own multiway registration tutorial uses.

    Edges must reference clouds by index; odometry edges (abs(source-target)==1,
    see Edge.is_loop_closure) seed the initial per-node pose via chained
    composition before optimization starts (global_optimization refines
    from there, it doesn't find a global pose from scratch).
    """
    n = len(clouds)
    pose_graph = o3d.pipelines.registration.PoseGraph()

    # Seed initial absolute poses by chaining ODOMETRY edges only (loop
    # closure edges refine afterwards via global_optimization, not used for
    # the initial seed -- consistent with how Open3D's own multiway
    # registration tutorial builds the initial graph).
    odometry_edges = {e.source: e for e in edges if not e.is_loop_closure}
    abs_poses = [np.eye(4)] * n
    for i in range(1, n):
        if i not in odometry_edges:
            raise ValueError(f"No odometry edge found registering frame {i} onto {i-1} -- "
                              f"build_and_optimize() requires a fully connected odometry chain")
        e = odometry_edges[i]
        # Edge.transformation is "target <- source" i.e. maps node e.source
        # into node e.target's frame; chain: abs_pose[source] = abs_pose[target] @ transformation
        abs_poses[i] = abs_poses[e.target] @ e.transformation

    for pose in abs_poses:
        pose_graph.nodes.append(o3d.pipelines.registration.PoseGraphNode(pose))

    for e in edges:
        pose_graph.edges.append(o3d.pipelines.registration.PoseGraphEdge(
            e.source, e.target, e.transformation, e.information,
            uncertain=e.is_loop_closure))

    option = o3d.pipelines.registration.GlobalOptimizationOption(
        max_correspondence_distance=FINE_MAX_CORRESPONDENCE_DISTANCE_M,
        edge_prune_threshold=EDGE_PRUNE_THRESHOLD_M,
        reference_node=0,
    )
    o3d.pipelines.registration.global_optimization(
        pose_graph,
        o3d.pipelines.registration.GlobalOptimizationLevenbergMarquardt(),
        o3d.pipelines.registration.GlobalOptimizationConvergenceCriteria(),
        option,
    )

    log.info("Pose graph optimized: %d nodes, %d edges (%d odometry, %d loop closure)",
              n, len(edges), sum(1 for e in edges if not e.is_loop_closure),
              sum(1 for e in edges if e.is_loop_closure))

    return [node.pose for node in pose_graph.nodes]


def _serpentine_pairs(rows: int, cols: int) -> list:
    """Returns the list of (source, target) index pairs stitch_serpentine_grid()
    registers -- odometry pairs first, then mirrored loop-closure pairs. Pure
    topology, no registration -- factored out so both the sequential and
    parallel entry points build the exact same pair list from one place.
    See stitch_serpentine_grid()'s docstring for why loop-closure pairs are
    mirrored across rows.
    """
    n = rows * cols
    pairs = [(i, i - 1) for i in range(1, n)]
    for row in range(rows - 1):
        for col in range(cols):
            i_top = row * cols + col
            i_bottom = (row + 1) * cols + (cols - 1 - col)
            pairs.append((i_bottom, i_top))
    return pairs


def stitch_serpentine_grid(clouds: list, poses_mm: list, rows: int, cols: int,
                            x_axis: int, x_sign: int, y_axis: int, dist_axis: int, dist_sign: int, cam_R=None
                            ) -> o3d.geometry.PointCloud:
    """Top-level entry point: given all captured clouds/poses from a
    serpentine grid scan (clouds[i]/poses_mm[i] in scan order, row-major --
    see wall_scan_checkpoint1.py's docstring for the exact serpentine
    ordering), builds odometry edges (consecutive scan-order pairs) AND
    loop-closure edges (same-column pairs across adjacent rows -- the
    physical Y-overlap pairs that scan order skips past), runs pose graph
    optimization, and returns ONE merged point cloud in node 0's frame.

    clouds must be in the row-major SCAN order: index = row * cols + col,
    where col is "serpentine-corrected" (col 0 is always the first capture
    of that row, in whichever physical X direction that row happened to
    sweep -- see wall_scan_checkpoint1.py's docstring for the serpentine
    path). Because the serpentine reverses X direction every row, scan-order
    col is NOT the same physical X position across rows: row 0's col 0 is
    at one end of the row, row 1's col 0 is at the OTHER end (confirmed
    against real debug_runs/20261102_222608 meta.json: row 0 swept X from
    -359 to -606, row 1 swept X from -606 back to -359 -- row 0 col 0 and
    row 1 col 0 are ~250mm apart, not overlapping; row 0 col 0 and row 1
    col LAST ARE the ones that physically coincide). So loop-closure pairs
    are built MIRRORED: row r's col c pairs with row r+1's col (cols-1-c),
    not col c.

    Sequential (one pair at a time) -- see
    stitch_serpentine_grid_parallel() for a multi-process version that
    registers independent pairs concurrently.
    """
    n = rows * cols
    if len(clouds) != n or len(poses_mm) != n:
        raise ValueError(f"Expected {n} clouds/poses for a {rows}x{cols} grid, got {len(clouds)}/{len(poses_mm)}")

    edges = []
    for source, target in _serpentine_pairs(rows, cols):
        edges.append(register_pair(clouds, poses_mm, source, target, x_axis, x_sign, y_axis, dist_axis, dist_sign,
                                   cam_R=cam_R))
        log.info("Edge %d <- %d done", target, source)

    abs_poses = build_and_optimize(clouds, edges)

    merged = o3d.geometry.PointCloud(clouds[0])
    for i in range(1, n):
        transformed = o3d.geometry.PointCloud(clouds[i])
        transformed.transform(abs_poses[i])
        merged += transformed

    return merged


def _cloud_to_arrays(pcd: o3d.geometry.PointCloud) -> tuple:
    """Serializes a PointCloud to plain numpy arrays (points, colors or
    None) for passing across a process boundary -- o3d.geometry.PointCloud
    objects themselves are not reliably picklable/cheap to transfer via
    multiprocessing, but numpy arrays are (standard pickle support, no
    Open3D-internal state). Colors are optional (None if the cloud has
    none) since register_pair()/adaptive_gicp() never use them -- only
    carried along so the merged result can keep colour if the input had it.
    """
    points = np.asarray(pcd.points)
    colors = np.asarray(pcd.colors) if pcd.has_colors() else None
    return points, colors


def _arrays_to_cloud(points: np.ndarray, colors: Optional[np.ndarray]) -> o3d.geometry.PointCloud:
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    if colors is not None:
        pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd


def _register_pair_worker(args) -> tuple:
    """Top-level (picklable) worker function for ProcessPoolExecutor --
    reconstructs the two clouds involved in ONE pair from their serialized
    arrays (not the whole clouds list -- each worker only needs the two
    clouds its pair actually references, keeping inter-process payload
    proportional to pair count, not grid size squared), calls
    register_pair(), and returns a plain-data tuple (Edge fields) since
    dataclasses with numpy fields pickle fine but there's no reason to
    depend on that -- explicit tuple is simpler to reason about across the
    process boundary.
    """
    (source, target, source_arrays, target_arrays, poses_mm_pair,
     x_axis, x_sign, y_axis, dist_axis, dist_sign, cam_R) = args

    # register_pair() indexes into `clouds`/`poses_mm` by absolute index --
    # reconstruct minimal stand-ins so it can be called unchanged. Its
    # information-matrix calculation at the end references
    # clouds[source]/clouds[target] again, which these satisfy.
    clouds = {source: _arrays_to_cloud(*source_arrays), target: _arrays_to_cloud(*target_arrays)}
    poses_mm = {source: poses_mm_pair[0], target: poses_mm_pair[1]}

    edge = register_pair(clouds, poses_mm, source, target, x_axis, x_sign, y_axis, dist_axis, dist_sign, cam_R=cam_R)
    return (edge.source, edge.target, edge.transformation, edge.information, edge.is_loop_closure)


def stitch_serpentine_grid_parallel(clouds: list, poses_mm: list, rows: int, cols: int,
                                     x_axis: int, x_sign: int, y_axis: int, dist_axis: int, dist_sign: int,
                                     max_workers: Optional[int] = None,
                                     merge_clouds: Optional[list] = None,
                                     return_poses: bool = False, cam_R=None):
    """Same topology/result as stitch_serpentine_grid() -- identical
    odometry + mirrored loop-closure pairs (see _serpentine_pairs()), same
    pose graph build/optimize -- but registers independent pairs
    CONCURRENTLY across worker processes via concurrent.futures.ProcessPoolExecutor,
    instead of one at a time.

    Why processes, not threads: adaptive_gicp()'s GICP calls are CPU-bound
    (not I/O-bound, not GPU-bound in this CPU-only module) and Open3D's
    legacy registration code is a C++ extension that, like most such
    extensions, doesn't release Python's GIL for the duration of a call --
    so Python threads would serialize anyway, gaining nothing. Separate
    processes genuinely run on separate CPU cores.

    Why this is valid to parallelize at all: each pair's registration is
    fully independent of every other pair's -- adaptive_gicp()'s TCP-based
    seed comes directly from poses_mm (encoder data, known upfront), NOT
    from any other pair's already-computed result, so there's no
    sequential dependency between edges the way e.g. a naive frame-by-frame
    sequential stitch would have. Pose graph OPTIMIZATION (build_and_optimize())
    still happens once, after ALL edges are computed -- that step is cheap
    (sparse solve sized by node count, not point count, see this module's
    top docstring) and inherently needs the whole edge set at once, so it
    isn't parallelized here.

    max_workers defaults to os.cpu_count() (via ProcessPoolExecutor's own
    default) if None.

    merge_clouds (optional): a second list, same frames in the same order,
    used ONLY for building the merged output -- registration still runs on
    `clouds`. Lets callers register on full frames (maximum overlap for the
    depth correction) but fuse only each frame's central part (frame edges
    measure worse, and stacking every frame's edges is what draws seams).
    """
    import concurrent.futures

    n = rows * cols
    if len(clouds) != n or len(poses_mm) != n:
        raise ValueError(f"Expected {n} clouds/poses for a {rows}x{cols} grid, got {len(clouds)}/{len(poses_mm)}")

    pairs = _serpentine_pairs(rows, cols)
    cloud_arrays = [_cloud_to_arrays(c) for c in clouds]

    tasks = [
        (source, target, cloud_arrays[source], cloud_arrays[target], (poses_mm[source], poses_mm[target]),
         x_axis, x_sign, y_axis, dist_axis, dist_sign, None if cam_R is None else np.asarray(cam_R, float))
        for source, target in pairs
    ]

    results_by_pair = {}
    import multiprocessing
    # spawn, as on Windows always: a forked worker (Linux default) can hang on Open3D's threads
    with concurrent.futures.ProcessPoolExecutor(max_workers=max_workers,
                                                mp_context=multiprocessing.get_context("spawn")) as pool:
        for (source, target, transformation, information, is_loop_closure) in pool.map(_register_pair_worker, tasks):
            results_by_pair[(source, target)] = Edge(
                source=source, target=target, transformation=transformation,
                information=information, is_loop_closure=is_loop_closure)
            log.info("Edge %d <- %d done (parallel)", target, source)

    edges = [results_by_pair[pair] for pair in pairs]

    abs_poses = build_and_optimize(clouds, edges)

    source = merge_clouds if merge_clouds is not None else clouds
    if len(source) != n:
        raise ValueError(f"merge_clouds has {len(source)} frames, expected {n}")
    merged = o3d.geometry.PointCloud(source[0])
    for i in range(1, n):
        transformed = o3d.geometry.PointCloud(source[i])
        transformed.transform(abs_poses[i])
        merged += transformed

    if return_poses:  # (merged, [4x4 world <- frame]) -- for seam_adjust.adjust_and_merge()
        return merged, abs_poses
    return merged
