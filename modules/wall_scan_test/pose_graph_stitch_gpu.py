"""GPU-accelerated variant of pose_graph_stitch.py -- same adaptive
full/translation-only GICP + pose-graph-with-loop-closure + physical bounds
architecture, but the expensive per-pair DATA PREP (voxel downsampling +
normal estimation, both O(n_points) over the full-resolution capture) runs
on CUDA via Open3D's tensor API instead of CPU. See pose_graph_stitch.py's
docstring for the full reasoning behind each of the three ideas combined
here -- not repeated in full below, only what differs.

STATUS (2026-11-03): written but NOT VALIDATED end-to-end -- blocked on an
apparent bug/incompatibility in Open3D's Windows CUDA preview build
(0.20.0+b6c5e19) on this machine's GTX 1660: even the most basic call,
o3d.t.geometry.PointCloud.voxel_down_sample() on a CUDA-resident tensor
cloud, hangs indefinitely (confirmed: process never returns even after 5+
minutes on a 600K-point test cloud, well past when it should take well
under a second). This is BEFORE this module's own code runs at all -- not a
bug in _prep_gpu_then_to_cpu() or adaptive_gicp() here, the hang reproduces
with bare Open3D tensor API calls alone. Given Open3D's own docs mark the
Windows CUDA wheel as preview/experimental, this reads as an upstream
issue, quite possibly specific to this GPU's architecture (GTX 1660 is
Turing, compute capability 7.5) -- worth re-testing on a newer GPU (RTX
4070/4090, Ada Lovelace) before assuming the approach itself is unusable.
Given this blocker, stitch_serpentine_grid_parallel() in pose_graph_stitch.py
(CPU multiprocessing, not GPU) is the module actually in use for now -- see
that function's docstring; on the current project's scan sizes the
process-spawn overhead that makes it look unimpressive on a tiny 3x2 test
grid becomes negligible at real scan sizes (claimed near-linear speedup
with core count once per-edge work dominates startup cost).

REQUIRES the separate .venv-gpu environment (open3d-cuda, not the project's
main .venv's plain open3d) -- see project memory for why this is kept in
its own venv rather than installed into the shared one. Run this file's
tests with ../../../.venv-gpu/Scripts/python.exe, not the regular .venv.

Deliberately a SEPARATE file from pose_graph_stitch.py, not a flag/branch
inside it -- this uses tensor (o3d.t.geometry.PointCloud) types for the GPU
portion, a genuinely different API from the legacy types pose_graph_stitch.py
uses throughout, so forking the file is cleaner than threading an if/else
through every function. Nothing in wall_scan_checkpoint1.py or
pose_graph_stitch.py imports from this file.

GICP STAYS ON CPU, DELIBERATELY -- this is NOT "GICP ported to GPU". Open3D's
tensor registration API (as of 0.20.0+b6c5e19, the Windows CUDA preview
build) does not expose Generalized ICP at all -- confirmed by inspecting
o3d.t.pipelines.registration.TransformationEstimation's subclasses:
PointToPoint, PointToPlane, Symmetric, ColoredICP, DopplerICP, no
GeneralizedICP. The nearest tensor-API alternative (Symmetric ICP,
Rusinkiewicz 2019) only uses each cloud's NORMALS, not GICP's full local
covariance structure -- and normals are exactly what degenerates on a flat
wall (same normal everywhere), which is the actual problem being fought
here. Using Symmetric ICP instead of GICP would trade away the main reason
GICP was chosen over point-to-plane in the first place, just to get GPU
acceleration on the wrong part of the pipeline. So: downsampling and normal
estimation (genuinely O(n_points), genuinely GPU-friendly, and NOT where
the degeneracy problem lives) run on CUDA via the tensor API; the GICP
solve itself (operates on the already-downsampled, much smaller point set --
a few thousand points after VOXEL_SIZE_M downsampling, not hundreds of
thousands) runs on CPU via the legacy registration_generalized_icp(), same
as pose_graph_stitch.py. This keeps the registration quality identical to
the CPU-only module while still offloading the part of the per-pair cost
that scales with raw capture resolution.

Pose graph construction/optimization (build_and_optimize()) also stays on
CPU -- Open3D's tensor API has no PoseGraph/global_optimization equivalent
(confirmed: not present in o3d.t.pipelines.registration's namespace), and
it isn't a bottleneck worth porting anyway (solves a sparse system sized by
node count, independent of point cloud size).
"""
import logging
from dataclasses import dataclass
from typing import Optional

import numpy as np
import open3d as o3d

log = logging.getLogger("pose_graph_stitch_gpu")
if not log.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s", "%H:%M:%S"))
    log.addHandler(_handler)
    log.setLevel(logging.INFO)

if not o3d.core.cuda.is_available():
    log.warning("o3d.core.cuda.is_available() is False -- this module will still run "
                "(falls back to CPU tensor ops for the prep step), but defeats the point "
                "of using it over pose_graph_stitch.py. Check you're running from "
                ".venv-gpu, not .venv.")

CUDA_DEVICE = o3d.core.Device("CUDA:0") if o3d.core.cuda.is_available() else o3d.core.Device("CPU:0")

# Same scale as pose_graph_stitch.py's constants -- kept numerically
# identical so CPU-only vs this hybrid module's results are comparable on
# the same input.
VOXEL_SIZE_M = 0.005
COARSE_MAX_CORRESPONDENCE_DISTANCE_M = 0.030
FINE_MAX_CORRESPONDENCE_DISTANCE_M = 0.005
MAX_ITERATIONS = 100
NORMAL_ESTIMATION_RADIUS_M = 0.02
NORMAL_ESTIMATION_MAX_NN = 30

ROTATION_RMSE_IMPROVEMENT_THRESHOLD = 0.15
EDGE_PRUNE_THRESHOLD_M = 0.01
MAX_ROTATION_SLACK_DEG = 15.0
MAX_TRANSLATION_SLACK_M = 0.050


def _rotation_angle_deltas_deg(transform_a: np.ndarray, transform_b: np.ndarray) -> np.ndarray:
    """Identical to pose_graph_stitch.py's helper of the same name -- plain
    numpy, no tensor/device dependency, so no need for a GPU variant."""
    r_rel = transform_a[:3, :3].T @ transform_b[:3, :3]
    sy = np.sqrt(r_rel[0, 0] ** 2 + r_rel[1, 0] ** 2)
    x = np.arctan2(r_rel[2, 1], r_rel[2, 2])
    y = np.arctan2(-r_rel[2, 0], sy)
    z = np.arctan2(r_rel[1, 0], r_rel[0, 0])
    return np.degrees(np.array([x, y, z]))


def check_physical_bounds(candidate_transform: np.ndarray, seed_transform: np.ndarray) -> Optional[str]:
    """Identical logic/bounds to pose_graph_stitch.py's function of the same
    name -- see that module's docstring point 3 for the full reasoning.
    Kept as a plain-numpy duplicate here (not imported from the CPU module)
    so this file has no import-time dependency on the main .venv's plain
    open3d -- it must be runnable standalone from .venv-gpu.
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


def _prep_gpu_then_to_cpu(pcd: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
    """The actual hybrid step: takes a legacy (CPU) full-resolution cloud,
    does voxel downsampling + normal estimation on CUDA via the tensor API
    (the O(n_points) part that's genuinely GPU-friendly and unrelated to
    the plane-degeneracy problem -- see this module's docstring), then
    converts the much smaller downsampled result BACK to a legacy cloud so
    registration_generalized_icp() (CPU-only, legacy API) can consume it
    directly. Normals carry over through the conversion -- Open3D's
    to_legacy()/from_legacy() preserve the normals attribute.
    """
    t_pcd = o3d.t.geometry.PointCloud.from_legacy(pcd).to(CUDA_DEVICE)
    t_down = t_pcd.voxel_down_sample(VOXEL_SIZE_M)
    t_down.estimate_normals(max_nn=NORMAL_ESTIMATION_MAX_NN, radius=NORMAL_ESTIMATION_RADIUS_M)
    return t_down.to(o3d.core.Device("CPU:0")).to_legacy()


def _gicp_two_pass(mov_down: o3d.geometry.PointCloud, ref_down: o3d.geometry.PointCloud,
                    init_transform: np.ndarray):
    """Identical to pose_graph_stitch.py's _gicp_two_pass() -- CPU
    Generalized ICP, verbatim. Operates on the already-GPU-downsampled
    clouds passed in, not full-resolution captures -- this is where the
    hybrid approach pays off: the expensive full-resolution prep happened
    on GPU, this iterative solve only ever sees the small downsampled set.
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


@dataclass
class PairwiseResult:
    """Same shape as pose_graph_stitch.py's PairwiseResult."""
    transformation: np.ndarray
    fitness: float
    rmse: float
    used_rotation: bool
    full_rmse: float
    translation_only_rmse: float


def adaptive_gicp(reference_pcd: o3d.geometry.PointCloud, moving_pcd: o3d.geometry.PointCloud,
                   init_transform: np.ndarray) -> PairwiseResult:
    """Hybrid GPU-prep / CPU-GICP equivalent of pose_graph_stitch.py's
    adaptive_gicp() -- identical decision logic (RMSE margin between full
    6-DOF and translation-only, then physical-bounds veto), identical GICP
    quality (same registration_generalized_icp call, same params) -- the
    only difference is _prep_gpu_then_to_cpu() running the downsample+normals
    step on CUDA instead of CPU. Results should be numerically very close to
    pose_graph_stitch.py's adaptive_gicp() on the same input (voxel
    downsampling is deterministic given the same voxel size; GICP itself is
    bit-identical since it's the same CPU code path either way) -- any
    difference would indicate a GPU/CPU downsampling discrepancy worth
    investigating, not an expected source of divergence.
    """
    ref_down = _prep_gpu_then_to_cpu(reference_pcd)
    mov_down = _prep_gpu_then_to_cpu(moving_pcd)

    full = _gicp_two_pass(mov_down, ref_down, init_transform)

    # Translation-only: project full 6-DOF's result onto translation-only
    # (same technique as pose_graph_stitch.py -- discard the rotation
    # block, re-run GICP seeded with translation-only, keep only ITS
    # translation). See pose_graph_stitch.py's adaptive_gicp() docstring
    # for the full reasoning.
    translation_only_transform = np.eye(4)
    translation_only_transform[:3, 3] = init_transform[:3, 3]
    translation_only_result = _gicp_two_pass(mov_down, ref_down, translation_only_transform)
    translation_only_final = np.eye(4)
    translation_only_final[:3, 3] = translation_only_result.transformation[:3, 3]
    translation_only_rmse = o3d.pipelines.registration.evaluate_registration(
        mov_down, ref_down, FINE_MAX_CORRESPONDENCE_DISTANCE_M, translation_only_final
    ).inlier_rmse

    full_rmse = full.inlier_rmse
    use_rotation = (
        full_rmse > 0
        and (translation_only_rmse - full_rmse) / max(translation_only_rmse, 1e-9) > ROTATION_RMSE_IMPROVEMENT_THRESHOLD
    )

    if use_rotation:
        bounds_violation = check_physical_bounds(full.transformation, init_transform)
        if bounds_violation is not None:
            log.warning("adaptive_gicp: full 6-DOF won on RMSE but FAILED physical bounds check "
                        "(%s) -- forcing translation-only instead", bounds_violation)
            use_rotation = False

    if use_rotation:
        chosen = full
        chosen_transform = full.transformation
    else:
        chosen = o3d.pipelines.registration.evaluate_registration(
            mov_down, ref_down, FINE_MAX_CORRESPONDENCE_DISTANCE_M, translation_only_final
        )
        chosen_transform = translation_only_final

    log.info("adaptive_gicp (GPU-prep): full_rmse=%.4fm translation_only_rmse=%.4fm -> %s (fitness=%.3f)",
              full_rmse, translation_only_rmse, "FULL 6-DOF" if use_rotation else "translation-only",
              chosen.fitness)

    return PairwiseResult(
        transformation=chosen_transform, fitness=chosen.fitness, rmse=chosen.inlier_rmse,
        used_rotation=use_rotation, full_rmse=full_rmse, translation_only_rmse=translation_only_rmse,
    )


@dataclass
class Edge:
    """Same shape as pose_graph_stitch.py's Edge."""
    source: int
    target: int
    transformation: np.ndarray
    information: np.ndarray
    is_loop_closure: bool


def register_pair(clouds, poses_mm, source: int, target: int, x_axis, x_sign, y_axis, dist_axis, dist_sign) -> Edge:
    """Same TCP seed sign conventions as pose_graph_stitch.py's
    register_pair() -- see that function's docstring. Registration via this
    module's hybrid adaptive_gicp() instead.
    """
    pose_s = poses_mm[source]
    pose_t = poses_mm[target]
    dx_tcp = pose_s[x_axis] - pose_t[x_axis]
    dy_tcp = pose_s[y_axis] - pose_t[y_axis]
    d_dist_tcp = pose_s[dist_axis] - pose_t[dist_axis]
    moved_towards_wall_mm = -dist_sign * d_dist_tcp
    shift_camera_frame = np.array([-dx_tcp, -dy_tcp, moved_towards_wall_mm]) / 1000.0

    init_transform = np.eye(4)
    init_transform[:3, 3] = shift_camera_frame

    result = adaptive_gicp(clouds[target], clouds[source], init_transform)

    info = o3d.pipelines.registration.get_information_matrix_from_point_clouds(
        clouds[source], clouds[target], FINE_MAX_CORRESPONDENCE_DISTANCE_M, result.transformation)

    return Edge(source=source, target=target, transformation=result.transformation,
                information=info, is_loop_closure=(abs(source - target) != 1))


def build_and_optimize(clouds: list, edges: list) -> list:
    """Identical to pose_graph_stitch.py's build_and_optimize() -- pose
    graph construction/optimization has no tensor equivalent, runs on CPU
    regardless (see this module's docstring), so this is a verbatim copy,
    not a GPU port.
    """
    n = len(clouds)
    pose_graph = o3d.pipelines.registration.PoseGraph()

    odometry_edges = {e.source: e for e in edges if not e.is_loop_closure}
    abs_poses = [np.eye(4)] * n
    for i in range(1, n):
        if i not in odometry_edges:
            raise ValueError(f"No odometry edge found registering frame {i} onto {i-1} -- "
                              f"build_and_optimize() requires a fully connected odometry chain")
        e = odometry_edges[i]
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


def stitch_serpentine_grid(clouds: list, poses_mm: list, rows: int, cols: int,
                            x_axis: int, x_sign: int, y_axis: int, dist_axis: int, dist_sign: int
                            ) -> o3d.geometry.PointCloud:
    """Hybrid GPU-prep / CPU-GICP equivalent of pose_graph_stitch.py's
    stitch_serpentine_grid() -- identical serpentine/mirrored loop-closure
    topology (see that function's docstring for the exact indexing and why
    it's mirrored across rows), registration via this module's
    register_pair() instead. clouds are legacy (o3d.geometry.PointCloud) in
    and out -- GPU usage for the prep step is an implementation detail of
    registration, invisible at this level.
    """
    n = rows * cols
    if len(clouds) != n or len(poses_mm) != n:
        raise ValueError(f"Expected {n} clouds/poses for a {rows}x{cols} grid, got {len(clouds)}/{len(poses_mm)}")

    edges = []
    for i in range(1, n):
        edges.append(register_pair(clouds, poses_mm, i, i - 1, x_axis, x_sign, y_axis, dist_axis, dist_sign))
        log.info("Odometry edge %d <- %d done", i - 1, i)

    for row in range(rows - 1):
        for col in range(cols):
            i_top = row * cols + col
            i_bottom = (row + 1) * cols + (cols - 1 - col)
            edges.append(register_pair(clouds, poses_mm, i_bottom, i_top, x_axis, x_sign, y_axis, dist_axis, dist_sign))
            log.info("Loop-closure edge %d <- %d done (row %d col %d <-> row %d col %d)",
                      i_top, i_bottom, row, col, row + 1, cols - 1 - col)

    abs_poses = build_and_optimize(clouds, edges)

    merged = o3d.geometry.PointCloud(clouds[0])
    for i in range(1, n):
        transformed = o3d.geometry.PointCloud(clouds[i])
        transformed.transform(abs_poses[i])
        merged += transformed

    return merged
