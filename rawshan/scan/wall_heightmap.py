"""Renders a stitched wall-scan point cloud as a 2D heightmap -- plane-
deviation (mm, signed) rasterized onto a regular grid in the wall's own
plane, with a labelled colourbar legend. This is the "final output" view
checkpoint 1 (wall_scan_checkpoint1.py) hands back after a grid scan: not
just "does the stitch look right" (the 3D point cloud viewer), but "what's
the actual surface shape, in a form a human can read off directly in mm" --
the thing an operator or a future finishing-pass planner actually needs
(e.g. "what's the max depth the squeegee has to reach to clear this low
spot").

Deliberately separate from plane_deviation.py (experiments/ferret/single_shot/)
rather than a copy -- that module fits a plane and colours a 3D point cloud
by deviation (fit_plane()/signed_distances(), reused here directly, not
duplicated). This module adds the missing piece for a MULTI-CAPTURE stitched
scan: projecting the (now large, wide) cloud into the plane's own 2D
coordinate frame and rasterizing it into a flat image, which a single-shot
capture's point cloud viewer alone doesn't need (a single frame is small
enough that "look at the coloured 3D cloud" is already a fine top-down
view; a stitched multi-row grid is wide enough that a flat 2D map reads
more clearly than rotating a 3D view).
"""
import sys
import os

import numpy as np
import open3d as o3d

from rawshan.core.plane import fit_plane, signed_distances  # noqa: E402

CELL_SIZE_MM = 2.0  # heightmap resolution -- each pixel covers this much of the wall
RANSAC_DISTANCE_THRESHOLD_M = 0.01  # looser than plane_deviation.py's 5mm default -- a stitched multi-capture cloud carries more residual noise (registration error on top of sensor noise) than a single frame, so a tighter threshold would reject genuinely on-plane points as outliers and bias the fit


def build_plane_basis(normal: np.ndarray) -> tuple:
    """Returns two unit vectors (u, v) spanning the plane perpendicular to
    `normal`, picked so they're stable regardless of the plane's exact
    orientation (no hardcoded "wall is roughly vertical" assumption,
    despite that being true here -- keeps this function reusable if a
    future scan target isn't a flat vertical wall). u is normal x
    (whichever world axis is LEAST aligned with normal, avoiding the
    near-parallel case that would make a naive cross product nearly zero),
    v completes a right-handed basis.
    """
    normal = normal / np.linalg.norm(normal)
    world_axes = np.eye(3)
    least_aligned = world_axes[np.argmin(np.abs(world_axes @ normal))]
    u = np.cross(normal, least_aligned)
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)
    return u, v


REF_PLANE_THRESHOLD_M = 0.003     # reference plane = the LARGEST FLAT part of the wall (see fit_reference_plane)
REF_PLANE_MIN_FRACTION = 0.25


def fit_reference_plane(pcd, loose_threshold_m: float = RANSAC_DISTANCE_THRESHOLD_M):
    """The plane the heightmap is measured from. A loose (10 mm) RANSAC on a wall with a step
    running at an angle across the area picks a DIAGONAL plane through both levels -- more
    points within 10 mm of it than of either level (scan 2026-11-26 04:28: 9.5 deg instead of
    the wall's 4 deg; both levels then showed as slopes and a fake 24 mm groove in front of the
    step). A tight 3 mm RANSAC finds the largest flat part instead; its plane is refined by a
    least-squares fit of those inliers. On walls without steps it differs from the loose fit
    by < 0.35 deg (all saved scans). Falls back to the loose fit if no flat part covers
    REF_PLANE_MIN_FRACTION of the cloud (a strongly curved wall)."""
    down = pcd.voxel_down_sample(0.002) if len(pcd.points) > 400000 else pcd
    model, inl, _ = fit_plane(down, distance_threshold=REF_PLANE_THRESHOLD_M, num_iterations=3000)
    if len(inl.points) >= REF_PLANE_MIN_FRACTION * len(down.points):
        P = np.asarray(inl.points)
        c = P.mean(axis=0)
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        n = vt[2]
        return (float(n[0]), float(n[1]), float(n[2]), float(-n @ c))
    model, _, _ = fit_plane(down, distance_threshold=loose_threshold_m)
    return tuple(float(x) for x in model)


def orient_plane_to_viewpoint(plane_model, viewpoint=(0.0, 0.0, 0.0)) -> tuple:
    """RANSAC (Open3D segment_plane) returns the plane normal pointing EITHER way -- 50/50
    from the 3 random points it picked. Unoriented, the heightmap's sign flips from scan to
    scan (a bump drawn as a dip, the fill plan computed for the inverted wall) and so does
    u (map mirrored left-right). Here: normal towards the viewpoint (the camera), so
    + = towards the camera = bump, always. Scan clouds live in the first camera frame
    (camera at the origin), wall clouds in the first patch's -> viewpoint (0, 0, 0)."""
    a, b, c, d = (float(x) for x in plane_model)
    vp = np.asarray(viewpoint, dtype=float)
    if a * vp[0] + b * vp[1] + c * vp[2] + d < 0:
        a, b, c, d = -a, -b, -c, -d
    return a, b, c, d


def camera_plane_basis(normal: np.ndarray) -> tuple:
    """(u, v) in the plane: u = the camera's image-right (+X) projected onto the plane,
    v = n x u = up in the image (camera Y points down). Fixed by the camera, not by
    whichever world axis is least aligned -- the map is never mirrored or turned 90 deg
    between scans. Requires the normal to point towards the camera (orient_plane_to_viewpoint)."""
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    x = np.array([1.0, 0.0, 0.0])
    u = x - (x @ n) * n
    if np.linalg.norm(u) < 1e-3:              # plane edge-on to the camera: fall back
        return build_plane_basis(n)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    return u, v


def project_to_plane_2d(points: np.ndarray, plane_model: tuple, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Projects 3D points onto the plane's own 2D (u, v) coordinate system,
    in millimetres, centred on the point cloud's own centroid (not the
    plane's arbitrary origin -- centroid keeps the resulting heightmap
    centred on actual scanned content instead of wherever RANSAC's plane
    equation happens to put (0,0)).
    """
    a, b, c, d = plane_model
    normal = np.array([a, b, c]) / np.linalg.norm([a, b, c])
    centroid = points.mean(axis=0)
    centered = points - centroid
    # Remove any out-of-plane component before projecting onto u/v, so
    # points that deviate from the plane still land at their correct
    # along-plane position (not shifted by their own deviation).
    out_of_plane = (centered @ normal)[:, None] * normal[None, :]
    in_plane = centered - out_of_plane
    coords_u = in_plane @ u
    coords_v = in_plane @ v
    return np.stack([coords_u, coords_v], axis=1) * 1000.0  # m -> mm


OUTLIER_MM = 3.0  # weighted mode: points farther than this from their cell's median are dropped first


def rasterize_heightmap(coords_2d_mm: np.ndarray, values_mm: np.ndarray,
                         cell_size_mm: float = CELL_SIZE_MM, weights: np.ndarray = None) -> tuple:
    """Bins (coords_2d_mm, values_mm) into a regular grid, cell_size_mm per
    pixel, aggregating by MEDIAN within each cell (not mean -- robust
    against the occasional leftover registration/sensor outlier a single
    bad point would otherwise skew). Returns (heightmap, extent) where
    heightmap is a 2D array (NaN where no points fell in that cell) and
    extent is (u_min, u_max, v_min, v_max) in mm, for axis labelling.

    Pure numpy (no scipy.stats.binned_statistic_2d -- not installed in this
    project's venv, see CLAUDE.md's shared single-.venv note) -- groups
    points by their flat cell index via np.argsort, then takes the median
    within each contiguous run. O(n log n), fine at the point counts this
    module deals with (single-digit millions at most).
    """
    u_min, u_max = coords_2d_mm[:, 0].min(), coords_2d_mm[:, 0].max()
    v_min, v_max = coords_2d_mm[:, 1].min(), coords_2d_mm[:, 1].max()

    n_cols = max(1, int(np.ceil((u_max - u_min) / cell_size_mm)) + 1)
    n_rows = max(1, int(np.ceil((v_max - v_min) / cell_size_mm)) + 1)

    col_idx = np.clip(((coords_2d_mm[:, 0] - u_min) / cell_size_mm).astype(np.int64), 0, n_cols - 1)
    row_idx = np.clip(((coords_2d_mm[:, 1] - v_min) / cell_size_mm).astype(np.int64), 0, n_rows - 1)
    flat_idx = row_idx * n_cols + col_idx

    # sorted by cell, then by value inside a cell: every cell's median is then one or two indexed
    # reads -- no Python loop over cells (2026-12-04: 1 m^2 at 1 mm, 3M points: 9.7 s -> under 1 s)
    values_mm = np.asarray(values_mm, dtype=np.float64)
    order = np.lexsort((values_mm, flat_idx))
    flat_idx_sorted = flat_idx[order]
    values_sorted = values_mm[order]

    unique_idx, start_pos, counts = np.unique(flat_idx_sorted, return_index=True, return_counts=True)
    lo_mid = start_pos + (counts - 1) // 2
    hi_mid = start_pos + counts // 2

    heightmap = np.full(n_rows * n_cols, np.nan, dtype=np.float64)
    heightmap[unique_idx] = 0.5 * (values_sorted[lo_mid] + values_sorted[hi_mid])
    if weights is not None:
        # feathered frames (seam_adjust.frame_edge_weights): weighted mean of the points near the
        # median -- a smooth cross-fade where frames overlap, instead of a median that flips at a line
        w_sorted = np.asarray(weights, dtype=np.float64)[order]
        med = heightmap[flat_idx_sorted]
        keep = np.abs(values_sorted - med) <= OUTLIER_MM
        n = n_rows * n_cols
        sw = np.bincount(flat_idx_sorted[keep], weights=w_sorted[keep], minlength=n)
        swv = np.bincount(flat_idx_sorted[keep], weights=w_sorted[keep] * values_sorted[keep], minlength=n)
        heightmap = np.where(sw > 0, swv / np.maximum(sw, 1e-12), heightmap)
    heightmap = heightmap.reshape(n_rows, n_cols)

    return heightmap, (u_min, u_max, v_min, v_max)


def compute_wall_heightmap(pcd: o3d.geometry.PointCloud, cell_size_mm: float = CELL_SIZE_MM,
                            ransac_distance_threshold_m: float = RANSAC_DISTANCE_THRESHOLD_M,
                            weights: np.ndarray = None) -> dict:
    """Top-level entry point: fits a plane through pcd, projects every point
    into the plane's own 2D frame, and rasterizes signed deviation (mm)
    into a heightmap grid. Returns a dict with everything a caller needs to
    display or save the result (see show_heightmap()/save_heightmap_png()):
      heightmap_mm: 2D array, NaN where no data, mm deviation elsewhere
      extent_mm: (u_min, u_max, v_min, v_max) for axis labelling
      plane_model, stats: the underlying fit and summary numbers, same
        shape as plane_deviation.py's console output, for logging
    """
    points = np.asarray(pcd.points)
    if len(points) < 100:
        raise ValueError(f"Too few points ({len(points)}) for a plane fit")

    plane_model = fit_reference_plane(pcd, ransac_distance_threshold_m)
    plane_model = orient_plane_to_viewpoint(plane_model)      # + = towards the camera, every time
    dist_mm = signed_distances(points, plane_model) * 1000.0

    a, b, c, d = plane_model
    normal = np.array([a, b, c])
    u, v = camera_plane_basis(normal)
    coords_2d_mm = project_to_plane_2d(points, plane_model, u, v)

    if weights is not None and len(weights) != len(points):
        weights = None   # stale weights file -- plain median rather than a wrong blend
    heightmap_mm, extent_mm = rasterize_heightmap(coords_2d_mm, dist_mm, cell_size_mm, weights)

    stats = dict(
        n_points=len(points), n_inliers=int((np.abs(dist_mm) < ransac_distance_threshold_m * 1000).sum()),
        inlier_fraction=float((np.abs(dist_mm) < ransac_distance_threshold_m * 1000).mean()),
        mean_mm=float(dist_mm.mean()), std_mm=float(dist_mm.std()),
        min_mm=float(dist_mm.min()), max_mm=float(dist_mm.max()),
        p05_mm=float(np.percentile(dist_mm, 5)), p95_mm=float(np.percentile(dist_mm, 95)),
    )

    # the map's own frame in the cloud frame: cell (u, v) at height h is origin + u*U + v*V + h*N
    # (metres; u, v, h in mm / 1000) -- what hand_eye/to_base.py needs to put the map on the robot
    nn = normal / np.linalg.norm(normal)
    centroid = points.mean(axis=0)
    origin = centroid - (centroid @ nn + d / np.linalg.norm(normal)) * nn
    frame = dict(origin_m=origin, u=u, v=v, n=nn)
    return dict(heightmap_mm=heightmap_mm, extent_mm=extent_mm, plane_model=plane_model, stats=stats, frame=frame)


def show_heightmap(result: dict, title: str = "Wall heightmap (deviation from fitted plane)"):
    """Displays the heightmap via matplotlib with a labelled mm colourbar
    and mm-scale axes -- unlike plane_deviation.py's 3D-cloud colouring
    (green=flat/red=deviation, no numeric scale beyond console text), this
    is meant to be read directly off the image: axis ticks in mm along the
    wall, colourbar in mm of deviation. Symmetric colour range (vmin=-cap,
    vmax=+cap, diverging colormap) so "bulges out" and "dips in" are
    visually distinguishable, not just "deviates" -- RdBu_r puts red on the
    positive (towards viewer / protruding) side and blue on negative
    (recessed), the same sense a wall inspector would expect ("hot spots"
    being the parts sticking out).
    """
    import matplotlib.pyplot as plt

    heightmap_mm = result["heightmap_mm"]
    u_min, u_max, v_min, v_max = result["extent_mm"]
    stats = result["stats"]

    cap = max(np.nanpercentile(np.abs(heightmap_mm), 98), 1e-6)

    fig, ax = plt.subplots(figsize=(10, 7))
    # v is "up" in the wall's own frame, but image row 0 is the TOP of the
    # array as rasterize_heightmap() built it (row index grows with v) --
    # origin='lower' keeps increasing v pointing up on screen, matching the
    # physical "up the wall" sense instead of an inverted image.
    im = ax.imshow(heightmap_mm, origin="lower", extent=(u_min, u_max, v_min, v_max),
                    cmap="RdBu_r", vmin=-cap, vmax=cap, aspect="equal")
    cbar = fig.colorbar(im, ax=ax)
    cbar.set_label("Deviation from fitted plane (mm)")
    ax.set_xlabel("Along wall (mm)")
    ax.set_ylabel("Up wall (mm)")
    ax.set_title(f"{title}\n"
                 f"std={stats['std_mm']:.2f}mm  p05/p95={stats['p05_mm']:+.1f}/{stats['p95_mm']:+.1f}mm  "
                 f"range={stats['min_mm']:+.1f}/{stats['max_mm']:+.1f}mm")
    fig.tight_layout()
    plt.show()


def save_heightmap_png(result: dict, path: str, title: str = "Wall heightmap (deviation from fitted plane)"):
    """Same rendering as show_heightmap() but saves to disk instead of
    opening an interactive window -- for offline/debug_dir output where no
    one is watching the screen live (e.g. an automated checkpoint-1 run).
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    heightmap_mm = result["heightmap_mm"]
    u_min, u_max, v_min, v_max = result["extent_mm"]
    stats = result["stats"]

    cap = max(np.nanpercentile(np.abs(heightmap_mm), 98), 1e-6)

    fig, ax = plt.subplots(figsize=(10, 7))
    im = ax.imshow(heightmap_mm, origin="lower", extent=(u_min, u_max, v_min, v_max),
                    cmap="RdBu_r", vmin=-cap, vmax=cap, aspect="equal")
    cbar = fig.colorbar(im, ax=ax)
    cbar.set_label("Deviation from fitted plane (mm)")
    ax.set_xlabel("Along wall (mm)")
    ax.set_ylabel("Up wall (mm)")
    ax.set_title(f"{title}\n"
                 f"std={stats['std_mm']:.2f}mm  p05/p95={stats['p05_mm']:+.1f}/{stats['p95_mm']:+.1f}mm  "
                 f"range={stats['min_mm']:+.1f}/{stats['max_mm']:+.1f}mm")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# --- heightmap files (heightmap.npz next to a scan / wall) -- moved here from processes/plaster/fill_plan.py
# (2026-12-02): every process reads the scan's map, not only plaster.

def load_heightmap(run_dir: str):
    """(heightmap_mm, extent_mm, cell_mm) for a scan folder: heightmap.npz if
    the scan saved one, else rebuilt from stitched.ply once and cached."""
    npz = os.path.join(run_dir, "heightmap.npz")
    if not os.path.exists(npz):
        ply = os.path.join(run_dir, "stitched.ply")
        if not os.path.exists(ply):
            raise FileNotFoundError("в папке скана нет ни heightmap.npz, ни stitched.ply")
        import open3d as o3d
        wf = os.path.join(run_dir, "stitched_weights.npy")
        hm = compute_wall_heightmap(o3d.io.read_point_cloud(ply),
                                    weights=np.load(wf).astype(np.float32) if os.path.isfile(wf) else None)
        save_heightmap_npz(hm, npz, CELL_SIZE_MM)
    d = np.load(npz)
    return d["heightmap_mm"], tuple(float(x) for x in d["extent_mm"]), float(d["cell_mm"])


def save_heightmap_npz(hm: dict, path: str, cell_mm: float):
    extra = {}
    fr = hm.get("frame")
    if fr is not None:      # the map's frame in the cloud frame (to_base.py): origin (m), u, v, n
        extra = dict(frame_origin_m=np.asarray(fr["origin_m"], np.float64), frame_u=np.asarray(fr["u"], np.float64),
                     frame_v=np.asarray(fr["v"], np.float64), frame_n=np.asarray(fr["n"], np.float64))
    np.savez_compressed(path, heightmap_mm=hm["heightmap_mm"].astype(np.float32),
                        extent_mm=np.asarray(hm["extent_mm"], dtype=np.float64), cell_mm=np.float64(cell_mm), **extra)
