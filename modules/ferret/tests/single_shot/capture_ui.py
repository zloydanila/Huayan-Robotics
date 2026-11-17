"""Ferret capture UI: live color/depth/IR preview (with a live distance-to-
centre readout and a full-frame protrusion/collision warning -- see
modules/standoff_safety/standoff_safety.py, which this just displays; for a
future scan pass where the sensor is held at a fixed standoff from the wall
and needs to not ram itself into an off-centre socket/bracket/etc.) + a
"Capture" button that runs the same max-quality pipeline as
single_shot_max_quality.py (frame averaging + bilateral denoise + outlier
removal), then opens the result in Open3D in one of three view modes.

Controls:
    SPACE / c  - capture (normal: averages CAPTURE_FRAMES depth frames)
    u          - ultra capture (averages ULTRA_FRAMES depth frames -- more
                 averaging means more temporal-noise cancellation, at the
                 cost of needing the camera to stay still longer; see
                 average_depth_frames()'s docstring in single_shot_max_quality.py)
    1          - after a capture: view as monochrome points (geometry only)
    2          - after a capture: view as colour points (RGB from camera)
    3          - after a capture: three interactive windows side by side --
                 repair-zone view (wall coloured by whether it needs filling
                 relative to the finishing surface, i.e. the most-protruding-
                 point plane a plasterer would level up to, with min/max
                 deviation reference wireframes), the plain colour scan, and
                 a raw-Z height map -- plus a companion stats window (can't
                 draw text inside Open3D's legacy interactive viewer). The
                 deepest point is highlighted consistently across windows.
                 Only this analysis is cropped to the centre ANALYSIS_ROI
                 fraction of the frame first (edges are noisier -- see
                 apply_roi()'s docstring); modes 1/2 show the full frame.
    q / ESC    - quit

Usage (from modules/ferret/tests/single_shot, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe capture_ui.py
"""
import os
import sys
import time

import numpy as np
import cv2
import open3d as o3d

_MODULES_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(_MODULES_DIR, "ferret"))  # for ferret_camera.py
sys.path.insert(0, os.path.join(_MODULES_DIR, "standoff_safety"))  # for standoff_safety.py

from pyorbbecsdk import OBDepthPrecisionLevel
from ferret_camera import FerretCamera
from single_shot_max_quality import average_depth_frames, process_capture
from plane_deviation import fit_plane, signed_distances
from standoff_safety import center_distance_mm, check_protrusion, SafetyMonitor, CENTER_DISTANCE_ROI, PROTRUSION_MARGIN_MM

TILE_W, TILE_H = 480, 300
WARMUP_SECONDS = 8.0
CAPTURE_FRAMES = 30
ULTRA_FRAMES = 150  # ~5s at 30fps; camera must stay fully still for the whole capture
ANALYSIS_ROI = 0.5  # same default as tests/precision/precision_test.py's --roi


def apply_roi(depth: np.ndarray, roi: float) -> np.ndarray:
    """Zeroes out everything outside a center-cropped rectangle -- same
    logic as tests/precision/precision_test.py's apply_roi(). Depth quality
    degrades towards the frame edges (shallower IR incidence angle, lens
    distortion, reduced stereo overlap between the two IR sensors -- see the
    precision batch findings in tests/precision/PRECISION_FINDINGS.md), so
    cropping to the centre before plane-fitting/repair-zone analysis
    excludes that noisier periphery from the measurement. roi is a fraction
    (0,1] of width/height kept, centered -- e.g. roi=0.5 keeps the middle
    50% of both dimensions.
    """
    if roi >= 1.0:
        return depth
    h, w = depth.shape
    keep_h, keep_w = int(h * roi), int(w * roi)
    y0, x0 = (h - keep_h) // 2, (w - keep_w) // 2
    out = np.zeros_like(depth)
    out[y0:y0 + keep_h, x0:x0 + keep_w] = depth[y0:y0 + keep_h, x0:x0 + keep_w]
    return out


def colorize_depth(depth_mm: np.ndarray, max_mm: int = 5000) -> np.ndarray:
    depth_clipped = np.clip(depth_mm, 0, max_mm)
    depth_norm = cv2.normalize(depth_clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    img = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
    img[depth_mm == 0] = [0, 0, 0]
    return img


def make_panel(img_bgr: np.ndarray, label: str) -> np.ndarray:
    panel = cv2.resize(img_bgr, (TILE_W, TILE_H))
    cv2.putText(panel, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return panel


def height_colored_cloud(pcd: o3d.geometry.PointCloud, highlight_point=None) -> o3d.geometry.PointCloud:
    """Recolours a point cloud by its raw Z (distance from the camera),
    independent of whatever colour it already carries -- a classic "height
    map" view. Different from plane_deviation_colored_cloud(): this is
    purely camera-relative depth (depends on viewing angle/distance), not
    deviation from a fitted plane (which answers "how flat is the surface"
    regardless of how the camera happened to be aimed at it).

    If highlight_point (an XYZ coordinate, e.g. repair_stats['max_point']
    from repair_zone_colored_cloud()) is given, the nearest point in this
    cloud is painted MAX_DEVIATION_COLOR, so the same worst spot is marked
    consistently across the deviation/repair and height-map views.
    """
    points = np.asarray(pcd.points)
    out = o3d.geometry.PointCloud(pcd)
    if len(points) == 0:
        return out
    z = points[:, 2]
    z_min, z_max = z.min(), z.max()
    z_norm = (z - z_min) / (z_max - z_min) if z_max > z_min else np.zeros_like(z)
    z_u8 = (z_norm * 255).astype(np.uint8).reshape(-1, 1)
    colormap = cv2.COLORMAP_TURBO if hasattr(cv2, "COLORMAP_TURBO") else cv2.COLORMAP_JET
    bgr = cv2.applyColorMap(z_u8, colormap).reshape(-1, 3)
    rgb = bgr[:, ::-1].astype(np.float64) / 255.0

    if highlight_point is not None:
        nearest_idx = int(np.argmin(np.sum((points - np.asarray(highlight_point)) ** 2, axis=1)))
        rgb[nearest_idx] = MAX_DEVIATION_COLOR

    out.colors = o3d.utility.Vector3dVector(rgb)
    return out


def remove_outliers_for_analysis(pcd: o3d.geometry.PointCloud,
                                  nb_neighbors: int = 20, std_ratio: float = 2.0) -> o3d.geometry.PointCloud:
    """Statistical outlier removal used before plane-fitting/deviation
    analysis in both plane_deviation_colored_cloud() and
    repair_zone_colored_cloud() -- a scan can carry a handful of stray/glitch
    points (sensor noise spikes, edge artefacts) that are visually obvious
    as disconnected specks but otherwise unremarkable to RANSAC, and which
    distorted both the plane fit and the deviation min/max on a real scan
    (see make_deviation_planes()'s percentile fix for the symptom). Doesn't
    touch the point cloud used for mono/colour display -- only the one fed
    into plane fitting.
    """
    if len(pcd.points) < nb_neighbors:
        return pcd
    cleaned, _ = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)
    return cleaned


def plane_deviation_colored_cloud(pcd: o3d.geometry.PointCloud, plane_threshold_m: float = 0.01):
    """Recolours a point cloud by its signed deviation from a RANSAC-fitted
    plane (green = flat/on-plane, red = deviates) -- answers "how uneven is
    this wall", not just "what's close/far from the camera" (which is what a
    raw-Z colour map shows and depends on viewing angle, not actual
    flatness). Returns (coloured_pcd, plane_model, dist_mm) so the caller can
    also build the min/max deviation reference planes and print stats.
    """
    pcd = remove_outliers_for_analysis(pcd)
    out = o3d.geometry.PointCloud(pcd)
    if len(pcd.points) < 100:
        return out, None, None

    plane_model, inliers, outliers = fit_plane(pcd, distance_threshold=plane_threshold_m)
    points = np.asarray(pcd.points)
    dist_mm = signed_distances(points, plane_model) * 1000.0

    abs_dist = np.abs(dist_mm)
    cap = max(np.percentile(abs_dist, 98), 1e-6)
    heat = np.clip(abs_dist / cap, 0, 1)
    colors_arr = np.zeros((len(points), 3))
    colors_arr[:, 0] = heat
    colors_arr[:, 1] = 1.0 - heat
    colors_arr[:, 2] = 0.1
    out.colors = o3d.utility.Vector3dVector(colors_arr)
    return out, plane_model, dist_mm


def make_deviation_planes(pcd: o3d.geometry.PointCloud, plane_model, dist_mm: np.ndarray,
                           percentile: float = 1.0):
    """Builds two rectangular wireframes (outline + diagonals, not a filled
    mesh) parallel to the fitted plane, offset along its normal to the
    (percentile, 100-percentile) signed deviation -- visualises the
    "corridor" the wall's surface sits within (e.g. how much filler/plaster
    thickness would be needed to bring it flat). Wireframes rather than
    filled/translucent meshes because Open3D's legacy Visualizer draws
    meshes fully opaque (no real alpha blending) -- a filled rectangle would
    hide the point cloud and the other plane entirely.

    Uses a percentile rather than the bare dist_mm.min()/max() -- on a real
    scan a handful of noisy/edge pixels produced wildly larger deviations
    than the rest of the surface, blowing the min/max planes out to several
    cm away from the cloud instead of hugging it closely (same root cause as
    repair_zone_colored_cloud()'s protrusion_percentile fix).
    """
    a, b, c, d = plane_model
    normal = np.array([a, b, c])
    normal = normal / np.linalg.norm(normal)

    points = np.asarray(pcd.points)
    center = points.mean(axis=0)
    # Project points onto the plane to find in-plane extents for sizing the
    # rectangle -- build two arbitrary orthogonal in-plane basis vectors.
    arbitrary = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(normal, arbitrary)
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)

    centered = points - center
    u_coords = centered @ u
    v_coords = centered @ v
    half_u = max(abs(u_coords.min()), abs(u_coords.max()))
    half_v = max(abs(v_coords.min()), abs(v_coords.max()))

    min_offset_m = np.percentile(dist_mm, percentile) / 1000.0
    max_offset_m = np.percentile(dist_mm, 100.0 - percentile) / 1000.0

    def make_plane_wireframe(offset_m, color):
        base = center + normal * offset_m
        corners = np.array([
            base + u * half_u + v * half_v,
            base - u * half_u + v * half_v,
            base - u * half_u - v * half_v,
            base + u * half_u - v * half_v,
        ])
        # Outline (4 edges) + both diagonals, so the rectangle's extent and
        # orientation are clear even viewed edge-on.
        lines = [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2], [1, 3]]
        lineset = o3d.geometry.LineSet()
        lineset.points = o3d.utility.Vector3dVector(corners)
        lineset.lines = o3d.utility.Vector2iVector(np.array(lines))
        lineset.colors = o3d.utility.Vector3dVector([color] * len(lines))
        return lineset

    min_plane = make_plane_wireframe(min_offset_m, [0.2, 0.4, 1.0])   # blue: closest to camera
    max_plane = make_plane_wireframe(max_offset_m, [1.0, 0.3, 0.2])   # red: farthest from camera
    return min_plane, max_plane


WALL_COLOR = np.array([0.72, 0.68, 0.60])       # неокрашенная стена: тёплый серо-бежевый
REPAIR_COLOR = np.array([1.0, 0.65, 0.0])       # зона шпаклёвки: насыщенный оранжевый
MAX_DEVIATION_COLOR = np.array([1.0, 0.0, 0.9]) # самая глубокая точка: ярко-розовый/магента


def repair_zone_colored_cloud(pcd: o3d.geometry.PointCloud, repair_threshold_mm: float = 1.0,
                               plane_threshold_m: float = 0.01, protrusion_percentile: float = 1.0):
    """Finishing-surface view: fits a plane parallel to the wall's overall
    RANSAC plane but passing near the most protruding points (closest to the
    camera) -- that's the "finished, flush" reference surface a plasterer
    would level everything else up to, not the least-squares average plane.
    The goal is a flush, flat surface, so repair_threshold_mm is a tolerance
    (how much deviation is acceptable, e.g. the scan's own measurement
    noise), not a "repair only if it's really bad" cutoff -- everything
    beyond it gets levelled. Anything more than repair_threshold_mm behind
    that reference is coloured as a zone that needs filling; the rest (the
    wall as it already is) gets a flat neutral colour. The single deepest
    point is additionally highlighted so the worst spot is obvious at a
    glance.

    Uses protrusion_percentile (default: 1st percentile of signed distance,
    not the bare minimum) to anchor the reference plane -- a single noisy or
    edge pixel becoming "the most protruding point" would otherwise shift
    the whole reference and inflate every other point's apparent depth (this
    is exactly what happened on a first real scan: one outlier pixel at the
    plane's edge became the anchor, making 98% of the wall register as
    "needing repair" with a 70mm+ max depth that wasn't real).

    Returns (coloured_pcd, repair_stats) where repair_stats carries the
    numbers needed for the companion text window.
    """
    pcd = remove_outliers_for_analysis(pcd)
    out = o3d.geometry.PointCloud(pcd)
    if len(pcd.points) < 100:
        return out, None

    plane_model, _, _ = fit_plane(pcd, distance_threshold=plane_threshold_m)
    a, b, c, d = plane_model
    points = np.asarray(pcd.points)
    dist_mm = signed_distances(points, plane_model) * 1000.0

    # dist_mm is signed distance along the plane's normal; the most
    # protruding points (closest to camera) have the smallest/most negative
    # signed distance. Anchor on a low percentile rather than the bare
    # minimum so one outlier pixel can't single-handedly set the reference,
    # then shift the reference plane by that amount so it passes just behind
    # the protrusion cluster, with everything else (mostly) behind it.
    finish_offset_mm = np.percentile(dist_mm, protrusion_percentile)
    depth_from_finish_mm = dist_mm - finish_offset_mm  # ~>=0, 0 near the protruding cluster

    max_idx = int(np.argmax(depth_from_finish_mm))
    needs_repair = depth_from_finish_mm > repair_threshold_mm

    colors_arr = np.tile(WALL_COLOR, (len(points), 1))
    colors_arr[needs_repair] = REPAIR_COLOR
    colors_arr[max_idx] = MAX_DEVIATION_COLOR
    out.colors = o3d.utility.Vector3dVector(colors_arr)

    repair_stats = dict(
        n_points=len(points),
        n_repair=int(needs_repair.sum()),
        pct_repair=100.0 * needs_repair.sum() / len(points),
        max_depth_mm=float(depth_from_finish_mm[max_idx]),
        mean_depth_mm=float(depth_from_finish_mm.mean()),
        repair_threshold_mm=repair_threshold_mm,
        max_point=points[max_idx],
        plane_model=plane_model,
        repair_points=points[needs_repair],
    )
    return out, repair_stats


TRAJECTORY_COLOR = [0.0, 0.0, 0.0]  # black: trowel path, drawn over the repair-zone colouring


def make_trowel_trajectory(repair_stats: dict, trowel_width_mm: float = 50.0) -> o3d.geometry.LineSet:
    """Rough first-pass coverage path for a trowel of given width over the
    repair zone: vertical (top-to-bottom) passes spaced trowel_width_mm
    apart (no overlap), stitched bottom-to-top-to-bottom into one
    continuous zigzag (serpentine/boustrophedon, same idea as a 3D printer's
    raster infill) so a robot arm doesn't have to lift and reposition
    between passes. This is a rough sizing/planning aid, not a validated
    motion plan -- no obstacle avoidance, no accounting for the actual
    repair-zone shape within its bounding box (a pass may dip in and out of
    actual repair pixels), no robot kinematics.

    Works in the fitted plane's own 2D basis (same u/v construction as
    make_deviation_planes()) so "vertical" means top-to-bottom along the
    wall's own up axis, not the camera's Y axis.
    """
    plane_model = repair_stats["plane_model"]
    repair_points = repair_stats["repair_points"]
    if len(repair_points) < 2:
        return o3d.geometry.LineSet()

    a, b, c, d = plane_model
    normal = np.array([a, b, c])
    normal = normal / np.linalg.norm(normal)

    center = repair_points.mean(axis=0)
    arbitrary = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(normal, arbitrary)  # "horizontal" in-plane axis
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)  # "vertical" in-plane axis (top-to-bottom passes run along this)

    centered = repair_points - center
    u_coords = centered @ u
    v_coords = centered @ v

    u_min, u_max = u_coords.min(), u_coords.max()
    v_min, v_max = v_coords.min(), v_coords.max()

    trowel_width_m = trowel_width_mm / 1000.0
    n_passes = max(1, int(np.ceil((u_max - u_min) / trowel_width_m)) + 1)

    path_points = []
    for i in range(n_passes):
        u_pos = u_min + i * trowel_width_m
        if u_pos > u_max:
            u_pos = u_max
        # Alternate direction each pass (serpentine): even passes top-to-
        # bottom (v_max -> v_min), odd passes bottom-to-top.
        v_start, v_end = (v_max, v_min) if i % 2 == 0 else (v_min, v_max)
        path_points.append(center + u * u_pos + v * v_start)
        path_points.append(center + u * u_pos + v * v_end)

    path_points = np.array(path_points)
    lines = [[i, i + 1] for i in range(len(path_points) - 1)]

    lineset = o3d.geometry.LineSet()
    lineset.points = o3d.utility.Vector3dVector(path_points)
    lineset.lines = o3d.utility.Vector2iVector(np.array(lines))
    lineset.colors = o3d.utility.Vector3dVector([TRAJECTORY_COLOR] * len(lines))
    return lineset


def show_stats_window(stats: dict):
    """Shows a plain OpenCV window with the repair-zone numeric summary.
    Window TITLE must stay ASCII -- cv2.imshow()/cv2.destroyWindow() titles
    go through Win32 APIs that garble non-ASCII text on Windows (confirmed:
    Cyrillic titles rendered as mojibake in the actual title bar). The
    in-image text drawn with cv2.putText has no such restriction, so the
    Cyrillic content itself is unaffected -- only the window chrome title.
    """
    text_img = np.full((360, 560, 3), 255, dtype=np.uint8)
    lines = [
        ("Анализ поверхности стены", (20, 20, 20), 0.7, True),
        ("", None, None, False),
        (f"Допуск точности: {stats['repair_threshold_mm']:.1f} мм", (40, 40, 40), 0.55, False),
        (f"Точек под шпаклёвку: {stats['pct_repair']:.1f}%  "
         f"({stats['n_repair']}/{stats['n_points']})", (40, 40, 40), 0.55, False),
        (f"Макс. глубина впадины: {stats['max_depth_mm']:.2f} мм", (0, 0, 200), 0.6, True),
        (f"Средняя глубина: {stats['mean_depth_mm']:.2f} мм", (40, 40, 40), 0.55, False),
        ("", None, None, False),
        ("Цвета в 3D-окне:", (20, 20, 20), 0.55, True),
        ("  стена (в норме)", tuple(int(c * 255) for c in WALL_COLOR[::-1]), 0.55, False),
        ("  зона под шпаклёвку", tuple(int(c * 255) for c in REPAIR_COLOR[::-1]), 0.55, False),
        ("  самая глубокая точка", tuple(int(c * 255) for c in MAX_DEVIATION_COLOR[::-1]), 0.55, False),
    ]
    y = 35
    for text, color, scale, bold in lines:
        if text:
            cv2.putText(text_img, text, (20, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color,
                        2 if bold else 1, cv2.LINE_AA)
        y += 32
    cv2.imshow("Wall Stats", text_img)
    cv2.waitKey(1)  # pump the event loop once so the window actually paints before draw_geometries blocks


def run_capture(cam: FerretCamera, n_frames: int = CAPTURE_FRAMES, depth_trunc_m: float = 4.0):
    """Runs the max-quality pipeline (shorter warmup here -- the projector
    already warmed up once at startup, this just re-settles after whatever
    camera motion happened since) and returns both the full-frame coloured
    point cloud and the raw averaged depth/color/ir/intrinsics, so callers
    that need a cropped (ROI) re-analysis later (see _show_deviation_and_repair())
    don't have to trigger a fresh capture.
    """
    print(f"\n--- Capturing ({n_frames} frames) ---")
    depth_avg, color_bgr, ir_avg = average_depth_frames(cam, n_frames, warmup_seconds=1.0)
    pcd = process_capture(depth_avg, color_bgr, ir_avg, cam.intrinsics, depth_trunc_m=depth_trunc_m)
    print(f"Capture done: {len(pcd.points)} points.")
    raw = dict(depth_avg=depth_avg, color_bgr=color_bgr, ir_avg=ir_avg,
               intrinsics=cam.intrinsics, depth_trunc_m=depth_trunc_m)
    return pcd, raw


def _make_visualizer(geometries, title, center, width=960, height=800):
    """Creates and shows one interactive Open3D window pinned to the
    camera's own forward-looking orientation (see show_cloud()'s comment on
    front/up for why this is needed), without blocking -- caller drives the
    event loop itself so multiple windows can run side by side.
    """
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name=title, width=width, height=height)
    for geom in geometries:
        vis.add_geometry(geom)
    ctr = vis.get_view_control()
    ctr.set_front([0, 0, -1])
    ctr.set_up([0, -1, 0])
    ctr.set_lookat(center)
    ctr.set_zoom(0.7)
    return vis


def show_clouds_interactive(windows: list):
    """Opens N Open3D windows side by side, all interactive (mouse rotation/
    zoom) at the same time -- draw_geometries() blocks until its one window
    closes, so multiple interactive windows need the lower-level Visualizer
    API driven by hand: create all of them, then pump every window's event
    loop in lockstep until any one of them is closed.

    windows is a list of (geometries, title) tuples.
    """
    viewers = [_make_visualizer(geoms, title, geoms[0].get_center()) for geoms, title in windows]

    while True:
        if not all(vis.poll_events() for vis in viewers):
            break
        for vis in viewers:
            vis.update_renderer()

    for vis in viewers:
        vis.destroy_window()


def show_cloud(pcd: o3d.geometry.PointCloud, mode: str, raw: dict = None):
    view = o3d.geometry.PointCloud(pcd)
    if mode == "mono":
        view.paint_uniform_color([0.6, 0.6, 0.6])
        title = "Capture - monochrome points"
    elif mode == "color":
        if not view.has_colors():
            view.paint_uniform_color([0.6, 0.6, 0.6])
        title = "Capture - colour points"
    elif mode == "height":
        _show_deviation_and_repair(raw)
        return
    else:
        raise ValueError(mode)
    # Point clouds here are in the camera's own coordinate frame (OpenCV
    # convention: X right, Y down, Z forward into the scene -- see
    # depth_to_points() in single_shot_max_quality.py). Open3D's default
    # draw_geometries() camera doesn't know that convention and opens
    # looking from some other direction, forcing a manual ~180 degree drag
    # to see the scene "as the camera saw it". Pin front/up explicitly:
    # front=-Z looks back along the camera's forward axis (towards the
    # scene, from where the points were captured), up=-Y flips for Open3D's
    # up-is-positive-Y display convention.
    o3d.visualization.draw_geometries(
        [view], window_name=title, width=1280, height=800,
        front=[0, 0, -1], up=[0, -1, 0], lookat=view.get_center(), zoom=0.7,
    )


def _show_deviation_and_repair(raw: dict, roi: float = ANALYSIS_ROI):
    """mode == 'height': three interactive windows side by side -- deviation/
    repair-zone colouring (with min/max reference wireframes) first, the
    plain colour scan second (so you can compare flagged zones against what
    the wall actually looks like), and a raw-Z height map third -- plus a
    companion stats text window. The deepest point (from repair-zone
    analysis) is marked consistently in both the repair and height-map
    windows. See show_clouds_interactive()'s docstring for why multiple
    *interactive* windows need the low-level API.

    Rebuilds the point cloud from raw (depth_avg/color_bgr/ir_avg -- see
    run_capture()) with apply_roi() cropping the depth to the centre before
    back-projection, rather than reusing the full-frame cloud from the
    initial capture -- see apply_roi()'s docstring for why the frame edges
    are excluded from this specific analysis.
    """
    if raw is None:
        print("No capture data available.")
        return
    cropped_depth = apply_roi(raw["depth_avg"], roi)
    pcd = process_capture(cropped_depth, raw["color_bgr"], raw["ir_avg"], raw["intrinsics"],
                           depth_trunc_m=raw["depth_trunc_m"])
    view = o3d.geometry.PointCloud(pcd)

    deviation_view, plane_model, dist_mm = plane_deviation_colored_cloud(view)
    if plane_model is None:
        print("Too few points to fit a plane.")
        return

    std_mm = dist_mm.std()
    print(f"\n--- Неровность стены (отклонение от плоскости) ---")
    print(f"  мин:  {dist_mm.min():+.2f} мм")
    print(f"  макс: {dist_mm.max():+.2f} мм")
    print(f"  размах (макс-мин): {dist_mm.max() - dist_mm.min():.2f} мм")
    print(f"  std: {std_mm:.2f} мм")

    # repair_zone_colored_cloud()'s docstring explains the percentile-
    # anchored finishing plane; show_stats_window()'s docstring explains
    # why the cv2 window title must stay ASCII.
    repair_view, repair_stats = repair_zone_colored_cloud(pcd)
    max_point = None
    if repair_stats is not None:
        print(f"\n--- Зоны шпаклёвки (относительно финишной плоскости) ---")
        print(f"  допуск точности: {repair_stats['repair_threshold_mm']:.1f} мм")
        print(f"  точек под шпаклёвку: {repair_stats['n_repair']} / {repair_stats['n_points']} "
              f"({repair_stats['pct_repair']:.1f}%)")
        print(f"  макс. глубина впадины: {repair_stats['max_depth_mm']:.2f} мм")
        print(f"  средняя глубина (по всем точкам): {repair_stats['mean_depth_mm']:.2f} мм")
        show_stats_window(repair_stats)
        deviation_view = repair_view  # repair-zone colouring is what's shown in the first window
        max_point = repair_stats["max_point"]

    min_plane, max_plane = make_deviation_planes(view, plane_model, dist_mm)

    color_view = o3d.geometry.PointCloud(view)
    if not color_view.has_colors():
        color_view.paint_uniform_color([0.6, 0.6, 0.6])

    height_view = height_colored_cloud(remove_outliers_for_analysis(view), highlight_point=max_point)
    height_window_geoms = [height_view]
    if repair_stats is not None and len(repair_stats["repair_points"]) >= 2:
        trajectory = make_trowel_trajectory(repair_stats)
        print(f"\n--- Траектория шпателя (прикидка, ширина {50:.0f} мм) ---")
        print(f"  проходов: {len(trajectory.points) // 2}")
        height_window_geoms.append(trajectory)

    show_clouds_interactive([
        ([deviation_view, min_plane, max_plane], "Wall Deviation / Repair Zones"),
        ([color_view], "Original Scan"),
        (height_window_geoms, "Height Map"),
    ])
    cv2.destroyWindow("Wall Stats")


def main():
    with FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Connected: {cam.device_name()}")
        print(f"Intrinsics: {cam.intrinsics}")
        print(f"Warming up projector ({WARMUP_SECONDS:.0f}s)...")
        deadline = time.time() + WARMUP_SECONDS
        while time.time() < deadline:
            cam.read(timeout_ms=500)

        print("Ready. SPACE/c=capture, u=ultra capture, 1/2/3=view last capture (mono/color/deviation+repair), q=quit.")

        last_pcd = None
        last_raw = None
        status = "No capture yet. Press SPACE to capture."
        safety = SafetyMonitor()  # debounced console warnings -- see standoff_safety.py

        while True:
            frame = cam.read(timeout_ms=200)
            if frame is None:
                continue

            color_panel = make_panel(frame.color_bgr, "Color")
            depth_panel = make_panel(colorize_depth(frame.depth_mm), "Depth (colour-mapped)")
            ir_bgr = cv2.cvtColor(frame.ir_gray, cv2.COLOR_GRAY2BGR)
            ir_panel = make_panel(ir_bgr, "IR")

            dist_mm = center_distance_mm(frame.depth_mm)
            dist_text = f"{dist_mm / 10.0:.1f} cm" if dist_mm is not None else "-- cm"
            # Mark the measured patch on the depth panel so it's visually
            # obvious where center_distance_mm() is sampling.
            box_h, box_w = int(TILE_H * CENTER_DISTANCE_ROI), int(TILE_W * CENTER_DISTANCE_ROI)
            box_y, box_x = (TILE_H - box_h) // 2, (TILE_W - box_w) // 2
            cv2.rectangle(depth_panel, (box_x, box_y), (box_x + box_w, box_y + box_h), (255, 255, 255), 1)

            # Full-frame protrusion check -- see standoff_safety.py's
            # check_protrusion() docstring for why this exists separately
            # from the centre-only dist_mm above: a socket/bracket/etc.
            # off-centre could hit the sensor before the wall it's locked
            # onto does. SafetyMonitor.update() logs to console on the
            # transition into/out of the warning state (debounced -- doesn't
            # spam every frame) -- the hook a future robot-motion loop would
            # use to actually stop movement (see standoff_safety.py's
            # SafetyMonitor docstring).
            result = safety.update(check_protrusion(frame.depth_mm, dist_mm))
            is_protruding, closest_mm, closest_yx = result.is_protruding, result.closest_mm, result.closest_yx
            if is_protruding:
                py, px = closest_yx
                scale_y, scale_x = TILE_H / frame.depth_mm.shape[0], TILE_W / frame.depth_mm.shape[1]
                marker = (int(px * scale_x), int(py * scale_y))
                cv2.circle(depth_panel, marker, 10, (0, 0, 255), 2)
                cv2.line(depth_panel, (marker[0] - 14, marker[1]), (marker[0] + 14, marker[1]), (0, 0, 255), 2)
                cv2.line(depth_panel, (marker[0], marker[1] - 14), (marker[0], marker[1] + 14), (0, 0, 255), 2)

            status_panel = np.zeros((TILE_H, TILE_W, 3), dtype=np.uint8)
            cv2.putText(status_panel, "Ferret Capture", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(status_panel, f"Distance: {dist_text}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            cv2.putText(status_panel, status, (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1)
            if is_protruding:
                cv2.putText(status_panel, f"! OBSTACLE {closest_mm/10.0:.1f} cm (< {(dist_mm - PROTRUSION_MARGIN_MM)/10.0:.1f} cm)",
                            (10, 108), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            cv2.putText(status_panel, f"[SPACE/c] capture ({CAPTURE_FRAMES}f)", (10, 150),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            cv2.putText(status_panel, f"[u] ultra capture ({ULTRA_FRAMES}f, hold still ~{ULTRA_FRAMES/30:.0f}s)",
                        (10, 175), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            cv2.putText(status_panel, "[1] mono  [2] color  [3] deviation+repair", (10, 200),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            cv2.putText(status_panel, "[q] quit", (10, 225), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

            top = np.hstack([color_panel, depth_panel])
            bottom = np.hstack([ir_panel, status_panel])
            canvas = np.vstack([top, bottom])
            if is_protruding:
                # Full-canvas red border -- hard to miss even if the operator
                # isn't looking directly at the status text.
                cv2.rectangle(canvas, (0, 0), (canvas.shape[1] - 1, canvas.shape[0] - 1), (0, 0, 255), 6)

            cv2.imshow("Ferret Capture UI", canvas)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q') or key == 27:
                break
            elif key == ord(' ') or key == ord('c'):
                status = "Capturing..."
                cv2.imshow("Ferret Capture UI", canvas)
                cv2.waitKey(1)
                last_pcd, last_raw = run_capture(cam, n_frames=CAPTURE_FRAMES)
                status = f"Captured {len(last_pcd.points)} points. Press 1/2/3 to view."
            elif key == ord('u'):
                status = f"Ultra capturing ({ULTRA_FRAMES} frames, hold still)..."
                cv2.imshow("Ferret Capture UI", canvas)
                cv2.waitKey(1)
                last_pcd, last_raw = run_capture(cam, n_frames=ULTRA_FRAMES)
                status = f"Ultra capture: {len(last_pcd.points)} points. Press 1/2/3 to view."
            elif key in (ord('1'), ord('2'), ord('3')) and last_pcd is not None:
                mode = {ord('1'): "mono", ord('2'): "color", ord('3'): "height"}[key]
                show_cloud(last_pcd, mode, last_raw)
            elif key in (ord('1'), ord('2'), ord('3')) and last_pcd is None:
                status = "No capture yet. Press SPACE first."

    cv2.destroyAllWindows()
    print("Done.")


if __name__ == "__main__":
    main()
