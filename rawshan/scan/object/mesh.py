"""The scanned part as a triangle mesh: the scan's frames fused into a TSDF (Open3D), cut to THE part.

Every frame of the scan (shot_NN/depth_mm.npy) goes into a cube around the part, where the model placed it (robot pose x hand-eye,
ICP-refined: model.placements), cleaned like the cloud (cloud.py: range, density); the TSDF averages the
frames, so what one frame made up weighs little. The surface (marching cubes) is then cut to the part --
vertices in THE part's voxels (model.py, two voxels of slack) and above the table band -- small loose pieces
kept only with local support from the scan, and thinned to MAX_TRIANGLES for the browser.

Same idea as ROS-Industrial's industrial_reconstruction (Open3D TSDF from an RGB-D camera on a robot with
known poses), without ROS. Next for painting: tool paths over this mesh (e.g. ROS-Industrial noether).

Files (folder of the scan):
    mesh.ply    the mesh, robot base, METRES (like model.ply)
    mesh.bin    the same for the panel's 3D view (static/obj3d.js): "RSM1", uint32 vertices, uint32
                triangles, float32 xyz (mm, robot base) per vertex, uint32 x3 per triangle; little-endian
"""
import glob
import json
import os
import struct

import numpy as np

from rawshan.scan.object import table as TBL
from rawshan.scan.object.cloud import FILL_MIN, FILL_WINDOW

VOXEL_MM = 2.0
TRUNC_MM = 8.0
MAX_RES = 320               # cells per side of the TSDF cube (320^3 x 8 bytes ~ 260 MB): a part over 64 cm gets
                            # coarser cells; a whole car needs a sparse volume (vdbfusion / nvblox)
MARGIN_MM = 40.0
MAX_TRIANGLES = 150000
MIN_PIECE = 0.02            # smaller islands need support from the measured part
SLACK_VOXELS = 2            # the cut: THE part's voxels grown by this many


def _clean_depth(depth_mm, min_range, max_range):
    import cv2
    d = np.asarray(depth_mm, dtype=np.float32)
    valid = ((d >= min_range) & (d <= max_range)).astype(np.float32)
    fill = cv2.boxFilter(valid, -1, (FILL_WINDOW, FILL_WINDOW))
    return np.where((valid > 0) & (fill >= FILL_MIN), d, 0.0)


def build(folder: str, model):
    """-> Open3D TriangleMesh (metres, robot base) of THE part, or None (nothing to mesh)."""
    import open3d as o3d
    from rawshan.scan.object.model import TABLE_BAND_MM
    from rawshan.scan.object.voxels import dilate26
    if model.grid is None or model.main_mask is None or not model.main_mask.any():
        return None
    # a cube around THE part (ScalableTSDFVolume integrates nothing in this Open3D build -- see
    # experiments/ferret/live_scanner/scan_engine.py; the dense UniformTSDFVolume works)
    c = model.grid.center(np.argwhere(model.main_mask))
    lo, hi = c.min(axis=0) - MARGIN_MM, c.max(axis=0) + MARGIN_MM
    length = float((hi - lo).max())
    res = int(min(MAX_RES, np.ceil(length / VOXEL_MM)))
    vol = o3d.pipelines.integration.UniformTSDFVolume(
        length=length / 1000.0, resolution=res, sdf_trunc=max(TRUNC_MM, 4.0 * length / res) / 1000.0,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.NoColor, origin=(lo / 1000.0).reshape(3, 1))
    shots = sorted(glob.glob(os.path.join(folder, "shot_*")))
    placements = list(getattr(model, "placements", []))
    for sd in shots:
        # A missing raw folder must not shift all subsequent poses by one frame.
        suffix = os.path.basename(sd)[5:]
        if not suffix.isdigit() or int(suffix) < 1:
            continue
        k = int(suffix) - 1
        if placements and k >= len(placements):
            continue  # interrupted before the frame was integrated
        try:
            with open(os.path.join(sd, "meta.json"), encoding="utf-8") as f:
                meta = json.load(f)
            depth = np.load(os.path.join(sd, "depth_mm.npy"))
        except (OSError, ValueError):
            continue
        T = np.array(placements[k] if k < len(placements) else meta["T_base_depth"], dtype=float)
        T[:3, 3] /= 1000.0
        intr = meta["intrinsics"]
        d = _clean_depth(depth, model.min_range, model.max_range)
        h, w = d.shape
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.zeros((h, w, 3), np.uint8)), o3d.geometry.Image(np.ascontiguousarray(d, dtype=np.float32)),
            depth_scale=1000.0, depth_trunc=model.max_range / 1000.0 + 0.01, convert_rgb_to_intensity=False)
        cam = o3d.camera.PinholeCameraIntrinsic(w, h, intr["fx"], intr["fy"], intr["cx"], intr["cy"])
        vol.integrate(rgbd, cam, np.linalg.inv(T))
    mesh = vol.extract_triangle_mesh()
    if len(mesh.triangles) == 0:
        return None
    # cut to THE part
    v = np.asarray(mesh.vertices) * 1000.0
    m = model.main_mask
    for _ in range(SLACK_VOXELS):
        m = dilate26(m)
    ijk, inside = model.grid.index(v)
    keep = np.zeros(len(v), bool)
    q = ijk[inside]
    keep[np.flatnonzero(inside)] = m[q[:, 0], q[:, 1], q[:, 2]]
    keep &= TBL.height(model.table, v) > TABLE_BAND_MM
    mesh.remove_vertices_by_mask(~keep)
    mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) == 0:
        return None
    labels, sizes, _ = mesh.cluster_connected_triangles()
    labels, sizes = np.asarray(labels), np.asarray(sizes)
    # At grazing incidence a real wall can consist of many disconnected TSDF islands.
    # Require the island to lie in THE part itself (no slack), within one grid cell
    # of a repeated observation. Ignore tiny specks even there.
    from rawshan.scan.object.model import CONFIRM_FRAMES
    small = sizes < MIN_PIECE * sizes.max()
    if small.any():
        near = model.main_mask & dilate26(model.main_mask & (model.grid.hit >= CONFIRM_FRAMES))
        faces = np.asarray(mesh.triangles)[small[labels]]
        centres = np.asarray(mesh.vertices)[faces].mean(axis=1) * 1000.0
        ijk, inside = model.grid.index(centres)
        supported = near[tuple(ijk[inside].T)]
        votes = np.bincount(labels[small[labels]][inside][supported], minlength=len(sizes))
        discard = small & ((sizes < 4) | (votes * 2 < sizes))
        mesh.remove_triangles_by_mask(discard[labels])
    mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) > MAX_TRIANGLES:
        mesh = mesh.simplify_quadric_decimation(MAX_TRIANGLES)
    mesh.compute_vertex_normals()
    return mesh


def save(folder: str, mesh) -> dict:
    """mesh.ply + mesh.bin; -> what goes into result.json."""
    import open3d as o3d
    name = os.path.basename(folder)
    o3d.io.write_triangle_mesh(os.path.join(folder, "mesh.ply"), mesh)
    v = (np.asarray(mesh.vertices) * 1000.0).astype("<f4")
    t = np.asarray(mesh.triangles).astype("<u4")
    with open(os.path.join(folder, "mesh.bin"), "wb") as f:
        f.write(b"RSM1" + struct.pack("<II", len(v), len(t)))
        f.write(v.tobytes())
        f.write(t.tobytes())
    return dict(mesh=f"/rawshan/objects/{name}/mesh.bin", mesh_ply=f"/rawshan/objects/{name}/mesh.ply",
                triangles=int(len(t)))


def agreement(mesh, cloud) -> dict:
    """One-way fidelity to observed data. Both inputs in metres. Cannot detect unseen surfaces."""
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    points = o3d.core.Tensor(np.asarray(cloud.points, dtype=np.float32))
    mm = scene.compute_distance(points).numpy() * 1000.0
    return dict(cloud_within_5mm_pct=round(float((mm < 5).mean() * 100), 2),
                cloud_mesh_p95_mm=round(float(np.percentile(mm, 95)), 2))


def build_and_save(folder: str, model, cloud=None) -> dict:
    mesh = build(folder, model)
    if mesh is None:
        return {}
    result = save(folder, mesh)
    if cloud is not None and len(cloud.points):
        result.update(agreement(mesh, cloud))
    return result
