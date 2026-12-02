"""Depth frame -> points for the object scan: fast, not the wall scan's max-quality pipeline.

The wall scan (scan/capture.py _process_job) denoises every frame to fractions of a mm guided by the IR
image: ~2.5 s a frame on the robot's laptop -- most of the time of an object scan step (2026-12-02: 60 views,
15 min). The object scan works on a 10 mm grid and merges many overlapping frames; it needs the depth as it
is, minus what is not believed:
  * outside [min_range, max_range] (the Ferret's 31-34 cm: islands 1-3 cm off);
  * pixels in a sparse, patchy neighbourhood (fill < FILL_MIN in a FILL_WINDOW px square): phantoms of a
    surface beyond the range come as holey blobs, real surfaces are solid. About half of the phantoms go
    here; the rest are dropped by the model (a part voxel needs two frames: model.py).
Module level and plain arrays in / out: runs in the station's worker processes.
"""
import numpy as np

FILL_WINDOW = 15
FILL_MIN = 0.6
STEP = 2                 # every 2nd pixel each way: ~0.5 mm apart at 26 cm, plenty for 1.5 mm fused points


def object_cloud_job(depth_mm, color_bgr, ir_gray, intr: dict, min_range_mm: float = 170.0,
                     max_range_mm: float = 310.0):
    """-> (points (N, 3) float32 in METRES, camera frame; None: no colours)."""
    import cv2
    from rawshan.scan.object.geometry import depth_to_points
    d = np.asarray(depth_mm, dtype=np.float32)
    valid = ((d >= min_range_mm) & (d <= max_range_mm)).astype(np.float32)
    fill = cv2.boxFilter(valid, -1, (FILL_WINDOW, FILL_WINDOW))
    d = np.where((valid > 0) & (fill >= FILL_MIN), d, 0.0)
    return (depth_to_points(d, intr, step=STEP) / 1000.0).astype(np.float32), None
