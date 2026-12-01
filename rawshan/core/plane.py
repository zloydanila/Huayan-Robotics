"""Fit a plane to a scanned point cloud (e.g. a concrete wall) and report how
far the surface deviates from it -- the measurement a robot would use to
decide how to align itself to the wall.

Usage:
    python plane_deviation.py scans/<scan_name>/cloud.ply
    python plane_deviation.py scans/<scan_name>/cloud.ply --no-viewer
"""
import argparse

import numpy as np
import open3d as o3d


def fit_plane(pcd, distance_threshold=0.005, ransac_n=3, num_iterations=1000):
    """Returns (plane_model, inlier_cloud, outlier_cloud).
    plane_model = (a, b, c, d) for ax+by+cz+d=0, with (a,b,c) a unit normal.
    """
    plane_model, inliers = pcd.segment_plane(
        distance_threshold=distance_threshold, ransac_n=ransac_n, num_iterations=num_iterations
    )
    inlier_cloud = pcd.select_by_index(inliers)
    outlier_cloud = pcd.select_by_index(inliers, invert=True)
    return plane_model, inlier_cloud, outlier_cloud


def signed_distances(points, plane_model):
    a, b, c, d = plane_model
    norm = np.sqrt(a * a + b * b + c * c)
    return (points @ np.array([a, b, c]) + d) / norm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cloud_path")
    ap.add_argument("--distance-threshold", type=float, default=0.005,
                     help="RANSAC inlier distance in metres (default 5mm)")
    ap.add_argument("--no-viewer", action="store_true")
    args = ap.parse_args()

    pcd = o3d.io.read_point_cloud(args.cloud_path)
    if len(pcd.points) == 0:
        print(f"No points loaded from {args.cloud_path}")
        return
    print(f"Loaded {len(pcd.points)} points from {args.cloud_path}")

    plane_model, inliers, outliers = fit_plane(pcd, distance_threshold=args.distance_threshold)
    a, b, c, d = plane_model
    print(f"\nPlane: {a:.5f}x + {b:.5f}y + {c:.5f}z + {d:.5f} = 0")
    print(f"Normal: ({a:.4f}, {b:.4f}, {c:.4f})")
    print(f"Inliers (on-plane, within {args.distance_threshold*1000:.1f} mm): "
          f"{len(inliers.points)} / {len(pcd.points)} ({100*len(inliers.points)/len(pcd.points):.1f}%)")

    points = np.asarray(pcd.points)
    dist_mm = signed_distances(points, plane_model) * 1000.0

    print("\nDeviation from fitted plane (all points, signed, mm):")
    print(f"  mean:   {dist_mm.mean():+.2f} mm")
    print(f"  std:    {dist_mm.std():.2f} mm")
    print(f"  min:    {dist_mm.min():+.2f} mm")
    print(f"  max:    {dist_mm.max():+.2f} mm")
    print(f"  p05/p95: {np.percentile(dist_mm, 5):+.2f} / {np.percentile(dist_mm, 95):+.2f} mm")

    if not args.no_viewer:
        abs_dist = np.abs(dist_mm)
        cap = max(np.percentile(abs_dist, 98), 1e-6)
        heat = np.clip(abs_dist / cap, 0, 1)
        colors = np.zeros((len(points), 3))
        colors[:, 0] = heat          # red channel grows with deviation
        colors[:, 1] = 1.0 - heat    # green fades out
        colors[:, 2] = 0.1
        pcd_colored = o3d.geometry.PointCloud()
        pcd_colored.points = pcd.points
        pcd_colored.colors = o3d.utility.Vector3dVector(colors)

        print(f"\nOpening viewer: green = on-plane, red = deviates by >= {cap:.1f} mm")
        o3d.visualization.draw_geometries(
            [pcd_colored], window_name="Plane deviation (green=flat, red=deviation)",
            width=1280, height=800,
        )


if __name__ == "__main__":
    main()
