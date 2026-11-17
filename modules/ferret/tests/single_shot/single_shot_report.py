"""Single-shot capture -> PDF report: RGB photo on the left, a tilted 3D
render of the point cloud colour-mapped by deviation from the best-fit
RANSAC plane on the right -- a quick before/after sanity check of one scan
(not the multi-distance precision study, see tests/precision/generate_report.py
for that).

Usage (from modules/ferret/tests/single_shot, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe single_shot_report.py
    ../../../../.venv/Scripts/python.exe single_shot_report.py --roi 0.5 --out my_report.pdf
"""
import argparse
import os
import sys
import time

import numpy as np
import cv2
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # modules/ferret/ for ferret_camera.py

from pyorbbecsdk import OBDepthPrecisionLevel
from ferret_camera import FerretCamera
from single_shot_max_quality import average_depth_frames, process_capture
from plane_deviation import fit_plane, signed_distances

from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.enums import TA_CENTER
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle
from reportlab.lib import colors
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

HERE = os.path.dirname(os.path.abspath(__file__))

# Same Cyrillic TTF registration approach as tests/precision/generate_report.py
_FONT_DIR = r"C:\Windows\Fonts"
FONT_REGULAR = "Helvetica"
FONT_BOLD = "Helvetica-Bold"
try:
    pdfmetrics.registerFont(TTFont("ArialCyr", os.path.join(_FONT_DIR, "arial.ttf")))
    pdfmetrics.registerFont(TTFont("ArialCyr-Bold", os.path.join(_FONT_DIR, "arialbd.ttf")))
    pdfmetrics.registerFontFamily("ArialCyr", normal="ArialCyr", bold="ArialCyr-Bold")
    FONT_REGULAR = "ArialCyr"
    FONT_BOLD = "ArialCyr-Bold"
except Exception as e:
    print(f"Warning: couldn't register Cyrillic TTF fonts ({e}), falling back to Helvetica.")


def apply_roi(depth: np.ndarray, roi: float) -> np.ndarray:
    if roi >= 1.0:
        return depth
    h, w = depth.shape
    keep_h, keep_w = int(h * roi), int(w * roi)
    y0, x0 = (h - keep_h) // 2, (w - keep_w) // 2
    out = np.zeros_like(depth)
    out[y0:y0 + keep_h, x0:x0 + keep_w] = depth[y0:y0 + keep_h, x0:x0 + keep_w]
    return out


def deviation_colored_cloud(pcd: o3d.geometry.PointCloud, plane_model, cap_mm: float = None):
    """Recolours a point cloud by signed deviation from a plane: green = flat,
    red = deviates. Returns (coloured_pcd, dist_mm, cap_mm_used).
    """
    points = np.asarray(pcd.points)
    dist_mm = signed_distances(points, plane_model) * 1000.0
    abs_dist = np.abs(dist_mm)
    cap = cap_mm if cap_mm is not None else max(np.percentile(abs_dist, 98), 1e-6)
    heat = np.clip(abs_dist / cap, 0, 1)
    colors_arr = np.zeros((len(points), 3))
    colors_arr[:, 0] = heat
    colors_arr[:, 1] = 1.0 - heat
    colors_arr[:, 2] = 0.1
    out = o3d.geometry.PointCloud()
    out.points = pcd.points
    out.colors = o3d.utility.Vector3dVector(colors_arr)
    return out, dist_mm, cap


def render_tilted_view(pcd: o3d.geometry.PointCloud, out_path: str,
                        width: int = 900, height: int = 900,
                        rotate_x: float = 100.0, rotate_y: float = 50.0):
    """Renders a static image of the point cloud from a tilted viewpoint
    (not the default straight-on camera view) so surface deviation/tilt is
    visually apparent, using an offscreen (visible=False) Visualizer window.

    rotate_x/rotate_y are Open3D ViewControl.rotate()'s own pixel-delta
    units (not degrees) -- (100, 50) was picked empirically by rendering a
    synthetic flat+bump test cloud at several values and choosing the one
    that keeps the surface readable (full-on views at (0,0) hide tilt
    entirely; large values like (200,100) or symmetric (80,80) rotate the
    cloud out of frame -- see git history for the comparison renders).
    """
    vis = o3d.visualization.Visualizer()
    vis.create_window(visible=False, width=width, height=height)
    vis.add_geometry(pcd)

    opt = vis.get_render_option()
    opt.background_color = np.asarray([1.0, 1.0, 1.0])
    opt.point_size = 2.0

    ctr = vis.get_view_control()
    ctr.rotate(rotate_x, rotate_y)
    ctr.set_zoom(0.7)

    vis.poll_events()
    vis.update_renderer()
    vis.capture_screen_image(out_path, do_render=True)
    vis.destroy_window()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=30, help="Depth frames averaged")
    parser.add_argument("--warmup-seconds", type=float, default=8.0)
    parser.add_argument("--roi", type=float, default=1.0,
                         help="Center-crop fraction applied before plane fitting (excludes edges/objects)")
    parser.add_argument("--plane-threshold", type=float, default=0.005,
                         help="RANSAC inlier distance in metres (default 5mm)")
    parser.add_argument("--voxel", type=float, default=0.0)
    parser.add_argument("--out", type=str, default="Ferret_Single_Shot_Report.pdf")
    args = parser.parse_args()

    with FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Connected: {cam.device_name()}")
        print(f"Intrinsics: {cam.intrinsics}")

        depth_avg, color_bgr, ir_avg = average_depth_frames(cam, args.frames, args.warmup_seconds)
        intr = cam.intrinsics

    depth_avg = apply_roi(depth_avg, args.roi)

    pcd = process_capture(depth_avg, color_bgr, ir_avg, intr, voxel=args.voxel)
    print(f"Point cloud: {len(pcd.points)} points after processing.")

    plane_model, inliers, outliers = fit_plane(pcd, distance_threshold=args.plane_threshold)
    colored_pcd, dist_mm, cap_mm = deviation_colored_cloud(pcd, plane_model)

    a, b, c, d = plane_model
    n_inliers = len(inliers.points)
    n_total = len(pcd.points)
    stats = dict(
        n_points=n_total, n_inliers=n_inliers, pct_inliers=100 * n_inliers / n_total,
        normal=(a, b, c), mean=dist_mm.mean(), std=dist_mm.std(),
        min=dist_mm.min(), max=dist_mm.max(),
        p05=np.percentile(dist_mm, 5), p95=np.percentile(dist_mm, 95),
        cap_mm=cap_mm,
    )
    print(f"Plane fit: {n_inliers}/{n_total} inliers ({stats['pct_inliers']:.1f}%), "
          f"deviation std={stats['std']:.3f}mm")

    rgb_path = os.path.join(HERE, "_report_rgb.png")
    cv2.imwrite(rgb_path, color_bgr)

    render_path = os.path.join(HERE, "_report_3d.png")
    print("Rendering tilted 3D view (offscreen)...")
    render_tilted_view(colored_pcd, render_path)

    build_pdf(rgb_path, render_path, stats, args, os.path.join(HERE, args.out))
    print(f"Report saved: {args.out}")

    os.remove(rgb_path)
    os.remove(render_path)


def build_pdf(rgb_path, render_path, stats, args, out_path):
    styles = getSampleStyleSheet()
    for name in ("Normal", "Title", "Heading2", "BodyText"):
        styles[name].fontName = FONT_REGULAR
    title_style = ParagraphStyle("TitleRu", parent=styles["Title"], fontSize=16, alignment=TA_CENTER,
                                  fontName=FONT_BOLD)
    h2 = ParagraphStyle("H2", parent=styles["Heading2"], spaceBefore=10, spaceAfter=6, fontName=FONT_BOLD)
    body = ParagraphStyle("BodyRu", parent=styles["BodyText"], fontSize=10, leading=14, spaceAfter=6,
                           fontName=FONT_REGULAR)

    doc = SimpleDocTemplate(out_path, pagesize=landscape(A4),
                             leftMargin=14 * mm, rightMargin=14 * mm,
                             topMargin=12 * mm, bottomMargin=12 * mm)
    story = []

    story.append(Paragraph("Отчёт по одиночному скану — Ferret", title_style))
    story.append(Paragraph(
        f"ROI: {args.roi}, точек: {stats['n_points']}, кадров усреднено: {args.frames}",
        styles["Normal"]))
    story.append(Spacer(1, 4 * mm))

    img_w = 120 * mm
    img_h = img_w * 800 / 1280  # matches Ferret's native aspect ratio
    render_h = img_w  # roughly square render

    pair_table = Table(
        [[Image(rgb_path, width=img_w, height=img_h), Image(render_path, width=img_w, height=render_h)],
         ["RGB-снимок", "3D-вид: цвет = отклонение от плоскости (зелёный=ровно, красный=отклонение)"]],
        colWidths=[img_w + 4 * mm, img_w + 4 * mm],
    )
    pair_table.setStyle(TableStyle([
        ("FONTNAME", (0, 0), (-1, -1), FONT_REGULAR),
        ("FONTSIZE", (0, 1), (-1, 1), 9),
        ("ALIGN", (0, 0), (-1, -1), "CENTER"),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
    ]))
    story.append(pair_table)
    story.append(Spacer(1, 6 * mm))

    story.append(Paragraph("Результаты фита плоскости (RANSAC)", h2))
    a, b, c = stats["normal"]
    rows = [
        ["Метрика", "Значение"],
        ["Нормаль плоскости", f"({a:.4f}, {b:.4f}, {c:.4f})"],
        ["Inliers (в пределах порога)", f"{stats['n_inliers']} / {stats['n_points']} ({stats['pct_inliers']:.1f}%)"],
        ["Среднее отклонение", f"{stats['mean']:+.3f} мм"],
        ["Std отклонения (ESD)", f"{stats['std']:.3f} мм"],
        ["Мин / Макс", f"{stats['min']:+.2f} / {stats['max']:+.2f} мм"],
        ["p05 / p95", f"{stats['p05']:+.2f} / {stats['p95']:+.2f} мм"],
        ["Цветовая шкала (красный с)", f"±{stats['cap_mm']:.2f} мм"],
    ]
    tbl = Table(rows, colWidths=[70 * mm, 90 * mm])
    tbl.setStyle(TableStyle([
        ("FONTNAME", (0, 0), (-1, -1), FONT_REGULAR),
        ("FONTNAME", (0, 0), (-1, 0), FONT_BOLD),
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#2060a0")),
        ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
        ("FONTSIZE", (0, 0), (-1, -1), 9),
        ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#f0f4f8")]),
    ]))
    story.append(tbl)

    doc.build(story)


if __name__ == "__main__":
    main()
