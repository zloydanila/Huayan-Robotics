"""One-page PDF report of a scan or a wall: numbers, heightmap, plaster plan.

Built with matplotlib only (already in the venv; its default font has
Cyrillic). The report reads the same files the page shows: heightmap.npz,
heightmap.png, fill_<layer>mm.json / .png -- so it says exactly what the
Results / Wall tab says.
"""
import json
import os
import time

import numpy as np


def wall_stats(heightmap_mm: np.ndarray, cell_mm: float = 2.0) -> dict:
    """Relief numbers WITHOUT the parts that are not the wall -- computed by the fill
    plan itself (same cleaning, same not-wall mask), so the map title, result.json,
    the page tiles and the PDF all show the same numbers."""
    from rawshan.processes.plaster.fill_plan import compute_fill_plan
    try:
        p = compute_fill_plan(heightmap_mm, cell_mm)
    except ValueError:
        return dict(std_mm=float("nan"), p05_mm=float("nan"), p95_mm=float("nan"), not_wall_cm2=0.0)
    return dict(std_mm=p["h_std_mm"], p05_mm=p["h_p05_mm"], p95_mm=p["h_p95_mm"], not_wall_cm2=p["not_wall_cm2"])


def save_heightmap_png(heightmap_mm: np.ndarray, extent_mm, path: str, cell_mm: float = 2.0, title_prefix: str = ""):
    """The heightmap picture of the page / PDF: colour scale from the WALL only (a pilaster or a
    reveal at the edge must not wash the wall out), not-wall cells (fill plan's mask) in grey."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from rawshan.processes.plaster.fill_plan import compute_fill_plan
    h = np.asarray(heightmap_mm, dtype=np.float64)
    try:
        p = compute_fill_plan(h, cell_mm)
        import cv2
        from rawshan.processes.plaster.fill_plan import EDGE_TRIM_MM
        k = max(1, int(round(EDGE_TRIM_MM / cell_mm)))       # + the trimmed map border next to it
        nw = cv2.dilate(p["not_wall_mask"].astype(np.uint8), np.ones((2 * k + 1, 2 * k + 1), np.uint8)) > 0
        other = np.isfinite(h) & nw
        wall = np.isfinite(h) & ~other
        s = dict(std_mm=p["h_std_mm"], p05_mm=p["h_p05_mm"], p95_mm=p["h_p95_mm"])
    except ValueError:
        wall = np.isfinite(h)
        other = np.zeros_like(wall)
        s = dict(std_mm=float("nan"), p05_mm=float("nan"), p95_mm=float("nan"))
    vals = h[wall] if wall.any() else h[np.isfinite(h)]
    # separate scales below / above the plane: 5 mm dips and a 45 mm step both get the full colour range
    lo = min(float(np.percentile(vals, 0.5)) if vals.size else -1.0, -0.5)
    hi = max(float(np.percentile(vals, 99.5)) if vals.size else 1.0, 0.5)
    u0, u1, v0, v1 = extent_mm
    w_in = 8.0
    h_in = max(3.0, min(10.0, w_in * (v1 - v0) / max(u1 - u0, 1.0) + 1.0))
    fig, ax = plt.subplots(figsize=(w_in, h_in))
    shown = np.where(other, np.nan, h)
    scaled = np.where(shown < 0, shown / -lo, shown / hi)          # -1 .. 0 .. +1, each side its own mm range
    im = ax.imshow(np.clip(scaled, -1, 1), extent=extent_mm, origin="lower", cmap="RdBu_r", vmin=-1, vmax=1,
                   interpolation="nearest")
    if other.any():
        ax.imshow(np.where(other, 1.0, np.nan), extent=extent_mm, origin="lower", cmap="Greys", vmin=0, vmax=2.5,
                  interpolation="nearest")
    # contour lines: the shape (a tilted step, a slope) is readable even where the colour saturates
    span = hi - lo
    step = next(x for x in (0.5, 1, 2, 5, 10, 20, 50) if span / x <= 14)
    import cv2
    sm = cv2.GaussianBlur(np.where(np.isfinite(shown), shown, 0).astype(np.float32), (0, 0), 2.0)
    wt = cv2.GaussianBlur(np.isfinite(shown).astype(np.float32), (0, 0), 2.0)
    sm = np.where(np.isfinite(shown) & (wt > 0.5), sm / np.maximum(wt, 1e-6), np.nan)
    levels = np.arange(np.ceil(lo / step) * step, hi + 1e-9, step)
    levels = levels[np.abs(levels) > 1e-9]
    if len(levels):
        ny, nx = h.shape
        xs = np.linspace(u0, u1, nx)
        ys = np.linspace(v0, v1, ny)
        cs = ax.contour(xs, ys, sm, levels=levels, colors="k", linewidths=0.5, alpha=0.55)
        ax.clabel(cs, fmt=lambda x: f"{x:+g}", fontsize=7, inline=True)
    ax.set_title(f"{title_prefix}std {s['std_mm']:.2f} mm   90%: {s['p05_mm']:+.1f} .. {s['p95_mm']:+.1f} mm"
                 + ("   (серое — не стена)" if other.any() else "") + f"\nлинии через {step:g} мм", fontsize=10)
    ax.set_xlabel("вдоль стены, мм")
    ax.set_ylabel("вверх, мм")
    cb = fig.colorbar(im, ax=ax, label="отклонение от плоскости, мм (+ к камере)")
    cb.set_ticks([-1, -0.5, 0, 0.5, 1])
    cb.set_ticklabels([f"{lo:+.1f}", f"{lo / 2:+.1f}", "0", f"{hi / 2:+.1f}", f"{hi:+.1f}"])
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def build_report(folder: str, title: str, subtitle: str, layer_mm: float = 5.0, plumb: dict = None) -> str:
    """Writes <folder>/report.pdf and returns its path."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    from rawshan.processes.plaster.fill_plan import fill_plan_for_run, load_heightmap

    h, extent, cell = load_heightmap(folder)
    st = wall_stats(h, cell)
    fp = fill_plan_for_run(folder, layer_mm)
    u0, u1, v0, v1 = extent

    out = os.path.join(folder, "report.pdf")
    with PdfPages(out) as pdf:
        fig = plt.figure(figsize=(11.69, 8.27))          # A4 landscape
        fig.text(0.04, 0.95, title, fontsize=20, weight="bold")
        fig.text(0.04, 0.915, subtitle, fontsize=11, color="#555")
        rows = [
            ("Размер участка", f"{(u1 - u0) / 10:.0f} × {(v1 - v0) / 10:.0f} см, площадь стены {fp['area_m2']} м²"),
            ("Неровность стены", f"90% поверхности в пределах {st['p05_mm']:+.1f} … {st['p95_mm']:+.1f} мм, std {st['std_mm']:.2f} мм"),
            (f"Штукатурка, мин. слой {fp['min_layer_mm']:.0f} мм",
             f"слой {fp['t_min_mm']} … {fp['t_max_mm']} мм (в среднем {fp['t_mean_mm']} мм)"),
            ("Материал (гипс, ~0.85 кг/л)", f"{fp['litres']} л ≈ {fp['kg']} кг  ({fp['kg_per_m2']} кг/м²)"),
        ]
        if plumb and plumb.get("lean_se_mm_per_m", 99) <= 10:
            rows.append(("Отвес (по роботу)", plumb.get("text", "")))
        notes = []
        if fp.get("protrusion_cm2"):
            notes.append(f"Выступы {fp['protrusion_cm2']} см² тоньше минимального слоя (до {fp['protrusion_max_mm']} мм) — "
                         "срезать или принять тоньше слой.")
        if fp.get("thick_cm2"):
            notes.append(f"Толще {fp['max_layer_mm']:.0f} мм: {fp['thick_cm2']} см² — в два слоя.")
        if fp.get("not_wall_cm2"):
            notes.append(f"Не стена (край, проём, предмет): {fp['not_wall_cm2']} см² — исключено из расчёта.")
        notes.append("Плоскость готовой стены — параллельно средней плоскости скана (не по отвесу).")
        y = 0.86
        for k, v in rows:
            fig.text(0.04, y, k, fontsize=11, color="#555")
            fig.text(0.30, y, v, fontsize=11)
            y -= 0.035
        for n in notes:
            fig.text(0.04, y, "• " + n, fontsize=9.5, color="#a15c00")
            y -= 0.028
        top = y - 0.02
        for i, (png, label) in enumerate(((os.path.join(folder, "heightmap.png"), "Карта высот (красное — бугры, синее — ямы)"),
                                          (os.path.join(folder, fp["png"]), "План штукатурки (толщина слоя)"))):
            ax = fig.add_axes([0.03 + i * 0.49, 0.03, 0.46, top - 0.06])
            ax.imshow(plt.imread(png))
            ax.set_axis_off()
            ax.set_title(label, fontsize=11)
        fig.text(0.96, 0.015, "Rawshan · " + time.strftime("%Y-%m-%d %H:%M"), fontsize=8, color="#888", ha="right")
        pdf.savefig(fig)
        fig.savefig(os.path.join(folder, "report.png"), dpi=80)   # preview of the same page
        plt.close(fig)

        # page 2: small defects (big shape removed), full width -- details need the size
        from rawshan.scan.relief import save_relief_png
        ri = save_relief_png(folder)
        fig = plt.figure(figsize=(11.69, 8.27))
        fig.text(0.04, 0.95, "Мелкие неровности", fontsize=20, weight="bold")
        fig.text(0.04, 0.915, title + " · " + subtitle, fontsize=11, color="#555")
        fig.text(0.04, 0.875, f"Ямы до {ri['dip_mm']:+.1f} мм, бугры до {ri['bump_mm']:+.1f} мм "
                              f"(без крупной формы стены: выпуклостей, ступенек, завала)", fontsize=11)
        notes = ["Видны ямки, бугорки, трещины и их кромки глубиной от ~0.3 мм и шириной до ~3 см "
                 f"(крупная форма вычтена скользящей медианой по окну {ri['window_mm']:.0f} мм)."]
        if ri.get("edge_cm2"):
            notes.append(f"Серое ({ri['edge_cm2']} см²) — край крупной ступеньки/выпуклости, его глубина на первой странице.")
        notes.append("Стена или след сшивки? Переснимите то же место со сдвигом области: деталь стены останется на месте, "
                     "след сшивки переедет вместе с краями кадров.")
        import textwrap
        y = 0.84
        for n in notes:
            for k, line in enumerate(textwrap.wrap(n, 115)):
                fig.text(0.04 if k == 0 else 0.052, y, ("• " if k == 0 else "") + line, fontsize=9.5, color="#555")
                y -= 0.026
        ax = fig.add_axes([0.04, 0.03, 0.92, y - 0.05])
        ax.imshow(plt.imread(os.path.join(folder, ri["png"])))
        ax.set_axis_off()
        fig.text(0.96, 0.015, "Rawshan · " + time.strftime("%Y-%m-%d %H:%M"), fontsize=8, color="#888", ha="right")
        pdf.savefig(fig)
        fig.savefig(os.path.join(folder, "report_p2.png"), dpi=80)
        plt.close(fig)
    return out
