r"""Покраска: траектория распыления по скану детали -- без робота.

Берёт облако скана (data/objects/<время>/model.ply) или снимает деталь в симуляторе, строит траекторию
пистолета (rawshan/processes/paint/spray_path.py), считает толщину мокрой плёнки по модели факела и пишет
spray_plan.json + spray_plan.png (сверху / спереди / сбоку: деталь цветом по плёнке, синее -- пистолет
распыляет, серое -- холостые ходы) в папку скана.

Запуск из корня репо:
    .\.venv\Scripts\python.exe experiments\paint\spray_plan.py data\objects\20261204_153000
    .\.venv\Scripts\python.exe experiments\paint\spray_plan.py --sim hood --speed 300 --overlap 0.6
"""
import argparse
import json
import os
import tempfile
import time

import numpy as np

from rawshan.processes.paint import spray_path as SP

SIMS = dict(box="box_on_table", hood="hood_on_table", step="step_on_table")


def sim_scan(kind):
    from rawshan.scan.object.job import ObjectScanJob
    from rawshan.scan.object.sim import SimWorld, SimIO
    from rawshan.scan.object import store
    world = getattr(SimWorld, SIMS[kind])()
    io = SimIO(world)
    folder = tempfile.mkdtemp(prefix=f"rawshan_paint_{kind}_")
    job = ObjectScanJob(io, world.table, io.T_flange_depth, folder)
    while not job.done:
        job.tick()
        if job.phase in ("cloud", "think", "saving"):
            time.sleep(0.002)
    if not os.path.isfile(os.path.join(folder, "model.ply")):
        store.save_result(folder, job.model, dict(job.result or {}))
    print(f"симулятор: {kind}, снимков {job.shots}, точек {len(job.model.pts)} -> {folder}")
    return folder, world.table


def draw(path, plan, film_um, target_um):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    P, w = plan.points, plan.waypoints
    pos = np.array([x.pos for x in w])
    fig, ax = plt.subplots(1, 3, figsize=(15, 5))
    for a, (i, j, t) in zip(ax, ((0, 1, "сверху (X, Y)"), (0, 2, "спереди (X, Z)"), (1, 2, "сбоку (Y, Z)"))):
        sc = a.scatter(P[:, i], P[:, j], c=film_um, s=1, cmap="RdYlGn", vmin=0.5 * target_um, vmax=1.5 * target_um)
        for k in range(1, len(w)):
            a.plot(pos[k - 1:k + 1, i], pos[k - 1:k + 1, j], color="#1f5fbf" if w[k].spray else "#aaaaaa",
                   lw=1.2 if w[k].spray else 0.6)
        a.set_title(t)
        a.set_aspect("equal")
        a.set_xlabel("мм")
    fig.colorbar(sc, ax=ax, shrink=0.7, label="мокрая плёнка, мкм")
    fig.savefig(path, dpi=90)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?", help="папка скана детали (data/objects/<время>)")
    ap.add_argument("--sim", choices=sorted(SIMS), help="снять деталь в симуляторе вместо папки")
    ap.add_argument("--standoff", type=float, help="мм, сопло -> поверхность")
    ap.add_argument("--fan", type=float, help="мм, ширина факела на поверхности")
    ap.add_argument("--overlap", type=float, help="перекрытие полос, доля ширины факела")
    ap.add_argument("--speed", type=float, help="мм/с по поверхности")
    ap.add_argument("--film", type=float, help="мкм мокрой плёнки: скорость подобрать под неё")
    a = ap.parse_args()
    s = SP.SpraySettings()
    for k, f in (("standoff", "standoff_mm"), ("fan", "fan_width_mm"), ("overlap", "overlap"), ("speed", "speed_mm_s")):
        if getattr(a, k) is not None:
            setattr(s, f, getattr(a, k))
    if a.film:
        s.speed_mm_s = s.speed_for_film(a.film)
    if a.sim:
        folder, table = sim_scan(a.sim)
    elif a.folder:
        folder, table = a.folder, None
    else:
        ap.error("нужна папка скана или --sim")
    plan = SP.plan_for_scan(folder, s, table=table)
    film = SP.simulate_film(plan, plan.points, plan.normals)
    ok = plan.paintable
    r = film[ok] / s.wet_film_um()
    st = plan.stats()
    st["film_on_target_0.7_1.4"] = round(float(((r > 0.7) & (r < 1.4)).mean()), 3)
    st["film_um_p5_p50_p95"] = [round(float(x), 1) for x in np.percentile(film[ok], [5, 50, 95])]
    print(json.dumps(st, indent=1, ensure_ascii=False))
    draw(os.path.join(folder, "spray_plan.png"), plan, film, s.wet_film_um())
    print("->", os.path.join(folder, "spray_plan.json"), os.path.join(folder, "spray_plan.png"))


if __name__ == "__main__":
    main()
