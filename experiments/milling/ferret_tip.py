"""Привязка кончика по свежим касаниям UCS. Только чтение позы и один неподвижный снимок."""
import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile
import threading
import time

import numpy as np

from rawshan.calib import collect, to_base
from rawshan.core.paths import HANDEYE_RUNS_DIR, calib_file
from rawshan.processes.milling import scan_map, surface_camera, ucs as U


def observe(cps, ucs, rpy):
    before = collect.read_flange_still(cps)
    if before is None or U.axis_angle_deg(before[0], [0, 0, 0, *rpy]) > .1:
        raise RuntimeError("Дождитесь остановки с ориентацией фланца как в точке 1 UCS")
    shot = surface_camera.capture(ucs, before[0], threading.Event())
    after = collect.read_flange_still(cps)
    if after is None or not collect.same_pose(before[0], after[0]):
        raise RuntimeError("Рука сместилась во время съёмки. Кадр отброшен")
    if shot.blocked:
        raise RuntimeError(shot.blocked)
    shot.depth = scan_map.corrected_depth(shot)
    return shot


MAX_TOL = 3.0   # --tol не шире: дальше уже не кончик, а промах касания или номера


def measure(shot, marks, ucs, rpy, corners, tol=None):
    tol = scan_map.MAX_LOO if tol is None else tol
    if not {1, 2, 3}.issubset(marks):
        raise ValueError("Укажите центры всех трёх меток касаний 1, 2, 3")
    offsets, keys = [], []
    for k, (frame, x, y) in sorted(marks.items()):
        if frame != 0 or not 1 <= k <= len(corners) or corners[k - 1] is None:
            raise ValueError("Метка не соответствует касанию")
        offsets.append(shot.point(x, y) - np.asarray(corners[k - 1]))
        keys.append(k)
    vectors = np.asarray(offsets, float)
    spread = float(np.max(np.linalg.norm(vectors[:, None] - vectors[None, :], axis=2)))
    # Какая метка и по какой оси выбивается: X/Y -- касание или клик, Z -- глубина под меткой.
    detail = "; ".join(f"{k}: X {d[0]:+.2f} Y {d[1]:+.2f} Z {d[2]:+.2f}"
                       for k, d in zip(keys, vectors - vectors.mean(axis=0)))
    print(f"Отклонение меток от среднего в осях UCS, мм. {detail}")
    if not np.isfinite(spread) or spread > tol:
        raise ValueError(f"Метки расходятся на {spread:.3f} мм. Допуск {tol:g} мм. "
                         f"Отклонения от среднего: {detail}. "
                         "По X/Y -- касание или клик этой метки, по Z -- глубина под ней")
    tip = U.rot(*rpy).T @ U.rot(*ucs[3:6]) @ vectors.mean(axis=0)
    return tip, spread


def save_tip(data):
    path = Path(scan_map.TIP_FILE)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        staged = Path(tmp) / path.name
        staged.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        if path.exists():
            Path(HANDEYE_RUNS_DIR).mkdir(parents=True, exist_ok=True)
            backup = Path(tempfile.mkdtemp(prefix="before_tip_", dir=HANDEYE_RUNS_DIR)) / path.name
            shutil.copy2(path, backup)
            print("Предыдущий кончик сохранён в", backup)
        os.replace(staged, path)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--ucs", required=True, help="имя новой сохранённой UCS с тремя метками")
    ap.add_argument("--tol", type=float, default=scan_map.MAX_LOO,
                    help=f"допуск разброса меток, мм ({scan_map.MAX_LOO:g}..{MAX_TOL:g}); кончик -- среднее трёх меток")
    args = ap.parse_args()
    name, tol = args.ucs, args.tol
    if not scan_map.MAX_LOO <= tol <= MAX_TOL:
        raise ValueError(f"--tol от {scan_map.MAX_LOO:g} до {MAX_TOL:g} мм")
    if tol > scan_map.MAX_LOO:
        # Расширенный допуск: XY кончика неточен на ~tol/2, Z ловят контрольные касания и проверка высоты.
        print(f"ВНИМАНИЕ: допуск {tol:g} мм вместо {scan_map.MAX_LOO:g}. Кончик -- среднее трёх меток. "
              "После скана обязательно контрольные касания и «Проверить высоту» (≤ 0,10 мм)")
    from experiments.milling.surface_scan_try import pick_marks
    with open(calib_file("milling.json"), encoding="utf-8") as f:
        item = json.load(f)["ucs"][name]
    ucs, rpy = item["pose"], item["fixed_rpy"]
    poses = item.get("point_poses") or []
    points = item["points"]
    if (not rpy or len(poses) < 3 or len(points) < 3 or not all(points[:3])
            or any(not pose or U.axis_angle_deg(pose, [0, 0, 0, *rpy]) > .1
                   or not np.allclose(pose[:3], p, atol=.001, rtol=0)
                   for pose, p in zip(poses[:3], points[:3]))):
        raise ValueError("Нужны три свежих касания в одной ориентации. Сохраните UCS заново")
    corners = [U.to_ucs(ucs, p) for p in points[:3]]
    calibration, pair_id = to_base.camera_pair()
    if calibration is None:
        raise RuntimeError("Сначала выполните калибровку камеры")
    print(f"UCS «{name}» от {item.get('created', '—')}. Один снимок. Команд движения нет.")
    import rawshan.hw.arm  # noqa: F401  register the vendor SDK
    from CPS import CPSClient
    cps = CPSClient()
    if cps.HRIF_Connect(collect.BOX, collect.HOST, collect.PORT) != 0:
        raise RuntimeError("Нет связи с контроллером")
    try:
        shot = observe(cps, ucs, rpy)
    finally:
        cps.HRIF_DisConnect(collect.BOX)
    print("Нажмите 1 и укажите центр метки 1. Повторите для 2 и 3. Enter — расчёт, Esc — отмена.")
    marks = pick_marks([shot], corners)
    if not marks:
        return
    tip, spread = measure(shot, marks, ucs, rpy, corners, tol)
    print(f"Кончик во фланце {tip.round(3).tolist()} мм. Разброс по меткам {spread:.3f} мм.")
    if input("Сохранить привязку для текущей оснастки? Введите ДА для записи. ").strip().lower() != "да":
        return
    current, current_id = to_base.camera_pair()
    if pair_id != current_id or not np.array_equal(calibration, current):
        raise RuntimeError("Привязка камеры изменилась. Повторите измерение")
    save_tip(dict(tip_flange=tip.tolist(), created=time.strftime("%Y-%m-%d %H:%M"),
                  ucs=name, marks=marks, spread_mm=spread, tol_mm=tol, pair_id=pair_id))
    print("Сохранено. Перед работой снимите новую UCS детали и проверьте карту на независимых касаниях.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        raise SystemExit(f"Привязка не сохранена. Проверьте имя UCS, камеру и позу. {exc}")
