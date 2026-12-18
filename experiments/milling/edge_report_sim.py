"""Две синтетические ступени под гербом A4. Без кадров камеры и управления рукой.

python -m experiments.milling.edge_report_sim [--report mill-z.json --archive mill-run.zip]
"""
import argparse
import hashlib
import json
import zipfile
from pathlib import Path

import numpy as np

from rawshan.core.paths import REPO
from rawshan.processes.milling import gcode, scan_map


def load(report, archive):
    if report is None:
        raw = (Path(REPO) / "Gerb_A4/Gerb_A4_V30.nc").read_bytes()
        corners = [[0, 0, 0], [208, 0, 0], [0, 295, 0], [208, 295, 0]]
    else:
        if report.stat().st_size > 2**20:
            raise ValueError("Отчёт больше 1 МиБ")
        data = json.loads(report.read_text(encoding="utf-8-sig"))
        with zipfile.ZipFile(archive) as z:
            files = [f for f in z.infolist() if f.filename == "program.nc"]
            if len(files) != 1 or files[0].file_size > 2**20:
                raise ValueError("Нужен один program.nc в корне ZIP до 1 МиБ")
            raw = z.read(files[0])
        if hashlib.sha256(raw).hexdigest() != data["digest"]:
            raise ValueError("SHA-256 программы не совпадает с отчётом")
        corners = data["points"]
        if (data["zero"] != [0, 0, 0] or np.shape(corners) != (4, 3)
                or not np.isfinite(np.asarray(corners, float)).all()):
            raise ValueError("Для этой модели нужны нулевое смещение и четыре касания UCS")
    program = gcode.parse(raw.decode("utf-8-sig"))
    if program.errors:
        raise ValueError("Ошибки при разборе G-code")
    return program, hashlib.sha256(raw).hexdigest(), corners


def model(program, digest, corners, side):
    # Высоты уже в осях детали. Внешняя калибровка и поза робота не участвуют.
    s = scan_map.ScanSurvey(program, digest, [0]*3, corners, [0]*6, [0]*3, [0]*3)
    if s.band.shape != (60, 42) or s.band.sum() != 2119:
        raise ValueError("Сценарии рассчитаны на сетку герба А4 с 2119 узлами в полосе")
    x, y = np.meshgrid(s.xe, s.ye)
    # Примеры, подобранные по числу и центру спорных узлов. Форма кромки не уникальна.
    if side == "bottom":
        z = np.where(y < 49.4 - .048*(x-105), -9., 0.)
        z[(x-5)**2 + (y-35)**2 < 7**2] = np.nan
    else:
        z = np.where(x < 10.8 + .016*y, -9., 0.)
    s.H = [z, z.copy()]   # одинаковые сетки, без ошибки сшивки
    s.solve()
    q = s.quality
    m = q["material_edge"]
    if not m or not m["blocked"] or q["state"] != "blocked" or s.grid is not None or s.candidate is not None:
        raise RuntimeError("Ожидался отказ карты по кромке")
    # Учёт на edcb2478 исключал пропуски вне опоры, но засчитывал фон под резом.
    old_missing = int((s.edge & (s.observations == 0)).sum())
    n = q["path_nodes"]
    j, i = np.nonzero(s.off_path)
    return dict(band_nodes=n,
                legacy=dict(nearest_off=len(i), center_mm=[round(np.mean(np.take(s.x, i))),
                                                            round(np.mean(np.take(s.y, j)))],
                            edge_missing=old_missing, coverage_pct=round(100*(n-old_missing-q["weak"])/n, 2)),
                current=dict(measured=q["measured"], coverage_pct=q["coverage"], state=q["state"],
                             edge={k: v for k, v in m.items() if k != "mask"}, reason=s.error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--archive", type=Path)
    args = parser.parse_args()
    if bool(args.report) != bool(args.archive):
        parser.error("Задайте вместе --report и --archive либо не задавайте оба")
    try:
        job = load(args.report, args.archive)
        results = {side: model(*job, side) for side in ("bottom", "left")}
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, zipfile.BadZipFile) as exc:
        parser.error(str(exc))
    print(json.dumps(dict(synthetic=True, digest=job[1], matched_report=bool(args.report),
                          note="Модельные высоты. Физическую кромку и сдвиг нуля по ним не определяют.",
                          models=results), ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
