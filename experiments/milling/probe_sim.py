"""Offline normal-force probe on a synthetic UCS. No arm, I/O, SDK or map activation."""
import argparse
import math

from rawshan.processes.milling.gcode import parse
from rawshan.processes.milling.surface import MAX_Z, Survey

# Invented model parameters. Never transfer these numbers to a controller.
EXTENT = (208., 295.)
START = 2.
TRIP, RELEASE, OVERLOAD = 1., .2, 4.  # N
STEP = .01  # mm per simulated tick
MAX_TICKS = 900
FAULTS = ("none", "spindle", "stop", "preload", "lost", "stale", "overload",
          "miss", "timeout", "late_stop", "bounce", "stuck", "shift")


def height(x, y):
    """Known reference surface with three coplanar corners and one raised corner."""
    u, v = x / EXTENT[0], y / EXTENT[1]
    return .3*u*v + .4*math.sin(math.pi*u)*math.sin(math.pi*v)


def _pass(surface, stiffness, fault):
    """Return latched Z, only after confirmation and simulated release."""
    if fault == "spindle":
        raise RuntimeError("Нет подтверждения остановки шпинделя")
    previous = -1

    def read(tick, z):
        nonlocal previous
        if fault == "stop" and tick >= 3:
            raise RuntimeError("Обход остановлен")
        if z < -MAX_Z:
            raise RuntimeError("Достигнута граница поиска Z")
        seq = previous if fault == "stale" and tick >= 3 else tick
        force = stiffness * max(0., surface - z)
        if fault == "miss":
            force = 0.
        elif fault == "lost" and tick >= 3:
            force = math.nan
        elif fault == "preload":
            force += TRIP
        elif fault == "overload" and tick >= 3:
            force = OVERLOAD
        elif fault == "bounce" and tick == 3:
            force = TRIP
        elif fault == "stuck" and tick and z == START:
            force = TRIP
        if seq <= previous or not math.isfinite(force):
            raise RuntimeError("Нет свежего отсчёта силы")
        previous = seq
        if force >= OVERLOAD:
            raise RuntimeError("Перегрузка щупа")
        return force

    if read(0, START) > RELEASE:
        raise RuntimeError("Щуп уже нагружен")
    step = STEP / 10 if fault == "timeout" else STEP
    for tick in range(1, MAX_TICKS + 1):
        z = START - step*tick
        if read(tick, z) < TRIP:
            continue
        # The trigger is latched before braking. Test two fresh samples at rest.
        stop_z = z - (10 if fault == "late_stop" else 2)*step
        if z - stop_z > .05:
            raise RuntimeError("Превышен тормозной путь")
        for dt in (1, 2):
            if read(tick + dt, stop_z) < TRIP:
                raise RuntimeError("Одиночный импульс без подтверждения")
        if read(tick + 3, START) > RELEASE:
            raise RuntimeError("Щуп остался нагружен после отвода")
        return z
    raise RuntimeError("Истекло время поиска")


def simulate(size=3, *, soft=False, fault="none"):
    """Four manually taught reference corners. Two probes per remaining grid node."""
    if fault not in FAULTS:
        raise ValueError(fault)
    width, length = EXTENT
    corners = [[x, y, height(x, y)] for x, y in
               ((0., 0.), (width, 0.), (0., length), (width, length))]
    prog = parse(f"G21 G90\nG0 Z10\nG0 X0 Y0\nG1 X{width} Y{length} F100\nG0 Z10\nM30")
    survey = Survey("precise", size, prog, "probe_sim", [0., 0., 0.], corners, setup_extent=EXTENT)
    stiffness = 1.5 if soft else 20.  # N/mm
    for _ in range(survey.size**2 - len(corners)):
        target = survey.target()
        if target is None:
            raise RuntimeError("Преждевременное завершение обхода")
        z = height(*target)
        first = _pass(z, stiffness, fault)
        second = _pass(z + (.2 if fault == "shift" else 0.), stiffness, fault)
        if abs(first - second) > .05:
            raise RuntimeError("Повторные касания расходятся")
        survey.touch([*target, second])
    if survey.candidate is None:
        raise RuntimeError(survey.error or "Неполная сетка")
    return survey


def main():
    parser = argparse.ArgumentParser(description="Симуляция щупа. Только синтетическая поверхность.")
    parser.add_argument("--size", type=int, choices=(3, 5), default=3)
    parser.add_argument("--soft", action="store_true", help="Податливая поверхность")
    parser.add_argument("--fault", choices=FAULTS, default="none", help="Имитировать отказ")
    args = parser.parse_args()
    try:
        s = simulate(args.size, soft=args.soft, fault=args.fault)
    except RuntimeError as err:
        parser.exit(1, f"Симуляция остановлена. {err}. Карта отброшена.\n")
    bias = max(abs(z - height(x, y)) for _, (x, y, z) in s.controls)
    print(f"Модель {s.size}×{s.size}. 4 угла UCS, ещё {len(s.controls)} узлов по 2 касания.")
    print(f"Максимальная ошибка узла относительно модели {bias:.3f} мм. Карта не применялась.")


if __name__ == "__main__":
    main()
