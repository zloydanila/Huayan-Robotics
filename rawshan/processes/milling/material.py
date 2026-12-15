"""Read-only Elfin and surface data for the G-code viewer, also used by offline exports."""
import math

import numpy as np

from rawshan.hw.arm import elfin_kinematics as K
from rawshan.processes.milling import check, ucs
from rawshan.processes.milling.surface import Grid
from rawshan.processes.milling.twist import Twist


def _vector(values, length):
    if not isinstance(values, (tuple, list)) or len(values) != length or not all(
            isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        raise ValueError("Неполные данные установки для 3D")
    return list(values)


def setup(name, digest, machine, *, archive=False, ucs_zero=False):
    """Use one already published snapshot. Never consult a controller, draft map or camera."""
    m = machine or {}
    if m.get("program") and m["program"] != name:
        raise ValueError("Выбран другой G-code. Откройте программу заново")
    expected = (m.get("ucs_targets") or {}).get("digest")
    if expected and expected != digest:
        raise ValueError("Файл изменился. Откройте G-code заново")
    measured = m.get("ucs") is not None
    if archive and (not measured or m.get("program") != name):
        raise ValueError("Проверьте UCS и название программы в снимке")
    surface = m.get("surface") or {}
    mode = surface.get("mode", "fast")
    correction = None
    # Without a setup, show an explicitly illustrative wall in front of the base.
    frame = _vector(m["ucs"], 6) if measured else [660, 200, 760, 90, 0, -90]
    zero = _vector(m["zero"], 3) if measured else [0., 0., 0.]
    rpy = m.get("fixed_rpy") if measured else [90, 0, 180]
    estimated = not rpy
    if not rpy:
        flange = (m.get("live") or {}).get("flange")
        rpy = flange[3:6] if flange and m.get("ucs_mode") == "tool" else check.tool_rpy(frame)
    if ucs_zero:
        if not archive or mode != "fast":
            raise ValueError("Демонстрация с нулём UCS доступна только для снимка быстрого режима")
        zero = [0., 0., 0.]
    data = dict(ucs=frame, zero=zero, rotation=ucs.rot(*frame[3:]).tolist(),
                flange=ucs.rot(*_vector(rpy, 3)).tolist(), estimated=estimated,
                arm=[K.D1, K.A2, K.D4, K.D6], limits=[K.JOINT_MIN, K.JOINT_MAX],
                archive=archive, ucsZero=ucs_zero, measured=measured, mode=mode, surface=None)
    if mode in ("precise", "auto", "scan"):
        if not surface.get("ready"):
            data["notice"] = "Карта Z не применена. Показана плоскость UCS."
        else:
            if not measured or m.get("program") != name or surface.get("digest") != digest:
                raise ValueError("Карта Z не соответствует программе. Пересоберите карту")
            x, y = surface["x"], surface["y"]
            max_axis = 160 if mode == "scan" else 101
            for axis in (x, y):
                if not 2 <= len(axis) <= max_axis or not np.isfinite(axis).all() or axis[1] <= axis[0] or not np.allclose(
                        np.diff(axis), axis[1]-axis[0], rtol=1e-8, atol=1e-9):
                    raise ValueError("Неверные оси карты Z")
            correction = Grid(x, y, np.asarray(surface["z"], dtype=float))
            stock = correction
            ring = surface.get("viewer_ring") if mode == "scan" else None
            if ring:
                # The measured outer ring is for material under the cutter edges only.
                # All motion and chord refinement must still use the original program grid.
                z = [[a, *row, b] for (a, b), row in zip(ring["sides"], correction.z, strict=True)]
                stock = Grid([x[0] - correction.dx, *x, x[-1] + correction.dx],
                             [y[0] - correction.dy, *y, y[-1] + correction.dy],
                             np.array([ring["bottom"], *z, ring["top"]], dtype=float))
            data["surface"] = dict(kind="grid", x=list(stock.x), y=list(stock.y), z=stock.z)
    elif measured and mode == "fast" and m.get("twist"):
        pts = [_vector(p, 3) for p in m["ucs_points"][1:4]]
        correction = Twist(*pts)
        data["surface"] = dict(kind="twist", **correction.to_dict())
    return data, correction
