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


def playback(prog, scene, correction, machine, period_ms, lift_mm=0., *, review=False):
    """Sample the same fixed-orientation ServoEsJ plan, with no controller or IK calls.

    Each record is four little-endian int32s: (line * 2 + rapid), X, Y, Z.
    XY are program coordinates, Z is already corrected in UCS. Quantize at 0.1 µm.
    Collapse only shared endpoints between chunks, preserving explicit timed holds.
    """
    from rawshan.processes.milling import servo, stream

    if period_ms not in servo.PERIODS_MS:
        raise ValueError("Неверный период потока")
    if not math.isfinite(lift_mm) or lift_mm < 0:
        raise ValueError("Неверная высота прогона")
    frame, zero = scene["ucs"], scene["zero"]
    rpy = K.R_to_rpy(scene["flange"])
    live = (machine.get("live") or {}).get("flange") if scene["measured"] else None
    if live:
        start = _vector(live, 6)
        if not np.allclose(ucs.rot(*start[3:]), scene["flange"], atol=.005):
            raise ValueError("Начальная ориентация отличается от рабочей")
    else:
        start = [*ucs.from_ucs(frame, [zero[0], zero[1], max(20., zero[2]+20.)]), *rpy]
    lim = machine.get("limits") or {}
    pct = machine.get("speed_pct", 100.)
    cmds, pauses = stream.build(
        prog, ucs=frame, zero=zero, rpy=rpy, tcp=(0., 0., 0.), current_tip=start[:3],
        max_feed=lim.get("feed", stream.RUN_MAX_MM_S), rapid=lim.get("rapid", stream.RUN_RAPID_MM_S),
        blend=lim.get("blend", stream.BLEND_MM), merge_tol=lim.get("merge", stream.MERGE_TOL_MM),
        zcorr=correction, lift_mm=lift_mm)
    dt = period_ms / 1000.
    # Limit the size of the in-browser timeline independently of the execution limit.
    budget = 1_000_000
    minimum = sum(c.get("length", 0) / max(c.get("speed", 0), .001) for c in cmds)
    if minimum > budget * servo.DT_S * pct / 100:
        raise ValueError("Слишком длинная программа для покадрового просмотра")
    stages = servo.chunks(cmds, pauses, start, lim.get("acc", stream.ACC_MM_S2), pct, playback_dt=dt)
    def package(parts):
        return _pack(prog, parts, cmds, start, frame, zero, scene, period_ms, pct, live, lift_mm)
    plan = package(stages)
    # At 25 samples/s the 14 and 22 Hz comparison modes are above Nyquist.
    # Keep the actual plan for offline exports, which always request a review.
    if review and period_ms != 40:
        from rawshan.processes.milling import trajectory_review as tr
        best, report = tr.choose(cmds, pauses, start, lim.get("acc", stream.ACC_MM_S2), pct, dt, stages)
        plan.update(tr.describe(stages, cmds, start, dt, report["rows"][0]))
        if report["best"]:
            other = package(best)
            other.update(tr.describe(best, cmds, start, dt, report["rows"][0]))
            report["alternative"] = other
        plan["review"] = report
    return plan


def _pack(prog, stages, cmds, start, frame, zero, scene, period_ms, pct, live, lift_mm):
    import base64
    dt, budget = period_ms / 1000., 1_000_000
    count = 1 + round(sum(ch["seconds"] for ch in stages)/dt)
    if count < 2 or count > budget:
        raise ValueError("Длина плана вне диапазона просмотра")
    tags = np.array([2*c["line"] + int(bool(c.get("rapid") or c.get("approach") or c.get("dwell_s")))
                     for c in cmds], dtype="<i4")
    packed = np.empty((count, 4), dtype="<i4")
    packed[0] = (1, 0, 0, 0)
    rot = np.array(scene["rotation"])
    offset = np.array([*zero[:2], 0.])

    def local(points):
        xyz = np.rint(((points - frame[:3]) @ rot - offset) * 10000)
        if not np.isfinite(xyz).all() or np.abs(xyz).max() > np.iinfo(np.int32).max:
            raise ValueError("Вне диапазона 3D")
        return xyz

    packed[0, 1:] = local(np.array(start[:3]))
    at = 1
    for ch in stages:
        samples = ch["poses"][:, :3]
        n = round(ch["seconds"]/dt)
        if len(samples) not in (n, n+1):
            raise ValueError("Несогласованное время плана")
        packed[at:at+n, 1:] = local(samples[-n:])
        packed[at:at+n, 0] = tags[ch["cmd"][-n:]]
        at += n
    # The first sample of a vertical G0 withdrawal may still include the last
    # fraction of a cutting chord. Only that mixed interval belongs to the cut.
    # An actual sideways G0 (including one below the surface) stays a rapid.
    retract = {m.line for m in prog.moves if m.kind == "rapid" and len(m.pts) == 2
               and tuple(m.pts[0][:2]) == tuple(m.pts[1][:2]) and m.pts[1][2] > m.pts[0][2]}
    rapid = packed[:, 0] & 1
    edges = np.flatnonzero((rapid[1:] == 1) & (rapid[:-1] == 0)) + 1
    for i in edges:
        if ((packed[i, 0] >> 1) in retract and (packed[i, 3] < packed[i-1, 3]
                or (packed[i, 1:3] != packed[i-1, 1:3]).any())):
            packed[i, 0] = packed[i-1, 0]
    return dict(period=period_ms, count=count, speed=pct, liveStart=bool(live), lift=lift_mm,
                data=base64.b64encode(packed.tobytes()).decode("ascii"))
