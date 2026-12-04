"""Where the tool tip is on the flange (TCP), from touches of ONE fixed point with different arm tilts
(no robot needed for the maths).

Pivot calibration: for every touch i the flange is at (R_i, p_i) (base frame, the controller's default TCP)
and the tip sits on the same fixed point P:   R_i @ t + p_i = P.
Unknowns: t (tip in the flange frame, mm) and P (the point, base mm) -- 6 numbers, 3 equations a touch:
two touches are the bare minimum, 4+ with tilts in different directions give a stable answer, and the
leftover per touch says which touch was sloppy.
"""
import math

import numpy as np

from rawshan.processes.milling import ucs as U

MIN_SPREAD_DEG = 15.0        # the touches' orientations must differ at least this much (else t is not defined)


class TcpError(ValueError):
    pass


def solve(poses):
    """poses: flange poses [x, y, z, rx, ry, rz] (>= 3), each with the tip on the same point.
    -> dict(tcp=[tx, ty, tz], point=[x, y, z], residuals=[mm per touch], rms, spread_deg)."""
    if len(poses) < 3:
        raise TcpError("нужно хотя бы 3 касания (лучше 4–6)")
    rs = [U.rot(*p[3:6]) for p in poses]
    spread = max(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(a.T @ b) - 1) / 2))))
                 for i, a in enumerate(rs) for b in rs[i + 1:])
    if spread < MIN_SPREAD_DEG:
        raise TcpError(f"наклоны почти одинаковые (разброс {spread:.0f}°) -- наклоните руку на 20–35° "
                       "в разные стороны")
    a = np.vstack([np.hstack([r, -np.eye(3)]) for r in rs])
    b = np.concatenate([-np.asarray(p[:3], float) for p in poses])
    x, *_ = np.linalg.lstsq(a, b, rcond=None)
    t, point = x[:3], x[3:]
    res = [float(np.linalg.norm(r @ t + np.asarray(p[:3], float) - point)) for r, p in zip(rs, poses)]
    return dict(tcp=[round(float(v), 3) for v in t], point=[round(float(v), 3) for v in point],
                residuals=[round(v, 3) for v in res], rms=round(float(np.sqrt(np.mean(np.square(res)))), 3),
                spread_deg=round(spread, 1))


def tip(pose, tcp):
    """Tool tip in the base for a flange pose and a TCP offset."""
    return (np.asarray(pose[:3], float) + U.rot(*pose[3:6]) @ np.asarray(tcp, float)).tolist()
