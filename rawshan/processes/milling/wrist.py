"""Read-only J6 winding selection for milling with the taught flange orientation."""
import math

from rawshan.motion.arm_route import route_check
from rawshan.scan.scan_region import LIMIT_WARN_DEG


class _Trace:
    """Track joint margin at every IK sample, including intermediate approach points."""

    def __init__(self, ik, start):
        self.ik = ik
        self.start = tuple(start)
        self.low = self.high = self.last = float(start[5])
        self.wrap = False
        self.complete = True
        self.first = True
        self.changed_start = False

    def solve(self, pose, seed):
        q = self.ik(pose, seed)
        if q is None:
            self.complete = False
            return None
        if len(q) != 6 or not all(math.isfinite(x) for x in q):
            raise RuntimeError("Некорректные углы при проверке J6")
        if self.first:
            self.first = False
            if max(abs(x - y) for x, y in zip(q, self.start)) > .5:
                self.complete = False
                self.changed_start = True
        self.wrap |= abs(q[5] - self.last) >= 180
        self.last = float(q[5])
        self.low = min(self.low, self.last)
        self.high = max(self.high, self.last)
        return q

    def metrics(self, lo, hi):
        return dict(start=float(self.start[5]), low=self.low, high=self.high,
                    margin=min(self.low - lo, hi - self.high), wrap=bool(self.wrap))


def check(route, ik, pose, joints, limits, vmax, space, rapid, step, progress):
    """Return the actual check unchanged. An alternative never grants permission to run."""
    if len(joints) != 6 or not all(math.isfinite(x) for x in joints):
        raise RuntimeError("Нет достоверных исходных углов суставов")

    def evaluate(trace):
        return route_check(route, trace.solve, pose, trace.start, limits, vmax, space,
                           start_speed=rapid, step_mm=step)

    current = _Trace(ik, joints)
    report = yield from evaluate(current)
    report["j6"] = info = dict(status="unavailable")
    if current.changed_start:
        raise RuntimeError("Начальные углы кинематики не совпадают с текущими. Проверьте положение руки")
    if limits is None or not current.complete:
        return report
    lo, hi = float(limits[0][5]), float(limits[1][5])
    if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi and lo <= joints[5] <= hi):
        return report
    actual = current.metrics(lo, hi)
    info.update(current=actual, limits=[lo, hi], status="keep")
    if not current.wrap and actual["margin"] >= LIMIT_WARN_DEG:
        return report
    # Only neighbouring equivalent turns. A partial rotation changes the tool direction
    # and possibly the tip position. The physical sweep itself is never planned here.
    info["status"] = "no_fit"
    for shift in (-360, 360):
        target = float(joints[5]) + shift
        if min(target - lo, hi - target) < LIMIT_WARN_DEG:
            continue
        progress["phase"] = "j6"
        alt = _Trace(ik, (*joints[:5], target))
        other = yield from evaluate(alt)
        report["calls"] += other["calls"]
        if not alt.complete or alt.wrap or len(other["statuses"]) != len(route) or other["worst"] == "bad":
            continue
        candidate = alt.metrics(lo, hi)
        if candidate["margin"] < LIMIT_WARN_DEG:
            continue
        if candidate["margin"] <= info.get("best", {}).get("margin", -math.inf):
            continue
        candidate.update(shift=shift, warnings=sum(st == "warn" for st, _ in other["statuses"]))
        info.update(status="suggest", best=candidate)
    return report
