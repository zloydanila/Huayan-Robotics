"""Read-only J6 winding selection for milling with the taught flange orientation."""
import math

from rawshan.motion.arm_route import route_check
from rawshan.scan.scan_region import LIMIT_BAD_DEG, LIMIT_WARN_DEG

# Запас J6 до предела -- подсказка, а не запрет (как было до 2026-12-15): движение блокирует только сама
# проверка пути (route_check), если по ходу траектории сустав подходит к пределу. True -- вернуть запрет
# подвода/обхода при малом запасе в исходной позе.
J6_START_BLOCK = False
PROBE_STEP = 128
MAX_TRACE = 150_000


def position(joints, limits):
    if limits is None:
        return None
    if len(joints) != 6 or not all(math.isfinite(x) for x in joints):
        raise RuntimeError("Не удалось прочитать положение суставов")
    q = float(joints[5])
    lo, hi = float(limits[0][5]), float(limits[1][5])
    if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
        raise RuntimeError("Некорректные пределы J6")
    margin = min(q - lo, hi - q)
    return dict(angle=q, margin=margin, limits=[lo, hi], blocked=J6_START_BLOCK and margin < LIMIT_BAD_DEG,
                warning=margin < LIMIT_WARN_DEG)


def require_start(joints, limits, guided=False):
    p = position(joints, limits)
    if not J6_START_BLOCK:
        return p
    if p and (p["blocked"] or (guided and p["warning"])):
        threshold = LIMIT_WARN_DEG if guided else LIMIT_BAD_DEG
        raise RuntimeError(f"Подход недоступен. Сейчас J6 {p['angle']:.2f}°, запас {p['margin']:.2f}°. "
                           f"Нужно от {threshold:g}°. Проверьте исходную позу. Не поворачивайте J6 у детали.")


class _Projection:
    """Advisory only. Replay a rigid winding offset, verifying anchors with the controller."""
    def __init__(self, ik, samples, shift):
        self.ik, self.samples, self.shift = ik, samples, shift
        self.i = self.calls = 0
        self.anchors = {len(samples) - 1, min(range(len(samples)), key=lambda i: samples[i][5]),
                        max(range(len(samples)), key=lambda i: samples[i][5])}

    def solve(self, pose, seed):
        i = self.i
        self.i += 1
        q = self.samples[i]
        projected = (*q[:5], q[5] + self.shift)
        if i % PROBE_STEP == 0 or i in self.anchors:
            self.calls += 1
            actual = self.ik(pose, seed)
            if (actual is None or len(actual) != 6 or
                    not all(abs(x-y) <= .05 for x, y in zip(actual, projected))):
                raise _Mismatch
        return projected


class _Mismatch(Exception):
    """The controller did not reproduce the estimated winding."""



class _Trace:
    """Track joint margin at every IK sample, including intermediate approach points."""

    def __init__(self, ik, start, record=False):
        self.ik = ik
        self.samples = [] if record else None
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
        if self.samples is not None:
            if len(self.samples) >= MAX_TRACE:
                self.samples = None
            else:
                self.samples.append(tuple(q))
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

    current = _Trace(ik, joints, record=limits is not None)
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
    if J6_START_BLOCK and min(joints[5] - lo, hi - joints[5]) < LIMIT_BAD_DEG and report["worst"] != "bad":
        reason = "Начальная поза J6 ближе допустимого к пределу"
        report["worst"] = "bad"
        report["issues"].insert(0, ("bad", reason))
        if report["statuses"]:
            report["statuses"][0] = ("bad", reason)
    if not current.wrap and actual["margin"] >= LIMIT_WARN_DEG:
        return report
    # Only neighbouring equivalent turns. A partial rotation changes the tool direction
    # and possibly the tip position. The physical sweep itself is never planned here.
    info["status"] = "no_fit"
    for shift in (-360, 360):
        target = float(joints[5]) + shift
        if min(target - lo, hi - target) < LIMIT_WARN_DEG:
            continue
        projection = None
        if not current.wrap and current.samples and len(current.samples) > PROBE_STEP:
            projection = _Projection(ik, current.samples, shift)
        progress["phase"] = "j6_estimate" if projection else "j6"
        alt = _Trace(projection.solve if projection else ik, (*joints[:5], target))
        try:
            other = yield from evaluate(alt)
        except _Mismatch:
            report["calls"] += projection.calls
            continue
        report["calls"] += projection.calls if projection else other["calls"]
        if not alt.complete or alt.wrap or len(other["statuses"]) != len(route) or other["worst"] == "bad":
            continue
        candidate = alt.metrics(lo, hi)
        if candidate["margin"] < LIMIT_WARN_DEG:
            continue
        if candidate["margin"] <= info.get("best", {}).get("margin", -math.inf):
            continue
        if projection:
            candidate.update(estimated=True, probes=projection.calls)
        candidate.update(shift=shift, warnings=sum(st == "warn" for st, _ in other["statuses"]))
        info.update(status="suggest", best=candidate)
    return report
