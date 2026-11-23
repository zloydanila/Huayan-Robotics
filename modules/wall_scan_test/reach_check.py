"""Can the arm actually drive the scan? Checked BEFORE it moves.

The arm faults mid-scan (and the operator re-homes it from the pendant) for
three kinematic reasons, all visible in advance from the controller's own
inverse kinematics (HRIF_GetInverseKin -- a pure calculator, nothing moves):

  * out of reach    -- IK has no solution for a pose;
  * joint limit     -- a joint ends up at (or next to) its range end;
  * singularity     -- near one, a straight TCP line needs huge joint speeds:
                       at the scan's 100 mm/s some joint would have to turn
                       faster than its max speed (the controller faults), or
                       the IK solution jumps to another branch (wrist flip).

So the scan path (move to corner 1, then the serpentine between capture
points) is sampled every SAMPLE_MM; at every sample the joints come from IK
seeded with the previous sample's joints -- exactly the branch the arm
follows -- and three numbers are tracked: joint margin to the limits, joint
speed needed vs. the joint's max, joint jump between samples. Plus a depth
probe at every capture point: the distance hold may move the camera
+-DEPTH_MARGIN_MM towards/away from the wall, that has to be reachable too.

Pure logic: the IK is a callable passed in (ElfinArm.inverse_kin on the
robot, a fake in tests). Incremental (step()) so the service's 30 Hz loop
does a few IK calls per tick instead of stalling for a second.
"""
import math
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence

SAMPLE_MM = 10.0
WARN_SPEED_FRAC = 0.5       # needs > 50% of a joint's max speed -> warning
ERR_SPEED_FRAC = 0.9        # > 90% -> the controller will very likely fault
WARN_LIMIT_DEG = 10.0       # joint closer than this to its range end -> warning
ERR_LIMIT_DEG = 2.0
JUMP_DEG = 20.0             # a joint turning this much over one 10 mm sample = branch flip (singularity)
DEPTH_MARGIN_MM = 30.0      # distance hold may move the camera this much along the distance axis

OK, WARN, ERR = 0, 1, 2
LEVEL_NAMES = {OK: "ok", WARN: "warn", ERR: "error"}


@dataclass
class Limits:
    q_max: Sequence[float]
    q_min: Sequence[float]
    v_max: Sequence[float]      # deg/s


@dataclass
class Sample:
    pose: tuple
    speed: float                # mm/s the arm moves through this sample at
    where: str                  # human label: "путь в угол 1", "кадр 3", "кадры 3→4"
    seed: str = "prev"          # "prev" = chain from previous sample, "wp<i>" = from capture point i
    wp: Optional[int] = None    # capture point index, if this sample IS one (its joints seed depth probes)
    probe: bool = False         # depth probe: only reach / limits matter (no motion speed of its own)


def _lerp_pose(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(6))


def _dist3(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def build_samples(waypoints: List[tuple], move_speed: float, start_pose: Optional[tuple] = None,
                  start_speed: float = 30.0, dist_axis: Optional[int] = None) -> List[Sample]:
    """Samples along: start_pose -> waypoint 0 (if given), then waypoint i -> i+1; then a depth
    probe +-DEPTH_MARGIN_MM along dist_axis at every waypoint."""
    out: List[Sample] = []

    def seg(a, b, speed, where):
        n = max(1, int(math.ceil(_dist3(a, b) / SAMPLE_MM)))
        for k in range(1, n):
            out.append(Sample(_lerp_pose(a, b, k / n), speed, where))

    if start_pose is not None:
        out.append(Sample(tuple(start_pose), start_speed, "текущая поза"))
        seg(start_pose, waypoints[0], start_speed, "путь в угол 1")
    for i, wp in enumerate(waypoints):
        if i > 0:
            seg(waypoints[i - 1], wp, move_speed, f"кадры {i}→{i + 1}")
        out.append(Sample(tuple(wp), move_speed, f"кадр {i + 1}", wp=i))
    if dist_axis is not None:
        for i, wp in enumerate(waypoints):
            for sgn in (+1, -1):
                p = list(wp)
                p[dist_axis] += sgn * DEPTH_MARGIN_MM
                out.append(Sample(tuple(p), 0.0, f"кадр {i + 1}, подъезд ±{DEPTH_MARGIN_MM / 10:.0f} см",
                                  seed=f"wp{i}", probe=True))
    return out


class ReachCheck:
    def __init__(self, samples: List[Sample], limits: Limits, seed_joints: Sequence[float],
                 ik: Callable[[tuple, Sequence[float]], Optional[Sequence[float]]]):
        self.samples, self.limits, self.ik = samples, limits, ik
        self._seed0 = tuple(seed_joints)
        self._i = 0
        self._prev_q = None
        self._prev_pose = None
        self._wp_q = {}
        self.issues = []            # (level, text) -- first/worst of each kind
        self._seen = set()
        self.worst_speed_frac = 0.0
        self.min_margin_deg = float("inf")
        self.level = OK
        self._chain_broken = False

    @property
    def done(self) -> bool:
        return self._i >= len(self.samples)

    def _add(self, level, key, text):
        self.level = max(self.level, level)
        if key in self._seen:
            # keep the worse one if this kind was only a warning so far
            for k, (lv, _t, kk) in enumerate(self.issues):
                if kk == key and level > lv:
                    self.issues[k] = (level, text, key)
            return
        self._seen.add(key)
        self.issues.append((level, text, key))

    def step(self, n: int = 4) -> bool:
        """Runs up to n IK calls. True when finished."""
        L = self.limits
        while n > 0 and not self.done:
            s = self.samples[self._i]
            self._i += 1
            n -= 1
            if s.seed.startswith("wp"):
                seed = self._wp_q.get(int(s.seed[2:]))
                if seed is None:
                    continue                    # that capture point itself is unreachable -- already reported
            else:
                seed = self._prev_q if self._prev_q is not None else self._seed0
            q = self.ik(s.pose, seed)
            if q is None:
                self._add(WARN if s.probe else ERR, ("reach", s.probe),
                          f"{s.where}: рука не дотягивается" + (" (запас по глубине мал)" if s.probe else ""))
                if not s.probe:
                    self._prev_q, self._prev_pose, self._chain_broken = None, None, True
                continue
            # joint limits
            for j in range(6):
                m = min(q[j] - L.q_min[j], L.q_max[j] - q[j])
                if not s.probe:
                    self.min_margin_deg = min(self.min_margin_deg, m)
                if m < WARN_LIMIT_DEG:
                    lv = ERR if (m < ERR_LIMIT_DEG and not s.probe) else WARN
                    self._add(lv, ("limit", j), f"{s.where}: J{j + 1} в {max(m, 0):.0f}° от упора")
            if s.probe:
                continue
            # motion from the previous sample: speed needed, branch jumps
            if self._prev_q is not None and self._prev_pose is not None and s.speed > 0:
                ds = _dist3(self._prev_pose, s.pose)
                if ds > 1e-6:
                    dq = [abs(q[j] - self._prev_q[j]) for j in range(6)]
                    jmax = max(range(6), key=lambda j: dq[j])
                    if dq[jmax] > JUMP_DEG and ds <= SAMPLE_MM * 1.5:
                        self._add(ERR, ("jump", jmax), f"{s.where}: J{jmax + 1} перескакивает на {dq[jmax]:.0f}° — "
                                                       "сингулярность, контроллер встанет")
                    else:
                        frac = max(dq[j] / ds * s.speed / max(L.v_max[j], 1e-6) for j in range(6))
                        jf = max(range(6), key=lambda j: dq[j] / max(L.v_max[j], 1e-6))
                        self.worst_speed_frac = max(self.worst_speed_frac, frac)
                        if frac > WARN_SPEED_FRAC:
                            lv = ERR if frac > ERR_SPEED_FRAC else WARN
                            self._add(lv, ("speed", jf), f"{s.where}: рядом сингулярность — J{jf + 1} нужно "
                                                         f"{frac * 100:.0f}% его макс. скорости")
            self._prev_q, self._prev_pose = q, s.pose
            if s.wp is not None:
                self._wp_q[s.wp] = q
        return self.done

    def result(self) -> dict:
        issues = sorted(self.issues, key=lambda x: -x[0])
        return dict(
            done=self.done, progress=round(self._i / max(1, len(self.samples)), 2),
            level=LEVEL_NAMES[self.level],
            issues=[dict(level=LEVEL_NAMES[lv], text=t) for lv, t, _k in issues[:4]],
            more=max(0, len(issues) - 4),
            speed_pct=round(self.worst_speed_frac * 100),
            margin_deg=None if self.min_margin_deg == float("inf") else round(self.min_margin_deg),
        )


def probe_here(pose: tuple, axes: dict, speed: float, step_mm: float = SAMPLE_MM) -> List[Sample]:
    """Samples for the live 'margin' indicator while the operator jogs: step_mm both ways along each
    axis ({axis index: human name}) from the current pose, each step starting from here again --
    so they measure the local joint speed per mm in every direction the scan may move."""
    out = [Sample(tuple(pose), speed, "здесь")]
    for a, name in axes.items():
        for sgn in (+1, -1):
            p = list(pose)
            p[a] += sgn * step_mm
            out.append(Sample(tuple(p), speed, f"отсюда {name}"))
            out.append(Sample(tuple(pose), speed, "здесь"))
    return out
