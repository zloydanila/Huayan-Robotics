"""G-code -> a toolpath in program coordinates (mm), no robot.

The subset a CAM post for a simple 3-axis mill (Grbl / "generic") writes:

  motion    G0 rapid, G1 line, G2 / G3 arc CW / CCW (I J K centre or R radius; helical: the third axis moves
            linearly along the arc), G4 dwell (P seconds)
  modes     G17 / G18 / G19 arc plane, G20 / G21 inch / mm, G90 / G91 absolute / incremental,
            G90.1 / G91.1 absolute / incremental arc centre (incremental is the default), G80 cancel motion,
            F feed (mm/min)
  machine   S speed, M3 / M4 / M5 spindle, M6 T tool change, M7 / M8 / M9 coolant, M0 / M1 pause,
            M2 / M30 end
  harmless  G54 (our zero is the UCS zero), G40, G49, G94, G61 / G64, G43 H (tool length is our TCP),
            N line numbers, ( ) and ; comments, % lines, lowercase, no spaces ("G1X10Y5F600")

Everything that would move the tool in a way this subset does not model is an ERROR (the program is not
runnable until fixed): rotary axes A B C, canned cycles G81-G89, cutter compensation G41 / G42, machine
coordinates G53, homing G28 / G30, probing G38.x, inverse-time feed G93, other work offsets G55-G59,
an arc whose start and end radius differ, a cut (G1/G2/G3) with no F given yet. Unknown words that do not
move anything are WARNINGS (listed, ignored).

Arcs are broken into straight segments with at most `arc_tol_mm` chord error, so a move is always a
polyline -- what the robot will follow (the controller's own arc move may replace it later).
"""
import math
import re
from dataclasses import dataclass, field

INCH = 25.4
ARC_RADIUS_TOL_MM = 0.05      # start / end radius of an arc may differ this much (CAM rounding)

_WORD = re.compile(r"([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))")
_PLANES = {17: ((0, 1, 2), "IJ"), 18: ((2, 0, 1), "KI"), 19: ((1, 2, 0), "JK")}   # (a, b, normal), centre letters
_HARMLESS_G = {40, 49, 54, 61, 64, 94}
_ERROR_G = {28: "G28 (уезд «домой»)", 30: "G30 (уезд «домой»)", 41: "G41 (коррекция на радиус)",
            42: "G42 (коррекция на радиус)", 53: "G53 (машинные координаты)", 93: "G93 (подача в обратном времени)",
            55: "G55 (другой ноль)", 56: "G56 (другой ноль)", 57: "G57 (другой ноль)", 58: "G58 (другой ноль)",
            59: "G59 (другой ноль)", 95: "G95 (подача на оборот)"}
_MODAL_GROUPS = ({0, 1, 2, 3, 80}, {17, 18, 19}, {20, 21}, {90, 91}, {90.1, 91.1})


class GcodeError(ValueError):
    pass


@dataclass
class Move:
    kind: str                 # "rapid" | "cut"
    pts: list                 # polyline [(x, y, z), ...] in mm, program coordinates; pts[0] = where it starts
    feed: float               # mm/min (rapid: 0 -- the robot's own rapid speed)
    line: int                 # source line number (1-based)
    arc: bool = False
    rapid_z: bool = False     # explicit Z in a rapid, even e.g. a leading G0 Z0


@dataclass
class Event:
    kind: str                 # "spindle" | "tool" | "coolant" | "pause" | "dwell" | "end"
    value: object
    line: int
    start: bool = False       # spindle: M3 / M4 (switch on) -- also when its speed is unknown (value 0, like M5)


def rpm_text(value) -> str:
    """A spindle event's speed for the operator: "12000 об/мин", or that the program gives none."""
    return f"{abs(value):.0f} об/мин" if value else "обороты в программе не заданы"


@dataclass
class Program:
    moves: list = field(default_factory=list)
    events: list = field(default_factory=list)
    errors: list = field(default_factory=list)     # (line, text): not runnable
    warnings: list = field(default_factory=list)   # (line, text): ignored
    lines: int = 0

    @property
    def ok(self):
        return not self.errors

    def bounds(self, kind=None):
        """((xmin, ymin, zmin), (xmax, ymax, zmax)) of all moves, or of one kind; None if there are none."""
        pts = [p for m in self.moves if kind in (None, m.kind) for p in m.pts]
        if not pts:
            return None
        return tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3))

    def stats(self, rapid_mm_s=50.0):
        """Lengths (mm), segments and a time estimate (s): cuts at their F, rapids at the robot's rapid speed."""
        cut = rapid = t = 0.0
        segs = 0
        for m in self.moves:
            ln = _length(m.pts)
            segs += len(m.pts) - 1
            if m.kind == "cut":
                cut += ln
                t += ln / (m.feed / 60.0)
            else:
                rapid += ln
                t += ln / rapid_mm_s
        t += sum(e.value for e in self.events if e.kind == "dwell")
        return dict(cut_mm=round(cut, 1), rapid_mm=round(rapid, 1), segments=segs, moves=len(self.moves),
                    time_s=round(t, 1))


def _length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def _arc_points(s, e, centre, plane, cw, tol, line):
    (a, b, n), _ = _PLANES[plane]
    sa, sb = s[a] - centre[a], s[b] - centre[b]
    ea, eb = e[a] - centre[a], e[b] - centre[b]
    r0, r1 = math.hypot(sa, sb), math.hypot(ea, eb)
    if not math.isfinite(r0 + r1):
        raise GcodeError("радиус дуги вне числового диапазона")
    if r0 < 1e-6:
        raise GcodeError("дуга нулевого радиуса")
    if abs(r0 - r1) > max(ARC_RADIUS_TOL_MM, 1e-3 * r0):
        raise GcodeError(f"дуга: радиус в начале {r0:.3f} мм, в конце {r1:.3f} мм -- центр задан неверно")
    t0, t1 = math.atan2(sb, sa), math.atan2(eb, ea)
    full = math.hypot(s[a] - e[a], s[b] - e[b]) < 1e-6
    sweep = t1 - t0
    if cw:
        if full:
            sweep = -2 * math.pi
        elif sweep >= 0:
            sweep -= 2 * math.pi
    else:
        if full:
            sweep = 2 * math.pi
        elif sweep <= 0:
            sweep += 2 * math.pi
    r = (r0 + r1) / 2
    step = 2 * math.acos(max(-1.0, 1 - tol / r)) if r > tol else math.pi / 2
    k = max(2 if full else 1, math.ceil(abs(sweep) / max(step, 1e-3)))
    out = [tuple(s)]
    for i in range(1, k):
        f = i / k
        ang = t0 + sweep * f
        p = [0.0, 0.0, 0.0]
        p[a] = centre[a] + r * math.cos(ang)
        p[b] = centre[b] + r * math.sin(ang)
        p[n] = s[n] + (e[n] - s[n]) * f
        out.append(tuple(p))
    out.append(tuple(e))
    return out


def _centre_from_r(s, e, radius, plane, cw):
    (a, b, _n), _ = _PLANES[plane]
    da, db = e[a] - s[a], e[b] - s[b]
    d = math.hypot(da, db)
    if d < 1e-9:
        raise GcodeError("дуга через R с совпадающими началом и концом (полный круг задают через I/J)")
    if not radius or abs(radius) < d / 2 - ARC_RADIUS_TOL_MM:
        raise GcodeError(f"дуга: радиус R{abs(radius):.3f} меньше половины хорды {d / 2:.3f} мм")
    h = math.sqrt(max(radius * radius - (d / 2) ** 2, 0.0))
    ua, ub = da / d, db / d
    na, nb = -ub, ua                                   # left of the chord
    side = -1 if cw else 1                             # R > 0 (short arc): CW -> centre on the right
    if radius < 0:
        side = -side                                   # R < 0: the long way round
    c = list(s)
    c[a] = (s[a] + e[a]) / 2 + side * h * na
    c[b] = (s[b] + e[b]) / 2 + side * h * nb
    return c


def parse(text: str, start=(0.0, 0.0, 0.0), arc_tol_mm: float = 0.01) -> Program:
    """Parse a whole program. Never raises on bad input: problems go to Program.errors / .warnings."""
    prog = Program()
    pos = list(map(float, start))
    motion, plane, scale, absolute, arc_abs, feed = None, 17, 1.0, True, False, None
    spindle_s, tool = None, 0             # modal: S and T stay set until changed ("S12000" then "M3" a line later)
    ended = False
    implicit_z = pos[2] == 0
    src = text.splitlines()
    prog.lines = len(src)
    for ln, raw in enumerate(src, 1):
        line = re.sub(r"\([^)]*\)", " ", raw)          # ( comments )
        line = line.split(";", 1)[0].strip().upper()
        if not line or line.startswith("%"):
            continue
        if ended:
            prog.warnings.append((ln, "строки после M2/M30 не выполняются"))
            break
        words = _WORD.findall(line)
        rest = _WORD.sub("", line).strip()
        if rest:
            prog.errors.append((ln, f"не удалось разобрать «{rest}»"))
            continue
        if not all(math.isfinite(float(num)) for _, num in words):
            prog.errors.append((ln, "слишком большое число"))
            continue
        vals, gs, ms = {}, [], []
        for letter, num in words:
            if letter == "G":
                gs.append(float(num))
            elif letter == "M":
                ms.append(float(num))
            else:
                vals[letter] = float(num)
        vals.pop("N", None)
        letters = [k for k, _ in words if k in "XYZIJKRFPST"]
        if len(set(letters)) != len(letters):
            prog.errors.append((ln, "повтор координаты или параметра в строке"))
            continue
        if any(not m.is_integer() for m in ms):
            prog.errors.append((ln, "дробная M-команда"))
            continue
        ms = [int(m) for m in ms]
        if any(len(group.intersection(gs)) > 1 for group in _MODAL_GROUPS):
            prog.errors.append((ln, "несовместимые G-команды в одной строке"))
            continue
        if len({3, 4, 5}.intersection(ms)) > 1:
            prog.errors.append((ln, "несовместимые команды шпинделя"))
            continue

        n_err = len(prog.errors)
        try:
            new_motion = None
            dwell = False
            for g in gs:
                if not math.isfinite(g * 10) or g * 10 != round(g * 10):
                    raise GcodeError(f"G{g:g} не поддерживается")
                gi = int(round(g * 10))               # 90.1 -> 901
                if gi in (0, 10, 20, 30):
                    new_motion = gi // 10
                elif gi == 800:
                    motion = None
                elif gi == 40:
                    dwell = True
                elif gi in (170, 180, 190):
                    plane = gi // 10
                elif gi == 200:
                    scale = INCH
                elif gi == 210:
                    scale = 1.0
                elif gi == 900:
                    absolute = True
                elif gi == 910:
                    absolute = False
                elif gi == 901:
                    arc_abs = True
                elif gi == 911:
                    arc_abs = False
                elif gi % 10 == 0 and gi // 10 in _HARMLESS_G:
                    pass
                elif gi % 10 == 0 and gi // 10 == 43:
                    pass                                   # tool length: our TCP
                elif gi % 10 == 0 and gi // 10 in _ERROR_G:
                    prog.errors.append((ln, f"{_ERROR_G[gi // 10]} не поддерживается"))
                elif 810 <= gi <= 890 or gi in (980, 990):
                    prog.errors.append((ln, f"G{g:g} (цикл сверления) не поддерживается -- выведите в CAM без циклов"))
                elif 382 <= gi <= 385:
                    prog.errors.append((ln, f"G{g:g} (щуп) не поддерживается"))
                else:
                    if gi in (100, 520, 680, 690, 920, 921, 922, 923) or any(k in vals for k in "XYZIJKR"):
                        raise GcodeError(f"G{g:g} не поддерживается")
                    prog.warnings.append((ln, f"G{g:g} -- неизвестно, пропущено"))
            if len(prog.errors) > n_err:
                continue                                   # an unsupported G on this line: do not move on it
            if any(not math.isfinite(vals[k] * scale) for k in "XYZIJKRF" if k in vals):
                raise GcodeError("число вне диапазона после перевода в мм")
            if "S" in vals:
                if vals["S"] < 0:
                    raise GcodeError("отрицательные обороты S")
                spindle_s = vals["S"]
            if "T" in vals:
                if vals["T"] < 0 or not vals["T"].is_integer():
                    raise GcodeError("номер инструмента T должен быть целым и неотрицательным")
                tool = int(vals["T"])
            for m in ms:
                if m in (3, 4):
                    if not spindle_s:
                        prog.warnings.append((ln, f"M{m} без оборотов S -- обороты шпинделя не заданы"))
                    prog.events.append(Event("spindle", (spindle_s or 0.0) * (1 if m == 3 else -1), ln, start=True))
                elif m == 5:
                    prog.events.append(Event("spindle", 0.0, ln))
                elif m == 6:
                    prog.events.append(Event("tool", tool, ln))
                elif m in (7, 8, 9):
                    prog.events.append(Event("coolant", m != 9, ln))
                elif m in (0, 1):
                    prog.events.append(Event("pause", m, ln))
                elif m in (2, 30):
                    prog.events.append(Event("end", m, ln))
                    ended = True
                else:
                    prog.warnings.append((ln, f"M{m} -- неизвестно, пропущено"))
            if "F" in vals:
                if vals["F"] <= 0:
                    raise GcodeError("подача F должна быть больше нуля")
                feed = vals["F"] * scale
            # X1e-3 otherwise becomes X1 followed by an ignored E-3.
            if "E" in vals:
                raise GcodeError("E не поддерживается. Укажите числа в десятичной записи")
            for ax in "ABCUVW":
                if ax in vals:
                    raise GcodeError(f"ось {ax} -- в 3-осевом режиме нельзя")
            if dwell:
                if vals.get("P", -1) < 0 or new_motion is not None or any(k in vals for k in "XYZ"):
                    raise GcodeError("для G4 нужен P в секундах без перемещения")
                prog.events.append(Event("dwell", vals["P"], ln))
                continue
            if new_motion is not None:
                motion = new_motion
            has_xyz = any(k in vals for k in "XYZ")
            has_arc = any(k in vals for k in "IJKR")
            if has_arc and motion not in (2, 3):
                raise GcodeError("I/J/K/R допустимы только для дуги G2/G3")
            if not has_xyz and not has_arc:
                continue
            if motion is None:
                raise GcodeError("координаты без G0/G1/G2/G3")
            end = list(pos)
            for i, ax in enumerate("XYZ"):
                if ax in vals:
                    v = vals[ax] * scale
                    end[i] = v if absolute else pos[i] + v
            if not all(math.isfinite(v) for v in end) or not math.isfinite(math.dist(pos, end)):
                raise GcodeError("перемещение вне числового диапазона")
            if implicit_z and ("Z" in vals or motion != 0 or not absolute):
                # Before the first explicit clearance, XY-only rapids have no taught
                # height. Use the first absolute G0 Z for these positioning moves.
                if absolute and motion == 0 and end[2] > 0 and prog.moves:
                    for move in prog.moves:
                        move.pts[-1] = (*move.pts[-1][:2], end[2])
                    for prev, move in zip(prog.moves, prog.moves[1:]):
                        move.pts[0] = prev.pts[-1]
                    pos[2] = end[2]
                    prog.warnings.append((ln, "начальные G0 без Z подняты на высоту первого G0 с Z"))
                implicit_z = False
            if motion == 0:
                prog.moves.append(Move("rapid", [tuple(pos), tuple(end)], 0.0, ln, rapid_z="Z" in vals))
            else:
                if feed is None:
                    raise GcodeError("рабочий ход без подачи F")
                if motion == 1:
                    prog.moves.append(Move("cut", [tuple(pos), tuple(end)], feed, ln))
                else:
                    cw = motion == 2
                    if any(k in vals and k not in _PLANES[plane][1] for k in "IJK"):
                        raise GcodeError(f"координата центра вне плоскости G{plane}")
                    if "R" in vals and any(k in vals for k in "IJK"):
                        raise GcodeError("дуга задана одновременно через R и I/J/K")
                    if "R" in vals:
                        centre = _centre_from_r(pos, end, vals["R"] * scale, plane, cw)
                    else:
                        _axes, letters = _PLANES[plane]
                        (a, b, _n) = _axes
                        if arc_abs and not all(k in vals for k in letters):
                            raise GcodeError(f"G90.1 требует обе координаты центра {letters}")
                        if not any(k in vals for k in letters):
                            raise GcodeError(f"дуга без центра ({letters[0]}/{letters[1]}) и без R")
                        centre = list(pos)
                        for axis, letter in ((a, letters[0]), (b, letters[1])):
                            off = vals.get(letter, 0.0) * scale
                            centre[axis] = off if arc_abs else pos[axis] + off
                    pts = _arc_points(pos, end, centre, plane, cw, arc_tol_mm, ln)
                    prog.moves.append(Move("cut", pts, feed, ln, arc=True))
            pos = end
        except (OverflowError, ValueError) as e:
            prog.errors.append((ln, str(e)))
    return prog


def preview_data(prog: Program, rapid_mm_s=50.0, max_points=200000) -> dict:
    """What the 3D preview needs (JSON-ready): polylines of cuts and rapids, bounds, stats, problems.
    Very long programs are thinned (every k-th point of long polylines) to stay under max_points."""
    total = sum(len(m.pts) for m in prog.moves)
    k = max(1, math.ceil(total / max_points))
    paths = []
    for m in prog.moves:
        pts = m.pts if k == 1 or len(m.pts) <= 2 else m.pts[::k] + ([m.pts[-1]] if (len(m.pts) - 1) % k else [])
        paths.append(dict(kind=m.kind, line=m.line, pts=[[round(c, 3) for c in p] for p in pts]))
    b, bc = prog.bounds(), prog.bounds("cut")
    return dict(paths=paths, bounds=b and [list(b[0]), list(b[1])], cut_bounds=bc and [list(bc[0]), list(bc[1])],
                stats=prog.stats(rapid_mm_s),
                errors=[list(e) for e in prog.errors], warnings=[list(w) for w in prog.warnings],
                events=[dict(kind=e.kind, value=e.value, line=e.line) for e in prog.events], thinned=k)
