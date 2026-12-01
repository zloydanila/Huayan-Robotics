"""Tool pick-up / return at a taught spot (QuickLink), for docs/quicklink.md's "tool from a rack".

Teaching, once per slot: jog the arm so the changer is 5-10 cm straight above / in front of the
tool's plate and press "approach"; then jog slowly down until the pins sit in the plate WITHOUT
pressing, and press "dock". The two flange poses are kept in tool_slots.json (this robot's
place, like a calibration -- not in git).

Pick:   approach -> straight to dock (slow) -> lock -> check locked -> straight back to approach
Return: approach -> straight to dock (slow) -> unlock -> check open -> straight back to approach
If the lock does not close at the dock, it is opened again and the arm backs off to the approach
pose empty; if it does not open, the arm backs off WITH the tool and says so.

Pure logic here (poses, checks, the list of steps); rawshan/station/service.py runs the steps with its
usual guards (STOP, lost page, the controller's IK check of the route).
"""
import json
import math
import os
from typing import Optional

from rawshan.core.paths import calib_file

SLOTS_FILE = calib_file("tool_slots.json")     # taught slots of this robot place: not in git
N_SLOTS = 3

APPROACH_SPEED_MM_S = 30.0     # free air to / from the approach pose
DOCK_SPEED_MM_S = 10.0         # the last straight bit into the plate and out of it
MIN_DOCK_MM = 20.0             # approach must be at least this far from dock (room to come in straight)
MAX_DOCK_MM = 200.0            # ... and not farther (the straight bit is slow and blind)
MIN_RISE_MM = 15.0             # approach must be at least this much HIGHER than dock (base Z): the slow bit goes
                               # DOWN into the plate, never in from the side or from below
START_NEAR_MM = 150.0          # pick / place starts only with the flange this close to the approach point: the
                               # first move is a straight line, and IK knows joints, not the table or the rack
START_BELOW_MM = 20.0          # ... and not lower than the approach point by more than this (from below the
                               # straight line comes up through the rack)
PAUSE_TEXT = "стою над инструментом -- проверьте и нажмите «Продолжить»"
MAX_TEACH_ROT_DEG = 2.0        # approach and dock: the same tool orientation (a straight move in)


class TeachError(ValueError):
    """Shown to the operator as is."""


def _rot(rx, ry, rz):
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    # R = Rz Ry Rx (Elfin's fixed-axis X, Y, Z; checked against the controller in hand_eye/collect.py)
    return [[cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa],
            [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa],
            [-sb, cb * sa, cb * ca]]


def rotation_diff_deg(p, q) -> float:
    A, B = _rot(*p[3:6]), _rot(*q[3:6])
    tr = sum(A[k][i] * B[k][i] for i in range(3) for k in range(3))     # trace(A^T B)
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def load(path: str = None) -> dict:
    """{slot (int): {"approach": pose | None, "dock": pose | None, "name": str}}"""
    path = path or SLOTS_FILE
    try:
        with open(path, encoding="utf-8") as f:
            raw = json.load(f)
    except (OSError, ValueError):
        raw = {}
    out = {}
    for n in range(1, N_SLOTS + 1):
        s = raw.get(str(n), {})
        out[n] = dict(approach=s.get("approach"), dock=s.get("dock"), name=s.get("name", f"гнездо {n}"))
    return out


def save(slots: dict, path: str = None):
    path = path or SLOTS_FILE
    with open(path, "w", encoding="utf-8") as f:
        json.dump({str(n): s for n, s in slots.items()}, f, indent=2, ensure_ascii=False)


def check_slot(slot: dict) -> Optional[str]:
    """None if the slot can be used, else why not (operator text)."""
    a, d = slot.get("approach"), slot.get("dock")
    if a is None or d is None:
        return "не обучено: нужны обе точки -- «подход» и «стыковка»"
    dist = math.dist(a[:3], d[:3])
    if dist < MIN_DOCK_MM:
        return f"подход всего в {dist:.0f} мм от стыковки -- отведите подход на 5-10 см"
    if dist > MAX_DOCK_MM:
        return f"подход в {dist / 10:.0f} см от стыковки -- больше {MAX_DOCK_MM / 10:.0f} см, подведите ближе"
    rise = a[2] - d[2]
    if rise < MIN_RISE_MM:
        return (f"подход не выше стыковки (выше на {rise:.0f} мм, нужно от {MIN_RISE_MM:.0f}) -- рука входила бы в "
                "стыковку сбоку или снизу: запомните подход, подняв руку из стыковки строго вверх на 5-10 см")
    rot = rotation_diff_deg(a, d)
    if rot > MAX_TEACH_ROT_DEG:
        return (f"между подходом и стыковкой рука повёрнута на {rot:.1f}° -- последний участок должен быть "
                f"прямым: запомните обе точки с одной ориентацией (допуск {MAX_TEACH_ROT_DEG:.0f}°)")
    return None


def start_check(slot: dict, pose) -> Optional[str]:
    """None if a pick / place may start with the flange at `pose`, else why not (operator text). The move to
    the approach point is a straight line through whatever is in between -- only from near and not from below."""
    a = slot.get("approach")
    if a is None or pose is None:
        return None                      # an untaught slot: check_slot says so
    far = math.dist(pose[:3], a[:3])
    if far > START_NEAR_MM:
        return (f"рука в {far / 10:.0f} см от точки подхода -- к инструменту едем по прямой только с "
                f"{START_NEAR_MM / 10:.0f} см: подведите руку пультом над гнездо")
    below = a[2] - pose[2]
    if below > START_BELOW_MM:
        return (f"рука на {below / 10:.0f} см ниже точки подхода -- по прямой снизу можно задеть держатель: "
                "поднимите руку пультом")
    return None


def teach(slots: dict, n: int, which: str, pose) -> dict:
    """Store the current flange pose as slot n's 'approach' or 'dock'. Returns the slot."""
    if n not in slots:
        raise TeachError(f"нет гнезда {n}")
    if which not in ("approach", "dock"):
        raise TeachError("точка -- «подход» или «стыковка»")
    slots[n][which] = [round(float(v), 3) for v in pose[:6]]
    return slots[n]


def steps(slot: dict, op: str):
    """The sequence for op 'pick' / 'place': list of (kind, arg, label):
    ('move', (pose, speed), text) | ('lock', None, text) | ('unlock', None, text)
    | ('expect', True/False, text) -- the lock must read locked / open here
    | ('pause', None, text) -- stand still until the operator presses «Продолжить»."""
    why = check_slot(slot)
    if why:
        raise TeachError(why)
    a, d = tuple(slot["approach"]), tuple(slot["dock"])
    if op == "pick":
        return [("move", (a, APPROACH_SPEED_MM_S), "к точке подхода"),
                ("pause", None, PAUSE_TEXT),
                ("move", (d, DOCK_SPEED_MM_S), "медленно в стыковку"),
                ("lock", None, "закрываю замок"),
                ("expect", True, "проверка: замок закрыт"),
                ("move", (a, DOCK_SPEED_MM_S), "медленно назад с инструментом")]
    if op == "place":
        return [("move", (a, APPROACH_SPEED_MM_S), "к точке подхода"),
                ("pause", None, PAUSE_TEXT),
                ("move", (d, DOCK_SPEED_MM_S), "медленно в стыковку"),
                ("unlock", None, "открываю замок"),
                ("expect", False, "проверка: замок открыт"),
                ("move", (a, DOCK_SPEED_MM_S), "медленно назад, пустой")]
    raise TeachError(f"неизвестная операция {op}")


def recovery(slot: dict, op: str):
    """What to do when the lock didn't do its job at the dock: pick -> open again and back off empty;
    place -> back off (the tool stays on the arm)."""
    a = tuple(slot["approach"])
    if op == "pick":
        return [("unlock", None, "замок не закрылся -- открываю обратно"),
                ("move", (a, DOCK_SPEED_MM_S), "назад, пустой")]
    return [("move", (a, DOCK_SPEED_MM_S), "замок не открылся -- назад, инструмент остаётся на руке")]
