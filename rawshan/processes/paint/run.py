"""Покраска: план распыления (spray_path.SprayPlan) -> очередь MoveL контроллера + когда открыть / закрыть
клапан пистолета. Как фрезеровка (processes/milling/stream.py): команды подкладываются в очередь
контроллера наперёд, стыки скругляются, рука не встаёт в каждой точке.

Позы -- фланца в базе (TCP контроллера нулевой, как у фрезеровки): поза пистолета (сопло, ось, факел) x
обратное крепление пистолета на фланце T_flange_gun. Скорость команды -- фланца: на прямом ходе она равна
скорости сопла, при повороте кисти фланец идёт быстрее / медленнее -- скорость пересчитана так, чтобы время
отрезка было тем, что задал план (от него зависит плёнка).

Клапан (docs/tool_io.md):
  * открыть -- в точке, где начинается распыл (за spray_past_edge_mm до детали), закрыть -- где кончается;
  * с опережением open_lead_mm / close_lead_mm: краска выходит не сразу после клапана;
  * два способа (что работает на нашем контроллере -- проверить пробой, docs/tool_io.md п. 5):
      "pose"   -- станция смотрит, какая команда идёт и где фланец, и включает выход сама (SetBoxDO):
                  ошибка ~ скорость x такт станции (250 мм/с x 33 мс ~ 8 мм), зато ничего неизвестного;
      "target" -- HRIF_SetIOBeforeTarget перед командой, в конце которой переключение: контроллер включит
                  выход сам за N мм до её конца (точно; к какой команде он привязывается -- не проверено).
Прогон в воздухе (air) клапан не трогает никогда.
"""
import math

import numpy as np

from rawshan.scan.object.geometry import flange_pose_for

ACC_MM_S2 = 1000.0          # как у фрезеровки (на меньшем рука дёргается на коротких отрезках)
BLEND_MM = 5.0              # скругление стыков; не больше 0,4 длины соседних команд
SAFE_ABOVE_MM = 80.0        # подход / уход: сопло выше самой высокой точки пути на столько
APPROACH_MM_S = 60.0        # подход к первой точке и уход
MIN_MM_S, MAX_MM_S = 5.0, 800.0


def gun_T(pos, axis, fan) -> np.ndarray:
    """T_base_gun: z = ось распыления, x = факел, начало = сопло (как spray_path.Waypoint.T)."""
    z = np.asarray(axis, float) / np.linalg.norm(axis)
    x = np.asarray(fan, float) - z * float(np.asarray(fan, float) @ z)
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, pos
    return T


def build(plan, T_flange_gun, current_flange_pose, air: bool = False, standoff_extra_mm: float = 0.0,
          open_lead_mm: float = 0.0, close_lead_mm: float = 0.0):
    """-> (cmds, events).

    cmds: [dict(kind="L", to=поза фланца, speed мм/с, radius мм, length мм (сопла), wp=индекс точки плана
           или -1 (подход / уход), spray=распыл на этом отрезке)]
    events: [dict(cmd=индекс команды, в КОНЦЕ которой переключение (-1: в самом начале), on=bool,
                  at=xyz фланца там, lead=мм -- раньше на столько)]
      -- пустой в прогоне в воздухе.
    standoff_extra_mm: весь путь дальше от детали по оси пистолета (прогон в воздухе подальше)."""
    X = np.asarray(T_flange_gun, float)
    w = plan.waypoints
    if not w:
        return [], []

    def pos_of(x):
        return np.asarray(x.pos, float) - np.asarray(x.axis, float) * standoff_extra_mm

    gun = [gun_T(pos_of(x), x.axis, x.fan) for x in w]
    flange = [flange_pose_for(T, X) for T in gun]
    top = max(float(p[2]) for p in (pos_of(x) for x in w)) + SAFE_ABOVE_MM

    def lifted(i):
        """Over waypoint i at the safe height: the gun as it is there, or turned straight down (the shortest turn) --
        whichever puts the flange nearer the arm's base. A gun lying sideways on the far side of the part has
        its flange 38 cm farther out; lifted as it is, that can be out of the arm's reach (the simulation,
        2026-12-07: 1.36 m)."""
        out = []
        for down in (False, True):
            T = gun[i].copy()
            if down:                                       # the shortest turn of the gun's axis to straight down
                a, b = T[:3, 2], np.array([0.0, 0.0, -1.0])
                v, c = np.cross(a, b), float(a @ b)
                if c < -0.999:                             # pointing up: nothing sensible to turn to
                    continue
                K = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
                T[:3, :3] = (np.eye(3) + K + K @ K / (1.0 + c)) @ T[:3, :3]
            T[2, 3] = max(T[2, 3], top)
            out.append(flange_pose_for(T, X))
        if len(out) > 1 and math.hypot(*out[1][:3]) < math.hypot(*out[0][:3]) - 1.0:
            return out[1]
        return out[0]

    cmds = []
    cur = [float(v) for v in current_flange_pose[:6]]
    first_up = lifted(0)
    above_here = cur[:2] + [max(cur[2], first_up[2])] + cur[3:6]
    prev = cur
    for k, q in enumerate((above_here, first_up, flange[0])):
        d = math.dist(prev[:3], q[:3])
        if d < 0.01:                                       # уже там -- нулевую команду не шлём
            continue
        cmds.append(dict(kind="L", to=_r(q), speed=APPROACH_MM_S, length=d, wp=0 if k == 2 else -1, spray=False))
        prev = q
    first_wp_cmd = len(cmds) - 1                           # -1: рука уже в первой точке
    for i in range(1, len(w)):
        a, b = w[i - 1], w[i]
        dn = float(np.linalg.norm(pos_of(b) - pos_of(a)))
        df = math.dist(flange[i - 1][:3], flange[i][:3])
        if dn < 0.01 and df < 0.01:
            continue
        v = b.speed * (df / dn) if dn > 0.5 else b.speed
        cmds.append(dict(kind="L", to=_r(flange[i]), speed=float(np.clip(v, MIN_MM_S, MAX_MM_S)), length=max(dn, df),
                         wp=i, spray=bool(b.spray) and not air))
    last_up = lifted(len(w) - 1)
    cmds.append(dict(kind="L", to=_r(last_up), speed=APPROACH_MM_S, length=math.dist(flange[-1][:3], last_up[:3]),
                     wp=-1, spray=False))
    for i, c in enumerate(cmds):          # скругление: 0 в конце и на стыке подхода / начала распыла не нужно
        nxt = cmds[i + 1] if i + 1 < len(cmds) else None
        c["radius"] = 0.0 if nxt is None or c["wp"] < 0 else round(min(BLEND_MM, 0.4 * c["length"], 0.4 * nxt["length"]), 2)
    events = []
    if not air:
        on = False
        for k in range(first_wp_cmd, len(cmds)):
            nxt = cmds[k + 1]["spray"] if k + 1 < len(cmds) else False
            at = list(cmds[k]["to"][:3]) if k >= 0 else cur[:3]
            if nxt and not on:
                events.append(dict(cmd=k, on=True, at=at, lead=float(open_lead_mm)))
                on = True
            elif on and not nxt:
                events.append(dict(cmd=k, on=False, at=at, lead=float(close_lead_mm)))
                on = False
    return cmds, events


def _r(p):
    return tuple(round(float(v), 4) for v in p[:6])


def route(cmds):
    """Для проверки через IK (motion/arm_route.route_check): [(поза фланца, скорость, подпись)]."""
    return [(c["to"], c["speed"], "распыл" if c["spray"] else ("подход" if c["wp"] < 0 else "ход")) for c in cmds]


def duration_s(cmds) -> float:
    return sum(c["length"] / max(c["speed"], 1e-6) for c in cmds)
