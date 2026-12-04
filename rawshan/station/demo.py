"""Демо размаха и скорости робота: две точки (A, B), ход между ними по суставам (MoveJ) N раз.

Точки запоминаются там, где рука стоит (джогом или с пульта): суставы + поза кончика. Ход -- MoveJ к
суставам точки (одно и то же положение руки каждый раз, без выбора решения кинематики). На каждом
ходе меряется время, и для показа: путь кончика по прямой между точками, наибольший поворот сустава,
средняя скорость кончика и сустава.

Как пользоваться (из RawshanService):
    d = Demo(msg)
    d.set_point(arm, 1) / d.set_point(arm, 2)
    d.start(arm, cycles=3, speed=60, acc=150)     # A -> B -> A ... ; d.go(arm, 1) -- просто к точке A
    d.tick(arm)                                   # в цикле сервиса, пока d.run
    d.stop()                                      # рука уже остановлена вызывающим
    d.info()                                      # для страницы
"""
import math
import time

SPEED_DEG_S = (5.0, 200.0)    # скорость суставов, °/с: заводской потолок Elfin; верх -- по пределу контроллера
ACC_DEG_S2 = (20.0, 720.0)    # ускорение суставов, °/с² (больше предела контроллера -- код 40083)
CYCLES = (1, 50)              # ходов туда-обратно
DEFAULT = dict(speed=60.0, acc=150.0, cycles=3)
SETTLE_S = 0.3                # после отправки хода: раньше не считать «рука стоит»
GO_SPEED_DEG_S = 30.0         # одиночный ход к точке -- спокойно
GO_ACC_DEG_S2 = 100.0
NAMES = {1: "A", 2: "B"}


def _clamp(v, lim):
    return max(lim[0], min(lim[1], float(v)))


class Demo:
    def __init__(self, msg):
        self.msg = msg
        self.points = [None, None]      # dict(joints, pose)
        self.run = None                 # идущий показ
        self.last = None                # итог последнего показа
        self.robot = None               # пределы контроллера: dict(speed, acc) -- самый медленный сустав
        self.lim = dict(speed=SPEED_DEG_S, acc=ACC_DEG_S2)

    def set_robot_limits(self, vmax=None, amax=None):
        """Пределы суставов с контроллера (при подключении): верх ползунков = самый «слабый» сустав, чтобы
        MoveJ не получил отказ (40083 по ускорению). None -- не прочитано, остаётся заводской потолок."""
        sp = min(vmax) if vmax else None
        ac = min(amax) if amax else None
        self.robot = dict(speed=sp, acc=ac, speed_joints=list(vmax) if vmax else None,
                          acc_joints=list(amax) if amax else None)
        self.lim = dict(speed=(SPEED_DEG_S[0], max(SPEED_DEG_S[0], min(SPEED_DEG_S[1], sp))) if sp else SPEED_DEG_S,
                        acc=(ACC_DEG_S2[0], max(ACC_DEG_S2[0], min(ACC_DEG_S2[1], ac))) if ac else ACC_DEG_S2)
        if sp or ac:
            self.msg(f"Демо: предел контроллера -- суставы до {sp or 0:.0f}°/с, ускорение до {ac or 0:.0f}°/с²")

    # --- точки --------------------------------------------------------------------------------
    def set_point(self, arm, n=1):
        n = int(n)
        if n not in (1, 2):
            raise RuntimeError("точка 1 (A) или 2 (B)")
        self._idle(arm)
        joints = [round(float(v), 3) for v in arm.read_joint_pose()]
        pose = [round(float(v), 3) for v in arm.read_tcp_pose().as_tuple()]
        self.points[n - 1] = dict(joints=joints, pose=pose)
        self.msg(f"Демо: точка {NAMES[n]} = ({pose[0]:.0f}, {pose[1]:.0f}, {pose[2]:.0f}) мм")
        if all(self.points):
            g = self.geometry()
            self.msg(f"Демо: между A и B {g['dist_mm'] / 10:.1f} см по прямой, сильнее всего поворачивается "
                     f"J{g['joint'] + 1} -- на {g['sweep_deg']:.0f}°")

    def geometry(self):
        a, b = self.points
        dj = [abs(x - y) for x, y in zip(a["joints"], b["joints"])]
        j = max(range(6), key=lambda k: dj[k])
        return dict(dist_mm=math.dist(a["pose"][:3], b["pose"][:3]), joint=j, sweep_deg=dj[j])

    # --- ход ----------------------------------------------------------------------------------
    def go(self, arm, n=1):
        n = int(n)
        if n not in (1, 2) or self.points[n - 1] is None:
            raise RuntimeError(f"точка {NAMES.get(n, n)} не задана")
        self._idle(arm)
        self.run = dict(legs=[n - 1], k=0, speed=GO_SPEED_DEG_S, acc=GO_ACC_DEG_S2, cycles=0, t_sent=None,
                        times=[], single=True)
        self.msg(f"Демо: к точке {NAMES[n]} (по суставам, {GO_SPEED_DEG_S:.0f}°/с)")

    def start(self, arm, cycles=DEFAULT["cycles"], speed=DEFAULT["speed"], acc=DEFAULT["acc"]):
        if not all(self.points):
            raise RuntimeError("сначала задайте точки A и B")
        self._idle(arm)
        cycles = int(_clamp(cycles, CYCLES))
        speed, acc = _clamp(speed, self.lim["speed"]), _clamp(acc, self.lim["acc"])
        here = list(arm.read_joint_pose())
        legs = [] if max(abs(x - y) for x, y in zip(here, self.points[0]["joints"])) < 0.5 else [0]   # сначала в A
        for _ in range(cycles):
            legs += [1, 0]
        self.run = dict(legs=legs, k=0, speed=speed, acc=acc, cycles=cycles, t_sent=None, times=[], single=False,
                        lead=1 if legs and legs[0] == 0 and len(legs) > 2 * cycles else 0)
        g = self.geometry()
        self.msg(f"Демо: {cycles} × A↔B, суставы {speed:.0f}°/с, ускорение {acc:.0f}°/с² "
                 f"({g['dist_mm'] / 10:.0f} см, J{g['joint'] + 1} на {g['sweep_deg']:.0f}°). СТОП -- красная кнопка")

    def stop(self, reason=""):
        if self.run is None:
            return
        self._finish(interrupted=True)
        if reason:
            self.msg(f"Демо остановлено: {reason}", "warn")

    def tick(self, arm):
        r = self.run
        if r is None:
            return
        now = time.monotonic()
        if r["t_sent"] is not None:
            if now - r["t_sent"] < SETTLE_S or not arm.is_motion_done():
                return
            r["times"].append(now - r["t_sent"])
            r["k"] += 1
            r["t_sent"] = None
        if r["k"] >= len(r["legs"]):
            self._finish()
            return
        p = self.points[r["legs"][r["k"]]]
        try:
            arm.move_joints(p["joints"], r["speed"], r["acc"], pose=p["pose"])
        except Exception as e:                                  # 40083 и т. п.: показ снимается, рука стоит
            self.run = None
            try:
                arm.stop()
            except Exception:
                pass
            raise RuntimeError(f"контроллер не принял ход: {e}") from e
        r["t_sent"] = now

    def _finish(self, interrupted=False):
        r, self.run = self.run, None
        if r is None or r["single"]:
            if r is not None and not interrupted:
                self.msg(f"Демо: в точке {NAMES[r['legs'][0] + 1]}")
            return
        times = r["times"][r.get("lead", 0):]                    # подход к A не считаем
        if not times:
            return
        g = self.geometry()
        best = min(times)
        self.last = dict(legs=len(times), best_s=round(best, 2), avg_s=round(sum(times) / len(times), 2),
                         dist_mm=round(g["dist_mm"]), joint=g["joint"] + 1, sweep_deg=round(g["sweep_deg"]),
                         tip_mm_s=round(g["dist_mm"] / best), joint_deg_s=round(g["sweep_deg"] / best),
                         speed=r["speed"], acc=r["acc"], interrupted=interrupted)
        L = self.last
        self.msg(f"Демо{' прервано' if interrupted else ' готово'}: {L['legs']} ходов, лучший {L['best_s']:.2f} с -- "
                 f"кончик {L['dist_mm'] / 10:.0f} см в среднем {L['tip_mm_s']} мм/с, J{L['joint']} {L['sweep_deg']}° "
                 f"в среднем {L['joint_deg_s']}°/с")

    def _idle(self, arm):
        if self.run is not None:
            raise RuntimeError("идёт демо -- сначала СТОП")
        if arm is None:
            raise RuntimeError("сначала подключитесь")

    # --- для страницы ---------------------------------------------------------------------------
    def info(self):
        r = self.run
        return dict(
            points=[None if p is None else [round(v, 1) for v in p["pose"][:3]] for p in self.points],
            geometry=None if not all(self.points) else {k: (round(v, 1) if isinstance(v, float) else v)
                                                        for k, v in self.geometry().items()},
            run=None if r is None else dict(leg=min(r["k"] + 1, len(r["legs"])), legs=len(r["legs"]),
                                            single=r["single"], speed=r["speed"], acc=r["acc"],
                                            last_s=round(r["times"][-1], 2) if r["times"] else None),
            last=self.last, limits=dict(speed=self.lim["speed"], acc=self.lim["acc"], cycles=CYCLES), robot=self.robot,
            default=DEFAULT)
