"""Painting car parts as a station process.

The chain: «Скан детали» (rawshan/scan/object, the station's job) -> «Траектория» (spray_path.plan_for_scan
over the scan's model.ply, in a background thread: a few seconds of numpy, no controller) -> «Проверить»
(the whole queue of flange poses through the controller's inverse kinematics, from idle_tick like the
milling check) -> «Прогон в воздухе» (the same queue, the valve never opens, optionally farther from the
part) -> «Покрасить» (the valve opens and closes along the strokes).

The run is the station's job in phase "stream" (the station's STOP, heartbeat, fault handling apply): the
process feeds MoveL commands into the controller's queue ahead (run.py builds them) and switches the spray
valve (hw/tool/actuators: a box DO, docs/tool_io.md) -- by the flange's position ("pose") or armed in the
controller ahead of the move's end ("target"). Every way a job ends closes the valve (the station: ToolIO.
all_off in _park_scan and when no job runs); the valve must be normally closed and cut by the E-stop in
hardware anyway.

Not checked on the robot: all of it. Before the first real paint: the air run, then water / a test panel.
"""
import json
import math
import os
import threading
import time

from types import SimpleNamespace

import numpy as np

from rawshan.core import paths as _paths
from rawshan.processes.base import Process
from rawshan.processes.paint import run as R
from rawshan.processes.paint import spray_path as SP
from rawshan.processes.paint import verify as _V

VERIFY_JOB = _V.verify_job           # the worker-process body (tests put a stand-in here)

CHECK_CALLS_PER_TICK = 20
STREAM_AHEAD = 30                    # commands in the controller's queue ahead
TICK_S = 0.035                       # the station's tick (camera frames): the "pose" valve mode is this late
IO_MODES = ("pose", "target")
DEFAULT_STORE = dict(gun_tcp=[0.0, 0.0, 200.0, 0.0, 0.0, 0.0],   # nozzle on the flange (mm, deg): NOT measured
                     open_lead_mm=15.0, close_lead_mm=10.0, io_mode="pose", settings={})
SETTING_ARGS = dict(standoff="standoff_mm", fan="fan_width_mm", overlap="overlap", speed="speed_mm_s",
                    flow="flow_ml_min")


def c_label(c) -> str:
    return "распыл" if c["spray"] else ("подход" if c["wp"] < 0 else "ход")


def _scan_time(name: str) -> str:
    """data/objects/<YYYYmmdd_HHMMSS> -> 'YYYY-mm-dd HH:MM' (the name as is if it is not a time)."""
    try:
        return time.strftime("%Y-%m-%d %H:%M", time.strptime(name, "%Y%m%d_%H%M%S"))
    except ValueError:
        return name


def _table_newer(folder: str) -> bool:
    """The table was taught again after this scan: the part may have been moved / another one put there."""
    from rawshan.scan.object import table as TBL
    try:
        return os.path.getmtime(TBL.TABLE_FILE) > os.path.getmtime(os.path.join(folder, "model.ply")) + 1.0
    except OSError:
        return False


def store_file():
    return _paths.calib_file("paint.json")         # learnt at this robot place: not in git


def _T(pose6):
    from rawshan.calib.collect import pose_to_T
    return pose_to_T(pose6)


class PaintProcess(Process):
    name = "paint"
    title = "Покраска деталей"
    summary = "Детали машин: скан детали со всех сторон → траектория распыления → проверка → прогон в воздухе → покраска"
    ready = False
    uses_wall_scan = False
    uses_object_scan = True
    commands = {
        "paint_gun": {"x", "y", "z", "rx", "ry", "rz", "open_lead", "close_lead", "io_mode"},
        "paint_settings": {"standoff", "fan", "overlap", "speed", "flow", "film"},
        "paint_plan": {"scan"},              # "" = the last object scan with a model
        "paint_check": {"away"},
        "paint_check_cancel": set(),
        "paint_run": {"air", "away", "verify", "resume"},   # air 1: the valve stays closed; away mm: the path
                                             # farther off; verify 0: no part check (air run only); resume 1:
                                             # from the stripe where the last run stopped
        "paint_pause": set(),
        "paint_continue": set(),
        "paint_speed": {"pct"},              # the override for the AIR run (painting is always 100 %)
    }

    def __init__(self, station):
        super().__init__(station)
        self._store = self._load_store()
        self.plan = None                     # SprayPlan
        self.plan_info = None                # dict(scan, stats, at)
        self._planning = None                # dict(thread, result, error, scan, t0)
        self._job = None                     # the IK check running from idle_tick
        self.check = None                    # dict(key, worst, counts, issues, ...)
        self._speed_pct = 30
        self._collide = None                 # dict(thread, result, error): the body check next to the IK one
        self._progress = None                # dict(plan, wp, stripe): where the last run got to (resume)
        self._journal = None                 # path of the run journal being written

    # --- settings ---------------------------------------------------------------------------------------

    def _load_store(self):
        d = json.loads(json.dumps(DEFAULT_STORE))
        try:
            with open(store_file(), encoding="utf-8") as f:
                d.update(json.load(f))
        except (OSError, ValueError):
            pass
        return d

    def _save_store(self, updated):
        with open(store_file(), "w", encoding="utf-8") as f:
            json.dump(updated, f, indent=1, ensure_ascii=False, allow_nan=False)
        self._store = updated

    def _require_idle_plan(self):
        if self._planning is not None or self._job is not None or self._run_job() is not None:
            raise RuntimeError("дождитесь завершения расчёта, проверки или прогона")

    def _discard_plan(self):
        self.plan = self.plan_info = self.check = self._progress = None

    def settings(self) -> SP.SpraySettings:
        s = SP.SpraySettings()
        for k, v in self._store.get("settings", {}).items():
            if k in s.__dataclass_fields__:
                setattr(s, k, float(v))
        return s

    def T_flange_gun(self):
        return _T(self._store["gun_tcp"])

    def cmd_paint_gun(self, x=None, y=None, z=None, rx=None, ry=None, rz=None, open_lead=None, close_lead=None,
                      io_mode=None):
        self._require_idle_plan()
        g = list(self._store["gun_tcp"])
        for i, v in enumerate((x, y, z, rx, ry, rz)):
            if v is not None:
                g[i] = float(v)
        if not all(map(math.isfinite, g)) or math.dist(g[:3], (0, 0, 0)) > 600:
            raise RuntimeError("сопло дальше 60 см от фланца? проверьте числа (мм)")
        updated = dict(self._store, gun_tcp=g)
        for key, v in (("open_lead_mm", open_lead), ("close_lead_mm", close_lead)):
            if v is not None:
                if not 0 <= float(v) <= 200:
                    raise RuntimeError("опережение клапана: 0…200 мм")
                updated[key] = float(v)
        if io_mode is not None:
            if io_mode not in IO_MODES:
                raise RuntimeError(f"способ включения клапана: {' / '.join(IO_MODES)}")
            updated["io_mode"] = io_mode
        moved = g != self._store["gun_tcp"]
        self._save_store(updated)
        self.check = None
        if moved:
            self._discard_plan()
        self.st._msg(f"Пистолет: сопло {g[0]:.0f}, {g[1]:.0f}, {g[2]:.0f} мм от фланца, углы {g[3]:.0f}/{g[4]:.0f}/{g[5]:.0f}°; "
                     f"клапан открыть за {self._store['open_lead_mm']:.0f} мм, закрыть за {self._store['close_lead_mm']:.0f} мм "
                     f"({self._store['io_mode']})")

    def cmd_paint_settings(self, standoff=None, fan=None, overlap=None, speed=None, flow=None, film=None):
        self._require_idle_plan()
        st = dict(self._store.get("settings", {}))
        s = self.settings()
        lim = dict(standoff=(80, 400), fan=(30, 500), overlap=(0.0, 0.9), speed=(20, 800), flow=(10, 1000))
        for arg, val in (("standoff", standoff), ("fan", fan), ("overlap", overlap), ("speed", speed), ("flow", flow)):
            if val is None:
                continue
            lo, hi = lim[arg]
            if not lo <= float(val) <= hi:
                raise RuntimeError(f"{arg}: {lo}…{hi}")
            st[SETTING_ARGS[arg]] = float(val)
            setattr(s, SETTING_ARGS[arg], float(val))
        if film is not None:
            if not math.isfinite(float(film)) or float(film) <= 0:
                raise RuntimeError("толщина плёнки должна быть положительной")
            v = s.speed_for_film(float(film))
            if not 20 <= v <= 800:
                raise RuntimeError(f"для {film} мкм нужна скорость {v:.0f} мм/с -- вне 20…800")
            st["speed_mm_s"] = round(v, 1)
        previous = self.settings()
        self._save_store(dict(self._store, settings=st))
        s = self.settings()
        if s != previous:
            self._discard_plan()
        self.st._msg(f"Распыл: {s.standoff_mm:.0f} мм от детали, факел {s.fan_width_mm:.0f} мм, перекрытие "
                     f"{s.overlap * 100:.0f} %, {s.speed_mm_s:.0f} мм/с -> плёнка ~{s.wet_film_um():.0f} мкм. "
                     "Траекторию постройте заново")

    # --- the plan (background thread) -------------------------------------------------------------------

    def _scan_folder(self, scan: str) -> str:
        from rawshan.scan.object import store
        base = store.OBJECTS_DIR
        if scan:
            if "/" in scan or "\\" in scan or scan.startswith("."):
                raise RuntimeError("имя скана -- папка в data/objects")
            d = os.path.join(base, scan)
            if not os.path.isfile(os.path.join(d, "model.ply")):
                raise RuntimeError(f"в скане {scan} нет model.ply")
            return d
        try:
            names = sorted(os.listdir(base), reverse=True)
        except OSError:
            names = []
        for n in names:
            if os.path.isfile(os.path.join(base, n, "model.ply")):
                return os.path.join(base, n)
        raise RuntimeError("нет ни одного скана детали -- сначала «Скан детали»")

    def cmd_paint_plan(self, scan=""):
        self._require_idle_plan()
        self._discard_plan()
        folder = self._scan_folder(str(scan or ""))
        s = self.settings()
        from rawshan.scan.object import table as TBL
        table = TBL.load()
        job = dict(scan=os.path.basename(folder), t0=time.monotonic(), result=None, error=None,
                   table_newer=_table_newer(folder), gun_tcp=list(self._store["gun_tcp"]))
        from rawshan.processes.paint import collide as CL
        # the planner holds the gun so that the body + camera on the flange keep off the table and the part
        fit = CL.planner_fit(self._store, self._flange_depth(), table)

        def work():
            try:
                job["result"] = SP.plan_for_scan(folder, s, table=table, fit=fit)
            except Exception as e:           # reported from idle_tick (this thread must not touch the station)
                job["error"] = e
        job["thread"] = threading.Thread(target=work, name="paint-plan", daemon=True)
        self._planning = job
        job["thread"].start()
        self.st._msg(f"Считаю траекторию по скану {job['scan']}…")

    def _plan_tick(self) -> bool:
        j = self._planning
        if j is None or j["thread"].is_alive():
            return j is not None
        self._planning = None
        if j["error"] is not None:
            self.st._msg(f"Траектория не построена: {j['error']}", "warn")
            return True
        self.plan = j["result"]
        self.check = None
        self._progress = None
        st = self.plan.stats()
        self.plan_info = dict(scan=j["scan"], stats=st, at=time.strftime("%Y-%m-%d %H:%M:%S"),
                              seconds=round(time.monotonic() - j["t0"], 1), source=getattr(self.plan, "source", "cloud"),
                              scan_at=_scan_time(j["scan"]), table_newer=j.get("table_newer", False),
                              gun_tcp=j.get("gun_tcp"))
        w = st["warnings"]
        extra = "".join(f", {t}: {w[k]}" for k, t in (("near_part", "сопло близко к детали"),
                                                      ("over_incidence", "косой угол"),
                                                      ("body_blocked", "корпус у стола/детали, не обойти")) if w.get(k))
        if j.get("table_newer"):
            self.st._msg(f"Стол перезапомнен ПОСЛЕ скана {j['scan']}: деталь могли переложить -- лучше снять её заново",
                         "warn")
        self.st._msg(f"Траектория по скану {j['scan']} ({'по сетке' if self.plan_info['source'] == 'mesh' else 'по облаку'}): "
                     f"{st['patches']} участков, {st['stripes']} полос, "
                     f"{st['time_s']:.0f} с, краски ~{st['paint_ml']:.0f} мл, плёнка ~{st['wet_film_um']:.0f} мкм{extra}. "
                     "Дальше «Проверить»", "warn" if extra else "info")
        if w.get("turned_for_body"):
            held = [p.hold for p in self.plan.patches if p.stripes and p.hold and p.hold != "полосы вдоль"]
            self.st._msg(f"Чтобы камера и корпус на фланце не задели стол и деталь, на {len(held)} участках из "
                         f"{st['patches']} пистолет держится иначе: {'; '.join(held)}")
        return True

    # --- the check through the controller's IK ----------------------------------------------------------

    def _need_arm(self):
        if self.st.arm is None:
            raise RuntimeError("подключите робота")

    def _key(self, away):
        return (id(self.plan), tuple(self._store["gun_tcp"]), float(away))

    def _build(self, air, away, from_wp: int = 0):
        """The run's commands from where the arm is now; from_wp > 0: only the plan from that waypoint on
        (resume: the start of a stripe) -- cmds' "wp" stay the plan's own indices."""
        pose = self.st.arm.read_tcp_pose().as_tuple()
        plan = self.plan if from_wp <= 0 else SimpleNamespace(waypoints=self.plan.waypoints[from_wp:])
        cmds, events = R.build(plan, self.T_flange_gun(), pose, air=air, standoff_extra_mm=away,
                               open_lead_mm=self._store["open_lead_mm"], close_lead_mm=self._store["close_lead_mm"])
        if from_wp > 0:
            for c in cmds:
                if c["wp"] >= 0:
                    c["wp"] += from_wp
        return cmds, events

    def _stripe_start(self, wp: int) -> int:
        """The first waypoint of the stripe wp is on (with its lead-in): a resume repaints the whole stripe
        from its start, never opens the valve in the middle of one (a spot of double film)."""
        w = self.plan.waypoints
        wp = int(max(0, min(wp, len(w) - 1)))
        key = (w[wp].patch, w[wp].stripe)
        if w[wp].stripe < 0:
            return wp
        while wp > 0 and (w[wp - 1].patch, w[wp - 1].stripe) == key:
            wp -= 1
        return wp

    def _quick_check(self, start, cmds, upto: int = None):
        """A resume path is new: the body against the part / table for all of it, the controller's IK for the
        approach (up to the plan's first point + one). Raises RuntimeError with why not."""
        from rawshan.motion.arm_route import route_check
        rep = self._checker().check_route(start, [c["to"] for c in cmds], [c_label(c) for c in cmds])
        if not rep["ok"]:
            raise RuntimeError("путь продолжения задевает: " + rep["issues"][0][1])
        arm = self.st.arm
        if not hasattr(arm, "inverse_kin"):
            return
        n = upto if upto is not None else next((i + 2 for i, c in enumerate(cmds) if c["wp"] >= 0), len(cmds))
        zero = (0.0,) * 6
        job = route_check(R.route(cmds[:n]), lambda p, seed: arm.inverse_kin(p, seed, zero), start,
                          arm.read_joint_pose(), self.st._joint_limits, self.st._joint_vmax, self.st._space,
                          step_mm=20.0)
        try:
            while True:
                next(job)
        except StopIteration as stop:
            r = stop.value or {}
        if r.get("worst") == "bad":
            raise RuntimeError("подход для продолжения не проходит по кинематике: " +
                               "; ".join(t for k, t in r.get("issues", []) if k == "bad")[:200])

    def cmd_paint_check(self, away=0.0):
        from rawshan.motion.arm_route import route_check
        self._require_idle_plan()
        away = self._away(away)
        if self.plan is None:
            raise RuntimeError("сначала «Траектория»")
        self._need_arm()
        if self.st._scan is not None:
            raise RuntimeError("рука занята")
        arm = self.st.arm
        cmds, _ = self._build(True, away)
        start = arm.read_tcp_pose().as_tuple()
        zero = (0.0,) * 6
        job = route_check(R.route(cmds), lambda p, seed: arm.inverse_kin(p, seed, zero), start, arm.read_joint_pose(),
                          self.st._joint_limits, self.st._joint_vmax, self.st._space, step_mm=20.0)
        self._job = dict(job=job, done=0, total=0, t0=time.monotonic(), key=self._key(away), n=len(cmds), away=away,
                         ik=None)
        self.check = None
        self._start_collide(start, cmds)
        self.st._msg(f"Проверяю траекторию через кинематику контроллера и корпус пистолета/камеры против детали и "
                     f"стола: {len(cmds)} точек (рука не двигается)")

    # --- the body check (collide.py): a thread next to the IK check -------------------------------------

    @staticmethod
    def _flange_depth():
        """T_flange_depth of this robot's hand-eye (where the camera hangs on the flange), None without one."""
        try:
            from rawshan.calib import to_base as TB
            from rawshan.scan.object.geometry import flange_depth
            cal = TB.calibration()
            return None if cal is None else flange_depth(cal)
        except Exception:
            return None

    def _checker(self):
        from rawshan.processes.paint import collide as CL
        from rawshan.scan.object import table as TBL
        return CL.Checker(CL.flange_segments(self._store, self._flange_depth()), self.plan.points, TBL.load())

    def _start_collide(self, start, cmds):
        job = dict(result=None, error=None)
        poses = [c["to"] for c in cmds]
        labels = [c_label(c) for c in cmds]

        def work():
            try:
                job["result"] = self._checker().check_route(start, poses, labels)
            except Exception as e:           # reported from idle_tick
                job["error"] = e
        job["thread"] = threading.Thread(target=work, name="paint-collide", daemon=True)
        self._collide = job
        job["thread"].start()

    def cmd_paint_check_cancel(self):
        if self._job is not None:
            self._job = None
            self._collide = None
            self.st._msg("Проверка остановлена")

    def _check_tick(self) -> bool:
        j = self._job
        if j is None:
            return False
        try:
            # A second next() on the exhausted IK generator loses its return value
            # while we wait for the body check to finish.
            if j["ik"] is None:
                for _ in range(CHECK_CALLS_PER_TICK):
                    j["done"], j["total"] = next(j["job"])
        except StopIteration as stop:
            j["ik"] = stop.value or {}
        except Exception as e:     # a failed calculation is not a robot fault: the arm is not moving for it
            self._job = None
            self._collide = None
            self.st._msg(f"Проверка прервана: {e}", "warn")
            return True
        if j["ik"] is None:
            return True
        col = self._collide
        if col is not None and col["thread"].is_alive():
            return True                                   # the IK part is done, the body check still runs
        self._job = None
        self._collide = None
        if True:
            rep = j["ik"]
            counts = dict(ok=0, warn=0, bad=0)
            for st, _why in rep.get("statuses", []):
                counts[st] = counts.get(st, 0) + 1
            issues = list(rep.get("issues", []))
            ik = dict(counts=dict(counts), issues=issues[:8])      # the arm's own part (IK, limits, singularities)
            worst = rep.get("worst", "bad")
            body = None
            if col is None or col["error"] is not None:
                worst = "bad"
                issues.insert(0, ("bad", f"проверка корпуса пистолета не удалась: {col and col['error']}"))
            else:
                body = col["result"]
                if not body["ok"]:
                    worst = "bad"
                    counts["bad"] += len(body["issues"])
                    issues = [("bad", t) for _k, t in body["issues"]] + issues
            self.check = dict(key=j["key"], away=j["away"], worst=worst, counts=counts,
                              issues=issues[:8], ik=ik, seconds=round(time.monotonic() - j["t0"], 1),
                              body=None if body is None else dict(min_part_mm=body["min_part_mm"],
                                                                  min_table_mm=body["min_table_mm"]))
            text = {"ok": "все точки в порядке", "warn": f"жёлтых {counts['warn']} (близко к пределу)",
                    "bad": f"красных {counts['bad']} -- запускать нельзя"}[self.check["worst"]]
            self.st._msg(f"Проверка траектории покраски: {text}", "info" if self.check["worst"] == "ok" else "warn")
            for st, t in self.check["issues"][:4]:
                self.st._msg(("Красное: " if st == "bad" else "Жёлтое: ") + t, "warn")
            if body is not None:
                self.st._msg(f"Корпус на фланце: до детали не ближе {body['min_part_mm']} мм, до стола "
                             f"{body['min_table_mm']} мм (сопло -- по траектории)")
        return True

    # --- the run: the station's job in phase "stream" ---------------------------------------------------

    @staticmethod
    def _away(away):
        a = float(away or 0.0)
        if not 0.0 <= a <= 200.0:
            raise RuntimeError("отступ для прогона в воздухе: 0…200 мм")
        return a

    def _run_job(self):
        s = self.st._scan
        return s if s is not None and s.get("kind") == "paint" else None

    def cmd_paint_run(self, air=1, away=0.0, verify=1, resume=0):
        air = bool(int(air))
        away = self._away(away)
        verify, resume = bool(int(verify)), bool(int(resume))
        if not air and not verify:
            raise RuntimeError("перед покраской сверка детали обязательна (без неё -- только прогон в воздухе)")
        if not air and away:
            raise RuntimeError("покраска идёт по траектории как есть (отступ -- только для прогона в воздухе)")
        if self.plan is None:
            raise RuntimeError("сначала «Траектория»")
        c = self.check
        if c is None or c["key"] != self._key(away):
            raise RuntimeError("сначала «Проверить» (с тем же отступом; после новой траектории или пистолета -- снова)")
        if c["worst"] == "bad":
            raise RuntimeError("проверка нашла красные точки -- запускать нельзя")
        self._need_arm()
        if self.st._scan is not None:
            raise RuntimeError("рука занята")
        from_wp = 0
        if resume:
            p = self._progress
            if p is None or p["plan"] != id(self.plan):
                raise RuntimeError("нечего продолжать: прошлый запуск этой траектории не найден")
            if (p["air"], p["away"]) != (air, away):
                raise RuntimeError("продолжать можно тем же запуском, что прервался (" +
                                   ("прогон в воздухе" if p["air"] else "покраска") + ")")
            from_wp = p["wp"]
        cmds, events = self._build(air, away, from_wp)
        if not cmds:
            raise RuntimeError("пустая траектория")
        start = self.st.arm.read_tcp_pose().as_tuple()
        if resume:
            self._quick_check(start, cmds)
        if not self.st._long_move_ok("paint", cmds[0]["to"], "к началу траектории покраски"):
            return
        pre = None
        if verify:
            pre = self._verify_route(start, air)
        arm = self.st.arm
        self.st.heartbeat()
        arm.stop()
        arm.wait_until_ready()
        self._set_override(self._speed_pct if air else 100)
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        mode = self._store["io_mode"]
        self.st._scan = dict(kind="paint", phase="stream", cmds=cmds, events=events, ev=0, sent=0, cur=0, seed=seed,
                             t0=time.monotonic(), t_last=0.0, rej_since=None, held=False, air=air, away=away,
                             mode=mode, valve_want=False, prompt="", fired=[], pre=pre, verify=None,
                             start=list(start), from_wp=from_wp)
        self._progress = dict(plan=id(self.plan), wp=from_wp, air=air, away=away)
        self._journal_start(self.st._scan)
        what = (f"Прогон в воздухе{f' (+{away:.0f} мм от детали)' if away else ''}, клапан закрыт, скорость "
                f"{self._speed_pct}%") if air else f"ПОКРАСКА: клапан по ходу ({mode}), скорость 100%"
        if from_wp:
            what += f", продолжение с полосы (точка {from_wp} из {len(self.plan.waypoints)})"
        first = ("Сначала сверка детали: камера к одному из видов скана и обратно, потом подъём и подход к первой "
                 "точке") if pre else "Сначала подъём и подход к первой точке"
        self.st._msg(f"{what}: {len(cmds)} команд, ~{R.duration_s(cmds) / (1 if not air else self._speed_pct / 100):.0f} с. "
                     f"СТОП -- красная кнопка. {first}", "info" if air else "warn")

    # --- is the part where it was scanned? (verify.py) --------------------------------------------------

    def _scan_dir(self):
        from rawshan.scan.object import store
        return os.path.join(store.OBJECTS_DIR, self.plan_info["scan"]) if self.plan_info else None

    def _verify_route(self, start, air):
        """The detour to one of the scan's views (checked: body vs part and table, the controller's IK), or
        None for an air run that can't make it (warned); raises for painting."""
        from rawshan.processes.paint import verify as V
        from rawshan.calib import to_base as TB
        why = ""
        route = None
        if TB.calibration() is None:
            why = "камера не откалибрована на руке"
        elif self.st._pool is None:
            why = "нет фоновой обработки кадров -- переподключитесь"
        else:
            arm = self.st.arm

            def ik_ok(rt):
                if not hasattr(arm, "inverse_kin"):
                    return True, ""
                from rawshan.motion.arm_route import route_check
                zero = (0.0,) * 6
                job = route_check([(p, V.VIEW_SPEED_MM_S, "к виду скана") for p in rt],
                                  lambda p, seed: arm.inverse_kin(p, seed, zero), start, arm.read_joint_pose(),
                                  self.st._joint_limits, self.st._joint_vmax, self.st._space, step_mm=20.0)
                try:
                    while True:
                        next(job)
                except StopIteration as stop:
                    r = stop.value or {}
                bad = [t for k, t in r.get("issues", []) if k == "bad"]
                return not bad, "; ".join(bad)[:200]
            route, why = V.pick_view(self._scan_dir(), start, self._checker(), ik_ok)
        if route is None:
            if not air:
                raise RuntimeError(f"сверку детали сделать нельзя ({why}) -- без неё не крашу")
            self.st._msg(f"Сверки детали не будет ({why}) -- прогон в воздухе без неё, следите за соплом", "warn")
            return None
        back = list(reversed(route[:-1])) + [list(start)]
        return dict(step="go", route=route, back=back, i=0, mv=dict(sent=False))

    def _pre_tick(self, s) -> bool:
        """The verification detour before the run. True while it goes on."""
        from rawshan.processes.paint import verify as V
        pre = s["pre"]
        st = self.st
        if pre["step"] in ("go", "back"):
            rt = pre["route"] if pre["step"] == "go" else pre["back"]
            if pre["i"] < len(rt):
                if st._move_step(pre["mv"], tuple(rt[pre["i"]]), V.VIEW_SPEED_MM_S):
                    pre["i"] += 1
                return True
            if pre["step"] == "back":
                s["pre"] = None
                s["t0"] = time.monotonic()
                return False
            pre["step"] = "grab"
        if pre["step"] == "grab":
            from rawshan.scan.capture import grab_frames, CAPTURE_FLUSH_S
            from rawshan.calib import to_base as TB
            from rawshan.scan.object.geometry import camera_T, flange_depth
            from rawshan.scan.object import table as TBL
            st.arm.wait_until_ready()
            ci = st.cam.intrinsics
            intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
            depth, _color, _ir = grab_frames(st.cam, 3, CAPTURE_FLUSH_S)
            T = camera_T(st.arm.read_tcp_pose().as_tuple(), flange_depth(TB.calibration()))
            ply = os.path.join(self._scan_dir(), "model.ply")
            pre["fut"] = st._pool.submit(VERIFY_JOB, ply, depth, intr, T, TBL.load())
            pre["step"] = "wait"
            st._msg("Сверяю деталь со сканом: не сдвигали ли её...")
            return True
        if pre["step"] == "wait":
            if not pre["fut"].done():
                return True
            try:
                r = pre["fut"].result()
            except Exception as e:
                r = dict(matched=False, why=f"расчёт не удался: {e}", points=0)
            kind, text = V.verdict(r)
            s["verify"] = dict(r, verdict=kind)
            self._journal_write(s)
            if kind == "moved" or (kind == "unsure" and not s["air"]):
                raise RuntimeError(text + ("" if kind == "moved" else " -- без уверенной сверки не крашу"))
            st._msg(text if kind == "ok" else text + " -- прогон в воздухе продолжаю, следите за соплом",
                    "info" if kind == "ok" else "warn")
            pre.update(step="back", i=0, mv=dict(sent=False))
            return True
        return False

    def cmd_paint_pause(self):
        s = self._run_job()
        if s is None:
            raise RuntimeError("покраска не идёт")
        if s["held"] or s.get("pre"):
            return
        self.st.arm.hold()
        if not s["air"]:
            self.st.tool_io.spray.close(self.st.arm)      # paint must not pool where the gun stands
            s["valve_want"] = False
        s.update(held=True, prompt="пауза -- «Продолжить»")
        self.st._msg("Пауза: рука остановлена на траектории, клапан закрыт" +
                     ("" if s["air"] else ". «Продолжить» -- с начала текущей полосы"))

    def cmd_paint_continue(self):
        s = self._run_job()
        if s is None:
            raise RuntimeError("покраска не идёт")
        self.st.heartbeat()
        if not s["held"]:
            return
        if s["air"]:
            self.st.arm.resume()
            s.update(held=False, prompt="")
            return
        # painting: never open the valve where the gun stood (a spot of double film) -- the queue is dropped and
        # the run goes on from the START of the stripe it was on: up, across, down with the valve closed
        k = min(s["cur"], len(s["cmds"]) - 1)
        wp = s["cmds"][k]["wp"] if k >= 0 else -1
        from_wp = self._stripe_start(wp) if wp > 0 else max(0, s.get("from_wp", 0))
        arm = self.st.arm
        arm.stop()
        arm.wait_until_ready()
        cmds, events = self._build(False, 0.0, from_wp)
        start = arm.read_tcp_pose().as_tuple()
        try:
            self._quick_check(start, cmds)
        except RuntimeError as e:
            self.st._abort_scan(f"{e}. Продолжить можно «Покрасить» → с полосы (после «Проверить»)")
            return
        s.update(cmds=cmds, events=events, ev=0, sent=0, cur=0, t_last=0.0, rej_since=None, held=False, prompt="",
                 valve_want=False, from_wp=from_wp)
        self.st._msg(f"Продолжаю с начала полосы (точка {from_wp} из {len(self.plan.waypoints)}): подъём, подход, "
                     "клапан откроется в начале полосы")

    def cmd_paint_speed(self, pct=30):
        self._speed_pct = int(max(1, min(100, float(pct))))
        s = self._run_job()
        if s is not None and s["air"]:
            self._set_override(self._speed_pct)
        elif s is not None:
            self.st._msg("Во время покраски скорость не меняется (от неё зависит плёнка)", "warn")

    def _set_override(self, pct):
        arm = self.st.arm
        if arm is None or not hasattr(arm, "cps"):
            return True
        n = arm.cps.HRIF_SetOverride(arm.box_id, arm.rbt_id, pct / 100.0)
        if n != 0:
            raise RuntimeError(f"контроллер не принял скорость {pct}% (код {n}) -- повторите запуск через секунду")
        return True

    def _valve(self, s, on: bool, how: str, k=None):
        v, arm = self.st.tool_io.spray, self.st.arm
        if s["air"]:
            return
        if how == "now":
            (v.open if on else v.close)(arm)
        elif on:
            v.open_before(arm, s["events"][k]["lead"])
        else:
            v.close_before(arm, s["events"][k]["lead"])
        s["valve_want"] = on
        s["fired"].append((round(time.monotonic() - s["t0"], 3), how, on))

    def stream_tick(self, s: dict) -> bool:
        """Feed the queue ahead (like milling), switch the valve on the way; done when all is sent and the
        arm stands. Raises RuntimeError to abort (the station stops the arm, closes the valve)."""
        if s.get("kind") != "paint":
            return True
        if s.get("pre"):
            if self._pre_tick(s):
                return False
            s["t_last"] = 0.0
        arm = self.st.arm
        now = time.monotonic()
        cmds, n, ev = s["cmds"], len(s["cmds"]), s["events"]
        cid = arm.current_cmd_id()
        idle = arm.is_motion_done()
        if cid > 0:
            s["cur"] = cid - 1
        elif idle and now - s["t_last"] > 0.5:
            s["cur"] = s["sent"]
        self._track(s)
        if s["held"]:
            return False
        # events at the very start (the arm already at the first point)
        while s["ev"] < len(ev) and ev[s["ev"]]["cmd"] < 0:
            self._valve(s, ev[s["ev"]]["on"], "now")
            s["ev"] += 1
        if s["mode"] == "pose":
            self._pose_events(s, idle)
        while s["sent"] < n and s["sent"] - s["cur"] < STREAM_AHEAD:
            k = s["sent"]
            c = cmds[k]
            if s["mode"] == "target":
                for i, e in enumerate(ev):
                    if e["cmd"] == k and i >= s["ev"]:
                        self._valve(s, e["on"], "target", i)
                        s["ev"] = i + 1
            ret = arm.queue_line(c["to"], s["seed"], c["speed"], R.ACC_MM_S2, c["radius"], k + 1)
            if ret != 0:
                s["rej_since"] = s["rej_since"] if s["rej_since"] is not None else now
                if idle and now - s["rej_since"] > 1.5:
                    raise RuntimeError(f"контроллер не принял команду {k + 1}: код {ret} {arm.error_text(ret)}")
                break
            s.update(rej_since=None, sent=k + 1, t_last=now)
        done = s["sent"] >= n and idle and now - s["t_last"] > 0.5
        if done and s["valve_want"]:
            self._valve(s, False, "now")
        if done:
            self._progress = None                         # nothing left to resume
            s["finished"] = True
            self._journal_write(s)
        return done

    def _track(self, s):
        """Where the run is, for «продолжить с полосы» after a STOP / fault, and the journal now and then."""
        k = min(s["cur"], len(s["cmds"]) - 1)
        wp = s["cmds"][k]["wp"] if k >= 0 else -1
        if wp > 0 and self._progress is not None and self._progress["plan"] == id(self.plan):
            start = self._stripe_start(wp)
            if start != self._progress["wp"] and start >= s.get("from_wp", 0):
                self._progress["wp"] = start
                s["stripe_wp"] = start
                self._journal_write(s)

    def _pose_events(self, s, idle):
        """The station switches the valve itself when the flange is within lead (+ one tick of travel) of the
        switch point on the command that ends there, or that command is already behind."""
        ev, cmds = s["events"], s["cmds"]
        if s["ev"] >= len(ev):
            return
        xyz = np.asarray(self.st.arm.read_tcp_pose().as_tuple()[:3], float)
        while s["ev"] < len(ev):
            e = ev[s["ev"]]
            k = e["cmd"]
            passed = s["cur"] > k or (idle and s["sent"] > k)
            near = s["cur"] == k and float(np.linalg.norm(xyz - np.asarray(e["at"], float))) <= \
                e["lead"] + cmds[k]["speed"] * TICK_S
            if not (passed or near):
                return
            self._valve(s, e["on"], "now")
            s["ev"] += 1

    # --- the run's journal: data/objects/<scan>/paint_runs/<time>.json ------------------------------------

    def _journal_start(self, s):
        d = self._scan_dir()
        if d is None:
            return
        try:
            jd = os.path.join(d, "paint_runs")
            os.makedirs(jd, exist_ok=True)
            self._journal = os.path.join(jd, time.strftime("%Y%m%d_%H%M%S") + ("_air" if s["air"] else "_paint") + ".json")
            s["started_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._journal_write(s)
        except OSError as e:
            self._journal = None
            self.st._msg(f"Журнал прогона не пишется: {e}", "warn")

    def _journal_write(self, s):
        if not self._journal:
            return
        k = min(s.get("cur", 0), len(s["cmds"]) - 1)
        rec = dict(scan=(self.plan_info or {}).get("scan"), started_at=s.get("started_at"), air=s["air"],
                   away=s["away"], io_mode=s["mode"], from_wp=s.get("from_wp", 0),
                   plan=dict(self.plan_info or {}), settings={k_: getattr(self.settings(), k_)
                                                             for k_ in SP.SpraySettings.__dataclass_fields__},
                   gun_tcp=self._store["gun_tcp"], open_lead_mm=self._store["open_lead_mm"],
                   close_lead_mm=self._store["close_lead_mm"], check=None if self.check is None else
                   {k_: v for k_, v in self.check.items() if k_ != "key"},
                   verify=s.get("verify"), commands=len(s["cmds"]), reached_cmd=k,
                   reached_wp=s["cmds"][k]["wp"] if k >= 0 else -1, stripe_wp=s.get("stripe_wp"),
                   valve=[list(f) for f in s.get("fired", [])], finished=bool(s.get("finished")),
                   elapsed_s=round(time.monotonic() - s["t0"], 1), updated_at=time.strftime("%Y-%m-%d %H:%M:%S"))
        try:
            with open(self._journal, "w", encoding="utf-8") as f:
                json.dump(rec, f, indent=1, ensure_ascii=False, default=str)
        except OSError:
            pass

    def route_done_text(self, job: dict) -> str:
        if job.get("kind") != "paint":
            return super().route_done_text(job)
        what = "Прогон в воздухе завершён" if job.get("air") else "Покраска завершена"
        return f"{what} за {time.monotonic() - job['t0']:.0f} с"

    # --- station hooks ----------------------------------------------------------------------------------

    def on_deselect(self):
        self._job = None

    def idle_tick(self) -> bool:
        busy = self._plan_tick()
        return self._check_tick() or busy

    def snapshot(self) -> dict:
        from rawshan.scan.object import store
        s = self.settings()
        r = self._run_job()
        j, p = self._job, self._planning
        run = None if r is None else dict(air=r["air"], away=r["away"], done=r["cur"], total=len(r["cmds"]),
                                          paused=r["held"], prompt=r["prompt"], valve=bool(r["valve_want"]),
                                          verifying=bool(r.get("pre")), verify=r.get("verify"),
                                          elapsed_s=round(time.monotonic() - r["t0"]))
        chk = None
        if self.check is not None:
            chk = {k: v for k, v in self.check.items() if k != "key"}
            chk["current"] = self.plan is not None and self.check["key"][:2] == self._key(0)[:2]
        return dict(paint=dict(
            plan=self.plan_info if self.plan is not None else None,
            planning=None if p is None else dict(scan=p["scan"], elapsed_s=round(time.monotonic() - p["t0"])),
            checking=None if j is None else dict(done=j["done"], total=j["total"],
                                                 pct=round(100 * j["done"] / j["total"]) if j["total"] else 0),
            check=chk, run=run, speed_pct=self._speed_pct,
            resume=None if self._progress is None or self.plan is None or self._progress["plan"] != id(self.plan)
            or r is not None or self._progress["wp"] <= 0 else dict(wp=self._progress["wp"], total=len(self.plan.waypoints),
                                                                    air=self._progress["air"], away=self._progress["away"]),
            gun_tcp=self._store["gun_tcp"], open_lead_mm=self._store["open_lead_mm"],
            close_lead_mm=self._store["close_lead_mm"], io_mode=self._store["io_mode"],
            settings=dict(standoff=s.standoff_mm, fan=s.fan_width_mm, overlap=s.overlap, speed=s.speed_mm_s,
                          flow=s.flow_ml_min, film_um=round(s.wet_film_um(), 1)),
            scans=[dict(name=x.get("name"), at=_scan_time(x.get("name") or ""), mesh=bool(x.get("mesh")),
                        **{k: x[k] for k in ("height_mm", "size_mm", "cloud_within_5mm_pct", "cloud_mesh_p95_mm",
                                             "interrupted", "why", "need_stand", "icp_reasons") if k in x})
                   for x in store.list_scans(10) if x.get("model")]))
