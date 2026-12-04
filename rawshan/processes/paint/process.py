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

import numpy as np

from rawshan.core import paths as _paths
from rawshan.processes.base import Process
from rawshan.processes.paint import run as R
from rawshan.processes.paint import spray_path as SP

CHECK_CALLS_PER_TICK = 20
STREAM_AHEAD = 30                    # commands in the controller's queue ahead
TICK_S = 0.035                       # the station's tick (camera frames): the "pose" valve mode is this late
IO_MODES = ("pose", "target")
DEFAULT_STORE = dict(gun_tcp=[0.0, 0.0, 200.0, 0.0, 0.0, 0.0],   # nozzle on the flange (mm, deg): NOT measured
                     open_lead_mm=15.0, close_lead_mm=10.0, io_mode="pose", settings={})
SETTING_ARGS = dict(standoff="standoff_mm", fan="fan_width_mm", overlap="overlap", speed="speed_mm_s",
                    flow="flow_ml_min")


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
        "paint_run": {"air", "away"},        # air 1: the valve stays closed; away mm: the path farther off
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

    # --- settings ---------------------------------------------------------------------------------------

    def _load_store(self):
        d = json.loads(json.dumps(DEFAULT_STORE))
        try:
            with open(store_file(), encoding="utf-8") as f:
                d.update(json.load(f))
        except (OSError, ValueError):
            pass
        return d

    def _save_store(self):
        with open(store_file(), "w", encoding="utf-8") as f:
            json.dump(self._store, f, indent=1, ensure_ascii=False)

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
        g = list(self._store["gun_tcp"])
        for i, v in enumerate((x, y, z, rx, ry, rz)):
            if v is not None:
                g[i] = float(v)
        if math.dist(g[:3], (0, 0, 0)) > 600:
            raise RuntimeError("сопло дальше 60 см от фланца? проверьте числа (мм)")
        self._store["gun_tcp"] = g
        for key, v in (("open_lead_mm", open_lead), ("close_lead_mm", close_lead)):
            if v is not None:
                if not 0 <= float(v) <= 200:
                    raise RuntimeError("опережение клапана: 0…200 мм")
                self._store[key] = float(v)
        if io_mode is not None:
            if io_mode not in IO_MODES:
                raise RuntimeError(f"способ включения клапана: {' / '.join(IO_MODES)}")
            self._store["io_mode"] = io_mode
        self._save_store()
        self.check = None
        self.st._msg(f"Пистолет: сопло {g[0]:.0f}, {g[1]:.0f}, {g[2]:.0f} мм от фланца, углы {g[3]:.0f}/{g[4]:.0f}/{g[5]:.0f}°; "
                     f"клапан открыть за {self._store['open_lead_mm']:.0f} мм, закрыть за {self._store['close_lead_mm']:.0f} мм "
                     f"({self._store['io_mode']})")

    def cmd_paint_settings(self, standoff=None, fan=None, overlap=None, speed=None, flow=None, film=None):
        st = self._store.setdefault("settings", {})
        lim = dict(standoff=(80, 400), fan=(30, 500), overlap=(0.0, 0.9), speed=(20, 800), flow=(10, 1000))
        for arg, val in (("standoff", standoff), ("fan", fan), ("overlap", overlap), ("speed", speed), ("flow", flow)):
            if val is None:
                continue
            lo, hi = lim[arg]
            if not lo <= float(val) <= hi:
                raise RuntimeError(f"{arg}: {lo}…{hi}")
            st[SETTING_ARGS[arg]] = float(val)
        if film is not None:
            s = self.settings()
            v = s.speed_for_film(float(film))
            if not 20 <= v <= 800:
                raise RuntimeError(f"для {film} мкм нужна скорость {v:.0f} мм/с -- вне 20…800")
            st["speed_mm_s"] = round(v, 1)
        self._save_store()
        s = self.settings()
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
        if self._planning is not None:
            raise RuntimeError("траектория уже считается")
        folder = self._scan_folder(str(scan or ""))
        s = self.settings()
        from rawshan.scan.object import table as TBL
        table = TBL.load()
        job = dict(scan=os.path.basename(folder), t0=time.monotonic(), result=None, error=None)

        def work():
            try:
                job["result"] = SP.plan_for_scan(folder, s, table=table)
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
        st = self.plan.stats()
        self.plan_info = dict(scan=j["scan"], stats=st, at=time.strftime("%Y-%m-%d %H:%M:%S"),
                              seconds=round(time.monotonic() - j["t0"], 1))
        w = st["warnings"]
        extra = "".join(f", {t}: {w[k]}" for k, t in (("near_part", "сопло близко к детали"),
                                                      ("over_incidence", "косой угол")) if w.get(k))
        self.st._msg(f"Траектория по скану {j['scan']}: {st['patches']} участков, {st['stripes']} полос, "
                     f"{st['time_s']:.0f} с, краски ~{st['paint_ml']:.0f} мл, плёнка ~{st['wet_film_um']:.0f} мкм{extra}. "
                     "Дальше «Проверить»", "warn" if extra else "info")
        return True

    # --- the check through the controller's IK ----------------------------------------------------------

    def _need_arm(self):
        if self.st.arm is None:
            raise RuntimeError("подключите робота")

    def _key(self, away):
        return (id(self.plan), tuple(self._store["gun_tcp"]), round(float(away), 1))

    def _build(self, air, away):
        pose = self.st.arm.read_tcp_pose().as_tuple()
        return R.build(self.plan, self.T_flange_gun(), pose, air=air, standoff_extra_mm=away,
                       open_lead_mm=self._store["open_lead_mm"], close_lead_mm=self._store["close_lead_mm"])

    def cmd_paint_check(self, away=0.0):
        from rawshan.motion.arm_route import route_check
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
        self._job = dict(job=job, done=0, total=0, t0=time.monotonic(), key=self._key(away), n=len(cmds), away=away)
        self.check = None
        self.st._msg(f"Проверяю траекторию через кинематику контроллера: {len(cmds)} точек (рука не двигается)")

    def cmd_paint_check_cancel(self):
        if self._job is not None:
            self._job = None
            self.st._msg("Проверка остановлена")

    def _check_tick(self) -> bool:
        j = self._job
        if j is None:
            return False
        try:
            for _ in range(CHECK_CALLS_PER_TICK):
                j["done"], j["total"] = next(j["job"])
        except StopIteration as stop:
            self._job = None
            rep = stop.value or {}
            counts = dict(ok=0, warn=0, bad=0)
            for st, _why in rep.get("statuses", []):
                counts[st] = counts.get(st, 0) + 1
            self.check = dict(key=j["key"], away=j["away"], worst=rep.get("worst", "bad"), counts=counts,
                              issues=rep.get("issues", [])[:8], seconds=round(time.monotonic() - j["t0"], 1))
            text = {"ok": "все точки в порядке", "warn": f"жёлтых {counts['warn']} (близко к пределу)",
                    "bad": f"красных {counts['bad']} -- запускать нельзя"}[self.check["worst"]]
            self.st._msg(f"Проверка траектории покраски: {text}", "info" if self.check["worst"] == "ok" else "warn")
            for st, t in self.check["issues"][:4]:
                self.st._msg(("Красное: " if st == "bad" else "Жёлтое: ") + t, "warn")
        except Exception as e:     # a failed calculation is not a robot fault: the arm is not moving for it
            self._job = None
            self.st._msg(f"Проверка прервана: {e}", "warn")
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

    def cmd_paint_run(self, air=1, away=0.0):
        air = bool(int(air))
        away = self._away(away)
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
        cmds, events = self._build(air, away)
        if not cmds:
            raise RuntimeError("пустая траектория")
        if not self.st._long_move_ok("paint", cmds[0]["to"], "к началу траектории покраски"):
            return
        arm = self.st.arm
        self.st.heartbeat()
        arm.stop()
        arm.wait_until_ready()
        self._set_override(self._speed_pct if air else 100)
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        mode = self._store["io_mode"]
        self.st._scan = dict(kind="paint", phase="stream", cmds=cmds, events=events, ev=0, sent=0, cur=0, seed=seed,
                             t0=time.monotonic(), t_last=0.0, rej_since=None, held=False, air=air, away=away,
                             mode=mode, valve_want=False, prompt="", fired=[])
        what = (f"Прогон в воздухе{f' (+{away:.0f} мм от детали)' if away else ''}, клапан закрыт, скорость "
                f"{self._speed_pct}%") if air else f"ПОКРАСКА: клапан по ходу ({mode}), скорость 100%"
        self.st._msg(f"{what}: {len(cmds)} команд, ~{R.duration_s(cmds) / (1 if not air else self._speed_pct / 100):.0f} с. "
                     "СТОП -- красная кнопка. Сначала подъём и подход к первой точке", "info" if air else "warn")

    def cmd_paint_pause(self):
        s = self._run_job()
        if s is None:
            raise RuntimeError("покраска не идёт")
        if s["held"]:
            return
        self.st.arm.hold()
        if not s["air"]:
            self.st.tool_io.spray.close(self.st.arm)      # paint must not pool where the gun stands
        s.update(held=True, prompt="пауза -- «Продолжить»")
        self.st._msg("Пауза: рука остановлена на траектории, клапан закрыт")

    def cmd_paint_continue(self):
        s = self._run_job()
        if s is None:
            raise RuntimeError("покраска не идёт")
        self.st.heartbeat()
        if s["held"]:
            if s["valve_want"] and not s["air"]:
                self.st.tool_io.spray.open(self.st.arm)
            self.st.arm.resume()
            s.update(held=False, prompt="")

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
        arm = self.st.arm
        now = time.monotonic()
        cmds, n, ev = s["cmds"], len(s["cmds"]), s["events"]
        cid = arm.current_cmd_id()
        idle = arm.is_motion_done()
        if cid > 0:
            s["cur"] = cid - 1
        elif idle and now - s["t_last"] > 0.5:
            s["cur"] = s["sent"]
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
        return done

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
            gun_tcp=self._store["gun_tcp"], open_lead_mm=self._store["open_lead_mm"],
            close_lead_mm=self._store["close_lead_mm"], io_mode=self._store["io_mode"],
            settings=dict(standoff=s.standoff_mm, fan=s.fan_width_mm, overlap=s.overlap, speed=s.speed_mm_s,
                          flow=s.flow_ml_min, film_um=round(s.wet_film_um(), 1)),
            scans=[x.get("name") for x in store.list_scans(10) if x.get("model")]))
