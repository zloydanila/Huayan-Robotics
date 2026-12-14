"""Milling as a station process: the arm as a 3-axis mill running G-code (README.md -- the plan by steps).

Now: the UCS of the part from three touched points (ucs.py), the program zero in it, the tool length, and
«Проверить» -- the loaded program (programs.py) as an arm route through the controller's inverse
kinematics (check.py + rawshan/motion/arm_route.route_check), run in small portions from the control loop
(idle_tick: the arm stands still, the controller connection belongs to that thread). Loading and the 3D
preview are web routes (apps/web/routes/milling.py) and need no robot. Next: the run itself.

What the station already gives it as is: connection, camera, jog, distance / axis calibration,
QuickLink + tool pick-up from a taught slot (the spindle is a tool), "point the camera at", safety.
"""
import json
import os
import re
import time

import numpy as np

from rawshan.core import paths as _paths
from rawshan.processes.base import Process
from rawshan.processes.milling import check as C
from rawshan.processes.milling import programs as P
from rawshan.processes.milling import stream as S
from rawshan.processes.milling import ucs as U

CHECK_CALLS_PER_TICK = 20
MAX_MARKS = 3000                     # flagged points sent to the panel's 3D view
_UCS_NAME = re.compile(r"^[\w\- .Ѐ-ӿ]{1,40}$")


def store_file():
    return _paths.calib_file("milling.json")      # learnt at this robot place: not in git


class MillingProcess(Process):
    name = "milling"
    title = "Фрезеровка"
    summary = "3 оси по G-code: программа и просмотр, UCS детали, проверка траектории, запуск очередью MoveL / MoveC"
    ready = False
    uses_wall_scan = False
    commands = {
        "mill_tool": {"length"},             # tool length along the flange Z, mm (0 = the flange itself)
        "mill_ucs_point": {"n"},              # 1, 2, 3: the tool tip here is point n
        "mill_ucs_compute": set(),
        "mill_ucs_save": {"ucs"},             # (not "name": the station's command() takes that itself)
        "mill_ucs_load": {"ucs"},
        "mill_ucs_delete": {"ucs"},
        "mill_zero_here": set(),              # program zero = the tool tip here (in the UCS)
        "mill_zero_reset": set(),             # program zero = the UCS origin (point 1)
        "mill_program": {"program"},          # the program to check / run
        "mill_check": set(),
        "mill_check_cancel": set(),
        "mill_run": {"lift"},                  # lift > 0: the air run, the whole program that many mm higher
        "mill_pause": set(),
        "mill_continue": set(),                # after a pause / a spindle prompt
        "mill_speed": {"pct"},                 # the controller's speed override, 1..100 %
    }

    def __init__(self, station):
        super().__init__(station)
        self.points = [None, None, None]      # tool tip, base mm
        self._touch_rpy = [None] * 3
        self.ucs = None                       # [x, y, z, rx, ry, rz]
        self.ucs_name = ""
        self.zero = [0.0, 0.0, 0.0]           # program zero in the UCS
        self.program = ""
        self._job = None                      # the running check
        self.check = None                     # the last check's report
        self._store = self._load_store()

    # --- stored: tool length + named UCS ------------------------------------------------------------

    def _load_store(self):
        try:
            with open(store_file(), encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
        d.setdefault("tool_len_mm", 0.0)
        d.setdefault("tcp_mm", [0.0, 0.0, float(d["tool_len_mm"])])   # tip on the flange; tcp_try.py calibrates it
        d.setdefault("ucs", {})
        return d

    def _save_store(self):
        os.makedirs(os.path.dirname(store_file()), exist_ok=True)
        with open(store_file(), "w", encoding="utf-8") as f:
            json.dump(self._store, f, ensure_ascii=False, indent=1)

    @property
    def tool_len(self):
        return float(self._store["tcp_mm"][2])

    @property
    def tcp_offset(self):
        """The tool tip in the flange frame, mm: [0, 0, length] typed in, or [x, y, z] from tcp_try.py."""
        return [float(v) for v in self._store["tcp_mm"]]

    def _tcp(self):
        return (*self.tcp_offset, 0.0, 0.0, 0.0)

    def _tip(self, pose):
        """Tool tip (base mm) for a flange pose."""
        return (np.asarray(pose[:3], float) + U.rot(*pose[3:6]) @ np.asarray(self.tcp_offset)).tolist()

    def _need_arm(self):
        self.st._require_ready()
        if self.st._arm_moving():
            raise RuntimeError("рука в движении -- сначала остановите её")

    def _changed(self):
        """UCS / zero / tool / program changed: the last check no longer holds."""
        self.cmd_mill_check_cancel(quiet=True)
        self.check = None

    # --- commands -------------------------------------------------------------------------------------

    def cmd_mill_tool(self, length=0.0):
        length = float(length)
        if not 0.0 <= length <= 400.0:
            raise RuntimeError("длина инструмента: 0…400 мм")
        self._store["tool_len_mm"] = round(length, 2)
        self._store["tcp_mm"] = [0.0, 0.0, round(length, 2)]       # typed in: on the flange axis
        for k in ("tcp_at", "tcp_rms_mm"):
            self._store.pop(k, None)
        self._save_store()
        self.ucs, self.ucs_name = None, ""
        self.points, self._touch_rpy = [None] * 3, [None] * 3
        self._changed()
        self.st._msg(f"Фрезеровка: длина инструмента {length:.1f} мм" +
                     (" -- точки UCS снимите заново" if any(self.points) else ""))

    def cmd_mill_ucs_point(self, n=1):
        n = int(n)
        if n not in (1, 2, 3):
            raise RuntimeError("точка 1, 2 или 3")
        self._need_arm()
        C.require_frame(self.st.arm)
        pose = self.st.arm.read_tcp_pose().as_tuple()
        tip = self._tip(pose)
        self.ucs, self.ucs_name = None, ""
        self._changed()
        if n == 1:
            self.points, self._touch_rpy = [None] * 3, [None] * 3
        self._touch_rpy[n - 1] = pose[3:6]
        self.points[n - 1] = [round(v, 3) for v in tip]
        self.st._msg(f"UCS: точка {n} = ({tip[0]:.1f}, {tip[1]:.1f}, {tip[2]:.1f}) мм")

    def cmd_mill_ucs_compute(self):
        if any(p is None for p in self.points):
            raise RuntimeError("нужны все три точки")
        try:
            u = U.from_3_points(*self.points)
        except U.UcsError as e:
            raise RuntimeError(str(e))
        if any(r is None for r in self._touch_rpy):
            raise RuntimeError("Снимите все три точки заново")
        for rpy in self._touch_rpy:
            axis = U.rot(*rpy)[:, 2]
            if abs(float(U.rot(*u[3:6])[:, 2] @ axis)) < np.cos(np.radians(C.TILT_MAX_DEG)):
                raise RuntimeError("Ось инструмента не согласуется с нормалью детали")
            if float(axis @ U.rot(*self._touch_rpy[0])[:, 2]) <= 0:
                raise RuntimeError("Направление инструмента изменилось между касаниями")
        u, flipped = U.face_tool(u, U.rot(*self._touch_rpy[0])[:, 2])
        self.ucs, self.ucs_name, self.zero = [round(v, 4) for v in u], "", [0.0, 0.0, 0.0]
        self._changed()
        p2, p3 = U.to_ucs(u, self.points[1]), U.to_ucs(u, self.points[2])
        self.st._msg(f"UCS установлен: начало в точке 1, X вдоль 1→2 ({p2[0]:.1f} мм), точка 3 на Y {p3[1]:.1f} мм, "
                     "Z — из детали к инструменту. Ноль программы — в точке 1")
        if flipped:
            self.st._msg("Точка 3 была справа от края 1→2 (если смотреть со стороны инструмента): чтобы Z смотрел "
                         "из детали, ось Y развёрнута -- +Y программы идёт ОТ точки 3. Хотите наоборот -- снимите "
                         "точку 3 по другую сторону края", "warn")

    def cmd_mill_ucs_save(self, ucs=""):
        name = str(ucs).strip()
        if not _UCS_NAME.match(name):
            raise RuntimeError("имя UCS: буквы, цифры, пробел, _ - (до 40)")
        if self.ucs is None:
            raise RuntimeError("UCS не задан")
        self._store["ucs"][name] = dict(pose=self.ucs, points=list(self.points), zero=self.zero, tcp_mm=self.tcp_offset,
                                        touch_rpy=list(self._touch_rpy),
                                        created=time.strftime("%Y-%m-%d %H:%M"))
        self._save_store()
        self.ucs_name = name
        self.st._msg(f"UCS «{name}» сохранён")

    def cmd_mill_ucs_load(self, ucs=""):
        name = str(ucs)
        d = self._store["ucs"].get(name)
        if d is None:
            raise RuntimeError(f"нет UCS «{name}»")
        if d.get("fixed_rpy") or d.get("tcp_mm", self.tcp_offset) != self.tcp_offset:
            raise RuntimeError("UCS сохранена для другой панели или другого инструмента")
        self._touch_rpy = list(d.get("touch_rpy", [None] * 3))
        self.ucs, self.ucs_name = list(d["pose"]), str(name)
        self.points = [list(p) if p else None for p in d.get("points", [None] * 3)]
        self.zero = list(d.get("zero", [0.0, 0.0, 0.0]))
        self._changed()
        self.st._msg(f"UCS «{name}» загружен (от {d.get('created', '?')}). Проверьте: поводите руку -- "
                     "координаты в UCS должны совпасть с деталью")

    def cmd_mill_ucs_delete(self, ucs=""):
        name = str(ucs)
        if self._store["ucs"].pop(name, None) is None:
            raise RuntimeError(f"нет UCS «{name}»")
        self._save_store()
        if self.ucs_name == name:
            self.ucs_name = ""
        self.st._msg(f"UCS «{name}» удалён из списка")

    def cmd_mill_zero_here(self):
        if self.ucs is None:
            raise RuntimeError("сначала UCS")
        self._need_arm()
        self.zero = [round(v, 3) for v in U.to_ucs(self.ucs, self._tip(self.st.arm.read_tcp_pose().as_tuple()))]
        self._changed()
        self.st._msg("Ноль программы: X {:.1f}, Y {:.1f}, Z {:.1f} мм в UCS".format(*self.zero))

    def cmd_mill_zero_reset(self):
        self.zero = [0.0, 0.0, 0.0]
        self._changed()
        self.st._msg("Ноль программы — начало UCS (точка 1)")

    def cmd_mill_program(self, program=""):
        name = str(program)
        if name:
            try:
                P.clean_name(name)
            except P.ProgramError as e:
                raise RuntimeError(str(e))
        if name != self.program:
            self.program = name
            self._changed()

    def cmd_mill_check(self):
        from rawshan.motion.arm_route import route_check
        if self.ucs is None:
            raise RuntimeError("сначала задайте UCS детали")
        if not self.program:
            raise RuntimeError("откройте программу")
        self._need_arm()
        self._changed()
        try:
            prog, digest = P.parse_saved(self.program)
        except P.ProgramError as e:
            raise RuntimeError(str(e))
        if not prog.ok:
            raise RuntimeError(f"в программе ошибки ({len(prog.errors)}), первая -- строка {prog.errors[0][0]}: "
                               f"{prog.errors[0][1]}")
        if not prog.moves:
            raise RuntimeError("в программе нет перемещений")
        arm = self.st.arm
        pose = arm.read_tcp_pose().as_tuple()
        rpy = C.tool_rpy(self.ucs, pose[3:6])
        C.require_frame(arm)
        C.require_orientation(pose, rpy)
        route, marks, step = C.checked_route(prog, self.ucs, self.zero, rpy, self._tip(pose))
        tcp = self._tcp()
        start = (*self._tip(pose), *pose[3:6])
        job = route_check(route, lambda p, seed: arm.inverse_kin(p, seed, tcp), start, arm.read_joint_pose(),
                          self.st._joint_limits, self.st._joint_vmax, self.st._space, step_mm=step)
        self._job = dict(job=job, digest=digest, marks=marks, done=0, total=0, t0=time.monotonic(), program=self.program,
                         points=len(route))
        self.check = None
        self.st._msg(f"Проверяю «{self.program}»: {len(route)} точек, шаг {step:.0f} мм, через кинематику "
                     "контроллера (рука не двигается)")

    def cmd_mill_check_cancel(self, quiet=False):
        if self._job is not None:
            self._job = None
            if not quiet:
                self.st._msg("Проверка остановлена")

    # --- the run: the station's route job (STOP, heartbeat, faults apply) ---------------------------------

    def _run_job(self):
        s = self.st._scan
        return s if s is not None and s.get("kind") == "mill" else None

    def cmd_mill_run(self, lift=0.0):
        lift = float(lift)
        if not 0.0 <= lift <= 100.0:
            raise RuntimeError("подъём для прогона в воздухе: 0…100 мм")
        if self.ucs is None:
            raise RuntimeError("сначала задайте UCS детали")
        if not self.program:
            raise RuntimeError("откройте программу")
        c = self.check
        if c is None or c.get("program") != self.program:
            raise RuntimeError("сначала «Проверить» (после любой смены UCS, нуля, инструмента или программы)")
        if c["worst"] == "bad":
            raise RuntimeError("проверка нашла красные точки -- запускать нельзя")
        self._need_arm()
        if self.st._scan is not None:
            raise RuntimeError("рука занята")
        try:
            prog, digest = P.parse_saved(self.program)
        except P.ProgramError as e:
            raise RuntimeError(str(e)) from e
        if digest != c["digest"]:
            self._changed()
            raise RuntimeError("Файл программы изменён. Нажмите «Проверить» заново")
        if not prog.ok:
            raise RuntimeError("в программе ошибки")
        arm = self.st.arm
        pose = arm.read_tcp_pose().as_tuple()
        rpy = C.tool_rpy(self.ucs, pose[3:6])
        C.require_frame(arm)
        C.require_orientation(pose, rpy)
        cmds, pauses = S.build(prog, self.ucs, self.zero, rpy, self.tcp_offset, self._tip(pose), lift)
        if not cmds:
            raise RuntimeError("в программе нет перемещений")
        far = max((c["to"] for c in cmds[:3] if c.get("approach")),
                  key=lambda p: np.linalg.norm(np.subtract(p[:3], pose[:3])), default=cmds[0]["to"])
        if not self.st._long_move_ok("mill", far, "к началу программы"):
            return
        C.check_entry(arm, pose, cmds, self.st._joint_limits, self.st._joint_vmax, self.st._space,
                      self.st._stop.is_set)
        self.st.heartbeat()
        arm.stop()
        arm.wait_until_ready()
        if self.st._stop.is_set():
            return
        S.verify_target(arm, dict(to=pose, approach="исходная поза"))
        if not self._set_override(self._speed_pct):
            raise RuntimeError(f"Контроллер не подтвердил скорость {self._speed_pct}%. Запуск отменён")
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        self.st._scan = dict(kind="mill", phase="stream", cmds=cmds, pauses=pauses, asked=set(), sent=0, cur=0,
                             start_pose=tuple(pose), seed=seed, t0=time.monotonic(), t_last=0.0, rej_since=None,
                             paused=False, held=False, pause_k=None, prompt="", program=self.program, lift=lift)
        n_arc = sum(1 for c in cmds if c["kind"] == "C")
        what = f"Прогон в воздухе (+{lift:.0f} мм)" if lift else "Фрезеровка"
        self.st._msg(f"{what}: «{self.program}», {len(cmds)} команд ({len(cmds) - n_arc} прямых, {n_arc} дуг), "
                     f"скорость {self._speed_pct}%. СТОП -- красная кнопка. Сначала подъём над деталью и подход "
                     "к первой точке")

    def cmd_mill_pause(self):
        s = self._run_job()
        if s is None:
            raise RuntimeError("программа не идёт")
        if s["held"] or s["paused"]:
            return
        self.st.arm.hold()                        # GrpInterrupt: тормозит на траектории, очередь сохраняется
        s.update(held=True, prompt="пауза -- «Продолжить»")
        self.st._msg("Пауза: рука остановлена на траектории")

    def cmd_mill_continue(self):
        s = self._run_job()
        if s is None:
            raise RuntimeError("программа не идёт")
        self.st.heartbeat()
        if s["held"]:
            self.st.arm.resume()                  # GrpContinue: дальше по той же очереди
            s.update(held=False)
        if s["paused"] and s["pause_k"] is not None:
            try:
                S.verify_queue_position(s, self.st.arm, "перед продолжением")
            except RuntimeError as exc:
                self._changed()
                self.st._abort_scan(str(exc))
                raise
            s["asked"].add(s["pause_k"])
        s.update(paused=False, pause_k=None, prompt="")

    STREAM_AHEAD = 30                             # команд в очереди контроллера наперёд

    def stream_tick(self, s: dict) -> bool:
        """Feed the controller's queue: send commands ahead (up to STREAM_AHEAD past the one executing), stop
        feeding at a pause (M3 / M0) until «Продолжить», done when everything is sent and the arm stands."""
        arm = self.st.arm
        now = time.monotonic()
        cmds, n = s["cmds"], len(s["cmds"])
        cid = arm.current_cmd_id()
        idle = arm.is_motion_done()
        if cid > 0:
            s["cur"] = cid - 1
        elif idle and now - s["t_last"] > 0.5:
            s["cur"] = s["sent"]
        if s["held"] or s["paused"]:
            return False
        if not S.queue_ready(s, arm, idle, now):
            return False
        if self._ovr_pending is not None and idle and not self._set_override(self._ovr_pending):
            raise RuntimeError("Контроллер не подтвердил скорость")
        limit = next((k for k in sorted(s["pauses"]) if k >= s["sent"] and k not in s["asked"]), n)
        if s["sent"] == limit < n and idle and now - s["t_last"] > 0.5:
            s.update(paused=True, pause_k=limit, prompt=s["pauses"][limit])
            self.st._msg(s["pauses"][limit], "warn")
            return False
        sent0 = s["sent"]
        while s["sent"] < limit and s["sent"] - s["cur"] < self.STREAM_AHEAD:
            k = s["sent"]
            c = cmds[k]
            if self.st._stop.is_set() or not S.dwell_ready(s, c, idle, sent0, now):
                return False
            if c["kind"] == "C":
                start = cmds[k - 1]["to"] if k > 0 else s["start_pose"]
                ret = arm.queue_arc(start, c["via"], c["to"], c["speed"], S.ACC_MM_S2, c["radius"], k + 1)
            else:
                ret = arm.queue_line(c["to"], s["seed"], c["speed"], S.ACC_MM_S2, c["radius"], k + 1)
            if ret != 0:                          # очередь полна -- подложу позже; рука стоит -- это не очередь
                s["rej_since"] = s["rej_since"] if s["rej_since"] is not None else now
                if idle and now - s["rej_since"] > 1.5:
                    raise RuntimeError(f"контроллер не принял команду {k + 1} (строка {c['line']}): код {ret} "
                                       f"{arm.error_text(ret)}")
                break
            s.update(rej_since=None, sent=k + 1, t_last=time.monotonic())
            if c.get("approach"):
                s["await_pose"] = True
                return False
            if c.get("post_dwell_s"):
                return False
        return s["sent"] >= n and idle and now - s["t_last"] > 0.5

    _speed_pct = 30
    _ovr_pending = None

    def cmd_mill_speed(self, pct=30):
        pct = int(max(1, min(100, float(pct))))
        self._speed_pct = pct
        self._set_override(pct)

    def _set_override(self, pct, quiet=False) -> bool:
        """Controller speed override. Right after a stop the controller refuses it (code 20018, seen
        2026-12-03): then it stays pending and before_route_step retries before the next move."""
        arm = self.st.arm
        if arm is None or not hasattr(arm, "cps"):
            self._ovr_pending = None
            return True
        n = arm.cps.HRIF_SetOverride(arm.box_id, arm.rbt_id, pct / 100.0)
        if n == 0:
            if self._ovr_pending is not None and not quiet:
                self.st._msg(f"Скорость {pct}% применена")
            self._ovr_pending = None
            return True
        if self._ovr_pending is None and not quiet:
            self.st._msg(f"скорость {pct}% пока не применилась (код {n}) -- повторю перед следующим движением", "warn")
        self._ovr_pending = pct
        return False

    def before_route_step(self, job: dict) -> bool:
        if job.get("kind") != "mill":
            return False
        if job["paused"]:
            return True
        if self._ovr_pending is not None and not job.get("sent"):
            self._set_override(self._ovr_pending)
        k = job["idx"]
        if k in job["pauses"] and k not in job["asked"] and not job["sent"]:
            job.update(paused=True, prompt=job["pauses"][k])
            self.st._msg(job["pauses"][k], "warn")
            return True
        return False

    def route_done_text(self, job: dict) -> str:
        if job.get("kind") != "mill":
            return super().route_done_text(job)
        return ("Прогон в воздухе завершён" if job.get("lift") else "Программа выполнена") + \
            f": «{job.get('program')}» за {time.monotonic() - job['t0']:.0f} с. Выключите шпиндель"

    # --- station hooks ----------------------------------------------------------------------------------

    def on_deselect(self):
        self._job = None

    def idle_tick(self) -> bool:
        j = self._job
        if j is None:
            return False
        try:
            for _ in range(CHECK_CALLS_PER_TICK):
                j["done"], j["total"] = next(j["job"])
        except StopIteration as stop:
            self._job = None
            self._finish(j, stop.value)
        except Exception as e:   # a failed calculation is not a robot fault: the arm is not moving for it
            self._job = None
            self.st._msg(f"Проверка прервана: {e}", "warn")
        return True

    def _finish(self, j, rep):
        sts = rep.get("statuses", [])
        counts = dict(ok=0, warn=0, bad=0)
        marks = []
        for (line, p), (st, why) in zip(j["marks"], sts):
            counts[st] = counts.get(st, 0) + 1
            if st != "ok" and len(marks) < MAX_MARKS:
                marks.append([*p, st, line])
        unchecked = len(j["marks"]) - len(sts)
        self.check = dict(program=j["program"], digest=j["digest"], worst=rep["worst"], counts=counts, issues=rep["issues"][:12],
                          n_issues=len(rep["issues"]), marks=marks, calls=rep.get("calls", 0),
                          seconds=round(time.monotonic() - j["t0"], 1), unchecked=max(0, unchecked))
        text = {"ok": "все точки в порядке", "warn": f"жёлтых {counts['warn']} (близко к пределу)",
                "bad": f"красных {counts['bad']}, жёлтых {counts['warn']} -- запускать нельзя"}[rep["worst"]]
        self.st._msg(f"Проверка «{j['program']}»: {text}", "info" if rep["worst"] == "ok" else "warn")
        for st, t in rep["issues"][:5]:
            self.st._msg(("Красное: " if st == "bad" else "Жёлтое: ") + t, "warn")

    def snapshot(self) -> dict:
        live = None
        pose = getattr(self.st, "_last_pose", None)
        if pose is not None:
            tip = self._tip(pose)
            live = dict(base=[round(v, 2) for v in tip])
            if self.ucs is not None:
                u = U.to_ucs(self.ucs, tip)
                live.update(ucs=[round(v, 2) for v in u], prog=[round(a - b, 2) for a, b in zip(u, self.zero)])
        j = self._job
        r = self._run_job()
        run = None if r is None else dict(
            program=r["program"], lift=r["lift"], done=r["cur"], total=len(r["cmds"]),
            paused=r["paused"] or r["held"], prompt=r["prompt"],
            line=r["cmds"][min(r["cur"], len(r["cmds"]) - 1)]["line"] if r["cmds"] else 0,
            elapsed_s=round(time.monotonic() - r["t0"]))
        return dict(milling=dict(run=run, speed_pct=self._speed_pct,
            tool_len_mm=self.tool_len, tcp_mm=self.tcp_offset, tcp_at=self._store.get("tcp_at"),
            tcp_rms_mm=self._store.get("tcp_rms_mm"), points=self.points, ucs=self.ucs, ucs_name=self.ucs_name, zero=self.zero,
            ucs_points=[U.to_ucs(self.ucs, p) if (self.ucs and p) else None for p in self.points],
            saved=[dict(name=k, created=v.get("created", "")) for k, v in sorted(self._store["ucs"].items())],
            program=self.program, live=live, check=self.check,
            checking=None if j is None else dict(program=j["program"], done=j["done"], total=j["total"],
                                                 pct=round(100 * j["done"] / j["total"]) if j["total"] else 0)))
