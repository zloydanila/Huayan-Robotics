"""Plastering walls as a station process (see rawshan/processes/base.py).

What is plaster-specific on the robot: the scan's numbers and picture come from the fill plan (the
parts that are not the wall -- openings, pilasters -- are excluded), and the dry run of the
application path: the camera rides along the plan's strokes (path_follow.py), with the strokes drawn
into the live picture, the camera's cross on the plan in a pop-up, and a check at the first stroke
that the wall is still where the map says.

Moved out of rawshan/station/service.py (2026-12-02) unchanged: `self.<x>` of the station became
`self.st.<x>`; the dry run's own state (pending confirm, live view) lives here.
"""
import logging
import math
import os
import time

import numpy as np

from rawshan.core.paths import calib_file
from rawshan.motion.arm_route import MOVE_TO_START_SPEED_MM_S, CONFIRM_WINDOW_S
from rawshan.motion.standoff_safety import STATE_READY
from rawshan.processes.base import Process

# camera SDK / arm SDK / OpenCV are imported inside the methods: the web server imports the process
# registry for its command list and must start without them (--no-robot, tests)

log = logging.getLogger("rawshan.plaster")
HAND_EYE_FILE = calib_file("hand_eye.json")


def reach_summary(clip: dict, traj: dict):
    """What the robot does from this stand vs what is left (path_follow.camera_route stats): m2, %, litres."""
    total = float(clip.get("total_mm") or 0.0)
    if total <= 0:
        return None
    pitch = float(traj.get("pitch_mm") or traj.get("width_mm") or 60.0)
    robot = float(clip.get("robot_mm") or 0.0)
    miss = clip.get("missed") or []
    return dict(robot_m2=round(robot * pitch / 1e6, 3), missed_m2=round(max(0.0, total - robot) * pitch / 1e6, 3),
                robot_pct=round(100.0 * robot / total, 1), missed_l=round(sum(m[3] for m in miss), 2),
                missed_strokes=len(miss))


class PlasterProcess(Process):
    name = "plaster"
    title = "Штукатурка"
    summary = "Стены: скан → карта неровностей → план слоя → траектория"
    ready = True
    uses_wall_scan = True
    commands = {"traj_dry": {"run", "layer", "width", "pass_mm", "plumb"}}

    def __init__(self, station):
        super().__init__(station)
        self._traj_live = None      # path_follow.LiveView of the trajectory dry run
        self._traj_view = None      # its state for the panel's pop-up (plan, cross, trail)
        self._traj_pending = None   # a checked route waiting for the 2nd press

    # --- the scan, as plastering reads it ------------------------------------------------------

    def on_scan_saved(self, run_dir, hm, result):
        from rawshan.processes.plaster.report import wall_stats, save_heightmap_png
        st = wall_stats(hm["heightmap_mm"])      # without the not-wall parts: same numbers as the page tiles
        result.update(std_mm=st["std_mm"], p05_mm=st["p05_mm"], p95_mm=st["p95_mm"])
        save_heightmap_png(hm["heightmap_mm"], hm["extent_mm"], os.path.join(run_dir, "heightmap.png"))

    # --- hooks --------------------------------------------------------------------------------

    def snapshot(self):
        return dict(traj_view=self._traj_view_info())

    def frame_tick(self, pose):
        self._traj_live_tick(pose)

    def draw_overlay(self, color):
        self._draw_traj_overlay(color)

    def before_route_step(self, s):
        # at the start of the first stroke (on the map, the camera looking at the scanned wall): is the
        # scan's tie to the robot still right, or was the robot moved / pushed since? (relocalize.verify_job)
        if s["kind"] == "trajdry" and s["idx"] == 2 and not s.get("verified") and self.st._pool is not None:
            return self._traj_verify_tick(s)
        return False

    def route_done_text(self, s):
        return "Прогон траектории завершён" if s.get("kind") == "trajdry" else super().route_done_text(s)

    # --- dry run of the application path ------------------------------------------------------

    def _traj_view_info(self):
        vw = self._traj_view
        if vw is None:
            return None
        running = self.st._scan is not None and self.st._scan.get("kind") == "trajdry"
        return dict(vw, running=running, trail=vw["trail"][::max(1, len(vw["trail"]) // 1500)])

    def cmd_traj_dry(self, run: str = "", layer: float = 5.0, width: float = 60.0, pass_mm: float = 10.0,
                     plumb: float = 0.0):
        """Dry run of the application path (path_follow.py): the camera's cross rides along the strokes
        at the scan distance. Needs the camera calibrated on the arm and the robot NOT moved since the
        scan. Checked through the controller's IK first; a route expected to fault needs a 2nd press."""
        from rawshan.processes.plaster import path_follow as PF
        from rawshan.hw.arm.elfin_arm import ElfinError
        st = self.st
        st._require_ready()
        if st._scan is not None:
            raise RuntimeError("уже идёт скан или прогон")
        key = (str(run), float(layer), float(width), float(pass_mm), bool(plumb))
        pend = self._traj_pending
        cur = st.arm.read_tcp_pose().as_tuple()
        if (pend is not None and pend["key"] == key and time.monotonic() < pend["until"]
                and float(np.linalg.norm(np.subtract(cur[:3], pend["pose"][:3]))) < 3.0):
            # the 2nd press: the route was checked a moment ago from this very pose -- go, no recheck
            self._traj_pending = None
            if st._long_move_ok("trajdry", pend["route"][0][0], "к первому мазку", reach_red=pend["red"]):
                self._start_traj(run, pend["route"], pend.get("segments"), pend.get("missed"), pend.get("reach"))
            return
        self._traj_pending = None
        st._msg("Проверяю маршрут прогона (расчёт контроллера, рука стоит)...")
        st._flush_messages()
        t_check = time.monotonic()
        d = st.map_dir(run)
        if d is None:
            raise RuntimeError("нет такого скана или стены")
        from rawshan.calib import solve as HE
        he = HAND_EYE_FILE
        if not os.path.isfile(he):
            raise RuntimeError("камера не откалибрована на руке (calib/hand_eye.json)")
        from rawshan.calib import to_base as TB_
        try:
            traj = PF.load_traj(d, float(layer), float(width), float(pass_mm), plumb=bool(plumb))
            clip = {}
            # only where the arm has already been while scanning (known free of pipes, frames, people's things)
            cal = st.controller.calibration
            if cal is None:
                raise ValueError("нужна калибровка дистанции (какая ось -- к стене)")
            box = PF.visited_boxes(d, cal.axis, cal.sign)
            flt = (PF.ik_stroke_filter(st._ik(), st.arm.read_joint_pose(), st._joint_limits, step_mm=20.0)
                   if hasattr(st.arm, "inverse_kin") else None)
            # the LAST pass: it is the continuous one over the whole wall (the first ones fill only the hollows)
            last = max([p_["pass"] for p_ in traj.get("passes", [])] or [1])
            route = PF.camera_route(traj, TB_.scan_pose(d), HE.load(he), clip_box=box, stats=clip, stroke_filter=flt,
                                    passes=(last,))
        except ValueError as e:
            raise RuntimeError(str(e))
        except ElfinError as e:     # a failed IK calculation is not a robot fault: the arm stands still
            raise RuntimeError(f"проверка маршрута не удалась: {e}")
        cur = st.arm.read_tcp_pose().as_tuple()
        risk = None
        if hasattr(st.arm, "inverse_kin"):
            job = PF.route_check(route, st._ik(), cur, st.arm.read_joint_pose(), st._joint_limits,
                                 st._joint_vmax, st._space, start_speed=MOVE_TO_START_SPEED_MM_S, step_mm=10.0)
            try:
                while True:
                    next(job)
            except StopIteration as stop:
                rep = stop.value
            except ElfinError as e:
                rep = dict(worst="warn", issues=[("warn", f"проверка не удалась: {e}")])
            for st_, text in rep["issues"][:4]:
                st._msg(("Красное: " if st_ == "bad" else "Жёлтое: ") + text, "warn")
            if rep["worst"] == "bad":
                risk = "; ".join(t for s_, t in rep["issues"] if s_ == "bad")[:300]
            elif rep["worst"] == "ok":
                st._msg(f"Маршрут прогона проверен: {len(route)} точек, рука дотянется")
            log.info("trajectory dry run check: %d IK calls, %.1f s", rep.get("calls", 0), time.monotonic() - t_check)
        if clip.get("cut") or clip.get("dropped"):
            st._msg(f"Мазки обрезаны до зоны, куда рука дотянется без сингулярности: обрезано {clip.get('cut', 0)}, "
                    f"пропущено {clip.get('dropped', 0)} из {clip.get('strokes', 0)} (края карты)")
        reach = reach_summary(clip, traj)
        if reach and reach["missed_m2"] > 0:
            st._msg(f"С этой стоянки робот сделает {reach['robot_m2']:.2f} м² ({reach['robot_pct']:.0f} %) последнего прохода; "
                    f"{reach['missed_m2']:.2f} м² (~{reach['missed_l']:.1f} л на проход) -- руками или с другой стоянки "
                    "(красное на плане прогона)", "warn")
        clip["reach"] = reach
        if clip.get("tilted"):
            st._msg(f"У {clip['tilted']} мазков камера наклонена на 10-20°, чтобы обойти сингулярность запястья "
                    "(ось всё равно через точку мазка)")
        if not st._long_move_ok("trajdry", route[0][0], "к первому мазку", reach_red=bool(risk)):
            self._traj_pending = dict(key=key, route=route, red=bool(risk), pose=cur, segments=clip.get("segments"),
                                      missed=clip.get("missed"), reach=clip.get("reach"),
                                      until=time.monotonic() + CONFIRM_WINDOW_S)
            return
        self._start_traj(run, route, clip.get("segments"), clip.get("missed"), clip.get("reach"))

    def _traj_live_setup(self, run, segments, missed=None, reach=None):
        """The live view of the dry run (path_follow.LiveView): the strokes in the camera picture and
        the pop-up plan with where the camera looks. Optional -- the run goes on without it."""
        self._traj_live, self._traj_view = None, None
        try:
            from rawshan.processes.plaster import path_follow as PF
            from rawshan.calib import to_base as TB
            from rawshan.calib import calib_color as CC
            from rawshan.calib import solve as HE
            from rawshan.processes.plaster.fill_plan import load_heightmap, compute_fill_plan
            d = self.st.map_dir(run)
            T_bc = TB.base_from_cloud(d)
            fr = TB.map_frame(os.path.join(d, "heightmap.npz"))
            K, dist = CC.load() if os.path.isfile(CC.OUT_FILE) else (None, None)
            self._traj_live = PF.LiveView(segments, T_bc, fr, HE.load(HAND_EYE_FILE),
                                          K, dist)
            h, ext, cell = load_heightmap(d)
            t = compute_fill_plan(h, cell)["thickness_mm"]
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            lo, hi = np.nanpercentile(t, [2, 98]) if np.isfinite(t).any() else (0, 1)
            rgba = plt.get_cmap("YlOrBr")(np.clip((t - lo) / max(hi - lo, 1e-6), 0, 1))
            rgba[~np.isfinite(t)] = (0.92, 0.92, 0.92, 1.0)
            plt.imsave(os.path.join(d, "traj_live_bg.png"), np.flipud(rgba))
            self._traj_view = dict(run=run, extent=[round(float(x), 1) for x in ext], t0=time.time(),
                                   bg=f"{self.st.map_url(run)}traj_live_bg.png?v={int(time.time())}",
                                   segs=[[round(sg["u0"], 1), round(sg["u1"], 1), round(sg["v"], 1), sg["level"]]
                                         for sg in segments],
                                   cross=None, trail=[], cur=-1, done=0,
                                   missed=[m[:3] for m in (missed or [])][:400], reach=reach)
        except Exception as e:
            log.exception("trajectory live view")
            self.st._msg(f"Живой вид прогона недоступен: {e}", "warn")

    def _traj_live_tick(self, pose):
        s, lv, vw = self.st._scan, self._traj_live, self._traj_view
        if lv is None or vw is None or s is None or s.get("kind") != "trajdry":
            return
        idx = s.get("idx", 0)
        cur = next((i for i, sg in enumerate(lv.segs) if sg["route_idx"] >= idx), len(lv.segs))
        vw["cur"], vw["done"] = cur, cur
        surf = lv.segs[min(cur, len(lv.segs) - 1)].get("surface_mm") if lv.segs else 0.0
        uv = lv.cross_uv(pose, surf or 0.0)
        if uv is None:
            return
        vw["cross"] = [round(uv[0], 1), round(uv[1], 1)]
        tr = vw["trail"]
        if not tr or math.hypot(uv[0] - tr[-1][0], uv[1] - tr[-1][1]) > 6.0:
            tr.append(vw["cross"])
            if len(tr) > 4000:                     # a whole wall: ~15 strokes x 0.5 m / 6 mm + moves
                del tr[: len(tr) - 4000]

    def _draw_traj_overlay(self, color):
        """The strokes projected into the color preview: done green, current yellow, next cyan."""
        import cv2
        lv, vw, pose = self._traj_live, self._traj_view, getattr(self.st, "_last_pose", None)
        running = self.st._scan is not None and self.st._scan.get("kind") == "trajdry"
        if lv is None or vw is None or pose is None or not running:
            return
        h, w = color.shape[:2]
        try:
            lines = lv.project(pose, w, h)
        except Exception:
            return
        for i, pts in lines:
            col = (80, 200, 80) if i < vw["cur"] else (0, 220, 255) if i == vw["cur"] else (230, 180, 60)
            arr = np.round(np.array(pts)).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(color, [arr], False, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.polylines(color, [arr], False, col, 3 if i == vw["cur"] else 2, cv2.LINE_AA)

    def _traj_verify_tick(self, s) -> bool:
        """True while the check runs (the arm waits at the first stroke). Moved -> the run stops."""
        from rawshan.scan import relocalize as RL
        from rawshan.scan.capture import grab_frames, CAPTURE_FRAMES, CAPTURE_FLUSH_S
        st = self.st
        if "verify_future" not in s:
            from rawshan.calib import to_base as TB
            from rawshan.calib.collect import pose_to_T
            st.arm.wait_until_ready()
            X, CD = TB.calibration()
            ci = st.cam.intrinsics
            intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
            depth, color, ir = grab_frames(st.cam, CAPTURE_FRAMES, CAPTURE_FLUSH_S)
            T_frame = pose_to_T(st.arm.read_tcp_pose().as_tuple()) @ X @ CD
            d = st.map_dir(s["run"])
            ply = "merged.ply" if os.path.isfile(os.path.join(d, "wall.json")) else "stitched.ply"
            s["verify_future"] = st._pool.submit(RL.verify_job, d, (depth, color, ir, intr, T_frame.tolist()),
                                                 TB.base_from_cloud(d).tolist(), ply)
            st._msg("Сверяю стену с картой: не сдвигали ли робота после скана...")
            return True
        fut = s["verify_future"]
        if not fut.done():
            return True
        s["verified"] = True
        try:
            r = fut.result()
        except Exception as e:
            log.exception("verify failed")
            st._msg(f"Сверку со стеной сделать не удалось ({e}) -- продолжаю, следите за крестиком", "warn")
            return False
        if not r["matched"]:
            st._msg(f"Сверка неуверенная (ровный участок, совпадение {r['score']}) -- продолжаю, следите за крестиком",
                    "warn")
            return False
        if r["shift_mm"] > RL.VERIFY_MAX_MM:
            st._abort_scan(f"стена не там, где по карте: расхождение {r['shift_mm']:.1f} мм -- робота сдвинули? "
                           "Нажмите «Робот переставлен — привязаться» у этого скана. (Скан снят до 26.11 ~09:00? "
                           "Его карта сшита без калибровки руки и скошена на 6-9 мм -- переснимите)")
            return True
        st._msg(f"Стена на месте: расхождение с картой {r['shift_mm']:.1f} мм (совпадение {r['score']})")
        return False

    def _start_traj(self, run, route, segments=None, missed=None, reach=None):
        st = self.st
        self._traj_live_setup(run, segments or [], missed, reach)
        st.heartbeat()
        st.arm.stop()
        st.controller.state = STATE_READY
        st._scan = dict(kind="trajdry", phase="trajdry", route=route, idx=0, sent=False, t0=time.monotonic(), run=run,
                        first_speed=MOVE_TO_START_SPEED_MM_S)
        st._msg(f"Прогон траектории скана {run}: {sum(1 for r in route if r[2] == 'мазок')} мазков на 26 см -- "
                "жёлтый крестик должен идти по полосам плана. Робот не должен был переезжать после скана.")
