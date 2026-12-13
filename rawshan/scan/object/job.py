"""Scanning an object from all sides by itself: the job the station runs (one tick per camera frame).

    capture -> (frame -> cloud: worker process) -> think (into the model + the next view: a thread, the
    control loop never waits) -> choose (the best views through the controller's IK, one per tick) ->
    move (up / over / down) -> settle -> capture ...

Start: the first frame is taken where the camera is. If it does not show the part, the job SEARCHES: the
camera goes over the middle of the taught table spot looking straight down and comes down step by step
until the part's top is in range. Stop: nothing left to see, nothing left reachable from this robot place
(a whole car: the robot has to be moved -- stands.py), the view limit, STOP / a fault (abort(): what was
scanned is still saved).

The job talks to the hardware through `io` (the station, or sim.SimIO in tests):
    io.pose() -> flange pose            io.capture() -> dict(depth_mm, color_bgr, ir_gray, intr)
    io.to_cloud(cap) -> future of (points (N,3) m camera frame, colours (N,3) or None)
    io.move_step(pose, speed) -> True when arrived (non-blocking, called every tick)
    io.route_ok(route) -> (ok, text)     route = [(flange pose, speed, label)], IK through the controller
    io.msg(text, level)
"""
import concurrent.futures
import time

import numpy as np

from rawshan.scan.object import store, table as TBL
from rawshan.scan.object.geometry import camera_T, flange_pose_for, look_at
from rawshan.scan.object.model import ObjectModel
from rawshan.scan.object.planner import Planner, Settings
from rawshan.scan.object.safety import Safety
from rawshan.scan.object.voxels import EMPTY, PART
from rawshan.scan.object.model import CONFIRM_FRAMES

MOVE_SPEED_MM_S = 50.0          # to a view / straight moves (near the part)
TRANSIT_SPEED_MM_S = 80.0       # up and over at the safe height (the legs before the last of a transit)
SETTLE_S = 0.25                 # after arriving, before the capture (the capture drops 0.2 s of frames more)
SEARCH_HEIGHTS_MM = (560.0, 500.0, 440.0, 380.0, 330.0)   # camera over the table spot, coming down
MIN_PART_POINTS = 800
MAX_REPLANS = 6            # all offered views unreachable: plan again without them, this many times in a row
                           # (each time the next turns of the same views about the camera axis are offered too)

PHASE_RU = {"capture": "снимок", "cloud": "обработка кадра", "think": "куда смотреть дальше", "choose": "проверка пути",
            "move": "переезд", "settle": "ждём остановки", "search": "ищу деталь на столе", "saving": "сохраняю модель",
            "done": "готово"}


class ObjectScanJob:
    def __init__(self, io, table: dict, T_flange_depth, folder: str = None, settings: Settings = None, body=None):
        self.io, self.table, self.X = io, table, np.asarray(T_flange_depth, dtype=float)
        self.s = settings or Settings()
        self.safety = Safety(table, self.X, self.s, body)     # body: rawshan/hw/camera/body.py (None = this robot's)
        self.folder = folder or store.new_folder()
        self.model = ObjectModel(table, self.s.min_range_mm, self.s.max_range_mm)
        self.planner = None
        self.phase, self.t0 = "capture", time.monotonic()
        self.shots = 0
        self.search_i = None              # index into SEARCH_HEIGHTS_MM while searching
        self.view = None                  # the view being driven to (its targets: for the tries count)
        self.route, self.route_i, self.cands = [], 0, []
        self.cap = self.cur_T = self.fut = None
        self.until = 0.0
        self.done, self.result, self.reason = False, None, ""
        self.frontier_n = None
        self.interrupted = False
        self.camera_path = []             # camera positions of every shot (tests: never in a forbidden place)
        self.replans = 0
        self._exec = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="object-scan")
        self.timing = dict(capture=0.0, cloud=0.0, think=0.0, choose=0.0, move=0.0, settle=0.0)
        self.ik_refused = {}              # why the controller's IK refused views: text -> how many (result.json)
        self._t_phase = time.monotonic()

    # --- for the station / panel ----------------------------------------------------------------

    def info(self) -> dict:
        return dict(phase=self.phase, phase_ru=PHASE_RU.get(self.phase, self.phase), shots=self.shots,
                    max_views=self.s.max_views, points=int(len(self.model.pts)), frontier=self.frontier_n,
                    folder=self.folder, searching=self.search_i is not None)

    def tick(self):
        if self.done:
            return
        was = self.phase
        getattr(self, "_" + was)()
        if self.phase != was:                         # where the time goes (result.json "timing")
            now = time.monotonic()
            if was in self.timing:
                self.timing[was] += now - self._t_phase
            self._t_phase = now

    def abort(self, reason: str):
        """Stopped from outside (STOP, fault, obstacle): keep what was scanned. Saving runs in the job's own
        thread -- the station does not wait for it."""
        if self.done:
            return
        self.done = True
        self.interrupted = True
        self.reason = f"остановлен: {reason}"
        self._exec.submit(self._save)
        self._exec.shutdown(wait=False)

    # --- phases -----------------------------------------------------------------------------------

    def _capture(self):
        pose = self.io.pose()
        self.cur_T = camera_T(pose, self.X)
        self.cap = self.io.capture()
        self.shots += 1
        self.camera_path.append(self.cur_T[:3, 3].copy())
        self.fut = self.io.to_cloud(self.cap)
        self._exec.submit(store.save_shot, self.folder, self.shots, self.cap, pose, self.cur_T)
        self.phase = "cloud"

    def _cloud(self):
        if not self.fut.done():
            return
        pts, cols = self.fut.result()
        self.fut = self._exec.submit(self._integrate_and_plan, self.cur_T, self.cap, pts, cols)
        self.phase = "think"

    def _think_done(self, r):
        if r["kind"] == "search":
            self._start_search()
        elif r["kind"] == "done":
            self._finish(r["why"], need_stand=r.get("need_stand", False))
        else:
            self.cands = r["views"]
            self.phase = "choose"

    def _think(self):
        if self.fut.done():
            self._think_done(self.fut.result())

    def _choose(self):
        if not self.cands:
            if self.replans < MAX_REPLANS:            # every offered view failed IK: offer the next ones
                self.replans += 1
                self.fut = self._exec.submit(self._plan_only)
                self.phase = "think"
                return
            self._finish("следующие виды недостижимы с этого места робота (суставы / сингулярность) -- для "
                         "остального робота нужно переставить", need_stand=True)
            return
        v = self.cands.pop(0)
        route = [(p, TRANSIT_SPEED_MM_S if k < len(v.route) - 1 else MOVE_SPEED_MM_S, "к следующему виду")
                 for k, p in enumerate(v.route)]
        ok, text = self.io.route_ok(route)
        if not ok:
            self.planner.blocked.append(v.T_cam)
            key = (text or "?").split(";")[0].strip()[:60]
            self.ik_refused[key] = self.ik_refused.get(key, 0) + 1
            return                                    # the next candidate on the next tick
        self.replans = 0
        self.view, self.route, self.route_i = v, route, 0
        self.phase = "move"

    def _move(self):
        pose, speed, _ = self.route[self.route_i]
        if self.io.move_step(pose, speed):
            self.route_i += 1
            if self.route_i >= len(self.route):
                self.until = time.monotonic() + SETTLE_S
                self.phase = "settle"

    def _settle(self):
        if time.monotonic() >= self.until:
            self.phase = "capture"

    def _saving(self):
        if self.fut.done():
            self.fut.result()
            self.done, self.phase = True, "done"
            self._exec.shutdown(wait=False)

    # --- search: the part was not in the first frame --------------------------------------------

    def _start_search(self):
        self.search_i = 0 if self.search_i is None else self.search_i + 1
        if self.search_i >= len(SEARCH_HEIGHTS_MM):
            self._finish("детали не видно: ни в первом кадре, ни над серединой запомненного стола. Положите деталь "
                         "туда, где запоминали стол, или наведите камеру на деталь сверху (~30 см)", error=True)
            return
        n = np.asarray(self.table["n"], dtype=float)
        c = np.asarray(self.table["center"], dtype=float)
        cam = look_at(c + n * SEARCH_HEIGHTS_MM[self.search_i], c, self.cur_T[:3, 0])
        target = flange_pose_for(cam, self.X)
        route = [(target, MOVE_SPEED_MM_S, "над серединой стола")]
        if self.search_i == 0:                         # first up (where the camera is), then over: never across
            up = np.array(self.cur_T)
            up[:3, 3] += n * max(0.0, SEARCH_HEIGHTS_MM[0] - TBL.height(self.table, up[:3, 3]))
            route.insert(0, (flange_pose_for(up, self.X), TRANSIT_SPEED_MM_S, "вверх"))
        why = self.safety.route_unsafe(self.io.pose(), [p for p, _, _ in route])
        if why:
            self._finish(f"поиск детали: на пути {why} -- проверьте запомненный стол", error=True)
            return
        ok, text = self.io.route_ok(route)
        if not ok:
            self._finish(f"поиск детали: рука не дотягивается над серединой стола ({text})", error=True)
            return
        self.io.msg(f"Ищу деталь: камера над серединой стола, {SEARCH_HEIGHTS_MM[self.search_i] / 10:.0f} см над ним")
        self.route, self.route_i, self.view = route, 0, None
        self.phase = "move"

    # --- the thinking (thread) ----------------------------------------------------------------------

    def _integrate_and_plan(self, T, cap, pts, cols) -> dict:
        r = self.model.integrate(T, cap["depth_mm"], cap["intr"], pts, cols)
        if len(self.model.pts) < MIN_PART_POINTS:
            return dict(kind="search")
        if self.planner is None:
            self.planner = Planner(self.model, self.X, cap["intr"], T, self.s, self.safety)
            self.search_i = None
        self.planner.visited.append(np.asarray(r["T"]))
        self.planner.refresh()
        g = self.model.grid
        if self.view is not None and len(self.view.targets):          # aimed at, still unknown -> tried once more
            flat = self.view.targets
            st, hit = g.s.reshape(-1)[flat], g.hit.reshape(-1)[flat]
            still = (st <= EMPTY) | ((st == PART) & (hit < CONFIRM_FRAMES))   # unknown / nothing / not confirmed
            t = g.tries.reshape(-1)
            t[flat[still]] = np.minimum(t[flat[still]] + 1, 255)
        if self.shots >= self.s.max_views:
            return dict(kind="done", why=f"предел видов ({self.s.max_views})")
        return self._plan_only()

    def _plan_only(self) -> dict:
        frontier = self.planner.frontier()
        self.frontier_n = int(frontier.sum())
        views = self.planner.candidates(self.cur_T, frontier)
        if not views:
            if self.frontier_n < 3 * self.s.min_gain:
                why = "снято всё, что видно"
            elif self.planner.n_unreachable:
                top = ", ".join(f"{t} ({n})" for t, n in sorted(self.ik_refused.items(), key=lambda kv: -kv[1])[:2])
                why = (f"осталось {self.frontier_n} непросмотренных мест: безопасные виды к ним есть "
                       f"({self.planner.n_unreachable}), но рука до них не достаёт" + (f" -- {top}" if top else "") +
                       ". Деталь ближе к роботу / развернуть -- или переставить робота")
                return dict(kind="done", why=why, need_stand=True)
            else:
                why = f"осталось {self.frontier_n} непросмотренных мест, но к ним нет безопасных поз камеры"
            return dict(kind="done", why=why)
        return dict(kind="views", views=views)

    # --- the end ------------------------------------------------------------------------------------

    def _finish(self, why: str, error: bool = False, need_stand: bool = False):
        self.reason = why
        self.interrupted = error
        self.need_stand = need_stand
        self.io.msg(("Скан детали не удался: " if error else "Скан детали закончен: ") + why, "error" if error else "info")
        self.fut = self._exec.submit(self._save)
        self.phase = "saving"

    def _save(self):
        lo_hi = self.model.part_box()
        size = None if lo_hi is None else [round(float(v)) for v in (lo_hi[1] - lo_hi[0])]
        from collections import Counter
        reasons = Counter(i["reason"] for i in self.model.icp)
        self.result = dict(name=self.folder.replace("\\", "/").rsplit("/", 1)[-1], shots=self.shots,
                           seconds=round(time.monotonic() - self.t0), points=int(self.model.part_sel().sum()),
                           size_mm=size, height_mm=round(self.model.top_height(part_only=True), 1),
                           frontier=self.frontier_n, other_voxels=self.model.others,
                           timing={k: round(v, 1) for k, v in self.timing.items()}, ik_refused=dict(self.ik_refused),
                           why=self.reason, need_stand=bool(getattr(self, "need_stand", False)),
                           interrupted=self.interrupted, icp_reasons=dict(reasons),
                           icp_used=reasons["accepted"], frames=self.model.frames)
        store.save_result(self.folder, self.model, self.result)
        return self.result
