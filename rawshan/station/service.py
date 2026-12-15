"""Rawshan robot service -- the logic of standoff_calibrate_ui.py (camera +
Elfin + standoff_safety + wall-axis calibration) as a background service
without OpenCV windows: commands come from the web panel instead of keys,
state goes back as a JSON snapshot, preview as JPEG frames.

One thread owns the camera and the arm (nothing else may touch them) and
runs the control loop at the camera's ~30fps, exactly like the desktop
script: read frame + pose -> centre distance + full-frame obstacle check ->
feed the StandoffController / WallAxisCalibrator -> execute its Decision.

Safety rules carried over unchanged (see standoff_safety.py / elfin_arm.py):
plain stop only, never an e-stop call; obstacle -> retreat/re-approach;
limit or lost signal -> FAULT. Added for the web: a HEARTBEAT watchdog --
if the browser stops pinging while the arm is being driven by this service
(distance hold), the arm is stopped (closed tab, dropped Wi-Fi, sleeping
laptop must not leave the arm moving with nobody watching).

The STATION of the robot (2026-12-02): everything every process shares lives here -- connection,
camera + preview, jog, distance / wall-axis calibration, the grid scan of a surface, re-finding a scan
after the robot was moved, "point the camera at", QuickLink + tool pick-up, faults and STOP. The job
itself (plastering, milling, painting) is a PROCESS (rawshan/processes/<name>/process.py), one active at
a time, picked on the website ("select_process"). The station knows processes only through
rawshan/processes/registry.py and the hooks of rawshan/processes/base.py (tests/test_layers.py checks).
"""
import json
import logging
import math
import os
import queue
import sys
import threading
import time
from collections import deque
from typing import Optional

import cv2
import numpy as np

from rawshan.core import paths as _paths  # noqa: E402
from rawshan.hw.arm.elfin_arm import ElfinArm, ElfinError  # noqa: E402
from rawshan.hw.arm.modbus_bridge import ModbusBridge  # noqa: E402
from rawshan.hw.tool.quicklink import QuickLink  # noqa: E402
from rawshan.hw.tool import tool_station as TS  # noqa: E402
from rawshan.hw.tool.actuators import ToolIO  # noqa: E402
TOOL_MODBUS_TRIES = 4      # lock / read attempts before giving up
TOOL_RETRY_S = 0.5
TOOL_SETTLE_S = 0.5        # after a move, before talking to the lock
from rawshan.motion.standoff_safety import (  # noqa: E402
    center_distance_mm, check_protrusion, SafetyMonitor, StandoffController, Calibration, AXIS_NAMES,
    STATE_IDLE, STATE_CALIBRATING, STATE_READY, STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING, STATE_FAULT,
)
from rawshan.calib.wall_axis_calibration import WallAxisCalibrator, AxisCalibration  # noqa: E402
from rawshan.motion.standoff_calibration import (  # noqa: E402
    save_calibration, CALIBRATION_FILE, _INSTRUCTIONS, _WALL_CAL_INSTRUCTIONS,
)
from rawshan.hw.camera.frame_processing import colorize_depth  # noqa: E402
from rawshan.motion.scan_guard import ScanGuard, GUARD_PROTRUDE_MM  # noqa: E402
from rawshan.scan.scan_region import (  # noqa: E402
    plan_grid, PlanError, rotation_diff_deg, MAX_ROTATION_DIFF_DEG, reach_job, shift_job, shift_candidates,
    live_probe_job, reach_map_job, largest_scan_rect, move_budget_job, RELOC_INSIDE_MM,
)
from rawshan.scan.wall_scan_checkpoint1 import (  # noqa: E402
    WallScanCheckpoint1, compute_overlap_step_mm, compute_overlap_step_y_mm, OVERLAP_FRACTION, X_SPEED_MM_S,
    PHASE_CAPTURE, PHASE_MOVING_X, PHASE_MOVING_Y, PHASE_STABILIZING, PHASE_STITCHING, PHASE_DONE, PHASE_FAILED,
)
# Capture pipeline shared with the desktop scan program (fast grab + background processing).
from rawshan.scan.capture import (  # noqa: E402
    grab_frames, LazyCloud, _process_job, _warm_up_worker, CAPTURE_FRAMES, CAPTURE_FLUSH_S, PROCESS_WORKERS,
)
from rawshan.motion.arm_route import MOVE_TO_START_SPEED_MM_S, CONFIRM_WINDOW_S  # noqa: E402
from rawshan.processes import registry as _processes  # noqa: E402
from rawshan.station.journal import Journal  # noqa: E402
from rawshan.station.demo import Demo  # noqa: E402
from rawshan.calib.collect import pose_to_T  # noqa: E402

_UNSET = object()

RUNS_DIR = _paths.RUNS_DIR
WALLS_DIR = _paths.WALLS_DIR
HAND_EYE_FILE = _paths.calib_file("hand_eye.json")


def _map_dir(name: str):
    """A scan (debug_runs/<time>) or a wall of several scans (walls/<id>) by its name; None if neither."""
    import re
    if not re.fullmatch(r"\d{8}_\d{6}", str(name)):
        return None
    for root in (RUNS_DIR, WALLS_DIR):
        d = os.path.join(root, name)
        if os.path.isdir(d):
            return d
    return None


def _map_url(name: str) -> str:
    d = _map_dir(name)
    return f"/rawshan/walls/{name}/" if d and os.path.dirname(d) == WALLS_DIR else f"/rawshan/runs/{name}/"
DRY_RUN_SPEED_MM_S = 30.0
APPROACH_STABLE_FRAMES = 15
APPROACH_TIMEOUT_S = 60.0
JOG_MIN_SPEED, JOG_MAX_SPEED = 2.0, 60.0
JOG_WATCHDOG_S = 0.3  # SpeedL runtime for jog commands: release / lost connection -> the controller stops by itself
# Jog wall guard: towards the wall the speed is capped to (gap - STOP) * SLOW_PER_MM (never below NEAR_SPEED),
# so 50 mm/s is allowed from ~22 cm out and it's a crawl at the end; at STOP the move is refused.
SHIFT_MAX_MM = 300.0      # "shift area" buttons: max TOTAL shift from the marked corners
LONG_MOVE_MM = 150.0      # dry run / scan whose first leg is longer than this needs a second click
REACH_CALLS_PER_TICK = 8   # IK calls (~1.1 ms each on the controller) per control tick for the reachability check
REACH_IDLE_BUDGET_S = 0.022  # ...and while the arm stands still: IK calls for this long per tick (~20 calls) -- the
                             # check / the max-area map finish ~2.5x sooner; the 30 fps loop still keeps its pace
LIVE_PROBE_PERIOD_S = 0.0  # pause between live probes (camera view edges): none -- a probe takes ~4 ticks anyway
GUARD_ACCEPT_MAX_MM = 100.0  # "it's part of the wall": the look-ahead threshold is never raised above this
                             # (the camera would come nearer than ~16 cm, where the depth stops measuring)
GUARD_ACCEPT_MARGIN_MM = 20.0
AREA_STALE_MM = 5.0        # the "max area" map is valid only while the arm stays where it was computed
LIVE_CALLS_PER_TICK = 6    # IK calls per tick for the live probe (~1.1 ms each): fresh edges ~8 times a second
LIVE_BETTER_AFTER = 2      # an edge turns to a BETTER colour only after this many probes in a row agree (no flicker)
LIVE_PROBE_MAX_AGE_S = 3.0 # older than this -> not shown
JOG_STOP_MM = 170.0      # also the nearest distance the camera still measures reliably
JOG_SLOW_PER_MM = 1.0     # mm/s of allowed speed per mm of gap beyond JOG_STOP_MM
JOG_NEAR_SPEED = 5.0
JOG_SLOW_FROM_MM = 230.0  # before calibration (direction unknown): crawl when closer than this
# With the hand-eye calibration the jog knows where the camera looks (no wall calibration needed: a table
# looked at from above works the same). Nothing in range ahead (the Ferret sees 17-34 cm) is then either
# "far" or "too close": told apart by where the nearest thing was last seen and how the camera moved since.
JOG_CAM_COS = 0.3            # a base-axis jog with this much along the camera's axis = "towards what it sees"
JOG_BLIND_SPEED = 20.0       # towards, nothing in range, last seen far: at most this (mm/s)
JOG_BLIND_UNKNOWN_SPEED = 10.0   # towards, nothing in range, nothing seen from about here yet
JOG_BLIND_STOP_MM = 200.0    # towards, nothing in range, but it was last seen closer than this: too close -> no
JOG_SEEN_SIDE_MM = 100.0     # the last sighting counts while the camera stayed within this sideways ...
JOG_SEEN_TURN_COS = 0.94     # ... and turned less than ~20 degrees
JOG_TABLE_GAP_MM = 100.0     # object processes, table taught: anything on the flange (camera body, bracket,
                             # wrist -- hw/camera/body.py) never closer than this to the table by jog
AUTOCAL_STEP_MM = 15.0
AUTOCAL_SPEED_MM_S = 10.0
AUTOCAL_SAMPLES = 12
AUTOCAL_SKIP_FRAMES = 6  # frames ignored after each move (settling) before measuring
SCAN_PHASE_RU = {
    "reloc_cap": "привязка: снимок стены",
    "reloc_move": "привязка: сдвиг вдоль стены",
    "reloc_wait": "привязка: ищу себя на карте скана (~15 с)",
    "trajdry": "прогон траектории",
    "stream": "программа: очередь команд",
    "tool": "смена инструмента",
    "ac_measure": "измерение", "ac_measure1": "измерение", "ac_move": "сдвиг на 15 мм", "ac_back": "возврат",
    "to_start": "едем в угол 1", "dry": "сухой прогон", "approach": "подъезд к стене",
    PHASE_CAPTURE: "снимок", PHASE_MOVING_X: "движение вдоль ряда", PHASE_MOVING_Y: "переход на новый ряд",
    PHASE_STABILIZING: "ждём остановки", PHASE_STITCHING: "сшивка", "saving": "строим карту высот",
}

log = logging.getLogger("rawshan.service")

ELFIN_HOST = "192.168.157.2"
ELFIN_PORT = 10003
WARMUP_SECONDS = 8.0
HEARTBEAT_TIMEOUT_S = 3.0  # no browser ping for this long while the service drives the arm -> stop
# no camera frame for this long while the service drives the arm -> stop: every check
# (obstacle in frame, guard ahead, heartbeat) and every job step runs on a frame
CAMERA_STALL_S = 1.5
# commands that may still run while the СТОП flag is set: stopping itself and "make it safe" ones
STOP_SAFE_COMMANDS = {"stop", "disconnect", "cal_cancel", "jog_stop"}
PREVIEW_EVERY_N_FRAMES = 3  # ~10fps preview
PREVIEW_W = 480
MOTION_STATES = (STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING)
QL_POLL_S = 1.0  # QuickLink status (lock / power / temperature) re-read period, only while the arm stands still
# The grid scan of a wall-like surface: only for a process that uses it (Process.uses_wall_scan)
WALL_SCAN_COMMANDS = {"corner", "corners_clear", "set_overlap", "dry_run", "scan", "scan_resume", "shift_area",
                      "area_map", "area_apply", "guard_accept"}
# The scan of an object from all sides (rawshan/scan/object): only for a process that uses it
OBJECT_SCAN_COMMANDS = {"object_table", "object_scan"}


class RawshanService:
    def __init__(self, host: str = ELFIN_HOST, port: int = ELFIN_PORT, sim: Optional[str] = None,
                 sim_any_dirs: bool = False, only_process: Optional[str] = None):
        """sim: a scene of the SIMULATION (rawshan/station/sim: wall | box | hood | step | panel) -- "connect" brings up
        the simulated arm and camera instead of the robot. Only with RAWSHAN_SIM set (rawshan.core.paths then
        keeps everything in data/sim/), unless sim_any_dirs (tests: they point the files to a temp folder)."""
        if sim and not _paths.SIM and not sim_any_dirs:
            raise RuntimeError("симуляция только с RAWSHAN_SIM (apps/web/server.py --sim): иначе она писала бы "
                               "в калибровки и сканы робота")
        self.host, self.port = host, port
        self.sim = sim or None
        self._cmds: "queue.Queue[tuple]" = queue.Queue()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._running = False
        # СТОП from ANY thread: the flag is set before the arm is stopped, and every long loop / motion step
        # checks it before touching the arm. The queued "stop" tidies the state up and clears it (stop_gen:
        # only when no newer stop came in between).
        self._stop = threading.Event()
        self._stop_gen = 0

        self.arm: Optional[ElfinArm] = None
        self.cam = None                   # FerretCamera (or the simulation's camera)
        self.controller = StandoffController()
        self.wall_cal = WallAxisCalibrator()
        self.safety = SafetyMonitor()

        self._status = "disconnected"  # disconnected | connecting | warming | ready | error
        self._error = ""
        self._last_heartbeat = time.monotonic()
        self._messages: deque = deque(maxlen=30)
        self.journal = Journal()
        self._snapshot: dict = {}
        self._jpeg: Optional[bytes] = None
        self._frame_no = 0

        # scan
        self._pool = None                 # worker processes for capture processing
        self._corners = [None, None]      # TCP poses marked as corner 1 / 2
        self._overlap = OVERLAP_FRACTION
        self._plan = None
        self._reach = None                # running reachability job: dict(job, kind check|shift, plan, done, total)
        self._reach_report = None         # scan_region.ReachReport for self._plan
        self._reach_shift = None          # suggested (dx, dy) area shift, "none" = no shift within the budget helps
        self._arm_tcp = None              # controller TCP + joint limits, read on connect (for inverse kinematics)
        self._area = None                 # running "max area from here" map: dict(job, pose, done, total)
        self._area_res = None             # its result: dict(map, rect, rect_warn, pose, t)
        self._live_job = None             # running live probe (scan_region.live_probe_job) + when it was last finished
        self._live = None                 # its result: dict(j5, here, dirs, t)
        self._live_t = 0.0
        self._joint_limits = None
        self._joint_vmax = None           # max joint speeds (deg/s), read on connect
        self._space = None                # controller's Cartesian space (xyz range, safe planes), read on connect
        self._live_better = {}            # direction -> how many probes in a row said "better" (hysteresis)
        self._plan_error = ""
        self._scan: Optional[dict] = None  # running scan / dry run / move-to-start state
        self._result: Optional[dict] = None
        self._gap_mm: Optional[float] = None   # last measured gap to the wall / obstacle (jog guard)
        self._jog: Optional[dict] = None       # live jog (axis, sign, towards, until)
        self._jog_warned = 0.0
        self._jog_blocked = None               # (axis, sign) found to close on the wall before calibration
        self._ahead_mm: Optional[float] = None # nearest thing anywhere in the frame (or the wall gap), jog guard
        self._seen = None                      # last time something was in range: dict(mm, pos, z) camera, base
        self._jog_X = _UNSET                   # T_flange_depth for the jog (hand-eye), None = not calibrated
        self._jog_table_cache = (0.0, None)    # (time, Safety over the taught table) for object processes
        self._shift = [0.0, 0.0]               # total "shift area" since the corners were marked (mm)
        self._confirm = None                   # pending long first move: dict(kind, dist_mm, until)
        self._resumable = None                 # interrupted scan that can be continued: dict(cp, run_dir, t0, plan)
        self.tool_io = ToolIO()                # box outputs of tools (spray valve): all off whenever a job ends
        self._last_pose = None
        self._ql: Optional[QuickLink] = None   # tool changer on the arm's RS485 (created on connect)
        self._ql_state: Optional[dict] = None  # last read: dict(locked, powered, temp_c) or dict(error)
        self._ql_next = 0.0
        # the processes (one object each, kept while the station runs) and the one picked on the website
        self._object_result = None             # the last scan of an object (rawshan/scan/object/job.py result)
        self._demo = Demo(self._msg)               # «Демо»: две точки, ход по суставам туда-обратно
        self._processes = {cls.name: cls(self) for cls in _processes.PROCESSES
                           if only_process is None or cls.name == only_process}
        self.process = self._processes[only_process or _processes.DEFAULT]
        self._update_snapshot(None, None, "")

    # --- public API (any thread) ------------------------------------------------

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="rawshan-service", daemon=True)
        self._thread.start()

    def shutdown(self):
        """Stop the arm BEFORE waiting for the service thread. The thread may be busy for seconds (a route
        check through IK, waiting for the arm to settle), it is a daemon, and a process exit that skips
        _disconnect() would leave an already sent MoveL queue running on the controller."""
        self._running = False
        self._halt()
        if self._thread:
            self._thread.join(timeout=5.0)

    def command(self, name: str, **kwargs):
        self._cmds.put((name, kwargs))

    def heartbeat(self):
        self._last_heartbeat = time.monotonic()

    def stop_now(self):
        """СТОП from the page, called from the web server's thread: the stop flag is set FIRST (the long
        loops -- a route check through IK, the stream of a milling/painting program -- check it before the
        next step), then the arm is stopped AT ONCE (the controller SDK serialises calls with its own lock),
        not after whatever the service thread is busy with. The queued "stop" tidies the station's state in
        order and clears the flag; a move the busy thread sends right after this is stopped again by it."""
        with self._lock:
            self._stop_gen += 1
            gen = self._stop_gen
        self._halt()
        self.command("stop", gen=gen)

    def _halt(self):
        """Stop the arm and every tool output from ANY thread. Idempotent, never raises: a failure here must
        not mask the reason the stop was asked for. Sets the stop flag, so no long loop sends the next step."""
        self._stop.set()
        arm = self.arm
        if arm is not None:
            try:
                arm.stop()
            except Exception:
                log.exception("halt: the arm did not stop (the queued stop follows)")
        self._tools_off()          # the spray valve shuts with the arm, not after the busy thread

    def snapshot(self) -> dict:
        with self._lock:
            return dict(self._snapshot)

    def preview_jpeg(self) -> Optional[bytes]:
        with self._lock:
            return self._jpeg

    @staticmethod
    def map_dir(name: str):
        """A scan or a wall folder by its name (None if neither) -- for processes."""
        return _map_dir(name)

    @staticmethod
    def map_url(name: str) -> str:
        return _map_url(name)

    # --- internals -------------------------------------------------------------

    def _msg(self, text: str, level: str = "info"):
        log.log(logging.WARNING if level != "info" else logging.INFO, text)
        self.journal.add("message", level=level, text=str(text)[:1024])
        self._messages.append(dict(t=time.strftime("%H:%M:%S"), level=level, text=text))

    def _flush_messages(self):
        """Publish the messages NOW (a long command blocks the loop that normally refreshes the
        snapshot) -- so 'checking the route...' shows up right after the press, not at the end."""
        with self._lock:
            self._snapshot = dict(self._snapshot, messages=list(self._messages)[-12:])

    def _loop(self):
        while self._running:
            self._handle_commands()
            if self._status not in ("ready",):
                time.sleep(0.05)
                self._update_snapshot(None, None, "")
                continue
            try:
                self._tick()
                self._reach_tick()
                self._ql_tick()
            except ElfinError as e:
                self._fault(f"Ошибка робота: {e}")
            except Exception as e:  # never let the service thread die silently
                log.exception("service tick failed")
                self._fault(f"Внутренняя ошибка: {e}")
        self._disconnect()

    def _handle_commands(self):
        while True:
            try:
                name, kw = self._cmds.get_nowait()
            except queue.Empty:
                return
            self.journal.command(name, kw)
            handler = getattr(self, "_cmd_" + name, None)
            if handler is None and name in self.process.commands:
                handler = getattr(self.process, "cmd_" + name, None)
            if handler is None:
                owner = _processes.owner(name)
                if owner is not None:
                    self._msg(f"Команда «{name}» -- процесса «{owner.title}», выберите его", "warn")
                else:
                    self._msg(f"Неизвестная команда: {name}", "warn")
                continue
            if name in WALL_SCAN_COMMANDS and not self.process.uses_wall_scan:
                self._msg(f"В процессе «{self.process.title}» скан стены не используется", "warn")
                continue
            if name in OBJECT_SCAN_COMMANDS and not self.process.uses_object_scan:
                self._msg(f"В процессе «{self.process.title}» скан детали не используется", "warn")
                continue
            if self._stop.is_set() and name not in STOP_SAFE_COMMANDS:
                # СТОП already pressed: a command that was queued behind a busy handler must not start new work
                self._msg(f"Команда «{name}» отклонена: нажат СТОП", "warn")
                continue
            try:
                handler(**kw)
            except ElfinError as e:
                self._fault(f"Ошибка робота: {e}")
            except RuntimeError as e:  # a precondition not met ("connect first", ...) -- no traceback needed
                self._msg(f"Команда «{name}» не выполнена: {e}", "warn")
            except Exception as e:
                log.exception("command %s failed", name)
                self._msg(f"Команда «{name}» не выполнена: {e}", "error")

    def _tick(self):
        frame = self.cam.read(timeout_ms=200)
        if frame is None:
            self._camera_silent()
            return
        self._no_frame_since = None
        if hasattr(type(self.arm), "read_pose_with_joints"):
            pose, joints = self.arm.read_pose_with_joints()
        else:
            pose, joints = self.arm.read_tcp_pose().as_tuple(), None
        self._last_pose = pose
        if self._demo.run is not None:
            if time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
                self.arm.stop()
                self._demo.stop("браузер не отвечает")
            else:
                try:
                    self._demo.tick(self.arm)
                except RuntimeError as e:
                    self._msg(f"Демо прервано: {e}", "error")
        dist_mm = center_distance_mm(frame.depth_mm)
        active = self._scan or {}
        self.journal.add("frame", process=self.process.name, pose=pose, joints=joints,
                         center_mm=None if dist_mm is None else float(dist_mm),
                         kind=active.get("kind"), phase=active.get("phase"))

        protrusion_text, prot = "", None
        if dist_mm is not None:
            prot = self.safety.update(check_protrusion(frame.depth_mm, dist_mm))
            if prot.is_protruding:
                protrusion_text = f"Препятствие в кадре: {prot.closest_mm / 10.0:.1f} см"
                if self._scan is None:
                    self.controller.report_obstacle()
        # nearest thing ahead of the camera: wall centre or an obstacle in frame
        self._gap_mm = None if dist_mm is None else (
            min(dist_mm, prot.closest_mm) if prot is not None and prot.is_protruding and prot.closest_mm else dist_mm)
        self._update_ahead(frame.depth_mm, pose)
        if self._scan is None:
            self._jog_guard_tick(self._ahead_mm, pose)
            if self.tool_io.maybe_on:          # a job ended without closing its valve (done, any path): close
                self._tools_off()

        if self._scan is not None:
            # A scan owns the arm: no free distance hold / calibration sampling meanwhile.
            ahead = self._scan_guard_tick(frame, dist_mm)
            if prot is not None and prot.is_protruding and self._scan["kind"] not in ("tool", "object", "mill", "paint"):
                self._abort_scan(protrusion_text)   # (docking a tool: the table / tool is near the camera by design)
            elif ahead is not None:
                kind = self._scan["kind"]
                can_accept = ahead["kind"] == "near" and ahead["mm"] + 5.0 <= GUARD_ACCEPT_MAX_MM + 1e-6
                self._guard_offer = dict(mm=round(ahead["mm"]), kind=kind) if can_accept else None
                self._abort_scan(ahead["text"] + ". Сдвиньте начальный угол области или уменьшите её"
                                 + (" -- снятое сохранено, «Продолжить скан» после проверки" if kind == "scan" else "")
                                 + (". Если это часть стены (ступенька, пилястра) -- «Это часть стены» и повторите"
                                    if can_accept else ""))
            elif time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
                self._abort_scan("браузер не отвечает")
            elif self._scan["kind"] == "autocal":
                self._autocal_tick(frame, pose, dist_mm)
            else:
                self._scan_tick(pose, dist_mm)
                self._safe_hook("frame", self.process.frame_tick, pose)
            self._frame_no += 1
            if self._frame_no % PREVIEW_EVERY_N_FRAMES == 0:
                self._encode_preview(frame, prot)
            self._update_snapshot(pose, dist_mm, protrusion_text)
            return

        c = self.controller
        if c.state == STATE_CALIBRATING:
            c.add_calibration_sample(pose, dist_mm)
        if self.wall_cal.step in ("x", "y"):
            self.wall_cal.add_sample(pose)

        if c.state in MOTION_STATES:
            if time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
                self.arm.stop()
                c.state = STATE_READY
                self._msg("Браузер не отвечает -- удержание остановлено, рука стоит", "warn")
            else:
                decision = c.update(pose, dist_mm, prot.closest_mm if prot is not None else None)
                if decision.action == "speed":
                    self.arm.set_speed_along_axis(decision.axis, decision.speed_mm_s)
                elif decision.action == "stop":
                    self.arm.stop()
                    self._msg(f"Стоп: {c.fault_reason}", "error")

        self._frame_no += 1
        if self._frame_no % PREVIEW_EVERY_N_FRAMES == 0:
            self._encode_preview(frame, prot)
        self._update_snapshot(pose, dist_mm, protrusion_text)

    def _camera_silent(self):
        """No frame this tick. A MoveL / a queued route already sent goes on by itself on the controller, but
        without frames nothing here watches it: no obstacle check, no guard ahead, no heartbeat, no job step
        (a pause of the program is never taken). So a silence over CAMERA_STALL_S while the service drives the
        arm stops it. (SpeedL -- the hold, a jog -- also stops by its own watchdog; here it is told.)"""
        now = time.monotonic()
        since = self.__dict__.get("_no_frame_since")
        if since is None:
            self._no_frame_since = now
            return
        if now - since < CAMERA_STALL_S:
            return
        text = f"камера не присылает кадры {now - since:.1f} с"
        if self._scan is not None:
            self._abort_scan(text)
        elif self._demo.run is not None:             # the demo's MoveJ: its heartbeat check runs on a frame too
            self.arm.stop()
            self._demo.stop(text)
        elif self.controller.state in MOTION_STATES:
            self.arm.stop()
            self.controller.state = STATE_READY
            self._msg(f"Удержание остановлено: {text}, рука стоит", "error")
        else:
            return
        self._update_snapshot(self._last_pose, None, "")

    def _safe_hook(self, name, fn, *args):
        """A process's per-frame hook: an error there is logged once and never stops the control loop
        (it does not drive the arm -- a job that does goes through the station's own steps)."""
        try:
            fn(*args)
        except Exception:
            seen = self.__dict__.setdefault("_hook_errors", set())
            if name not in seen:
                seen.add(name)
                log.exception("process %s hook failed", name)

    def _safe_overlay(self, name, fn, img):
        """Drawing ON the preview must never cost the preview itself (or the control loop): an error is
        logged once per kind and the picture goes out without that overlay."""
        try:
            fn(img)
        except Exception:
            seen = self.__dict__.setdefault("_overlay_errors", set())
            if name not in seen:
                seen.add(name)
                log.exception("preview %s failed (picture sent without it)", name)

    def _encode_preview(self, frame, prot):
        h, w = frame.color_bgr.shape[:2]
        ph = int(PREVIEW_W * h / w)
        color = cv2.resize(frame.color_bgr, (PREVIEW_W, ph))
        depth = cv2.resize(colorize_depth(frame.depth_mm), (PREVIEW_W, ph))
        self._safe_overlay("process overlay", self.process.draw_overlay, color)
        for img in (color, depth):
            cv2.drawMarker(img, (PREVIEW_W // 2, ph // 2), (0, 255, 255), cv2.MARKER_CROSS, 22, 2)
        if prot is not None and prot.is_protruding and prot.closest_yx:
            py, px = prot.closest_yx
            cv2.circle(depth, (int(px * PREVIEW_W / w), int(py * ph / h)), 12, (0, 0, 255), 2)
        img = np.vstack([color, depth])
        self._safe_overlay("live edges", self._draw_live_edges, img)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self._lock:
                self._jpeg = buf.tobytes()

    def _instruction(self) -> str:
        if self._status == "disconnected":
            return "Нажмите «Подключить»: подключение к роботу и камере."
        if self._status in ("connecting", "warming"):
            return "Подключение и прогрев камеры (~10 с)..."
        if self._status == "error":
            return "Ошибка подключения -- см. сообщения ниже."
        if self.wall_cal.step in ("x", "y"):
            return _WALL_CAL_INSTRUCTIONS.get((self.wall_cal.step, self.wall_cal.phase_prompt()), "")
        return _INSTRUCTIONS.get(self.controller.state, "").replace("[r]", "«Начать» (дистанция)") \
            .replace("[e]", "«Готово»").replace("[s]", "«Старт удержания»").replace("[q]", "«СТОП»")

    def _update_snapshot(self, pose, dist_mm, protrusion_text):
        c, wc = self.controller, self.wall_cal
        cal = c.calibration
        snap = dict(
            status=self._status, error=self._error, sim=self.sim,
            instruction=self._instruction().replace("\n", " "),
            distance_mm=None if dist_mm is None else round(float(dist_mm), 1),
            target_mm=c.target_mm,
            pose=None if pose is None else [round(float(v), 2) for v in pose],
            obstacle=protrusion_text,
            state=c.state, fault_reason=c.fault_reason,
            distance_cal=None if cal is None else dict(axis=AXIS_NAMES[cal.axis], sign=cal.sign,
                                                       correlation=round(float(cal.correlation), 2)),
            wall_step=wc.step if wc.step in ("x", "y") else None,
            wall_x=None if wc.x is None else dict(axis=AXIS_NAMES[wc.x.axis], sign=wc.x.sign),
            wall_y=None if wc.y is None else dict(axis=AXIS_NAMES[wc.y.axis], sign=wc.y.sign),
            saved_calibration=self._saved_calibration_info(),
            calib=self._calib_progress(),
            calibrated=self._fully_calibrated(),
            corners=[None if p is None else [round(float(v), 1) for v in p[:3]] for p in self._corners],
            corner_rot_deg=(None if pose is None or self._corners[0] is None
                            else round(rotation_diff_deg(self._corners[0], pose), 1)),
            corner_rot_max=MAX_ROTATION_DIFF_DEG,
            reach=self._reach_info(),
            aim=self._aim_info_cached(),
            live_reach=self._live_info(),
            area=self._area_info(pose),
            tools=self._tools_info(),
            guard=dict(cm=round(self._guard_mm() / 10, 1), raised=bool(getattr(self, "_guard_accepted_mm", None)),
                       offer_cm=(None if getattr(self, "_guard_offer", None) is None else
                                 round(min(GUARD_ACCEPT_MAX_MM, self._guard_offer["mm"] + GUARD_ACCEPT_MARGIN_MM) / 10))),
            overlap=self._overlap,
            shift_mm=[round(self._shift[0]), round(self._shift[1])],
            on_battery=_on_battery(),
            resumable=(dict(done=self._resumable["cp"]._shot_index, total=self._plan.frames)
                       if self._resumable and self._plan is self._resumable["plan"] else None),
            confirm=(dict(kind=self._confirm["kind"], dist_cm=round(self._confirm["dist_mm"] / 10),
                          reach=self._confirm.get("reach", False))
                     if self._confirm and time.monotonic() < self._confirm["until"] else None),
            plan=None if self._plan is None else dict(
                cols=self._plan.cols, rows=self._plan.rows, frames=self._plan.frames,
                span_x_mm=round(self._plan.span_x_mm), span_y_mm=round(self._plan.span_y_mm),
                step_x_mm=round(self._plan.step_x_mm), step_y_mm=round(self._plan.step_y_mm),
                estimate_s=round(self._plan.estimate_s())),
            plan_error=self._plan_error,
            scan=self._scan_info(),
            result=self._result,
            heartbeat_age_s=round(time.monotonic() - self._last_heartbeat, 1),
            quicklink=self._ql_state,
            messages=list(self._messages)[-12:],
            process=self.process.name,
            processes=[p.info() for p in self._processes.values()],
            object_scan=self._object_info(),
            demo=self._demo.info(),
        )
        try:
            snap.update(self.process.snapshot())
        except Exception:
            log.exception("process snapshot")
        with self._lock:
            self._snapshot = snap

    # Live feedback for the calibration coach in the panel. Thresholds are
    # what makes a calibration trustworthy in practice: a clear dominant axis
    # with enough travel, and (for distance) a strong correlation between that
    # axis and the measured distance.
    CAL_MIN_TRAVEL_DIST_MM = 30.0
    CAL_MIN_TRAVEL_WALL_MM = 20.0
    CAL_MIN_CORR = 0.85

    def _calib_progress(self):
        c, wc = self.controller, self.wall_cal
        if c.state == STATE_CALIBRATING:
            samples = list(c.samples)
            if not samples:
                return dict(kind="distance", n=0, ok=False)
            axes = np.array([s.axis_mm[:3] for s in samples], dtype=float)
            dist = np.array([s.distance_mm for s in samples], dtype=float)
            ranges = axes.max(axis=0) - axes.min(axis=0)
            dom = int(np.argmax(ranges))
            corr = None
            if len(samples) >= 5 and axes[:, dom].std() > 1e-6 and dist.std() > 1e-6:
                corr = float(np.corrcoef(axes[:, dom], dist)[0, 1])
            travel = float(ranges[dom])
            others = sorted(ranges)[:2]
            single_axis = travel < 1.0 or max(others) < 0.3 * travel
            ok = travel >= self.CAL_MIN_TRAVEL_DIST_MM and corr is not None and abs(corr) >= self.CAL_MIN_CORR
            return dict(kind="distance", n=len(samples), axis=AXIS_NAMES[dom], travel_mm=round(travel, 1),
                        need_travel_mm=self.CAL_MIN_TRAVEL_DIST_MM, dist_min=round(float(dist.min()), 1),
                        dist_max=round(float(dist.max()), 1), corr=None if corr is None else round(corr, 2),
                        need_corr=self.CAL_MIN_CORR, single_axis=bool(single_axis), ok=bool(ok))
        if wc.step in ("x", "y"):
            samples = list(wc.samples)
            if not samples:
                return dict(kind=wc.step, n=0, ok=False, phase=wc.phase)
            axes = np.array([p[:3] for p in samples], dtype=float)
            ranges = axes.max(axis=0) - axes.min(axis=0)
            dom = int(np.argmax(ranges))
            travel = float(ranges[dom])
            others = sorted(ranges)[:2]
            return dict(kind=wc.step, n=len(samples), axis=AXIS_NAMES[dom], travel_mm=round(travel, 1),
                        need_travel_mm=self.CAL_MIN_TRAVEL_WALL_MM, phase=wc.phase,
                        single_axis=bool(travel < 1.0 or max(others) < 0.3 * travel),
                        ok=bool(travel >= self.CAL_MIN_TRAVEL_WALL_MM))
        return None

    def _fully_calibrated(self) -> bool:
        return self.controller.calibration is not None and self.wall_cal.x is not None and self.wall_cal.y is not None

    def _scan_info(self):
        s = self._scan
        if s is None:
            return None
        cp = s.get("cp")
        phase = cp.state if (s["phase"] == "scan" and cp is not None) else s["phase"]
        total = self._plan.frames if self._plan else 0
        done = cp._shot_index if cp is not None else 0
        if s["phase"] == "dry":
            done, total = s.get("idx", 0), len(s.get("points", []))
        if s["phase"] == "trajdry":
            done, total = s.get("idx", 0), len(s.get("route", []))
        if s["phase"] == "stream":
            done, total = s.get("cur", 0), len(s.get("cmds", []))
        if s["kind"] == "tool":
            done, total = s.get("idx", 0), len(s.get("steps", []))
            st = s["steps"][min(s["idx"], len(s["steps"]) - 1)] if s.get("steps") else None
            phase = st[2] if st else phase
        if s["kind"] == "reloc":
            done, total = s.get("step", 0) + (1 if s["phase"] == "reloc_wait" else 0), 4
        if s["kind"] == "autocal":
            done, total = s.get("axis_i", 0), 3
        if s["kind"] == "object":
            ji = s["job"].info()
            phase, done, total = ji["phase"], ji["shots"], ji["max_views"]
            return dict(kind="object", phase=phase, phase_ru=ji["phase_ru"], done=done, total=total, row=None,
                        rows=None, elapsed_s=round(time.monotonic() - s["t0"]), points=ji["points"],
                        frontier=ji["frontier"], searching=ji["searching"])
        return dict(kind=s["kind"], phase=phase, phase_ru=SCAN_PHASE_RU.get(phase, phase), done=done, total=total,
                    waiting=bool(s.get("waiting")),
                    row=(cp._row + 1) if cp is not None else None, rows=self._plan.rows if self._plan else None,
                    elapsed_s=round(time.monotonic() - s["t0"]))

    # --- scan: corners / plan --------------------------------------------------

    def _replan(self):
        self._plan, self._plan_error = None, ""
        self._guard_accepted_mm, self._guard_offer = None, None     # a new area: back to the default threshold
        self._reach, self._reach_report, self._reach_shift = None, None, None
        if self._corners[0] is None or self._corners[1] is None or not self._fully_calibrated() or self.cam is None:
            return
        try:
            intr = self.cam.intrinsics
            mx = compute_overlap_step_mm(intr, self.controller.target_mm, self._overlap)
            my = compute_overlap_step_y_mm(intr, self.controller.target_mm, self._overlap)
            self._plan = plan_grid(self._corners[0], self._corners[1], self.wall_cal.x.axis, self.wall_cal.y.axis,
                                   mx, my, move_speed_mm_s=X_SPEED_MM_S)
        except PlanError as e:
            self._plan_error = str(e)
            return
        self._start_reach()

    # --- scan: reachability check (inverse kinematics on the controller, the arm does not move) ---

    def _ik(self):
        tcp = self._arm_tcp
        return lambda pose, seed: self.arm.inverse_kin(pose, seed, tcp)

    def _start_reach(self):
        if self.arm is None or self._plan is None:
            return
        cal = self.controller.calibration
        self._reach_from_pose = self.arm.read_tcp_pose().as_tuple()
        self._reach_report_pose = None
        job = reach_job(self._plan, self._ik(), self._reach_from_pose, self.arm.read_joint_pose(),
                        self._joint_limits, depth_axis=None if cal is None else cal.axis,
                        depth_sign=1 if cal is None else -cal.sign,   # cal.sign +1: + along the axis = farther
                        joint_vmax=self._joint_vmax, speeds=(MOVE_TO_START_SPEED_MM_S, X_SPEED_MM_S),
                        space=self._space)
        self._reach = dict(job=job, kind="check", plan=self._plan, done=0, total=0)

    def _reach_tick(self):
        """Advances the running reachability job by a few IK calls -- never stalls the control loop.
        With no such job: the live probe for the camera view (which way along the wall can the arm go)."""
        r = self._reach
        if self._scan is not None:
            return
        if self._stop.is_set():              # СТОП: no new calculation starts, a running one is dropped
            self._reach = None
            return
        if r is None:
            if self._area is not None:
                self._area_tick()
            elif not self._process_idle_tick():
                self._live_tick()
            return
        if r["plan"] is not self._plan:
            self._reach = None
            return
        try:
            for _ in self._ik_calls():
                r["done"], r["total"] = next(r["job"])
        except StopIteration as stop:
            self._reach = None
            if r["kind"] == "check":
                self._reach_finished(stop.value)
            else:
                self._reach_shift = stop.value or "none"
                if stop.value:
                    self._msg("Подсказка: " + self._shift_words(*stop.value) + " -- все кадры станут зелёными")
                else:
                    self._msg("Сдвиг области в пределах ±30 см не помогает -- отметьте углы в другом месте "
                              "или переставьте робота", "warn")
        except ElfinError as e:   # a failed calculation is not a robot fault: the arm is not moving for it
            self._reach = None
            self._msg(f"Проверка досягаемости прервана: {e}", "warn")

    def _ik_calls(self):
        """How many IK steps a background job may take this tick: REACH_CALLS_PER_TICK while the arm moves
        (the hold / a jog need the loop), as many as fit in REACH_IDLE_BUDGET_S while it stands still."""
        if self._arm_moving():
            yield from range(REACH_CALLS_PER_TICK)
            return
        end = time.monotonic() + REACH_IDLE_BUDGET_S
        n = 0
        while n < REACH_CALLS_PER_TICK or time.monotonic() < end:
            yield n
            n += 1

    def _process_idle_tick(self) -> bool:
        """The active process's own calculation (Process.idle_tick); an error there never stops the loop."""
        try:
            return bool(self.process.idle_tick())
        except Exception:
            log.exception("process %s idle_tick failed", self.process.name)
            return False

    def _live_tick(self):
        if self.wall_cal.x is None or self.wall_cal.y is None or self.arm is None:
            self._live_job = self._live = None
            return
        if self._live_job is None:
            if time.monotonic() - self._live_t < LIVE_PROBE_PERIOD_S:
                return
            wx, wy = self.wall_cal.x, self.wall_cal.y
            self._live_job = live_probe_job(self._ik(), self.arm.read_tcp_pose().as_tuple(), self.arm.read_joint_pose(),
                                            self._joint_limits, (wx.axis, wx.sign), (wy.axis, wy.sign),
                                            space=self._space)
        try:
            for _ in range(LIVE_CALLS_PER_TICK):
                next(self._live_job)
        except StopIteration as stop:
            self._live_job, self._live_t = None, time.monotonic()
            self._live = dict(self._live_hysteresis(stop.value), t=self._live_t)
        except ElfinError as e:   # a failed calculation is not a robot fault
            self._live_job, self._live, self._live_t = None, None, time.monotonic()
            log.warning("live probe failed: %s", e)

    _RANK = {"ok": 0, "warn": 1, "bad": 2}

    def _live_hysteresis(self, new: dict) -> dict:
        """Worse colours show at once; better ones only after LIVE_BETTER_AFTER probes in a row --
        a pose right at a threshold must not make the edge blink."""
        old = self._live
        if old is None:
            self._live_better = {}
            return new
        dirs = {}
        for d, cur in new["dirs"].items():
            prev = old["dirs"].get(d)
            if prev is None or self._RANK[cur[0]] >= self._RANK[prev[0]]:
                self._live_better[d] = 0
                dirs[d] = cur
            else:
                self._live_better[d] = self._live_better.get(d, 0) + 1
                dirs[d] = cur if self._live_better[d] >= LIVE_BETTER_AFTER else prev
                if dirs[d] is cur:
                    self._live_better[d] = 0
        return dict(new, dirs=dirs)

    def _draw_live_edges(self, img):
        """The live probe painted straight into the camera picture: always on the picture's edges,
        and as fresh as the video (no page layout, no extra polling)."""
        lv = self._live
        if lv is None or self._scan is not None or time.monotonic() - lv["t"] > LIVE_PROBE_MAX_AGE_S:
            return
        col = {"ok": (113, 193, 76), "warn": (60, 162, 230), "bad": (102, 64, 255)}   # BGR: green / orange / red
        h, w = img.shape[:2]
        for d, (st, _why) in lv["dirs"].items():
            t = 4 if st == "ok" else 12
            box = {"right": (w - t, 0, w, h), "left": (0, 0, t, h), "up": (0, 0, w, t), "down": (0, h - t, w, h)}[d]
            if st == "ok":
                over = img.copy()
                cv2.rectangle(over, box[:2], (box[2] - 1, box[3] - 1), col[st], -1)
                cv2.addWeighted(over, 0.6, img, 0.4, 0, dst=img)
            else:
                cv2.rectangle(img, box[:2], (box[2] - 1, box[3] - 1), col[st], -1)
        if lv.get("j5") is not None:
            st = lv["here"][0]
            txt = f"J5 {lv['j5']:.0f} deg" + {"ok": "", "warn": "  near singularity", "bad": "  SINGULARITY"}[st]
            cv2.putText(img, txt, (16, h - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, txt, (16, h - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255) if st == "ok" else col[st], 1, cv2.LINE_AA)

    def _live_info(self):
        lv = self._live
        if lv is None or self._scan is not None or time.monotonic() - lv["t"] > LIVE_PROBE_MAX_AGE_S:
            return None
        return dict(j5=None if lv["j5"] is None else round(float(lv["j5"]), 1),
                    here=dict(s=lv["here"][0], why=lv["here"][1]),
                    dirs={k: dict(s=v[0], why=v[1]) for k, v in lv["dirs"].items()})

    def _reach_to_end(self):
        r = self._reach
        try:
            while True:
                if self._stop.is_set():
                    self._reach = None
                    raise RuntimeError("проверка остановлена кнопкой СТОП")
                next(r["job"])
        except StopIteration as stop:
            self._reach = None
            self._reach_finished(stop.value)

    def _reach_finished(self, report):
        self._reach_report = report
        self._reach_report_pose = getattr(self, "_reach_from_pose", None)   # the report is valid from this pose
        n = report.counts()
        if report.worst == "ok":
            self._msg(f"Досягаемость: все {len(report.points)} кадров в порядке")
            return
        first = next(p for p in report.points if p.status == report.worst)
        self._msg(f"Досягаемость: красных {n['bad']}, жёлтых {n['warn']}. Кадр {first.index + 1}: {first.reason}",
                  "warn" if report.worst == "warn" else "error")
        if report.worst != "bad" or self.wall_cal.x is None or self.wall_cal.y is None:
            return
        wx, wy = self.wall_cal.x, self.wall_cal.y

        def shift_pose(p, dx, dy):
            q = list(p)
            q[wx.axis] += wx.sign * dx
            q[wy.axis] += wy.sign * dy
            return tuple(q)

        sx, sy = self._shift
        cands = shift_candidates((-SHIFT_MAX_MM - sx, SHIFT_MAX_MM - sx), (-SHIFT_MAX_MM - sy, SHIFT_MAX_MM - sy))
        job = shift_job(self._plan, self._ik(), self.arm.read_joint_pose(), self._joint_limits, shift_pose, cands)
        self._reach = dict(job=job, kind="shift", plan=self._plan, done=0, total=0)

    @staticmethod
    def _shift_words(dx: float, dy: float) -> str:
        parts = []
        if dx:
            parts.append(f"{'вправо' if dx > 0 else 'влево'} на {abs(dx) / 10:.0f} см")
        if dy:
            parts.append(f"{'вверх' if dy > 0 else 'вниз'} на {abs(dy) / 10:.0f} см")
        return "сдвиньте область " + " и ".join(parts)

    def _reach_info(self):
        r, rep, plan = self._reach, self._reach_report, self._plan
        if plan is None or (r is None and rep is None):
            return None
        info = dict(running=None, cols=plan.cols, rows=plan.rows, points=None, counts=None, worst=None,
                    reason=None, shift=None, shift_none=self._reach_shift == "none")
        if r is not None:
            info["running"] = dict(kind=r["kind"], pct=round(100 * r["done"] / r["total"]) if r["total"] else 0)
        if rep is not None:
            wx, wy = self.wall_cal.x, self.wall_cal.y
            right = plan.x_sign * (wx.sign if wx is not None else 1) > 0   # columns run to the right on the wall
            up = plan.y_sign * (wy.sign if wy is not None else 1) > 0      # rows run upwards
            info["points"] = [dict(n=p.index + 1, x=p.col if right else plan.cols - 1 - p.col,
                                   y=p.row if up else plan.rows - 1 - p.row, s=p.status, why=p.reason)
                              for p in rep.points]
            info["counts"], info["worst"] = rep.counts(), rep.worst
            first = next((p for p in rep.points if p.status == rep.worst), None)
            info["reason"] = None if first is None or rep.worst == "ok" else f"кадр {first.index + 1}: {first.reason}"
        if isinstance(self._reach_shift, tuple):
            dx, dy = self._reach_shift
            info["shift"] = dict(dx=dx, dy=dy, text=self._shift_words(dx, dy))
        return info

    def _cmd_corner(self, n: int = 1):
        self._require_ready()
        if not self._fully_calibrated():
            raise RuntimeError("сначала откалибруйте дистанцию и оси X/Y (или загрузите сохранённую калибровку)")
        if self._scan is not None:
            raise RuntimeError("идёт скан")
        n = 1 if int(n) == 1 else 2
        pose = self.arm.read_tcp_pose().as_tuple()
        self._corners[n - 1] = pose
        self._shift = [0.0, 0.0]
        self._confirm = None
        self._replan()
        self._msg(f"Угол {n} отмечен")

    def _cmd_corners_clear(self):
        self._corners = [None, None]
        self._shift = [0.0, 0.0]
        self._confirm = None
        self._replan()

    def _cmd_shift_area(self, dx: float = 0.0, dy: float = 0.0):
        """Moves both corners along the wall: dx > 0 = right, dy > 0 = up (mm, wall
        calibration directions). For neighbouring patches of a bigger wall without
        re-aiming the corners by hand."""
        if self._scan is not None:
            raise RuntimeError("идёт скан")
        if self._corners[0] is None or self._corners[1] is None:
            raise RuntimeError("сначала задайте оба угла")
        if not self._fully_calibrated():
            raise RuntimeError("нужна калибровка")
        dx, dy = float(dx), float(dy)
        tx, ty = self._shift[0] + dx, self._shift[1] + dy
        if abs(tx) > SHIFT_MAX_MM + 1e-6 or abs(ty) > SHIFT_MAX_MM + 1e-6:
            raise RuntimeError(f"дальше {SHIFT_MAX_MM / 10:.0f} см от отмеченных углов сдвигать нельзя -- "
                               "для дальнего участка отметьте углы заново")
        self._shift = [tx, ty]
        self._confirm = None
        wx, wy = self.wall_cal.x, self.wall_cal.y
        new = []
        for c in self._corners:
            p = list(c)
            p[wx.axis] += wx.sign * dx
            p[wy.axis] += wy.sign * dy
            new.append(tuple(p))
        self._corners = new
        self._replan()
        parts = []
        if dx:
            parts.append(f"{'вправо' if dx > 0 else 'влево'} на {abs(dx) / 10:.0f} см")
        if dy:
            parts.append(f"{'вверх' if dy > 0 else 'вниз'} на {abs(dy) / 10:.0f} см")
        self._msg("Область сдвинута " + " и ".join(parts) +
                  f" (всего от углов: вбок {self._shift[0] / 10:+.0f} см, вверх {self._shift[1] / 10:+.0f} см)"
                  " -- сначала «Сухой прогон», потом «Скан»")

    def _cmd_set_overlap(self, value: float = OVERLAP_FRACTION):
        v = float(value)
        if not 0.3 <= v <= 0.8:
            raise RuntimeError("перекрытие должно быть от 0.3 до 0.8")
        self._overlap = v
        self._replan()

    # --- scan: run -------------------------------------------------------------

    def _cmd_dry_run(self):
        self._start_scan("dry")

    RELOC_STEP_MM = 130.0      # the 2nd frame: this far along the camera's image-right (wider patch -> rotation)

    RELOC_TEST_MOVE = [400.0, 0.0, 0.0, 0.0, 0.0, 5.0]    # the "virtual move" of the self-test: 40 cm + 5 deg

    def _cmd_relocalize(self, run: str = "", test: float = 0.0):
        """The robot was moved: find the scan's map from the NEW place (relocalize.py). Two frames of the
        scanned wall (here + 13 cm along the camera's right), joined by the robot poses, are searched on the
        map in a worker process; the result ties the map to the current base (relocalized.json)."""
        import re
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("уже идёт скан или прогон")
        if not re.fullmatch(r"\d{8}_\d{6}", str(run)) or not os.path.isfile(os.path.join(RUNS_DIR, run, "stitched.ply")):
            raise RuntimeError("нет такого скана (или у него нет облака stitched.ply)")
        if self._pool is None:
            raise RuntimeError("нет фоновой обработки -- переподключитесь")
        from rawshan.calib import to_base as TB
        from rawshan.calib.collect import pose_to_T
        if TB.calibration() is None:
            raise RuntimeError("камера не откалибрована на руке (hand_eye.json + color_depth.json)")
        T_old = TB.base_from_cloud(os.path.join(RUNS_DIR, run), original=True)
        pose0 = self.arm.read_tcp_pose().as_tuple()
        X, CD = TB.calibration()
        right = (pose_to_T(pose0)[:3, :3] @ X[:3, :3])[:, 0]           # the camera's image-right, base frame
        # three frames: here, 13 cm right, 13 cm left (26 cm of extra width pins the rotation about the
        # wall normal: offline 2 -> 3 frames took the error at the wall 2.45 -> 1.08 mm, max 5.6 -> 1.4 mm)
        pose1 = tuple(list(np.add(pose0[:3], right * self.RELOC_STEP_MM)) + list(pose0[3:6]))
        pose2 = tuple(list(np.add(pose0[:3], -right * self.RELOC_STEP_MM)) + list(pose0[3:6]))
        if self._gap_mm is not None and self._gap_mm < 200.0:
            raise RuntimeError("камера ближе 20 см к стене -- отъедьте на ~26 см")
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        # self-test without moving the robot: the frames are handed over as if the base had been moved by
        # RELOC_TEST_MOVE -- the search must find exactly that move; the answer is compared, NOT saved
        M = pose_to_T(self.RELOC_TEST_MOVE) if test else None
        self._scan = dict(kind="reloc", phase="reloc_cap", step=0, t0=time.monotonic(), sent=False, run=run,
                          route=[(pose1, MOVE_TO_START_SPEED_MM_S, "вправо"), (pose2, MOVE_TO_START_SPEED_MM_S, "влево"),
                                 (tuple(pose0), MOVE_TO_START_SPEED_MM_S, "назад")], idx=0, raws=[], T_old=T_old,
                          X=X, CD=CD, settle_until=time.monotonic() + 0.6, M=M)
        if test:
            self._msg("Проверка привязки: робот стоит, но расчёт считает, что его сдвинули на 40 см и повернули на 5°. "
                      "Ответ сравнится с этим и НЕ сохранится")
        self._msg(f"Привязка к скану {run}: 3 снимка -- здесь, на {self.RELOC_STEP_MM / 10:.0f} см вправо и влево вдоль "
                  "кадра, потом рука вернётся. Камера должна смотреть на уже снятую стену")

    def _reloc_tick(self, s):
        from rawshan.calib.collect import pose_to_T
        if s["phase"] == "reloc_cap":
            if time.monotonic() < s["settle_until"]:
                return
            self.arm.wait_until_ready()
            ci = self.cam.intrinsics
            intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
            depth, color, ir = grab_frames(self.cam, CAPTURE_FRAMES, CAPTURE_FLUSH_S)
            pose = self.arm.read_tcp_pose().as_tuple()
            T_frame = pose_to_T(pose) @ s["X"] @ s["CD"]
            if s.get("M") is not None:
                T_frame = s["M"] @ T_frame                  # as seen from the virtually moved base
            s["raws"].append((depth, color, ir, intr, T_frame.tolist()))
            s["step"] += 1
            if len(s["raws"]) < 3:
                s.update(phase="reloc_move", idx=len(s["raws"]) - 1)
            else:
                from rawshan.scan import relocalize as RL
                d = os.path.join(RUNS_DIR, s["run"])
                try:    # keep the frames: a doubtful result can be re-run offline (relocalize.relocalize_job)
                    fn = os.path.join(d, time.strftime("reloc_frames_%Y%m%d_%H%M%S.npz"))
                    np.savez_compressed(fn, **{f"{k}{i}": v for i, r in enumerate(s["raws"])
                                               for k, v in zip(("depth", "color", "ir"), r[:3])},
                                        intr=json.dumps(s["raws"][0][3]), T=np.array([r[4] for r in s["raws"]]),
                                        T_old=np.asarray(s["T_old"]),
                                        M=np.asarray(s["M"]) if s.get("M") is not None else np.eye(4))
                except Exception:
                    log.exception("saving relocalization frames")
                s["future"] = self._pool.submit(RL.relocalize_job, d, s["raws"], s["T_old"].tolist())
                s["raws"] = None
                s.update(phase="reloc_wait", idx=2, back=False)
            return
        if s["phase"] == "reloc_move":
            if self._move_step(s, s["route"][s["idx"]][0], MOVE_TO_START_SPEED_MM_S):
                s.update(phase="reloc_cap", settle_until=time.monotonic() + 0.6)
            return
        if s["phase"] == "reloc_wait":
            if not s["back"]:                       # back to where the operator put the camera, while it computes
                if self._move_step(s, s["route"][2][0], MOVE_TO_START_SPEED_MM_S):
                    s["back"] = True
                return
            fut = s["future"]
            if not fut.done():
                return
            self._scan = None
            try:
                T, info = fut.result()
            except Exception as e:
                log.exception("relocalize failed")
                self._msg(f"Привязка не удалась: {e}", "error")
                return
            if not info.get("ok"):
                self._msg(f"Не нашёл себя на скане уверенно ({info.get('why', '')}): совпадение {info['score']}, "
                          f"запас {info['margin']}. Наведите камеру на участок с деталями (трещины, ребро) и повторите",
                          "warn")
                return
            from rawshan.scan import relocalize as RL
            if s.get("M") is not None:
                self._reloc_test_report(s, np.array(T), info)
                return
            RL.save(os.path.join(RUNS_DIR, s["run"]), np.array(T), info)
            self._msg(f"Нашёл себя на скане {s['run']}: робот сдвинут на {info['moved_mm'] / 10:.1f} см, повёрнут на "
                      f"{info['moved_deg']:.1f}° (совпадение {info['score']}, {info['seconds']:.0f} с). Траектория, прогон и "
                      "наведение теперь от нового места -- проверьте наведением 2-3 детали")
            return

    def _reloc_test_report(self, s, T, info):
        """Self-test result: the error AT THE WALL over the whole map between the answer and the truth
        (virtual move x the scan's own tie to the base)."""
        from rawshan.calib import to_base as TB
        d = os.path.join(RUNS_DIR, s["run"])
        truth = s["M"] @ s["T_old"]
        fr = TB.map_frame(os.path.join(d, "heightmap.npz"))
        from rawshan.scan.wall_heightmap import load_heightmap
        h, (u0, u1, v0, v1), cell = load_heightmap(d)
        uu, vv = np.meshgrid(np.linspace(u0, u1, 15), np.linspace(v0, v1, 9))
        P = fr[0] + uu.ravel()[:, None] * fr[1] + vv.ravel()[:, None] * fr[2]          # map points, cloud frame mm
        e = np.linalg.norm((P @ T[:3, :3].T + T[:3, 3]) - (P @ truth[:3, :3].T + truth[:3, 3]), axis=1)
        self._msg(f"Проверка привязки: нашёл переезд {info['moved_mm'] / 10:.1f} см / {info['moved_deg']:.1f}° "
                  f"(задано 40 см / 5°, учтите и сам наклон основания). Ошибка у стены по всей карте: в среднем "
                  f"{e.mean():.1f} мм, максимум {e.max():.1f} мм (совпадение {info['score']}, {info['seconds']:.0f} с)",
                  "info" if e.mean() < 5 else "warn")

    def _cmd_point_at(self, run: str = "", u: float = 0.0, v: float = 0.0):
        """Accuracy check: the camera's optical axis to a point picked on the map (u, v, mm), 26 cm off
        the wall, the scan's orientation. The yellow cross should land on the detail picked -- the miss
        is the error of the whole chain (scan -> map -> hand-eye -> arm)."""
        import re
        from rawshan.motion import arm_route as PF
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("уже идёт скан или прогон")
        d = _map_dir(run)
        if d is None:
            raise RuntimeError("нет такого скана или стены")
        from rawshan.calib import solve as HE
        from rawshan.calib import to_base as TB
        he = HAND_EYE_FILE
        T = TB.base_from_cloud(d)
        fr = TB.map_frame(os.path.join(d, "heightmap.npz"))
        if T is None or fr is None or not os.path.isfile(he):
            raise RuntimeError("скан не в координатах робота (нет калибровки камеры на руке или карта старая)")
        h = PF.map_height(d, float(u), float(v))
        if h is None:
            raise RuntimeError("в этой точке карты нет данных")
        P = TB.map_to_base(T, fr, float(u), float(v), h)
        try:
            pose = PF.camera_pose_for_point(P, TB.normal_in_base(T, fr), TB.scan_pose(d), HE.load(he))
        except ValueError as e:
            raise RuntimeError(str(e))
        cal = self.controller.calibration
        if cal is not None and not PF._inside(np.array(pose[:3]), PF.visited_boxes(d, cal.axis, cal.sign)):
            raise RuntimeError("для этой точки руке пришлось бы выйти за зону, где она была при скане (там могут быть "
                               "трубы, рамы) -- выберите точку ближе к середине скана")
        route = [(pose, MOVE_TO_START_SPEED_MM_S, "к точке")]
        red = False
        if hasattr(self.arm, "inverse_kin"):
            try:
                job = PF.route_check(route, self._ik(), self.arm.read_tcp_pose().as_tuple(), self.arm.read_joint_pose(),
                                     self._joint_limits, self._joint_vmax, self._space,
                                     start_speed=MOVE_TO_START_SPEED_MM_S, step_mm=10.0)
                while True:
                    next(job)
            except StopIteration as stop:
                rep = stop.value
                for st_, text in rep["issues"][:3]:
                    self._msg(("Красное: " if st_ == "bad" else "Жёлтое: ") + text, "warn")
                red = rep["worst"] == "bad"
            except ElfinError as e:
                raise RuntimeError(f"проверка не удалась: {e}")
        if not self._long_move_ok("pointat", pose, "к точке", reach_red=red):
            return
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        R = T[:3, :3]
        self._point_target = dict(run=run, u=round(float(u), 1), v=round(float(v), 1), h=round(h, 1),
                                  base=[float(x) for x in P], normal=TB.normal_in_base(T, fr).tolist(),
                                  U=(R @ fr[1]).tolist(), V=(R @ fr[2]).tolist(), arrived=False)
        self._scan = dict(kind="pointat", phase="trajdry", route=route, idx=0, sent=False, t0=time.monotonic(),
                          first_speed=MOVE_TO_START_SPEED_MM_S)
        self._msg(f"Навожу камеру на точку карты ({float(u):.0f}, {float(v):.0f}) мм -- робот в "
                  f"({P[0]:.0f}, {P[1]:.0f}, {P[2]:.0f}) мм")

    @staticmethod
    def _scan_end_pose(d):
        """The flange pose of a scan's LAST shot (shot_NN/meta.json), in the scan's original base."""
        shots = sorted(n for n in os.listdir(d) if n.startswith("shot_") and
                       os.path.isfile(os.path.join(d, n, "meta.json")))
        if not shots:
            return None
        with open(os.path.join(d, shots[-1], "meta.json"), encoding="utf-8") as f:
            return json.load(f)["pose"], len(shots)

    def _cmd_goto_scan_end(self, run: str = ""):
        """After the robot was moved and re-found on this scan (relocalize): bring the camera back to where
        the scan ENDED (its last shot, carried into the current base) -- the corner the next area starts
        from. Without a re-find (robot not moved) the scan's own pose is used. Same checks as "point at":
        only inside the space the arm swept during the scan, route through the controller's IK."""
        from rawshan.motion import arm_route as PF
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("уже идёт скан или прогон")
        d = _map_dir(run)
        if d is None or os.path.isfile(os.path.join(d, "wall.json")):
            raise RuntimeError("нет такого скана (для стены -- выберите её последний скан)")
        from rawshan.calib import to_base as TB
        end = self._scan_end_pose(d)
        if end is None:
            raise RuntimeError("у скана нет снимков с позами руки")
        pose0, n = end
        moved = TB.relocalized(d) is not None
        pose = tuple(TB.move_pose(TB.base_moved(d), pose0)) if moved else tuple(pose0)
        cal = self.controller.calibration
        if cal is not None and not PF._inside(np.array(pose[:3]), PF.visited_boxes(d, cal.axis, cal.sign)):
            raise RuntimeError("конец скана вне зоны, где рука была при скане -- так быть не должно, проверьте привязку")
        route = [(pose, MOVE_TO_START_SPEED_MM_S, "к концу скана")]
        red = False
        if hasattr(self.arm, "inverse_kin"):
            try:
                job = PF.route_check(route, self._ik(), self.arm.read_tcp_pose().as_tuple(), self.arm.read_joint_pose(),
                                     self._joint_limits, self._joint_vmax, self._space,
                                     start_speed=MOVE_TO_START_SPEED_MM_S, step_mm=10.0)
                while True:
                    next(job)
            except StopIteration as stop:
                rep_ = stop.value
                for st_, text in rep_["issues"][:3]:
                    self._msg(("Красное: " if st_ == "bad" else "Жёлтое: ") + text, "warn")
                red = rep_["worst"] == "bad"
            except ElfinError as e:
                raise RuntimeError(f"проверка не удалась: {e}")
        if red:
            raise RuntimeError("с этого места рука не дотягивается до конца скана -- робот переставлен слишком далеко "
                               "(см. подсказку «не дальше N см» перед сканом)")
        if not self._long_move_ok("pointat", pose, "к концу скана", reach_red=red):
            return
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        self._point_target = None
        self._scan = dict(kind="pointat", phase="trajdry", route=route, idx=0, sent=False, t0=time.monotonic(),
                          first_speed=MOVE_TO_START_SPEED_MM_S)
        self._msg(f"Еду к концу скана {run} (снимок {n})" + (" -- с поправкой на переезд робота" if moved else
                  " -- робот не переставлен (привязки нет)") +
                  ". Там -- «Максимальная область» в нужную сторону")

    # --- aim check: the miss of "point the camera at", measured by a click on the picture --------------

    def _aim_checks(self):
        from rawshan.calib import to_base as TB
        try:
            with open(TB.CHECKS_FILE, encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return []

    def _cmd_point_miss(self, x: float = 0.5, y: float = 0.5):
        """The operator clicked the color picture where the detail really is (x, y in 0..1 of the color
        image) after "point the camera at": the miss in mm along the wall / up, kept for statistics."""
        from rawshan.calib import to_base as TB
        from rawshan.calib import calib_color as CC
        from rawshan.calib import solve as HE
        pt = getattr(self, "_point_target", None)
        if pt is None or not pt.get("arrived") or self._scan is not None or self._last_pose is None:
            raise RuntimeError("сначала «Навести камеру» и дождаться, пока рука встанет")
        if not os.path.isfile(CC.OUT_FILE):
            raise RuntimeError("нет калибровки цветной камеры (color_intrinsics.json)")
        K, dist = CC.load()
        D, miss = TB.miss_from_click(self._last_pose, HE.load(HAND_EYE_FILE),
                                     K, dist, float(x) * 1280.0, float(y) * 800.0, pt["base"], pt["normal"])
        du, dv = float(miss @ np.asarray(pt["U"])), float(miss @ np.asarray(pt["V"]))
        corr = TB.aim_correction()
        rec = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), run=pt["run"], u=pt["u"], v=pt["v"],
                   du=round(du, 2), dv=round(dv, 2), miss_base=[round(float(m), 2) for m in miss],
                   correction=None if corr is None else [round(float(c), 2) for c in corr])
        checks = self._aim_checks()
        checks.append(rec)
        with open(TB.CHECKS_FILE, "w", encoding="utf-8") as f:
            json.dump(checks, f, indent=1, ensure_ascii=False)
        st = self._aim_info()
        self._msg(f"Промах: {abs(du):.1f} мм {'вправо' if du > 0 else 'влево'}, {abs(dv):.1f} мм "
                  f"{'вверх' if dv > 0 else 'вниз'} (всего {math.hypot(du, dv):.1f} мм) -- деталь относительно крестика. "
                  f"По {st['n']} точкам: в среднем {st['mean_du']:+.1f} / {st['mean_dv']:+.1f} мм, разброс {st['sd_mm']:.1f} мм")

    def _aim_info(self):
        from rawshan.calib import to_base as TB
        corr = TB.aim_correction() if "to_base" in sys.modules else None
        cur = None if corr is None else [round(float(c), 2) for c in corr]
        rs = [r for r in self._aim_checks() if r.get("correction") == cur]    # measured with the current correction
        pt = getattr(self, "_point_target", None)
        out = dict(n=len(rs), awaiting=bool(pt and pt.get("arrived") and self._scan is None),
                   correction_mm=None if corr is None else round(float(np.linalg.norm(corr)), 1))
        if rs:
            du = np.array([r["du"] for r in rs])
            dv = np.array([r["dv"] for r in rs])
            out.update(mean_du=round(float(du.mean()), 1), mean_dv=round(float(dv.mean()), 1),
                       sd_mm=round(float(np.sqrt(((du - du.mean()) ** 2 + (dv - dv.mean()) ** 2).mean())), 1),
                       last=rs[-1])
        else:
            out.update(mean_du=0.0, mean_dv=0.0, sd_mm=0.0, last=None)
        return out

    def _aim_info_cached(self):
        """_aim_info at most once a second (the snapshot is rebuilt every frame; it reads two files)."""
        if "to_base" not in sys.modules:
            return None
        c = getattr(self, "_aim_cache", None)
        pt = getattr(self, "_point_target", None)
        key = (bool(pt and pt.get("arrived")), self._scan is None)
        if c is None or time.monotonic() - c[0] > 1.0 or c[1] != key:
            self._aim_cache = (time.monotonic(), key, self._aim_info())
        return self._aim_cache[2]

    def _cmd_aim_apply(self):
        """Add the mean miss (checks made with the current correction) to the map -> robot transform."""
        from rawshan.calib import to_base as TB
        corr = TB.aim_correction()
        cur = None if corr is None else [round(float(c), 2) for c in corr]
        rs = [r for r in self._aim_checks() if r.get("correction") == cur]
        if len(rs) < 3:
            raise RuntimeError("нужно хотя бы 3 проверки по разным точкам")
        mean = np.mean([r["miss_base"] for r in rs], axis=0)
        new = (np.zeros(3) if corr is None else corr) + mean
        with open(TB.AIM_FILE, "w", encoding="utf-8") as f:
            json.dump(dict(shift_base_mm=[round(float(c), 2) for c in new], n_checks=len(rs),
                           created=time.strftime("%Y-%m-%d %H:%M:%S")), f, indent=2)
        self._msg(f"Поправка применена: сдвиг {np.linalg.norm(new):.1f} мм (по {len(rs)} точкам). Траектории "
                  "пересчитаются; проверьте ещё 2-3 точки -- промах должен стать маленьким и случайным")

    def _cmd_aim_reset(self):
        from rawshan.calib import to_base as TB
        if os.path.isfile(TB.AIM_FILE):
            os.remove(TB.AIM_FILE)
        self._msg("Поправка наведения сброшена")

    def _cmd_scan(self):
        self._start_scan("scan")

    def _start_scan(self, kind: str):
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("скан уже идёт")
        if self._plan is None:
            raise RuntimeError("сначала отметьте оба угла области" + (f" ({self._plan_error})" if self._plan_error else ""))
        if self.controller.state not in (STATE_READY, STATE_RUNNING):
            raise RuntimeError("удержание в ошибке или калибровка не завершена")
        # A check from where the arm is NOW: the arm may have been jogged since the corners were marked
        # (another route to corner 1). Reused if the last finished check of this plan started from this
        # pose (a 2nd press to confirm, or the background check already done) -- every press used to
        # redo ~600 IK calls, long enough for the 10 s confirm window to run out.
        cur = self.arm.read_tcp_pose().as_tuple()
        rp = getattr(self, "_reach_report_pose", None)
        fresh = (self._reach_report is not None and rp is not None
                 and (self._reach is None or self._reach["kind"] == "shift")
                 and float(np.linalg.norm(np.subtract(cur[:3], rp[:3]))) < 3.0)
        if not fresh:
            try:
                self._msg("Проверяю, дотянется ли рука по всему маршруту...")
                self._flush_messages()
                t0 = time.monotonic()
                self._start_reach()
                if self._reach is not None:
                    self._reach_to_end()
                log.info("reach check before start: %.1f s", time.monotonic() - t0)
            except ElfinError as e:
                self._reach = None
                self._msg(f"Проверка досягаемости перед стартом не удалась: {e}", "warn")
        if self._stop.is_set():               # СТОП while the reach check was running: do not start the job
            self._msg("Скан не начат: нажат СТОП", "warn")
            return
        red = self._reach_report is not None and self._reach_report.worst == "bad"
        if not self._long_move_ok(kind, self._plan.start_pose, "в угол 1", red):
            return
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        if kind == "scan":
            self._result = None
            self._resumable = None   # a new scan replaces the interrupted one
        self._scan = dict(kind=kind, phase="to_start", t0=time.monotonic(), sent=False)
        self._msg("Сухой прогон: рука едет в угол 1" if kind == "dry" else "Скан: рука едет в угол 1")

    def _long_move_ok(self, kind: str, target, where: str, reach_red: bool = False) -> bool:
        """A first move longer than LONG_MOVE_MM -- or a route the reachability check marked red --
        needs a second press of the same button within CONFIRM_WINDOW_S (the page shows it in
        orange). True = go."""
        cur = self.arm.read_tcp_pose().as_tuple()
        dist = float(np.linalg.norm(np.subtract(target[:3], cur[:3])))
        c = self._confirm
        if (dist > LONG_MOVE_MM or reach_red) and not (c and c["kind"] == kind and time.monotonic() < c["until"]):
            self._confirm = dict(kind=kind, dist_mm=dist, until=time.monotonic() + CONFIRM_WINDOW_S, reach=reach_red)
            if reach_red:
                self._msg("Проверка досягаемости нашла красные кадры: рука может встать с ошибкой сингулярности. "
                          f"Лучше сдвиньте область; ехать всё равно -- нажмите кнопку ещё раз в течение "
                          f"{CONFIRM_WINDOW_S:.0f} с", "warn")
            else:
                self._msg(f"Рука уедет на {dist / 10:.0f} см {where}. Проверьте, что путь свободен, и нажмите кнопку "
                          f"ещё раз в течение {CONFIRM_WINDOW_S:.0f} с", "warn")
            return False
        self._confirm = None
        return True

    def _tools_off(self):
        """Every tool output (valve, ...) off -- best effort, never raises (called on every way a job ends)."""
        try:
            if self.arm is not None:
                self.tool_io.all_off(self.arm)
        except Exception as e:
            log.exception("tool outputs off failed")
            self._msg(f"Не удалось выключить выходы инструмента: {e} -- проверьте клапан!", "error")

    def _park_scan(self):
        """Keep an interrupted real scan (frames taken so far) so it can be continued. An object scan saves
        what it has scanned (its own thread). Tool outputs (the spray valve) go off first."""
        if self.tool_io.maybe_on:
            self._tools_off()
        s = self._scan
        if s and s.get("kind") == "object":
            s["job"].abort("СТОП / ошибка / отключение")
            self._msg("Скан детали прерван -- отснятое сохранено", "warn")
            return
        if not s or s.get("kind") != "scan" or s.get("cp") is None:
            return
        cp = s["cp"]
        if cp.resume_pose() is None:
            return
        self._resumable = dict(cp=cp, run_dir=s["run_dir"], t0=s["t0"], plan=self._plan)
        self._msg(f"Скан можно продолжить с кадра {cp._shot_index + 1} из {self._plan.frames} -- "
                  "кнопка «Продолжить скан»", "warn")

    def _cmd_scan_resume(self):
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("уже идёт скан")
        r = self._resumable
        if r is None:
            raise RuntimeError("нечего продолжать")
        if self._plan is not r["plan"]:
            raise RuntimeError("область или калибровка изменились после обрыва -- начните скан заново")
        if self.controller.state not in (STATE_READY, STATE_RUNNING):
            raise RuntimeError("удержание в ошибке или калибровка не завершена")
        cp = r["cp"]
        target = cp.resume_pose()
        if not self._long_move_ok("resume", target, f"к кадру {cp._shot_index + 1}"):
            return
        if self._pool is None:
            raise RuntimeError("нет фоновой обработки кадров -- переподключитесь")
        cp._capture_fn = self._make_capture_fn()       # the camera / worker pool may be new after a reconnect
        self._revive_clouds(cp)
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        self._result = None
        self._resumable = None
        self._scan = dict(kind="scan", phase="to_resume", t0=r["t0"], sent=False, cp=cp, run_dir=r["run_dir"],
                          target=target)
        self._msg(f"Продолжение скана: рука едет к кадру {cp._shot_index + 1} из {self._plan.frames}")

    def _revive_clouds(self, cp):
        """Frames whose background processing was lost (pool shut down by a disconnect) are
        processed again from the raw data the scan keeps."""
        for k, c in enumerate(cp._clouds):
            fut = getattr(c, "_future", None)
            if fut is None or getattr(c, "_pcd", None) is not None:
                continue
            if fut.cancelled() or (fut.done() and fut.exception() is not None):
                raw = cp._raws[k]
                ci = raw["intrinsics"]
                intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
                c._future = self._pool.submit(_process_job, raw["depth_avg"], raw["color_bgr"], raw["ir_avg"], intr,
                                              raw.get("depth_trunc_m", 4.0))

    def _scan_guard_tick(self, frame, dist_mm):
        """Look-ahead obstacle guard (scan_guard.py) for the moves along the wall: the scan and its
        dry run, not the calibration / relocalization / trajectory moves (their own checks)."""
        s = self._scan
        if s is None or s["kind"] not in ("scan", "dry"):
            return None
        g = s.get("guard")
        if g is None:
            g = s["guard"] = ScanGuard(self.controller.target_mm, protrude_mm=self._guard_mm())
        return g.update(frame.depth_mm, dist_mm)

    def _guard_mm(self) -> float:
        return getattr(self, "_guard_accepted_mm", None) or GUARD_PROTRUDE_MM

    def _cmd_guard_accept(self):
        """The operator says the "protrusion" that stopped the scan is part of the wall (a step at an angle,
        a pilaster), not a pipe: for THIS area the look-ahead threshold goes up to it + 2 cm (never above
        10 cm). Bigger things and lost depth still stop. Back to 6 cm with new corners / a new area."""
        off = getattr(self, "_guard_offer", None)
        if off is None:
            raise RuntimeError("нечего принимать -- остановки по выступу не было")
        self._guard_accepted_mm = min(GUARD_ACCEPT_MAX_MM, off["mm"] + GUARD_ACCEPT_MARGIN_MM)
        self._guard_offer = None
        self._msg(f"Принято: выступ до {self._guard_accepted_mm / 10:.0f} см -- часть стены, для этой области скан на нём "
                  "не встанет (больше -- встанет). Повторите " + ("«Продолжить скан»" if off["kind"] == "scan" else
                                                                   "«Сухой прогон»"))

    def _abort_scan(self, reason: str):
        self._park_scan()
        try:
            self.arm.stop()
        except Exception:
            pass
        if self.controller.state in MOTION_STATES:
            self.controller.state = STATE_READY
        self._scan = None
        self._msg(f"Скан остановлен: {reason}", "error")

    def _move_step(self, s: dict, target, speed: float, acc: float = 50.0) -> bool:
        """Non-blocking MoveL with completion polling; True once arrived."""
        if self._stop.is_set():
            raise RuntimeError("остановлено кнопкой СТОП")
        if not s["sent"]:
            self.arm.wait_until_ready()
            self.arm.move_to_pose(target, speed_mm_s=speed, acc_mm_s2=acc)
            cur = self.arm.read_tcp_pose().as_tuple()
            d = float(np.linalg.norm(np.subtract(target[:3], cur[:3])))
            s.update(sent=True, t_sent=time.monotonic(), deadline=time.monotonic() + d / speed + 15.0)
            return False
        if time.monotonic() > s["deadline"]:
            raise RuntimeError("рука не доехала за отведённое время")
        if time.monotonic() - s["t_sent"] > 0.5 and self.arm.is_motion_done():
            s["sent"] = False
            return True
        return False

    def _scan_tick(self, pose, dist_mm):
        s = self._scan
        if s is None:
            return
        if self._stop.is_set():               # the job was running when СТОП came: no further step is sent
            self._abort_scan("кнопка СТОП")
            return
        if s["kind"] == "object":
            self._object_tick(s)
            return
        try:
            if s["phase"] == "to_start":
                if self._move_step(s, self._plan.start_pose, MOVE_TO_START_SPEED_MM_S):
                    if s["kind"] == "dry":
                        s.update(phase="dry", points=self._plan.waypoints(), idx=0)
                    else:
                        s.update(phase="approach")
                return
            if s["phase"] == "to_resume":
                if self._move_step(s, s["target"], MOVE_TO_START_SPEED_MM_S):
                    s.update(phase="approach")
                return
            if s["kind"] == "reloc":
                self._reloc_tick(s)
                return
            if s["kind"] == "tool":
                self._tool_tick(s)
                return
            if s["phase"] == "stream":                     # the process feeds the controller's command queue
                if self.process.stream_tick(s):
                    self._scan = None
                    self._msg(self.process.route_done_text(s))
                return
            if s["phase"] == "trajdry":
                if s["idx"] >= len(s["route"]):
                    self._scan = None
                    if s["kind"] == "pointat":
                        if getattr(self, "_point_target", None):
                            self._point_target["arrived"] = True
                        self._msg("Камера смотрит на выбранную точку: жёлтый крестик должен стоять на детали. "
                                  "Промах в мм = точность всей цепочки")
                    else:
                        self._msg(self.process.route_done_text(s))
                    return
                if s["kind"] not in ("pointat",) and self.process.before_route_step(s):
                    return
                pose_t, speed, _label = s["route"][s["idx"]]
                if self._move_step(s, pose_t, s["first_speed"] if s["idx"] == 0 else speed):
                    s["idx"] += 1
                return
            if s["phase"] == "dry":
                if s["idx"] >= len(s["points"]):
                    self._scan = None
                    self._msg("Сухой прогон завершён: все точки достижимы")
                    return
                if self._move_step(s, s["points"][s["idx"]], DRY_RUN_SPEED_MM_S):
                    s["idx"] += 1
                return
            if s["phase"] == "approach":
                c = self.controller
                if "stable" not in s:
                    cal = c.calibration
                    c.calibration = Calibration(axis=cal.axis, sign=cal.sign, origin_mm=pose[cal.axis],
                                                correlation=cal.correlation)
                    c.state = STATE_READY
                    c.start()
                    s.update(stable=0, deadline=time.monotonic() + APPROACH_TIMEOUT_S)
                if time.monotonic() > s["deadline"]:
                    raise RuntimeError(f"не удалось выйти на дистанцию за {APPROACH_TIMEOUT_S:.0f} с")
                d = c.update(pose, dist_mm)
                if d.action == "speed":
                    self.arm.set_speed_along_axis(d.axis, d.speed_mm_s)
                elif d.action == "stop" or c.state == STATE_FAULT:
                    raise RuntimeError(f"удержание дистанции: {c.fault_reason}")
                ok = c.state == STATE_RUNNING and dist_mm is not None and abs(dist_mm - c.target_mm) <= c.tolerance_mm
                s["stable"] = s["stable"] + 1 if ok else 0
                if s["stable"] >= APPROACH_STABLE_FRAMES:
                    self.arm.stop()
                    self.arm.wait_until_ready()
                    if s.get("cp") is not None:      # continuing an interrupted scan
                        s["cp"].resume_capture()
                        s["phase"] = "scan"
                        self._msg(f"Скан продолжается: кадр {s['cp']._shot_index + 1} из {self._plan.frames}")
                    else:
                        self._begin_capture(pose)
                return
            if s["phase"] == "scan":
                cp = s["cp"]
                now = time.monotonic()                     # where the scan's time goes (shown at the end)
                tst = s.setdefault("tstat", {})
                key = "съёмка" if cp.state != PHASE_STITCHING else "обработка"
                tst[key] = tst.get(key, 0.0) + now - s.get("t_last", now)
                s["t_last"] = now
                if cp.state == PHASE_STITCHING:
                    self._update_snapshot(pose, dist_mm, "")  # show "stitching" before the blocking stitch
                cp.update(pose, dist_mm, self.controller, self.arm)
                if cp.state == PHASE_FAILED:
                    raise RuntimeError(cp.fail_reason)
                if cp.state == PHASE_DONE:
                    self._finish_scan(cp)
                return
        except ElfinError:
            raise
        except Exception as e:
            self._abort_scan(str(e))

    def _make_capture_fn(self):
        ci = self.cam.intrinsics
        intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
        cam, pool = self.cam, self._pool

        def capture_fn():
            depth, color, ir = grab_frames(cam, CAPTURE_FRAMES, CAPTURE_FLUSH_S)
            fut = pool.submit(_process_job, depth, color, ir, intr, 4.0)
            return LazyCloud(fut), dict(depth_avg=depth, color_bgr=color, ir_avg=ir, intrinsics=ci, depth_trunc_m=4.0)
        return capture_fn

    def _begin_capture(self, pose):
        s = self._scan
        run_dir = os.path.join(RUNS_DIR, time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(run_dir, exist_ok=True)
        c, wx, wy = self.controller.calibration, self.wall_cal.x, self.wall_cal.y
        calib = dict(saved_at=time.strftime("%Y-%m-%d %H:%M:%S"),
                     distance=dict(axis=c.axis, sign=c.sign, correlation=c.correlation, target_mm=self.controller.target_mm),
                     wall_x=dict(axis=wx.axis, sign=wx.sign), wall_y=dict(axis=wy.axis, sign=wy.sign))
        with open(os.path.join(run_dir, "scan_plan.json"), "w", encoding="utf-8") as f:
            json.dump(dict(plan=self._plan.to_dict(), target_mm=self.controller.target_mm, dry_run=False,
                           source="web", overlap=self._overlap, calibration=calib,
                           reach=None if self._reach_report is None else self._reach_report.to_dict()),
                      f, indent=2, ensure_ascii=False)
        capture_fn = self._make_capture_fn()

        p = self._plan
        cp = WallScanCheckpoint1(x_axis=p.x_axis, x_sign=p.x_sign, step_mm=p.step_x_mm, y_axis=p.y_axis,
                                 y_sign=p.y_sign, y_step_mm=p.step_y_mm, dist_axis=c.axis, dist_sign=c.sign,
                                 x_steps=p.cols, y_steps=p.rows, debug_dir=run_dir)
        cp.start(capture_fn, pose)
        s.update(phase="scan", cp=cp, run_dir=run_dir, t_capture=time.monotonic())
        self._msg(f"Скан {p.cols}x{p.rows}: съёмка началась")

    def _finish_scan(self, cp):
        s = self._scan
        s["phase"] = "saving"
        t_save = time.monotonic()
        self.arm.stop()
        self.controller.state = STATE_READY  # the approach left distance hold RUNNING -- don't keep driving the arm
        self._update_snapshot(None, None, "")
        run_dir = s["run_dir"]
        name = os.path.basename(run_dir)
        result = dict(run=name, seconds=round(time.monotonic() - s["t0"]), points=len(cp.result.points),
                      frames=self._plan.frames, grid=f"{self._plan.cols}x{self._plan.rows}",
                      area_mm=[round(self._plan.span_x_mm), round(self._plan.span_y_mm)])
        try:
            import open3d as o3d
            o3d.io.write_point_cloud(os.path.join(run_dir, "stitched.ply"), cp.result)
            weights = getattr(cp, "result_weights", None)
            if weights is not None:
                np.save(os.path.join(run_dir, "stitched_weights.npy"), weights.astype(np.float16))
            from rawshan.scan.wall_heightmap import compute_wall_heightmap, save_heightmap_npz, CELL_SIZE_MM
            hm = compute_wall_heightmap(cp.result, weights=weights)
            save_heightmap_npz(hm, os.path.join(run_dir, "heightmap.npz"), CELL_SIZE_MM)  # the map every process reads
            # numbers + heightmap.png: as the active process reads the map (plaster: without the not-wall parts)
            self.process.on_scan_saved(run_dir, hm, result)
            result["process"] = self.process.name
            result["heightmap"] = f"/rawshan/runs/{name}/heightmap.png"
        except Exception as e:
            log.exception("saving scan result failed")
            result["error"] = str(e)
        with open(os.path.join(run_dir, "result.json"), "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2, ensure_ascii=False)
        self._result = result
        self._scan = None
        tm = dict(s.get("tstat", {}))
        tm.pop("обработка", None)                   # = the stitch stage below, split into its parts
        tm.update(getattr(cp, "timings", {}) or {})
        tm["карта и файлы"] = time.monotonic() - t_save
        parts = ", ".join(f"{k} {v:.0f} с" for k, v in tm.items())
        self._msg(f"Скан готов за {result['seconds']} с: {result['points']} точек ({parts})"
                  + (" -- ноутбук от батареи: скан в ~3 раза медленнее" if _on_battery() else ""))

    # --- jog from the Rawshan page (hold-to-move) --------------------------------

    BASE_JOG = {"x+": (0, 1), "x-": (0, -1), "y+": (1, 1), "y-": (1, -1), "z+": (2, 1), "z-": (2, -1)}

    def _jog_axis(self, direction: str):
        if direction in self.BASE_JOG:
            return self.BASE_JOG[direction]
        c, wx, wy = self.controller.calibration, self.wall_cal.x, self.wall_cal.y
        wall = {}
        if c is not None:  # sign: +1 = increasing the axis increases distance
            wall.update(toward=(c.axis, -c.sign), away=(c.axis, c.sign))
        if wx is not None:
            wall.update(right=(wx.axis, wx.sign), left=(wx.axis, -wx.sign))
        if wy is not None:
            wall.update(up=(wy.axis, wy.sign), down=(wy.axis, -wy.sign))
        if direction not in wall:
            raise RuntimeError("для этого направления нужна калибровка")
        return wall[direction]

    def _jog_towards_wall(self, axis: int, sign: int, pose=None):
        """True = this move brings the camera closer to what it looks at (the wall by the distance calibration,
        or -- with the hand-eye -- anything along the camera's axis: a table from above), False = away / along,
        None = unknown (neither calibration)."""
        c = self.controller.calibration
        wall = None if c is None else (axis == c.axis and sign * c.sign < 0)  # c.sign: +1 = axis up = farther
        z = self._camera_axis(pose)
        cam = None if z is None else bool(sign * z[axis] > JOG_CAM_COS)
        if cam is None:
            return wall
        return cam if wall is None else (wall or cam)

    # --- what the jog knows about the camera (hand-eye) and what is ahead of it ---------------

    def _jog_hand_eye(self):
        if self._jog_X is _UNSET:
            try:
                from rawshan.calib import to_base as TB
                from rawshan.scan.object.geometry import flange_depth
                calib = TB.calibration()
                self._jog_X = None if calib is None else flange_depth(calib)
            except Exception:
                log.exception("hand-eye for the jog")
                self._jog_X = None
        return self._jog_X

    def _camera_T(self, pose):
        X = self._jog_hand_eye()
        if X is None or pose is None:
            return None
        return pose_to_T(pose) @ X

    def _camera_axis(self, pose):
        T = self._camera_T(pose if pose is not None else self._last_pose)
        return None if T is None else T[:3, 2]

    def _update_ahead(self, depth_mm, pose):
        """The nearest thing in front of the camera: the wall gap, or the nearest bit anywhere in the frame (a
        part on a table may be off the image centre); remember where it was last seen."""
        d = np.asarray(depth_mm)[::8, ::8]
        v = d[(d > 0) & (d < 2000)]
        near = float(np.percentile(v, 2)) if v.size >= 0.005 * d.size else None
        vals = [x for x in (self._gap_mm, near) if x is not None]
        self._ahead_mm = min(vals) if vals else None
        if self._ahead_mm is not None:
            T = self._camera_T(pose)
            self._seen = None if T is None else dict(mm=self._ahead_mm, pos=T[:3, 3].copy(), z=T[:3, 2].copy())

    def _blind_ahead(self, pose):
        """Nothing in range ahead: how far the nearest thing probably is (mm), from where it was last seen and
        how the camera moved since; None = no idea (never seen from about here, or no hand-eye)."""
        sn, T = self._seen, self._camera_T(pose)
        if sn is None or T is None or float(T[:3, 2] @ sn["z"]) < JOG_SEEN_TURN_COS:
            return None
        dp = T[:3, 3] - sn["pos"]
        along = float(dp @ sn["z"])
        if np.linalg.norm(dp - along * sn["z"]) > JOG_SEEN_SIDE_MM:
            return None
        return sn["mm"] - along

    def _jog_table(self):
        """Object processes with the table taught: scan/object Safety over it (camera body vs table); else None."""
        t, sf = self._jog_table_cache
        if time.monotonic() - t < 2.0:
            return sf
        sf = None
        if getattr(self.process, "uses_object_scan", False) and self._jog_hand_eye() is not None:
            try:
                from rawshan.scan.object import table as OT
                from rawshan.scan.object.planner import Settings
                from rawshan.scan.object.safety import Safety
                tb = OT.load()
                if tb is not None:
                    sf = Safety(tb, self._jog_hand_eye(), Settings())
            except Exception:
                log.exception("table guard for the jog")
        self._jog_table_cache = (time.monotonic(), sf)
        return sf

    def _table_gap_now(self, pose):
        """(air between the lowest thing on the flange and the taught table mm, what it is, table normal) or None."""
        sf = self._jog_table()
        if sf is None or pose is None:
            return None
        gap, name = sf.table_gap(pose_to_T(pose))
        return gap, name, np.asarray(sf.table["n"], dtype=float)

    def _cmd_jog(self, dir: str = "", speed: float = 20.0):
        """One 'still pressed' tick of a hold-to-move jog button. The panel
        repeats it every ~100ms while the button is held; the SpeedL watchdog
        (JOG_WATCHDOG_S) stops the arm by itself on release / lost link.

        Wall guard: towards the wall the speed is capped by the measured gap
        (nearest of wall centre / obstacle in frame) and the move is refused
        under JOG_STOP_MM; _jog_guard_tick() re-checks on every camera frame."""
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("идёт скан или автокалибровка")
        if self._demo.run is not None:
            raise RuntimeError("идёт демо -- сначала СТОП")
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")
        axis, sign = self._jog_axis(str(dir))
        v = min(JOG_MAX_SPEED, max(JOG_MIN_SPEED, float(speed)))
        pose = self._last_pose                              # read by the control loop every frame
        towards = self._jog_towards_wall(axis, sign, pose)
        gap = self._ahead_mm
        tg = self._table_gap_now(pose)
        down = 0.0 if tg is None else -sign * float(tg[2][axis])    # > 0: this move goes towards the table
        if down > 0.1:                                               # object process, table taught: camera body
            if tg[0] <= JOG_TABLE_GAP_MM:
                self._jog_refused(f"{tg[1]}: до стола {tg[0] / 10:.1f} см -- ближе {JOG_TABLE_GAP_MM / 10:.0f} см "
                                  "джогом нельзя")
                return
            v = min(v, max(JOG_NEAR_SPEED, (tg[0] - JOG_TABLE_GAP_MM) * JOG_SLOW_PER_MM / down))
        if towards:
            hand_eye = self._jog_hand_eye() is not None
            if gap is None:
                est = self._blind_ahead(pose) if hand_eye else 0.0
                if est is not None and est < JOG_BLIND_STOP_MM:
                    self._jog_refused(
                        f"камера перестала видеть то, что было в {est / 10:.0f} см впереди -- ближе "
                        f"{JOG_STOP_MM / 10:.0f} см она не меряет, отъедьте" if hand_eye else
                        "камера не видит стену -- к стене джогом нельзя (слишком близко или стены нет)")
                    return
                blind = JOG_BLIND_SPEED if est is not None else JOG_BLIND_UNKNOWN_SPEED
                if v > blind and time.monotonic() - self._jog_warned > 5.0:
                    self._jog_warned = time.monotonic()
                    self._msg(f"Впереди в кадре пусто (дальше 34 см) -- к поверхности медленно, {blind:.0f} мм/с; "
                              f"когда камера её увидит, остановится в {JOG_STOP_MM / 10:.0f} см")
                v = min(v, blind)
            elif gap <= JOG_STOP_MM:
                self._jog_refused(f"до стены {gap / 10:.1f} см -- ближе {JOG_STOP_MM / 10:.0f} см джогом нельзя")
                return
            else:
                v = min(v, max(JOG_NEAR_SPEED, (gap - JOG_STOP_MM) * JOG_SLOW_PER_MM))
        elif towards is None:
            if self._jog_blocked == (axis, sign) and (gap is None or gap <= JOG_STOP_MM + 10.0):
                self._jog_refused(f"это направление ведёт к стене -- ближе {JOG_STOP_MM / 10:.0f} см нельзя, отъедьте")
                return
            if gap is None or gap < JOG_SLOW_FROM_MM:
                v = min(v, JOG_NEAR_SPEED)  # direction unknown before calibration: crawl near the wall
        self.heartbeat()
        prev = self._jog
        if prev is not None and prev["axis"] == axis and prev["sign"] == sign and prev["gap0"] is not None:
            gap = prev["gap0"]  # same held button: compare against the gap when it was first pressed
        self._jog = dict(axis=axis, sign=sign, towards=towards, gap0=gap, until=time.monotonic() + JOG_WATCHDOG_S + 0.1,
                         table=down > 0.1)
        try:
            self.arm.set_speed_along_axis(axis, sign * v, runtime_s=JOG_WATCHDOG_S)
        except ElfinError as e:
            # 20018 "RobotStopping": the arm is still braking from the previous release / stop (a few tenths
            # of a second) -- not a fault. The panel repeats the jog every 100 ms, the next one goes through.
            # (2026-11-26: every quick re-press of a jog button raised "Ошибка робота" and recorded a fault.)
            if "code=20018" in str(e):
                log.debug("jog skipped while the arm is stopping: %s", e)
                return
            raise

    def _jog_refused(self, text: str):
        self.arm.stop()
        self._jog = None
        if time.monotonic() - self._jog_warned > 2.0:  # the panel repeats jog every 100ms -- don't flood messages
            self._jog_warned = time.monotonic()
            self._msg(text, "warn")

    def _jog_guard_tick(self, gap, pose=None):
        """Every camera frame while a jog is live: stop if it closes on the wall too far (or, object processes,
        brings anything on the flange too close to the taught table)."""
        j = self._jog
        if j is None:
            return
        if time.monotonic() > j["until"]:
            self._jog = None
            return
        if j.get("table"):
            tg = self._table_gap_now(pose)
            if tg is not None and tg[0] <= JOG_TABLE_GAP_MM:
                self._jog_refused(f"Стоп: {tg[1]} в {tg[0] / 10:.1f} см от стола -- ближе "
                                  f"{JOG_TABLE_GAP_MM / 10:.0f} см джогом нельзя")
                return
        if j["towards"] is False:
            return
        if j["towards"] and gap is None and self._jog_hand_eye() is not None:
            est = self._blind_ahead(pose)                  # nothing in range: far (go on) or too close (stop)
            if est is None or est >= JOG_BLIND_STOP_MM:
                return
        closing = j["towards"] or (gap is not None and j["gap0"] is not None and gap < j["gap0"] - 1.0)
        if closing and (gap is None or gap <= JOG_STOP_MM):
            if j["towards"] is None:
                self._jog_blocked = (j["axis"], j["sign"])  # remember: this base direction closes on the wall
            self._jog_refused(f"Стоп: до стены {'?' if gap is None else f'{gap / 10:.1f}'} см -- ближе "
                              f"{JOG_STOP_MM / 10:.0f} см джогом нельзя")

    def _cmd_jog_stop(self):
        self._jog = None
        if self.arm is not None and self._scan is None and self.controller.state not in MOTION_STATES:
            self.arm.stop()

    # --- automatic calibration -------------------------------------------------

    def _cmd_auto_calibrate(self):
        """Arm moves +15mm along base X, Y, Z in turn (and back), the axis
        whose move changes the measured distance is "towards the wall"; Z is
        "up"; "right" comes from which way the colour image shifts. Same
        guards as a scan (obstacle / heartbeat / STOP abort it)."""
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("уже идёт скан или калибровка")
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")
        if self.controller.state == STATE_CALIBRATING or self.wall_cal.step in ("x", "y"):
            self._cmd_cal_cancel()
        pose = self.arm.read_tcp_pose().as_tuple()
        self.heartbeat()
        self.arm.stop()
        self._scan = dict(kind="autocal", phase="ac_measure", t0=time.monotonic(), sent=False,
                          start=pose, axis_i=0, buf=[], skip=AUTOCAL_SKIP_FRAMES, results=[])
        self._msg("Автокалибровка: рука сделает три сдвига по 15 мм и вернётся")

    @staticmethod
    def _gray_small(frame):
        g = cv2.cvtColor(frame.color_bgr, cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, (g.shape[1] // 4, g.shape[0] // 4), interpolation=cv2.INTER_AREA).astype(np.float32)
        return cv2.GaussianBlur(g, (0, 0), 1.5)

    def _autocal_tick(self, frame, pose, dist_mm):
        s = self._scan
        try:
            if s["phase"] == "ac_measure" or s["phase"] == "ac_measure1":
                if s["skip"] > 0:
                    s["skip"] -= 1
                    return
                if dist_mm is None:
                    raise RuntimeError("камера не видит стену -- поставьте камеру ~26 см перпендикулярно стене")
                s["buf"].append(dist_mm)
                if len(s["buf"]) < AUTOCAL_SAMPLES:
                    return
                d = float(np.median(s["buf"]))
                s["buf"] = []
                if s["phase"] == "ac_measure":
                    if not 170.0 <= d <= 340.0:
                        raise RuntimeError(f"дистанция {d / 10:.1f} см вне 17–34 см -- подведите камеру ближе к 26 см")
                    s.update(d0=d, g0=self._gray_small(frame), phase="ac_move")
                else:
                    shift, resp = cv2.phaseCorrelate(s["g0"], self._gray_small(frame),
                                                     cv2.createHanningWindow(s["g0"].shape[::-1], cv2.CV_32F))
                    s["results"].append(dict(axis=s["axis_i"], dd=d - s["d0"], shift=shift, resp=resp))
                    s["phase"] = "ac_back"
                return
            if s["phase"] == "ac_move":
                target = list(s["start"])
                target[s["axis_i"]] += AUTOCAL_STEP_MM
                if self._move_step(s, target, AUTOCAL_SPEED_MM_S):
                    s.update(phase="ac_measure1", skip=AUTOCAL_SKIP_FRAMES)
                return
            if s["phase"] == "ac_back":
                if self._move_step(s, s["start"], AUTOCAL_SPEED_MM_S):
                    s["axis_i"] += 1
                    if s["axis_i"] >= 3:
                        self._autocal_finish(s)
                    else:
                        s.update(phase="ac_measure", skip=AUTOCAL_SKIP_FRAMES)
                return
        except ElfinError:
            raise
        except Exception as e:
            self._abort_scan(f"автокалибровка: {e}")

    def _autocal_finish(self, s):
        self._scan = None
        res = sorted(s["results"], key=lambda r: r["axis"])
        dd = np.array([r["dd"] for r in res])
        a = int(np.argmax(np.abs(dd)))
        others = np.delete(np.abs(dd), a)
        detail = ", ".join(f"{AXIS_NAMES[r['axis']]}: {r['dd']:+.1f} мм" for r in res)
        if abs(dd[a]) < 0.6 * AUTOCAL_STEP_MM or others.max() > 0.35 * AUTOCAL_STEP_MM:
            self._msg(f"Автокалибровка не удалась: ось к стене неясна ({detail}). Поверните камеру "
                      "перпендикулярно стене или откалибруйте вручную.", "error")
            return
        if a == 2:
            self._msg("Автокалибровка: к стене ведёт ось Z -- камера смотрит вниз/вверх? Используйте ручную калибровку.",
                      "error")
            return
        start = s["start"]
        sign = 1 if dd[a] > 0 else -1
        right_axis = [i for i in (0, 1) if i != a][0]
        r = res[right_axis]
        # camera moved +axis: if the picture moved LEFT (dx < 0), +axis is "right"
        right_sign, right_known = 1, False
        if r["resp"] >= 0.08 and abs(r["shift"][0]) >= 3.0:
            right_sign, right_known = (1 if r["shift"][0] < 0 else -1), True
        self.controller.calibration = Calibration(axis=a, sign=sign, origin_mm=start[a],
                                                  correlation=float(np.clip(dd[a] / AUTOCAL_STEP_MM, -1, 1)))
        self.controller.state = STATE_READY
        self.controller.fault_reason = ""
        self.wall_cal.x = AxisCalibration(axis=right_axis, sign=right_sign, origin_mm=start[right_axis])
        self.wall_cal.y = AxisCalibration(axis=2, sign=1, origin_mm=start[2])
        self.wall_cal.step = "done"
        try:
            save_calibration(CALIBRATION_FILE, self.controller, self.wall_cal, self.arm.read_tcp_pose().as_tuple())
        except Exception as e:
            self._msg(f"Калибровка не сохранена: {e}", "warn")
        self._replan()
        self._msg(f"Автокалибровка готова: к стене {AXIS_NAMES[a]}{'+' if sign > 0 else '−'} (от стены), вверх Z+, "
                  f"вправо {AXIS_NAMES[right_axis]}{'+' if right_sign > 0 else '−'}"
                  + ("" if right_known else " (направление «вправо» не определено по картинке -- проверьте джогом)")
                  + f". Замер: {detail}. Сохранено.")

    def _cmd_cal_cancel(self):
        c = self.controller
        if c.state == STATE_CALIBRATING:
            c.state = STATE_READY if c.calibration is not None else STATE_IDLE
        if self.wall_cal.step in ("x", "y"):
            self.wall_cal.step = "idle"
        self._msg("Калибровка отменена")

    def _saved_calibration_info(self):
        try:
            with open(CALIBRATION_FILE) as f:
                d = json.load(f)
            return dict(saved_at=d.get("saved_at"), distance_axis=AXIS_NAMES[d["distance"]["axis"]],
                        x_axis=AXIS_NAMES[d["wall_x"]["axis"]], y_axis=AXIS_NAMES[d["wall_y"]["axis"]])
        except Exception:
            return None

    def _fault(self, text: str):
        self._msg(text, "error")
        try:
            if self.arm is not None:
                self.arm.stop()
        except Exception:
            pass
        self._record_fault(text)
        if self._scan is not None:
            self._park_scan()
            self._scan = None
            self._msg("Скан прерван", "error")
        if self.controller.state in MOTION_STATES:
            self.controller.state = STATE_FAULT
            self.controller.fault_reason = text

    def _record_fault(self, text: str):
        """Where the arm stood when it faulted -- joints, pose, controller state -- in the messages and,
        during a scan, in <run>/fault.json next to the reach check's prediction (scan_plan.json "reach"):
        what the thresholds of the check get tuned on."""
        if self.arm is None or not hasattr(self.arm, "read_joint_pose"):
            return
        info = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), text=text,
                    scan=None if self._scan is None else dict(kind=self._scan.get("kind"), phase=self._scan.get("phase")))
        try:
            info["joints"] = [round(v, 2) for v in self.arm.read_joint_pose()]
            info["pose"] = [round(v, 2) for v in self.arm.read_tcp_pose().as_tuple()]
            st = self.arm.read_state()
            info["error_code"] = st.error_code
            info["fsm"] = self.arm._read_fsm() if hasattr(self.arm, "_read_fsm") else None
        except Exception as e:      # the controller may be half-gone -- record what we have
            info["read_error"] = str(e)
        if info.get("joints"):
            self._msg("В момент ошибки: " + ", ".join(f"J{i + 1}={v:.0f}°" for i, v in enumerate(info["joints"])) +
                      (f", код {info['error_code']}" if info.get("error_code") else "") +
                      (f", FSM {info['fsm']}" if info.get("fsm") is not None else ""), "error")
        run_dir = (self._scan or {}).get("run_dir")
        if run_dir and os.path.isdir(run_dir):
            try:
                with open(os.path.join(run_dir, "fault.json"), "w", encoding="utf-8") as f:
                    json.dump(info, f, indent=2, ensure_ascii=False)
            except OSError:
                log.exception("fault.json")

    def _require_ready(self):
        if self._status != "ready":
            raise RuntimeError("сначала подключитесь к роботу и камере")

    # --- commands --------------------------------------------------------------

    def _connect_robot(self):
        """The real camera, arm and QuickLink."""
        self._msg("Подключение камеры...")
        from pyorbbecsdk import OBDepthPrecisionLevel   # the camera SDK: only on the robot's computer
        from rawshan.hw.camera.ferret_camera import FerretCamera
        try:
            self.cam = FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM)
        except RuntimeError as e:
            if "No matching stream profile" in str(e):
                raise RuntimeError("камера подключена через USB 2.0 -- переткните её в синий порт USB 3.0 "
                                   "(без хабов и удлинителей)") from e
            if "No Ferret" in str(e):
                raise RuntimeError("камера не найдена -- проверьте USB-кабель") from e
            raise
        self._msg(f"Камера: {self.cam.device_name()}")
        self._msg(f"Подключение к Elfin {self.host}:{self.port}...")
        try:
            self.arm = ElfinArm(self.host, self.port)
        except ElfinError as e:
            if "39503" not in str(e):
                raise
            # The controller dropped the session right after connect -- seen right after a previous
            # session was closed; give it a moment and try once more.
            self._msg("Контроллер оборвал подключение, повтор через 3 с...", "warn")
            time.sleep(3.0)
            self.arm = ElfinArm(self.host, self.port)
        self._msg("Робот подключён (рука стоит)")
        self._ql, self._ql_state, self._ql_next = QuickLink(ModbusBridge(self.arm)), None, 0.0

    def _connect_sim(self):
        """SIMULATION (rawshan/station/sim): the arm, camera and QuickLink are simulated, all else is the station."""
        from rawshan.station import sim as SIMU
        self._msg(f"СИМУЛЯЦИЯ, сцена «{self.sim}»: робота и камеры нет, рука и камера поддельные. Данные и "
                  "калибровки -- отдельно, в data/sim/", "warn")
        self.arm, self.cam, self._ql = SIMU.make_hardware(self.sim, msg=self._msg)
        self._ql_state, self._ql_next = None, 0.0
        self._msg(f"Камера: {self.cam.device_name()}")

    def _cmd_connect(self):
        if self._status in ("ready", "connecting", "warming"):
            return
        self._status, self._error = "connecting", ""
        self._update_snapshot(None, None, "")
        try:
            # Camera FIRST: if it isn't usable there's no point bringing the arm up (and down again).
            if self.sim:
                self._connect_sim()
            else:
                self._connect_robot()
            try:
                self._arm_tcp = self.arm.read_cur_tcp()
                self._joint_limits = self.arm.read_joint_limits()
            except ElfinError as e:
                self._arm_tcp, self._joint_limits = None, None
                self._msg(f"Проверка досягаемости будет без лимитов суставов: {e}", "warn")
            try:
                self._joint_vmax = self.arm.read_joint_max_vel()
                self._space = self.arm.read_safety_space()
            except (ElfinError, AttributeError, ValueError, IndexError) as e:
                self._joint_vmax, self._space = None, None
                self._msg(f"Проверка досягаемости будет без скоростей суставов и рабочей зоны: {e}", "warn")
            try:
                self._demo.set_robot_limits(self._joint_vmax, self.arm.read_joint_max_acc())
            except (ElfinError, AttributeError, ValueError, IndexError) as e:
                self._demo.set_robot_limits(self._joint_vmax, None)
                self._msg(f"Демо: предел ускорения суставов не прочитан ({e}) -- ускорение до {self._demo.lim['acc'][1]:.0f}°/с²",
                          "warn")
            self._status = "warming"
            self._update_snapshot(None, None, "")
            if self._pool is None:  # capture-processing workers: spawn now, not on the first scan frame
                import concurrent.futures
                import multiprocessing
                # spawn, as on Windows always: a forked worker (Linux default) can hang on Open3D's threads
                self._pool = concurrent.futures.ProcessPoolExecutor(max_workers=PROCESS_WORKERS,
                                                                    mp_context=multiprocessing.get_context("spawn"))
                for _ in range(PROCESS_WORKERS):
                    self._pool.submit(_warm_up_worker)
            t_end = time.time() + (0.0 if self.sim else WARMUP_SECONDS)
            while time.time() < t_end:
                self.cam.read(timeout_ms=500)
            self._status = "ready"
            self._msg("Готово к работе")
        except Exception as e:
            self._error = str(e)
            self._status = "error"
            self._msg(f"Не удалось подключиться: {e}", "error")
            self._disconnect(keep_status=True)

    # --- max area from this robot stand (scan_region.reach_map_job) ---------------------

    AREA_DIR_WORDS = {(1, 1): ("вверх-вправо", "левый нижний"), (1, -1): ("вниз-вправо", "левый верхний"),
                      (-1, 1): ("вверх-влево", "правый нижний"), (-1, -1): ("вниз-влево", "правый верхний")}

    def _cmd_area_map(self, sx: float = 1, sy: float = 1):
        """The camera is at a CORNER of the wanted area; the scan will go from it only towards sx
        (+1 right / -1 left) and sy (+1 up / -1 down). Probe the wall that way through the
        controller's IK (the arm does not move) and find the largest area a scan from this stand can
        cover. E.g. after the robot was moved right and pointed back at the top-right corner of the
        previous scan: down-right; after it was moved up: up-left."""
        self._require_ready()
        if not self._fully_calibrated():
            raise RuntimeError("сначала откалибруйте дистанцию и оси стены (или загрузите сохранённую калибровку)")
        if self._arm_moving():
            raise RuntimeError("рука в движении -- сначала остановите её")
        cal, wx, wy = self.controller.calibration, self.wall_cal.x, self.wall_cal.y
        d = (1 if float(sx) >= 0 else -1, 1 if float(sy) >= 0 else -1)
        pose = self.arm.read_tcp_pose().as_tuple()
        job = reach_map_job(self._ik(), pose, self.arm.read_joint_pose(), self._joint_limits,
                            (wx.axis, wx.sign), (wy.axis, wy.sign), depth_axis=cal.axis,
                            depth_sign=-cal.sign, space=self._space, corner=d)   # cal.sign +1: + = farther
        self._area, self._area_res = dict(job=job, pose=pose, done=0, total=0, dir=d), None
        w, c = self.AREA_DIR_WORDS[d]
        self._msg(f"Ищу максимальную область {w} от этой точки -- камера = {c} угол области (рука не двигается)...")

    def _area_tick(self):
        a = self._area
        if self._arm_moving():
            self._area = None
            self._msg("Поиск максимальной области прерван: рука поехала", "warn")
            return
        try:
            for _ in self._ik_calls():
                step = next(a["job"])
                if step is not None:
                    a["done"], a["total"] = step
        except StopIteration as stop:
            self._area = None
            if a.get("kind") == "budget":
                self._budget_finished(stop.value)
            else:
                self._area_finished(a["pose"], stop.value, a.get("dir", (1, 1)))
        except ElfinError as e:   # a failed calculation is not a robot fault: the arm is not moving for it
            self._area = None
            self._msg(f"Поиск максимальной области прерван: {e}", "warn")

    def _area_frame(self):
        """(frame w, h on the wall, max step x, y), mm -- as _replan() plans the grid."""
        intr, d = self.cam.intrinsics, self.controller.target_mm
        return (d * intr.width / intr.fx, d * intr.height / intr.fy,
                compute_overlap_step_mm(intr, d, self._overlap), compute_overlap_step_y_mm(intr, d, self._overlap))

    def _area_finished(self, pose, amap, d=(1, 1)):
        fw, fh, sx, sy = self._area_frame()
        rect = largest_scan_rect(amap, fw, fh, sx, sy)
        rect_w = largest_scan_rect(amap, fw, fh, sx, sy, allow_warn=True)
        self._area_res = dict(map=amap, rect=rect, rect_warn=rect_w, pose=pose, t=time.time(), dir=d)
        if rect is None and rect_w is None:
            self._msg("С этого места нет ни одной достижимой позы -- переставьте руку или робота", "error")
            return
        self._start_budget(rect or rect_w)
        r = rect or rect_w
        hw = "вправо" if d[0] > 0 else "влево"
        vw = "вверх" if d[1] > 0 else "вниз"
        self._msg(f"Максимальная область {self.AREA_DIR_WORDS[d][0]}: ~{r['area_m2']:.2f} м² "
                  f"({(r['span_w_mm'] + fw) / 10:.0f} × {(r['span_h_mm'] + fh) / 10:.0f} см, {r['frames']} кадров)"
                  + ("" if rect else " -- только с жёлтыми кадрами (близко к сингулярности)")
                  + (f". {hw.capitalize()} упирается: {r['limit_h']}" if r.get("limit_h") else "")
                  + (f". {vw.capitalize()} упирается: {r['limit_v']}" if r.get("limit_v") else "")
                  + f". IK-вызовов: {amap['calls']}")

    def _area_end_pose(self, rect):
        """Where a scan of this rectangle ends: the corner opposite the camera (odd number of rows)."""
        res, (sx, sy) = self._area_res, self._area_res.get("dir", (1, 1))
        wx, wy = self.wall_cal.x, self.wall_cal.y
        far = (rect["dx1_mm"] if sx > 0 else rect["dx0_mm"], rect["dy1_mm"] if sy > 0 else rect["dy0_mm"])
        p = list(res["pose"])
        p[wx.axis] += wx.sign * far[0]
        p[wy.axis] += wy.sign * far[1]
        m = res["map"]
        cell = (rect["r1"] if sy > 0 else rect["r0"], rect["c1"] if sx > 0 else rect["c0"])
        seed = (m.get("sols") or [[None]])[cell[0]][cell[1]] if m.get("sols") else None
        return tuple(p), seed

    def _start_budget(self, rect):
        """How far the robot may be moved on after this scan (scan_region.move_budget_job): sideways in the
        scan's direction and up / down in it, from the corner where the scan will end."""
        end, seed = self._area_end_pose(rect)
        if seed is None:
            return
        sx, sy = self._area_res.get("dir", (1, 1))
        wx, wy = self.wall_cal.x, self.wall_cal.y
        ik, lim, space = self._ik(), self._joint_limits, self._space

        def both():
            h = yield from move_budget_job(ik, end, seed, lim, wx.axis, wx.sign * sx, space=space)
            v = yield from move_budget_job(ik, end, seed, lim, wy.axis, wy.sign * sy, space=space)
            return dict(h=h, v=v)
        self._area = dict(job=both(), kind="budget", pose=self._area_res["pose"], done=0, total=0)

    def _budget_finished(self, b):
        res = self._area_res
        if res is None:
            return
        res["budget"] = b
        sx, sy = res.get("dir", (1, 1))
        end_words = self.AREA_DIR_WORDS[(-sx, -sy)][1]
        hw, vw = ("вправо" if sx > 0 else "влево"), ("вверх" if sy > 0 else "вниз")

        def part(w, x):
            return (f"{w} -- не дальше {x['budget_mm'] / 10:.0f} см" if x["budget_mm"] > 0 else
                    f"{w} -- некуда (рука дальше {x['reach_mm'] / 10:.0f} см назад не тянется: {x['why']})")
        self._msg(f"Скан закончится в {end_words} углу. Чтобы продолжить, переставьте робота "
                  f"{part(hw, b['h'])}; {part(vw, b['v'])}. После переезда: «Автокалибровка», привязка к этому скану "
                  f"(камера ~{RELOC_INSIDE_MM / 10:.0f} см внутрь скана от угла), затем «К концу скана» в «Результатах»")

    def _area_stale(self, pose) -> bool:
        res = self._area_res
        if res is None or pose is None:
            return False
        p0 = res["pose"]
        return math.dist(p0[:3], pose[:3]) > AREA_STALE_MM or rotation_diff_deg(p0, pose) > 1.0

    def _cmd_area_apply(self, warn: float = 0):
        """Corners of the scan = the rectangle found by area_map (warn=1: the one with yellow cells)."""
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("идёт скан")
        res = self._area_res
        if res is None:
            raise RuntimeError("сначала «Найти максимальную область»")
        if self._area_stale(self.arm.read_tcp_pose().as_tuple()):
            raise RuntimeError("рука сдвинулась после расчёта -- пересчитайте область")
        r = res["rect_warn"] if warn else res["rect"]
        if r is None:
            raise RuntimeError("такой области нет")
        wx, wy = self.wall_cal.x, self.wall_cal.y
        d = res.get("dir", (1, 1))
        # corner 1 = where the camera is (the scan starts there), corner 2 = the far one
        far = (r["dx1_mm"] if d[0] > 0 else r["dx0_mm"], r["dy1_mm"] if d[1] > 0 else r["dy0_mm"])
        corners = []
        for dx, dy in ((0.0, 0.0), far):
            p = list(res["pose"])
            p[wx.axis] += wx.sign * dx
            p[wy.axis] += wy.sign * dy
            corners.append(tuple(p))
        self._corners = corners
        self._shift = [0.0, 0.0]
        self._confirm = None
        self._replan()
        self._msg(f"Углы скана = максимальная область ({r['frames']} кадров) -- идёт подробная проверка досягаемости")

    def _budget_info(self, res):
        b = res.get("budget")
        if b is None:
            return None
        sx, sy = res.get("dir", (1, 1))
        return dict(end_words=self.AREA_DIR_WORDS[(-sx, -sy)][1],
                    h=dict(word="вправо" if sx > 0 else "влево", cm=round(b["h"]["budget_mm"] / 10),
                           reach_cm=round(b["h"]["reach_mm"] / 10), why=b["h"]["why"]),
                    v=dict(word="вверх" if sy > 0 else "вниз", cm=round(b["v"]["budget_mm"] / 10),
                           reach_cm=round(b["v"]["reach_mm"] / 10), why=b["v"]["why"]))

    def _area_info(self, pose):
        a, res = self._area, self._area_res
        if a is not None and a.get("kind") != "budget":
            return dict(running=dict(pct=round(100 * a["done"] / a["total"]) if a["total"] else 0))
        if res is None:
            return None
        m = res["map"]
        letter = {"ok": "g", "warn": "y", "bad": "r", None: "."}
        rows = ["".join(letter[s] for s in row) for row in reversed(m["status"])]   # top row first
        fw, fh, _, _ = self._area_frame() if self.cam is not None else (0, 0, 0, 0)

        def rect(r):
            if r is None:
                return None
            H = len(m["status"])
            return dict(c0=r["c0"], c1=r["c1"], top=H - 1 - r["r1"], bottom=H - 1 - r["r0"],
                        area_m2=round(r["area_m2"], 2), w_cm=round((r["span_w_mm"] + fw) / 10),
                        h_cm=round((r["span_h_mm"] + fh) / 10), frames=r["frames"], cols=r["cols"], rows=r["rows"],
                        limit_h=r.get("limit_h", ""), limit_v=r.get("limit_v", ""))
        d = res.get("dir", (1, 1))
        return dict(running=None, rows=rows, cell_mm=m["cell_mm"], cx=m["nx"], cy=len(m["status"]) - 1 - m["ny"],
                    sx=d[0], sy=d[1], dir_words=self.AREA_DIR_WORDS[d][0], corner_words=self.AREA_DIR_WORDS[d][1],
                    rect=rect(res["rect"]), rect_warn=rect(res["rect_warn"]), stale=self._area_stale(pose),
                    budget=self._budget_info(res), budget_running=a is not None,
                    calls=m["calls"])

    # --- tool pick-up / return at a taught spot (tool_station.py) -----------------------

    def _tool_slots(self):
        return TS.load()

    def _tools_info(self):
        try:
            slots = self._tool_slots()
        except Exception:
            return None
        out = []
        for n, sl in slots.items():
            a, d = sl.get("approach"), sl.get("dock")
            out.append(dict(n=n, name=sl.get("name"), approach=a is not None, dock=d is not None,
                            dist_mm=None if a is None or d is None else round(math.dist(a[:3], d[:3])),
                            problem=TS.check_slot(sl),
                            start=TS.start_check(sl, self._last_pose)))     # from where the arm stands now
        return out

    def _cmd_tool_teach(self, slot: float = 1, which: float = 0):
        """Remember the current flange pose as slot's approach (which=0) or dock (which=1) point."""
        self._require_ready()
        if self._arm_moving():
            raise RuntimeError("рука в движении -- сначала остановите её")
        n, w = int(slot), ("approach" if int(which) == 0 else "dock")
        slots = self._tool_slots()
        try:
            TS.teach(slots, n, w, self.arm.read_tcp_pose().as_tuple())
        except TS.TeachError as e:
            raise RuntimeError(str(e))
        TS.save(slots)
        problem = TS.check_slot(slots[n])
        if problem and "не обучено" in problem:
            problem = "теперь запомните " + ("стыковку" if slots[n].get("dock") is None else "подход")
        self._msg(f"Гнездо {n}: запомнил {'подход' if w == 'approach' else 'стыковку'}"
                  + (f" -- {problem}" if problem else " -- гнездо готово: можно «Взять» / «Вернуть»"),
                  "warn" if problem and not problem.startswith("теперь") else "info")

    def _cmd_tool_continue(self):
        s = self._scan
        if s is None or s["kind"] != "tool" or not s.get("waiting"):
            raise RuntimeError("сейчас нечего продолжать")
        self.heartbeat()
        s.update(waiting=False, idx=s["idx"] + 1)

    def _cmd_tool_pick(self, slot: float = 1):
        self._tool_start(int(slot), "pick")

    def _cmd_tool_place(self, slot: float = 1):
        self._tool_start(int(slot), "place")

    def _tool_start(self, n: int, op: str):
        from rawshan.motion import arm_route as PF
        self._require_ready()
        if self._scan is not None or self._arm_moving():
            raise RuntimeError("рука занята -- сначала остановите её")
        if self._ql is None:
            raise RuntimeError("QuickLink не создан -- переподключитесь")
        slots = self._tool_slots()
        if n not in slots:
            raise RuntimeError(f"нет гнезда {n}")
        try:
            steps = TS.steps(slots[n], op)
        except TS.TeachError as e:
            raise RuntimeError(f"гнездо {n}: {e}")
        locked = self._ql.is_locked()
        if op == "pick" and locked:
            raise RuntimeError("замок уже закрыт -- на руке инструмент? Сначала «Вернуть» его")
        if op == "place" and not locked:
            raise RuntimeError("замок открыт -- на руке нет инструмента")
        why = TS.start_check(slots[n], self.arm.read_tcp_pose().as_tuple())
        if why:
            raise RuntimeError(f"гнездо {n}: {why}")
        route = [(arg[0], arg[1], label) for kind, arg, label in steps if kind == "move"]
        red = False
        if hasattr(self.arm, "inverse_kin"):
            try:
                job = PF.route_check(route, self._ik(), self.arm.read_tcp_pose().as_tuple(), self.arm.read_joint_pose(),
                                     self._joint_limits, self._joint_vmax, self._space,
                                     start_speed=TS.APPROACH_SPEED_MM_S, step_mm=5.0)
                while True:
                    next(job)
            except StopIteration as stop:
                rep_ = stop.value
                for st_, text in rep_["issues"][:3]:
                    self._msg(("Красное: " if st_ == "bad" else "Жёлтое: ") + text, "warn")
                red = rep_["worst"] == "bad"
            except ElfinError as e:
                raise RuntimeError(f"проверка маршрута не удалась: {e}")
        if red:
            raise RuntimeError(f"гнездо {n}: маршрут через сингулярность / недостижим -- переучите точки")
        if not self._long_move_ok("tool", route[0][0], "к инструменту"):
            return
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        self._scan = dict(kind="tool", phase="tool", op=op, slot=n, steps=steps, idx=0, sent=False,
                          t0=time.monotonic(), recovering=False)
        self._msg(f"{'Беру инструмент из' if op == 'pick' else 'Возвращаю инструмент в'} гнездо {n}: "
                  "подход -> медленно в стыковку -> " + ("замок" if op == "pick" else "открыть") + " -> назад")

    def _tool_tick(self, s):
        if s["idx"] >= len(s["steps"]):
            self._scan = None
            self._ql_read()
            if s["recovering"]:
                self._msg(s.get("fail_text", "Смена инструмента не удалась"), "error")
            else:
                self._msg(f"Готово: инструмент {'взят из' if s['op'] == 'pick' else 'возвращён в'} гнездо {s['slot']}")
            return
        kind, arg, label = s["steps"][s["idx"]]
        now = time.monotonic()
        if now < s.get("retry_at", 0.0):
            return
        if kind == "move":
            if self._move_step(s, arg[0], arg[1]):
                s.update(idx=s["idx"] + 1, tries=0, retry_at=now + TOOL_SETTLE_S)   # let the arm settle before the lock
            return
        if kind == "pause":
            s["waiting"] = True                        # until «Продолжить» (tool_continue)
            return
        if kind in ("lock", "unlock"):
            try:
                self._ql.lock() if kind == "lock" else self._ql.unlock()
            except ElfinError as e:
                s["tries"] = s.get("tries", 0) + 1
                silent = "did not change" not in str(e)  # no reply at all (40059) vs. a clear "the coil stayed put"
                if silent and s["tries"] < TOOL_MODBUS_TRIES:   # Modbus drops a reply now and then: try again
                    s["retry_at"] = now + TOOL_RETRY_S
                    return
                self._msg(f"{label}: {e}", "warn")       # judged by the next 'expect' (the coil itself)
            s.update(idx=s["idx"] + 1, tries=0, retry_at=now + TOOL_RETRY_S)
            return
        if kind == "expect":
            try:
                ok = self._ql.is_locked() == arg
            except ElfinError as e:
                s["tries"] = s.get("tries", 0) + 1
                if s["tries"] < TOOL_MODBUS_TRIES:
                    s["retry_at"] = now + TOOL_RETRY_S
                    return
                # the lock state is UNKNOWN: moving on could carry a half-locked tool or drag it -- stop right here
                raise RuntimeError(f"замок QuickLink не отвечает ({e}) -- рука остановлена на месте. Проверьте питание и "
                                   "кабель замка, кнопками «Взять»/«Отпустить» поставьте замок как нужно, потом отведите "
                                   "руку вверх с пульта")
            s["tries"] = 0
            if ok:
                s["idx"] += 1
                return
            if s["recovering"]:          # the recovery's own check failed: stop where we are
                raise RuntimeError("замок не в нужном состоянии и после повтора -- рука остановлена на месте")
            slot = self._tool_slots()[s["slot"]]
            s.update(steps=TS.recovery(slot, s["op"]), idx=0, recovering=True,
                     fail_text=("Замок не закрылся на инструменте -- открыл обратно и отъехал пустым. Инструмент лежит "
                                "на месте? Штифты вошли? Переучите «стыковку»" if s["op"] == "pick" else
                                "Замок не открылся -- отъехал с инструментом на руке. Проверьте замок (кнопки QuickLink)"))
            self._msg(s["fail_text"], "warn")
            return
        raise RuntimeError(f"неизвестный шаг {kind}")

    # --- QuickLink tool changer ------------------------------------------------------

    def _arm_moving(self) -> bool:
        return (self._scan is not None or self._jog is not None or self.controller.state in MOTION_STATES
                or self.controller.state == STATE_CALIBRATING or self.wall_cal.step in ("x", "y"))

    def _ql_read(self):
        try:
            st = self._ql.read_status()
            self._ql_state = dict(locked=bool(st.locked), powered=bool(st.powered), temp_c=st.temperature_c)
        except ElfinError as e:   # no QuickLink on the bus / Modbus off: show it, never fault the arm over it
            self._ql_state = dict(error=str(e))

    def _ql_tick(self):
        """Refresh the QuickLink status about once a second -- only while the arm stands still: each
        Modbus read stalls this (control) loop for a moment, which a scan or a jog must not get."""
        if self._ql is None or time.monotonic() < self._ql_next or self._arm_moving():
            return
        self._ql_next = time.monotonic() + QL_POLL_S
        self._ql_read()

    def _ql_switch(self, lock: bool):
        self._require_ready()
        if self._ql is None:
            raise RuntimeError("QuickLink не создан -- переподключитесь")
        if self._arm_moving():
            raise RuntimeError("рука в движении -- сначала остановите её")
        what = "Взять (закрыть замок)" if lock else "Отпустить (открыть замок)"
        t0 = time.monotonic()
        try:
            # blocks this thread up to quicklink.CONFIRM_TIMEOUT_S (2 s): fine, the arm stands still
            self._ql.lock() if lock else self._ql.unlock()
        except ElfinError as e:
            self._msg(f"{what}: не получилось -- {e}" + (". Деталь дошла до упора?" if lock else ""), "error")
        else:
            self._msg(f"{what}: готово за {time.monotonic() - t0:.1f} с")
        self._ql_read()
        self._ql_next = time.monotonic() + QL_POLL_S

    def _cmd_ql_lock(self):
        self._ql_switch(True)

    def _cmd_ql_unlock(self):
        self._ql_switch(False)

    # --- scan of an object from all sides (rawshan/scan/object) -----------------------------------

    def _object_info(self):
        from rawshan.scan.object import table as OT
        t = getattr(self, "_obj_table_cache", None)
        if t is None or time.monotonic() - t[0] > 2.0:
            tb = OT.load()
            t = self._obj_table_cache = (time.monotonic(), None if tb is None else
                                         dict(saved_at=tb.get("saved_at"), rms_mm=tb.get("rms_mm")))
        return dict(table=t[1], last=self._object_result)

    def _cloud_now(self):
        """One frame -> (points in the robot base (mm), T_base_depth). Blocks ~2 s: only with the arm still."""
        from rawshan.calib import to_base as TB
        from rawshan.scan.object.geometry import camera_T, flange_depth, transform
        calib = TB.calibration()
        if calib is None:
            raise RuntimeError("камера не откалибрована на руке (hand_eye.json + color_depth.json)")
        if self._pool is None:
            raise RuntimeError("нет фоновой обработки кадров -- переподключитесь")
        self.arm.wait_until_ready()
        ci = self.cam.intrinsics
        intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
        depth, color, ir = grab_frames(self.cam, CAPTURE_FRAMES, CAPTURE_FLUSH_S)
        T = camera_T(self.arm.read_tcp_pose().as_tuple(), flange_depth(calib))
        pts, _ = self._pool.submit(_process_job, depth, color, ir, intr, 0.6).result(timeout=60)
        return transform(T, np.asarray(pts, dtype=float) * 1000.0), T

    def _cmd_object_table(self):
        """Teach the table the objects lie on: the camera ~26 cm over an EMPTY bit of it (scan/object/table.py)."""
        from rawshan.scan.object import table as OT
        self._require_ready()
        if self._scan is not None or self._arm_moving():
            raise RuntimeError("рука занята -- сначала остановите её")
        self._msg("Запоминаю стол: снимок и плоскость...")
        self._flush_messages()
        pts, T = self._cloud_now()
        try:
            tb = OT.fit_table(pts, center_hint=T[:3, 3] + T[:3, 2] * 260.0)
        except ValueError as e:
            raise RuntimeError(str(e))
        OT.save(tb)
        self._obj_table_cache = None
        tilt = float(np.degrees(np.arccos(np.clip(tb["n"][2], -1, 1))))
        self._msg(f"Стол запомнен: наклон {tilt:.1f}° к базе робота, ровность {tb['rms_mm']} мм. Деталь кладите туда, "
                  "куда смотрела камера -- оттуда робот начнёт искать её сам")

    def _cmd_object_scan(self):
        """Scan the object on the table from all sides, the robot choosing the views (scan/object/job.py)."""
        from rawshan.calib import to_base as TB
        from rawshan.scan.object import table as OT
        from rawshan.scan.object.geometry import flange_depth
        from rawshan.scan.object.job import ObjectScanJob
        self._require_ready()
        if self._scan is not None or self._arm_moving():
            raise RuntimeError("рука занята -- сначала остановите её")
        calib = TB.calibration()
        if calib is None:
            raise RuntimeError("камера не откалибрована на руке (hand_eye.json + color_depth.json)")
        tb = OT.load()
        if tb is None:
            raise RuntimeError("сначала «Запомнить стол»: камера ~26 см над пустым местом стола")
        if self._pool is None:
            raise RuntimeError("нет фоновой обработки кадров -- переподключитесь")
        self.heartbeat()
        self.arm.stop()
        self.controller.state = STATE_READY
        job = ObjectScanJob(_StationObjectIO(self), tb, flange_depth(calib))
        self._object_result = None
        self._scan = dict(kind="object", phase="object", job=job, t0=time.monotonic(), sent=False,
                          run_dir=job.folder)
        self._msg("Скан детали: робот сам выбирает виды -- сверху, потом по краям и с боков. Скорость до 80 мм/с "
                  "(у детали 50), СТОП под рукой. Стол вокруг детали должен быть пустым")

    def _object_tick(self, s):
        job = s["job"]
        try:
            job.tick()
        except ElfinError:
            raise                                   # a robot error: the station's fault handling (saves the scan)
        except Exception as e:                      # anything else: stop the scan, keep what it has
            log.exception("object scan")
            self._abort_scan(f"скан детали: {e}")
            return
        if job.done:
            self._scan = None
            self._object_result = job.result
            r = job.result or {}
            if r:
                tm = r.get("timing") or {}
                spent = ", ".join(f"{name} {tm.get(k, 0):.0f} с" for k, name in (
                    ("capture", "съёмка"), ("cloud", "обработка"), ("think", "расчёт"), ("choose", "проверка пути"),
                    ("move", "езда"), ("settle", "успокоение")))
                self._msg(f"Скан детали: {r['shots']} снимков за {r['seconds']} с, {r['points']} точек, размер "
                          f"{r.get('size_mm')} мм. {r['why']}. Время: {spent}")

    def _cmd_select_process(self, process: str = ""):
        """The process picked on the website. Only while the arm stands still and no job runs: a job of one
        process must not go on under another's hooks."""
        new = self._processes.get(str(process))
        if new is None:
            raise RuntimeError(f"нет процесса {process}")
        if new is self.process:
            return
        if self._scan is not None or self._arm_moving():
            raise RuntimeError("рука занята -- дождитесь конца задания или нажмите СТОП")
        self.process.on_deselect()
        self.process = new
        new.on_select()
        self._msg(f"Процесс: {new.title}" + ("" if new.ready else " -- в разработке: работают общие функции "
                                             "(подключение, калибровка, джог, инструмент), своих операций пока нет"))

    def _cmd_disconnect(self):
        self._disconnect()
        self._msg("Отключено")

    def _disconnect(self, keep_status: bool = False):
        self._park_scan()
        self._scan = None
        self._demo.run = None
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None
        try:
            if self.arm is not None:
                self.arm.stop()
                self.arm.close()
        except Exception:
            pass
        try:
            if self.cam is not None:
                self.cam.stop()
        except Exception:
            pass
        self.arm, self.cam = None, None
        self._ql, self._ql_state = None, None
        self._area, self._area_res = None, None
        if self.controller.state in MOTION_STATES:
            self.controller.state = STATE_READY
        if not keep_status:
            self._status = "disconnected"
        with self._lock:
            self._jpeg = None

    def _cmd_stop(self, gen: float = 0):
        """The queued half of СТОП: the state is tidied up in order, then the flag is cleared. gen is the
        stop_now() counter -- a newer СТОП that came in meanwhile must not be cleared by this one."""
        if self.arm is not None:
            self.arm.stop()
        self._tools_off()
        if self._demo.run is not None:
            self._demo.stop("кнопка СТОП")
        if self._scan is not None:
            self._park_scan()
            self._scan = None
            self._msg("Скан остановлен кнопкой СТОП", "warn")
        c = self.controller
        if c.state in MOTION_STATES or c.state == STATE_CALIBRATING:
            c.state = STATE_READY if c.calibration is not None else STATE_IDLE
        self._confirm = None
        self._reach = None
        if gen == 0 or gen == self._stop_gen:
            self._stop.clear()
        self._msg("СТОП: рука остановлена")

    # --- «Демо»: размах и скорость -- две точки, ход по суставам (rawshan/station/demo.py) ---------

    def _demo_ready(self):
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("идёт скан -- сначала СТОП")
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")

    def _cmd_demo_point(self, n: float = 1):
        self._demo_ready()
        self._demo.set_point(self.arm, int(n))

    def _cmd_demo_go(self, n: float = 1):
        self._demo_ready()
        self.arm.stop()
        self._demo.go(self.arm, int(n))

    def _cmd_demo_start(self, cycles: float = 3, speed: float = 60.0, acc: float = 150.0):
        self._demo_ready()
        self.arm.stop()
        self._demo.start(self.arm, cycles, speed, acc)

    def _cmd_demo_stop(self):
        if self.arm is not None:
            self.arm.stop()
        self._demo.stop("остановлено")

    def _cmd_cal_distance_start(self):
        self._require_ready()
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")
        self.controller.begin_calibration()
        self._msg("Калибровка дистанции: двигайте руку с пульта к стене и обратно, затем «Готово»")

    def _cmd_cal_x_start(self):
        self._require_ready()
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")
        self.wall_cal.begin_x()
        self._msg("Калибровка оси X: двигайте руку с пульта влево-вправо, затем «Готово»")

    def _cmd_cal_y_start(self):
        self._require_ready()
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")
        self.wall_cal.begin_y()
        self._msg("Калибровка оси Y: двигайте руку с пульта вверх-вниз, затем «Готово»")

    def _cmd_cal_confirm(self):
        self._require_ready()
        pose = self.arm.read_tcp_pose().as_tuple()
        c = self.controller
        if c.state == STATE_CALIBRATING:
            if c.confirm_calibration(pose):
                cal = c.calibration
                level = "info" if abs(cal.correlation) >= 0.85 else "warn"
                self._msg(f"Дистанция: ось {AXIS_NAMES[cal.axis]}, знак {cal.sign:+d}, корреляция "
                          f"{cal.correlation:+.2f}" + ("" if level == "info" else " -- низковата, лучше повторить"), level)
            else:
                self._msg("Калибровка дистанции не удалась: движение не связалось с дистанцией. Повторите.", "warn")
        elif self.wall_cal.step == "x":
            self.wall_cal.confirm_x()
            self._msg(f"Ось X: {AXIS_NAMES[self.wall_cal.x.axis]}, знак {self.wall_cal.x.sign:+d}")
        elif self.wall_cal.step == "y":
            self.wall_cal.confirm_y()
            self._msg(f"Ось Y: {AXIS_NAMES[self.wall_cal.y.axis]}, знак {self.wall_cal.y.sign:+d}")
        else:
            self._msg("Нечего подтверждать: калибровка не запущена", "warn")
        self._replan()

    def _cmd_save_calibration(self):
        self._require_ready()
        pose = self.arm.read_tcp_pose().as_tuple()
        save_calibration(CALIBRATION_FILE, self.controller, self.wall_cal, pose)
        self._msg("Калибровка сохранена")

    def _cmd_load_calibration(self):
        """Restores the AXES from the saved file without moving the arm
        (unlike 'l' in the desktop script): the distance origin -- centre of
        the +/-safety range -- becomes the CURRENT position."""
        self._require_ready()
        if self.controller.state in MOTION_STATES:
            raise RuntimeError("сначала остановите удержание дистанции")
        with open(CALIBRATION_FILE) as f:
            d = json.load(f)
        pose = self.arm.read_tcp_pose().as_tuple()
        dd = d["distance"]
        self.controller.calibration = Calibration(axis=dd["axis"], sign=dd["sign"], origin_mm=pose[dd["axis"]],
                                                  correlation=dd.get("correlation", 0.0))
        self.controller.target_mm = dd.get("target_mm", self.controller.target_mm)
        self.controller.state = STATE_READY
        self.controller.fault_reason = ""
        wx, wy = d["wall_x"], d["wall_y"]
        self.wall_cal.x = AxisCalibration(axis=wx["axis"], sign=wx["sign"], origin_mm=pose[wx["axis"]])
        self.wall_cal.y = AxisCalibration(axis=wy["axis"], sign=wy["sign"], origin_mm=pose[wy["axis"]])
        self.wall_cal.step = "done"
        self._msg(f"Калибровка загружена (от {d.get('saved_at', '?')}), рука не двигалась. "
                  "Если робот, камера или стена сдвигались -- откалибруйте заново.")
        self._replan()

    def _cmd_hold_start(self):
        self._require_ready()
        if self._scan is not None:
            raise RuntimeError("идёт скан")
        if self.controller.state != STATE_READY:
            raise RuntimeError("сначала откалибруйте дистанцию (или загрузите калибровку)")
        self.heartbeat()
        self.controller.start()
        self._msg("Удержание дистанции включено -- рука двигается сама")

    def _cmd_reset_fault(self):
        c = self.controller
        if c.state == STATE_FAULT:
            c.state = STATE_IDLE
            c.calibration = None
            self._replan()
            self._msg("Ошибка сброшена -- нужна новая калибровка дистанции")



OBJECT_CAPTURE_FRAMES = 6       # the object scan merges many frames on a 10 mm grid: 6 averaged are enough (0.2 s)
OBJECT_MOVE_ACC_MM_S2 = 150.0   # its moves are short and many: 50 mm/s^2 made every one of them crawl


class _StationObjectIO:
    """ObjectScanJob's view of the station (see rawshan/scan/object/job.py): the station's camera, worker
    pool, non-blocking moves and the route check through the controller's IK."""

    def __init__(self, st: "RawshanService"):
        self.st = st
        self._mv = dict(sent=False)

    def pose(self):
        return self.st.arm.read_tcp_pose().as_tuple()

    def capture(self) -> dict:
        st = self.st
        st.arm.wait_until_ready()
        ci = st.cam.intrinsics
        intr = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
        depth, color, ir = grab_frames(st.cam, OBJECT_CAPTURE_FRAMES, CAPTURE_FLUSH_S)
        return dict(depth_mm=depth, color_bgr=color, ir_gray=ir, intr=intr)

    def to_cloud(self, cap):
        from rawshan.scan.object.cloud import object_cloud_job
        return self.st._pool.submit(object_cloud_job, cap["depth_mm"], cap["color_bgr"], cap["ir_gray"], cap["intr"])

    def move_step(self, pose, speed) -> bool:
        return self.st._move_step(self._mv, tuple(pose), speed, OBJECT_MOVE_ACC_MM_S2)

    def route_ok(self, route):
        from rawshan.motion import arm_route as AR
        st = self.st
        if not hasattr(st.arm, "inverse_kin"):
            return True, ""
        job = AR.route_check(route, st._ik(), st.arm.read_tcp_pose().as_tuple(), st.arm.read_joint_pose(),
                             st._joint_limits, st._joint_vmax, st._space, start_speed=route[0][1], step_mm=10.0)
        try:
            while True:
                next(job)
        except StopIteration as stop:
            rep = stop.value
        except ElfinError as e:
            return False, f"проверка не удалась: {e}"
        bad = [t for k, t in rep["issues"] if k == "bad"]
        return (not bad), "; ".join(bad)[:200]

    def msg(self, text, level="info"):
        self.st._msg(text, level)

_power = {"t": 0.0, "battery": False}


def _on_battery() -> bool:
    """True when the laptop runs on battery (the OS throttles the CPU: scans ~3x slower).
    Cached for 10 s; False if unknown. psutil (Windows, macOS, Linux), else GetSystemPowerStatus via
    ctypes on Windows."""
    now = time.monotonic()
    if now - _power["t"] < 10.0:
        return _power["battery"]
    _power["t"] = now
    _power["battery"] = False
    try:
        import psutil
        b = psutil.sensors_battery()
        _power["battery"] = b is not None and b.power_plugged is False
        return _power["battery"]
    except Exception:
        pass
    try:
        import ctypes

        class _SPS(ctypes.Structure):
            _fields_ = [("ACLineStatus", ctypes.c_ubyte), ("BatteryFlag", ctypes.c_ubyte),
                        ("BatteryLifePercent", ctypes.c_ubyte), ("SystemStatusFlag", ctypes.c_ubyte),
                        ("BatteryLifeTime", ctypes.c_ulong), ("BatteryFullLifeTime", ctypes.c_ulong)]
        sps = _SPS()
        if ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(sps)):
            _power["battery"] = sps.ACLineStatus == 0
    except Exception:
        _power["battery"] = False
    return _power["battery"]
    _power["t"] = now
    try:
        import ctypes

        class _SPS(ctypes.Structure):
            _fields_ = [("ACLineStatus", ctypes.c_ubyte), ("BatteryFlag", ctypes.c_ubyte),
                        ("BatteryLifePercent", ctypes.c_ubyte), ("SystemStatusFlag", ctypes.c_ubyte),
                        ("BatteryLifeTime", ctypes.c_ulong), ("BatteryFullLifeTime", ctypes.c_ulong)]
        sps = _SPS()
        if ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(sps)):
            _power["battery"] = sps.ACLineStatus == 0
    except Exception:
        _power["battery"] = False
    return _power["battery"]
