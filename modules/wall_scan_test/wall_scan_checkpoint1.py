"""Checkpoint 1 of the wall-scan test pipeline (see README.md's plan): capture
a grid of frames over the wall -- x_steps columns by y_steps rows, moved by
one overlap-sized step at a time along the calibrated X/Y axes -- then
stitch the whole grid at once via pose_graph_stitch.py's adaptive GICP +
loop-closure pose graph, and hand back the combined cloud for the caller to
view (e.g. via capture_ui.py's show_cloud()). x_steps=1/y_steps=1 (the
original "checkpoint 1" shape) is just the degenerate single-capture case of
the same state machine (no stitching happens at all).

The path is a serpentine (boustrophedon) raster: a full X row (x_steps
captures, overlap-stepping across), then one Y step down, then a full X row
back the OTHER way (x_sign negated for that row only), and so on. Chosen
over "always return to the row start" because it's half the X travel for
the same coverage -- no point retracing the whole row width just to start
each row from the same side.

STITCHING: this module used to stitch incrementally (each new capture onto
the accumulated result, via a single sequential translation-only ICP chain)
-- see git history / README.md's "Метод сшивки" section for that version's
reasoning. It's been replaced by a single batch call to
pose_graph_stitch.py's stitch_serpentine_grid_parallel() once ALL captures
are done, because the sequential approach had two problems the pose-graph
version fixes:

  1. Accumulated drift: sequential stitching has no way to correct earlier
     mistakes using later information -- error at each step compounds into
     the next, one-directionally along the scan path. The pose graph adds
     LOOP-CLOSURE edges between captures that physically overlap but aren't
     scan-order neighbours (serpentine row N's end is adjacent, in Y, to
     row N+1's end -- see pose_graph_stitch.py's docstring for the exact
     mirrored indexing), and global_optimization() distributes
     inconsistency across the whole graph instead of letting it pile up.
  2. Rotation handling: translation-only ICP (always discarding rotation)
     is a blunt, scan-wide policy -- it assumes NO pair ever has genuine
     rotation between captures, which is often true on a flat wall but
     throws away real signal whenever a pair's overlap actually has enough
     structure to constrain rotation safely. pose_graph_stitch.py's
     adaptive_gicp() decides full-6-DOF vs translation-only PER PAIR (RMSE
     margin, with a physical-bounds veto against TCP odometry) instead of
     one fixed rule for the whole scan -- confirmed on real captured data to
     recover a correct stitch in a case where a fixed translation-only
     scan had a visible seam.

See pose_graph_stitch.py's own module docstring for the full reasoning
behind adaptive GICP, loop closure, and the physical-bounds check.

Distance hold is OFF during X moves (within a row) but ON during Y moves
(between rows) -- see update()'s docstring for the full reasoning. Short
version: holding distance active during an X move would mean the robot
compensates for ROW-LOCAL wall unevenness by physically moving along the
distance axis, entangling "did the robot just drift a bit" with "the
controller deliberately moved to track the wall" in a way that's hard to
turn back into a correct depth shift for stitching -- so X moves leave hold
off, same as the original single-row checkpoint 1. But a real grid run
showed row-to-row (Y-direction) wall unevenness is a real problem too: row 1
captured ~20-30mm closer to the wall than row 0 with distance fixed only
once before the whole grid, shrinking row 1's actual frame width on the
wall and starving same-row registration of overlap. Running distance hold
during the Y move (and while settling afterwards) re-centres on target_mm
once per row, so each row's overlap stays close to what step_mm/y_step_mm
were sized for -- at the cost of no longer being able to treat the Y
move's distance-axis TCP delta as "pure positioning drift" (it's now
genuine correction, same caveat the original single-row version avoided by
turning hold off entirely). That tradeoff is intentional here: same-row
pairs (the majority) still get a clean, uncorrected delta; only the
once-per-row Y transition pays the entanglement cost, in exchange for
row-to-row overlap actually being usable.

This is explicitly a state machine, not a single blocking function: capture
takes several seconds (frame averaging), movement + distance settling takes
an unknown amount of time, and the final batch stitch (pose_graph_stitch.py's
adaptive GICP across every pair) takes several seconds to tens of seconds
depending on grid size -- the caller's UI loop needs to keep pumping camera
reads during all of it. Typical caller loop (see standoff_calibrate_ui.py's
'T' key handling):

    checkpoint = WallScanCheckpoint1(x_axis=.., x_sign=.., step_mm=.., y_axis=..,
                                      y_sign=.., y_step_mm=.., dist_axis=.., dist_sign=..,
                                      x_steps=3, y_steps=2)
    checkpoint.start(lambda: run_capture(cam), pose)   # on keypress
    while checkpoint.state not in (PHASE_DONE, PHASE_FAILED):
        frame = cam.read(...)
        pose = arm.read_tcp_pose()
        dist_mm = center_distance_mm(frame.depth_mm)
        checkpoint.update(pose, dist_mm, standoff_controller, arm)  # drives capture/move/stitch
    stitched_pcd = checkpoint.result
"""
import logging
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import open3d as o3d

from pose_graph_stitch import stitch_serpentine_grid_parallel

SEAM_ADJUST = True  # per-frame offset/tilt from the overlaps after the pose graph (seam_adjust.py)

log = logging.getLogger("wall_scan_checkpoint1")
if not log.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s", "%H:%M:%S"))
    log.addHandler(_handler)
    log.setLevel(logging.INFO)

OVERLAP_FRACTION = 0.65  # step = (1 - OVERLAP_FRACTION) of the frame's width/height on the wall. Raised from 0.5 -- a real 3x2 grid run found actual row-to-row overlap sagging well below the nominal 50% (wall not vertically flat, see PHASE_MOVING_Y's docstring), starving registration of correspondences; a smaller step leaves more margin before overlap gets too thin even when the real distance drifts a bit off target_mm
X_SPEED_MM_S = 100.0  # cruise speed of the X-axis move. Was 30 -- a 96mm step took ~3.2s of a ~10s/frame cycle. Safe to raise: every capture now waits for a full stop (StandBy) first, and braking below keeps the stop on target
Y_SPEED_MM_S = 100.0  # cruise speed of the Y-axis (row change) move
BRAKE_DECEL_MM_S2 = 300.0  # approach profile: speed <= sqrt(2 * this * remaining distance), so the arm slows down INTO the target instead of cruising at full speed and overshooting (elfin_arm's SpeedL ramps with 500mm/s^2 -- at 100mm/s a cut to 0 would overshoot ~10mm)
MIN_MOVE_SPEED_MM_S = 3.0  # floor of the braking profile, so the last millimetres don't crawl
POSITION_TOLERANCE_MM = 2.0  # "reached the target X/Y position" tolerance
STABLE_FRAMES = 10  # consecutive frames with both position and distance unchanged (within their epsilons) before capturing the next shot. Was 15 -- a full stop + StandBy wait now precedes every capture anyway
POSITION_STABLE_EPSILON_MM = 0.5  # frame-to-frame X/Y movement below this counts as "not moving"
DIST_STABLE_EPSILON_MM = 0.3  # frame-to-frame distance change below this counts as "not moving". Was 1.0 -- that is 30mm/s at 30fps, so a distance hold still creeping towards target at 5-7mm/s passed as "settled" and captures started mid-motion (confirmed on a real 5x3 scan: the first frame of rows 2 and 3 was taken while the arm still moved ~2.5mm). The centre-patch median at 0.05mm precision is quiet enough for 0.3.
Y_SETTLE_TIMEOUT_S = 10.0  # after a row change, wait at most this long for distance hold to reach target_mm +/- tolerance before capturing anyway (with a warning) -- e.g. if hold is braking against its safety limit and can't get there

def _write_debug_files(step_dir: str, meta: dict, raw: dict):
    """Background-thread body of WallScanCheckpoint1._dump_debug_data()."""
    import os
    import json
    import cv2
    try:
        np.save(os.path.join(step_dir, "depth_mm.npy"), raw["depth_avg"])
        with open(os.path.join(step_dir, "meta.json"), "w") as f:
            json.dump(meta, f, indent=2)
        cv2.imwrite(os.path.join(step_dir, "color.png"), raw["color_bgr"])
        if raw.get("ir_avg") is not None:
            cv2.imwrite(os.path.join(step_dir, "ir.png"), raw["ir_avg"])
    except Exception as e:
        log.warning("Could not save debug data to %s: %s", step_dir, e)


PHASE_IDLE = "idle"
PHASE_CAPTURE = "capture"
PHASE_MOVING_X = "moving_x"
PHASE_MOVING_Y = "moving_y"
PHASE_STABILIZING = "stabilizing"
PHASE_STITCHING = "stitching"
PHASE_DONE = "done"
PHASE_FAILED = "failed"


def compute_overlap_step_mm(intrinsics, target_distance_mm: float, overlap_fraction: float = OVERLAP_FRACTION) -> float:
    """Computes the X step size for a given overlap fraction, from the
    camera's horizontal field of view at target_distance_mm -- frame_width_mm
    = target_distance_mm * frame_width_px / fx (small-angle pinhole
    approximation, consistent with the pinhole model used throughout
    single_shot_max_quality.py's depth_to_points(), itself based on the SL
    Sensor paper's eq. 6). step = frame_width_mm * (1 - overlap_fraction):
    at 50% overlap, each new frame only needs to advance half the frame's
    width to keep that much of the previous frame in view for stitching.
    """
    frame_width_mm = target_distance_mm * intrinsics.width / intrinsics.fx
    return frame_width_mm * (1.0 - overlap_fraction)


def compute_overlap_step_y_mm(intrinsics, target_distance_mm: float, overlap_fraction: float = OVERLAP_FRACTION) -> float:
    """Same idea as compute_overlap_step_mm() but for the Y (up/down) step,
    using the camera's VERTICAL field of view (fy, height) instead of
    horizontal -- the frame isn't square, so the two steps differ whenever
    fx/width and fy/height aren't in the same ratio.
    """
    frame_height_mm = target_distance_mm * intrinsics.height / intrinsics.fy
    return frame_height_mm * (1.0 - overlap_fraction)


@dataclass
class WallScanCheckpoint1:
    """State machine for a serpentine grid scan: capture -> move (X then,
    at row ends, Y) -> wait to settle -> capture -> ... -> repeat for
    x_steps * y_steps captures -> stitch the whole grid at once -> done.
    See this module's docstring for the caller loop shape, the serpentine
    path's exact ordering, and why stitching happens once at the end rather
    than incrementally.

    x_axis/x_sign: which TCP axis is "left/right along the wall" and its
    sign for the FIRST row, from WallAxisCalibrator's wall_cal.x. Flips for
    alternating rows internally (serpentine) -- callers always pass the
    same wall_cal.x/.y values regardless of grid size.
    y_axis/y_sign: which TCP axis is "up/down" (wall_cal.y.axis/.sign) --
    y_sign should be the sign that means "down" for this grid (the project
    asked for downward sweeps; pass wall_cal.y.sign negated if
    wall_cal.y.sign happens to mean "up").
    dist_axis/dist_sign: which TCP axis is "towards/away from the wall"
    (standoff_controller.calibration.axis/.sign) -- REQUIRED for the final
    stitch to seed each pair's registration correctly.

    Confirmed on real hardware that these rarely land on the "obvious" TCP
    index (0=X, 1=Y, 2=Z): e.g. one calibration run found distance on TCP-Y,
    up/down on TCP-Z, left/right on TCP-X -- all mixed up relative to their
    names. Always index through the calibrated axis numbers, never assume a
    fixed TCP axis means a fixed real-world direction.

    x_steps/y_steps: grid size -- x_steps captures per row, y_steps rows.
    x_steps=1, y_steps=1 reduces to a single capture (no stitching at all).
    x_steps>1, y_steps=1 is the original "checkpoint 1" single-row sweep.

    standoff: the StandoffController that was already used to bring distance
    to target before start() -- kept in update()'s signature for interface
    compatibility, but DELIBERATELY NOT driven during any move/settle phase
    EXCEPT Y moves/their settling (see update()'s docstring).
    """
    x_axis: int
    x_sign: int
    step_mm: float
    y_axis: int
    y_sign: int
    y_step_mm: float
    dist_axis: int
    dist_sign: int
    x_steps: int = 1
    y_steps: int = 1
    state: str = PHASE_IDLE
    result: Optional[o3d.geometry.PointCloud] = None
    fail_reason: str = ""
    debug_dir: Optional[str] = None  # if set, each capture dumps raw depth/colour here for offline analysis -- see _dump_debug_data()'s docstring

    _col: int = field(default=0, init=False)  # 0-based column index within the current row (0 = row's first capture, already taken)
    _row: int = field(default=0, init=False)  # 0-based row index (0 = first row)
    _row_x_sign: int = field(default=0, init=False)  # effective x_sign for the CURRENT row -- flips each row for the serpentine path
    _target_mm: float = field(default=0.0, init=False)  # target position (X or Y depending on current move phase) along whichever axis is moving right now
    _move_axis: int = field(default=0, init=False)  # which axis (self.x_axis or self.y_axis) the current move phase targets
    _pos_stable_streak: int = field(default=0, init=False)
    _dist_stable_streak: int = field(default=0, init=False)
    _last_pos_mm: Optional[float] = field(default=None, init=False)
    _last_dist_mm: Optional[float] = field(default=None, init=False)
    _stab_started_s: float = field(default=0.0, init=False)  # time.monotonic() when PHASE_STABILIZING began
    _hold_speed: float = field(default=0.0, init=False)  # last distance-hold speed during a row change, sent together with the Y move
    _dump_threads: list = field(default_factory=list, init=False)  # background debug-file writers, joined before stitching
    _shot_index: int = field(default=0, init=False)  # total captures taken so far, for logging/debug filenames

    _clouds: list = field(default_factory=list, init=False)  # all captured clouds, scan order (row-major, serpentine-corrected col -- see pose_graph_stitch.py's stitch_serpentine_grid() docstring)
    _poses_mm: list = field(default_factory=list, init=False)  # TCP pose at each capture, same order as _clouds
    _raws: list = field(default_factory=list, init=False)  # raw capture dict (depth_avg/color_bgr/...) at each capture, same order -- kept for debug dumps and overlap diagnostics
    _current_pose: Optional[tuple] = None  # pose at the capture currently in progress, set right before capture_fn() runs
    _capture_fn = None  # set by start(); zero-arg callable -> (pcd, raw dict), see run_capture() in standoff_calibrate_ui.py

    def start(self, capture_fn, pose: tuple):
        """capture_fn: a zero-arg callable that performs one capture and
        returns (pcd, raw) -- pass e.g. `lambda: run_capture(cam)`. pose:
        the robot's current TCP pose, used only as the starting point the
        grid is built relative to (this is where column 0, row 0 is taken).
        """
        self._capture_fn = capture_fn
        self.state = PHASE_CAPTURE
        self.result = None
        self.result_weights = None   # per-point feather weights of self.result (seam_adjust), or None
        self.fail_reason = ""
        self._col = 0
        self._row = 0
        self._row_x_sign = self.x_sign
        self._pos_stable_streak = 0
        self._dist_stable_streak = 0
        self._last_pos_mm = None
        self._last_dist_mm = None
        self._shot_index = 0
        self._clouds = []
        self._poses_mm = []
        self._raws = []
        self._dump_threads = []
        log.info("Checkpoint 1 grid scan started: %d x %d (x_steps x y_steps), step=%.1fmm y_step=%.1fmm",
                  self.x_steps, self.y_steps, self.step_mm, self.y_step_mm)

    def resume_pose(self) -> Optional[tuple]:
        """TCP pose of the next frame NOT yet taken, for continuing an interrupted
        scan (STOP / fault / lost page); None if there's nothing to continue
        (no frame taken yet, or already stitching / done). After a frame the
        scan always sets the next move (axis + target) before moving, so the
        next frame's pose = the last captured pose with that axis at the target."""
        if self._shot_index == 0 or self._current_pose is None or self.state in (PHASE_STITCHING, PHASE_DONE):
            return None
        p = list(self._current_pose)
        p[self._move_axis] = self._target_mm
        return tuple(p)

    def resume_capture(self):
        """Continue an interrupted scan: the caller has driven the arm to resume_pose(),
        re-acquired the distance and stopped the arm -- take the next frame now."""
        self.state = PHASE_CAPTURE
        self.fail_reason = ""

    def update(self, pose: tuple, dist_mm: Optional[float], standoff_controller, arm):
        """Call once per frame. arm: the ElfinArm, used to issue axis speed
        commands and to stop at the end of each move.

        standoff_controller: must be STATE_RUNNING. Driven during
        PHASE_MOVING_Y and the PHASE_STABILIZING that follows it (Y-axis
        wall unevenness means row-to-row distance needs active correction --
        see this module's docstring), but NOT during PHASE_MOVING_X or the
        PHASE_STABILIZING that follows an X move (same-row distance is left
        to drift freely, so the TCP delta used for registration stays "pure
        positioning drift", not entangled with deliberate correction).

        Capture phases block for several seconds inside capture_fn() (frame
        averaging) -- that's acceptable here since the robot isn't moving
        during a capture (captures only happen when stationary). The final
        PHASE_STITCHING also blocks (seconds to tens of seconds, depending
        on grid size) -- the whole grid's pose-graph registration runs in
        one call, there's no intermediate state to pump the caller's loop
        with partway through.
        """
        if self.state == PHASE_CAPTURE:
            log.info("Capturing frame %d (row %d, col %d)...", self._shot_index + 1, self._row, self._col)
            try:
                pcd, raw = self._capture_fn()
            except Exception as e:
                self._fail(f"capture failed: {e}")
                return
            self._shot_index += 1
            self._clouds.append(pcd)  # a PointCloud, or a pending result with .get() (background processing)
            self._poses_mm.append(pose)
            self._raws.append(raw)
            self._current_pose = pose
            if hasattr(pcd, "points"):
                log.info("Capture %d done (%d points).", self._shot_index, len(pcd.points))
            else:
                log.info("Capture %d grabbed, processing in background.", self._shot_index)

            if self.debug_dir:
                self._dump_debug_data()

            self._advance_to_next_shot(arm)
            return

        if self.state == PHASE_MOVING_X:
            # Distance hold is deliberately NOT driven during an X move --
            # see this method's docstring: holding distance active while
            # sweeping sideways would mean the robot compensates for wall
            # unevenness ALONG THE ROW by physically moving along the
            # distance axis, and that TCP movement would then need to be
            # disentangled from "wall is curved" vs "robot drifted" before
            # the stitch could use it. Fix distance once per row (see
            # PHASE_MOVING_Y) and leave distance-hold OFF for the X move
            # itself, so any TCP delta on the distance axis between
            # same-row captures is pure positioning drift, not curvature
            # compensation.
            return self._move_towards_target(pose, arm, X_SPEED_MM_S)

        if self.state == PHASE_MOVING_Y:
            # Unlike PHASE_MOVING_X, distance hold DOES run here -- see this
            # method's docstring and README.md's checkpoint-1 section: a
            # real grid run found row 1 captured ~20-30mm closer to the wall
            # than row 0 even though the TCP's distance axis barely moved,
            # because the wall isn't vertically flat and distance was fixed
            # only once, before the whole grid, with no correction across
            # rows. That shrank row 1's effective frame width on the wall,
            # which shrank the ACTUAL overlap between row-1 captures well
            # below the overlap step_mm/y_step_mm was sized for. Running
            # standoff_controller.update() concurrently with the Y move (two
            # independent set_speed_along_axis calls per cycle, one per
            # axis -- same pattern as standoff_calibrate_ui.py's normal
            # RUNNING-state loop) re-centres on the target distance by the
            # time each new row starts, so every row's step_mm/y_step_mm
            # (computed for target_mm) stays valid for that row too.
            # The hold's speed and the Y move go out as ONE SpeedL vector
            # (see elfin_arm.set_speed_vector) -- two single-axis calls per
            # cycle would overwrite each other. The controller rate-limits
            # itself ("none" between updates), so its last speed is kept.
            try:
                decision = standoff_controller.update(pose, dist_mm)
                if decision.action == "speed":
                    self._hold_speed = decision.speed_mm_s
                elif decision.action == "stop":
                    arm.stop()
                    self._fail(f"distance hold faulted during Y move: {standoff_controller.fault_reason}")
                    return
            except Exception as e:
                self._fail(f"distance hold update failed during Y move: {e}")
                return
            return self._move_towards_target(pose, arm, Y_SPEED_MM_S, extra={self.dist_axis: self._hold_speed})

        if self.state == PHASE_STABILIZING:
            pos_mm = pose[self._move_axis]
            pos_moved = abs(pos_mm - self._last_pos_mm) if self._last_pos_mm is not None else float("inf")
            self._pos_stable_streak = self._pos_stable_streak + 1 if pos_moved < POSITION_STABLE_EPSILON_MM else 0
            self._last_pos_mm = pos_mm

            # After a Y move, distance hold is still actively correcting
            # (see PHASE_MOVING_Y) -- keep driving it here too, so it
            # actually reaches target_mm (and the stability check below
            # reflects its real settled state) instead of freezing mid
            # correction the instant Y position alone reaches tolerance.
            # After an X move, this mirrors the old behaviour: no hold
            # update, just watching dist_mm settle on its own (whatever the
            # robot drifted to during the X move, unchanged by this phase).
            if self._move_axis == self.y_axis:
                try:
                    decision = standoff_controller.update(pose, dist_mm)
                    if decision.action == "speed":
                        arm.set_speed_along_axis(decision.axis, decision.speed_mm_s)
                    elif decision.action == "stop":
                        arm.stop()
                        self._fail(f"distance hold faulted while settling after Y move: {standoff_controller.fault_reason}")
                        return
                except Exception as e:
                    self._fail(f"distance hold update failed while settling after Y move: {e}")
                    return

            if dist_mm is not None:
                dist_moved = abs(dist_mm - self._last_dist_mm) if self._last_dist_mm is not None else float("inf")
                self._dist_stable_streak = self._dist_stable_streak + 1 if dist_moved < DIST_STABLE_EPSILON_MM else 0
                self._last_dist_mm = dist_mm
            else:
                self._dist_stable_streak = 0

            if self._pos_stable_streak < STABLE_FRAMES or self._dist_stable_streak < STABLE_FRAMES:
                return

            # After a row change, "not changing much" isn't enough: the hold
            # may still be creeping slowly towards target. Require the
            # distance to actually be within tolerance of target_mm (up to
            # Y_SETTLE_TIMEOUT_S, then capture anyway with a warning).
            if self._move_axis == self.y_axis and dist_mm is not None:
                err = dist_mm - standoff_controller.target_mm
                if abs(err) > standoff_controller.tolerance_mm:
                    if time.monotonic() - self._stab_started_s < Y_SETTLE_TIMEOUT_S:
                        return
                    log.warning("Distance still %.1fmm off target after %.0fs -- capturing anyway",
                                err, Y_SETTLE_TIMEOUT_S)

            # Full stop before every capture: cut any speed command still
            # ramping (the hold's last SpeedL keeps the arm moving for up to
            # its runtime_s watchdog otherwise) and wait for the controller
            # to report StandBy, so the frame averaging sees a still arm.
            try:
                arm.stop()
                if hasattr(arm, "wait_until_ready"):
                    arm.wait_until_ready()
            except Exception as e:
                self._fail(f"could not bring the arm to a full stop before capture: {e}")
                return
            self.state = PHASE_CAPTURE
            log.info("Position and distance both settled, arm stopped -- capturing next frame")
            return

        if self.state == PHASE_STITCHING:
            self._stitch_all()
            return

    def _move_towards_target(self, pose: tuple, arm, speed_mm_s: float, extra: Optional[dict] = None):
        """Shared by PHASE_MOVING_X/PHASE_MOVING_Y: drives self._move_axis
        towards self._target_mm at speed_mm_s, or stops and transitions to
        PHASE_STABILIZING once within POSITION_TOLERANCE_MM. Doesn't touch
        distance hold -- callers handle that themselves (differently for X
        vs Y, see PHASE_MOVING_Y's comment).
        """
        pos_mm = pose[self._move_axis]
        error = self._target_mm - pos_mm
        if abs(error) <= POSITION_TOLERANCE_MM:
            try:
                arm.set_speed_along_axis(self._move_axis, 0.0)
            except Exception as e:
                self._fail(f"failed to stop axis {self._move_axis}: {e}")
                return
            self.state = PHASE_STABILIZING
            self._pos_stable_streak = 0
            self._dist_stable_streak = 0
            self._last_pos_mm = None
            self._last_dist_mm = None
            self._stab_started_s = time.monotonic()
            log.info("Reached target -- waiting for position and distance to settle")
            return
        move_sign = 1 if error > 0 else -1
        # Braking profile: never faster than what can still stop within the
        # remaining distance (v = sqrt(2*a*d)), so a fast cruise ends on target.
        v = min(speed_mm_s, max(MIN_MOVE_SPEED_MM_S, (2.0 * BRAKE_DECEL_MM_S2 * abs(error)) ** 0.5))
        try:
            if extra and hasattr(arm, "set_speed_vector"):
                arm.set_speed_vector({self._move_axis: move_sign * v, **extra})
            else:
                arm.set_speed_along_axis(self._move_axis, move_sign * v)
        except Exception as e:
            self._fail(f"axis move step failed: {e}")

    def _advance_to_next_shot(self, arm):
        """Called right after a capture completes. Decides whether the grid
        is done, or where to move next -- another column in the current
        row, or down one row and flip X direction (serpentine) -- and
        kicks off that move. Once the grid is fully captured, transitions
        to PHASE_STITCHING (the actual batch stitch runs on the NEXT
        update() call, so this method itself stays non-blocking like every
        other phase transition).
        """
        if self._col + 1 < self.x_steps:
            # More columns left in this row -- step X by one overlap step,
            # in the current row's direction.
            self._col += 1
            self._move_axis = self.x_axis
            self._target_mm = self._current_pose[self.x_axis] + self._row_x_sign * self.step_mm
            self.state = PHASE_MOVING_X
            log.info("Row %d: moving to column %d/%d (target %.1fmm)",
                      self._row, self._col + 1, self.x_steps, self._target_mm)
            return

        if self._row + 1 < self.y_steps:
            # Row finished -- step Y down one overlap step, then start the
            # next row from column 0 in the OPPOSITE X direction (serpentine).
            self._row += 1
            self._col = 0
            self._row_x_sign = -self._row_x_sign
            self._move_axis = self.y_axis
            self._target_mm = self._current_pose[self.y_axis] + self.y_sign * self.y_step_mm
            self._hold_speed = 0.0
            self.state = PHASE_MOVING_Y
            log.info("Row %d done -- moving down to row %d (target %.1fmm)",
                      self._row - 1, self._row, self._target_mm)
            return

        # Grid fully captured -- stitch happens on the next update() call.
        self.state = PHASE_STITCHING
        log.info("Grid capture done: %d captures (%d x %d). Stitching...",
                  self._shot_index, self.x_steps, self.y_steps)

    def _stitch_all(self):
        """Batch-stitches the entire grid via pose_graph_stitch.py's
        stitch_serpentine_grid_parallel() -- adaptive GICP (full 6-DOF or
        translation-only, decided per pair) plus loop-closure pose graph
        optimization across every pair that physically overlaps, not just
        scan-order neighbours. See this module's docstring and
        pose_graph_stitch.py's for the full reasoning. Runs once, after ALL
        captures are done (not incrementally per-capture like the previous
        version of this module) -- see this method's caller, update()'s
        PHASE_STITCHING branch.

        self._clouds/self._poses_mm are already in the exact scan order
        stitch_serpentine_grid_parallel() expects (row-major,
        serpentine-corrected column index) -- no reordering needed, since
        _advance_to_next_shot() appends captures in that same order as the
        scan actually proceeds.
        """
        import time as _time
        self.timings = getattr(self, "timings", {})
        _t0 = _time.monotonic()
        self._join_dumps()
        try:
            # Captures may still be processing in the background (the caller's
            # capture_fn can return a pending result with .get() instead of a
            # finished PointCloud) -- collect them all before stitching.
            if any(hasattr(c, "get") for c in self._clouds):
                log.info("Waiting for background processing of the last captures...")
            clouds = [c.get() if hasattr(c, "get") else c for c in self._clouds]
        except Exception as e:
            self._fail(f"background processing of a capture failed: {e}")
            return
        self.timings["ожидание обработки кадров"] = _time.monotonic() - _t0
        _t0 = _time.monotonic()
        log.info("Running pose-graph stitch across %d captures (%d x %d grid)...",
                  len(clouds), self.x_steps, self.y_steps)
        # with the camera calibrated on the arm, frames are laid out by the robot's moves through the REAL
        # camera axes (hand-eye) -- the old "camera axes = base axes" formula sheared maps by 6-9 mm
        cam_R = None
        try:
            import os as _os
            import sys as _sys
            _he = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))), "hand_eye")
            if _he not in _sys.path:
                _sys.path.insert(0, _he)
            import to_base
            cam_R = to_base.stitch_rotation(self._poses_mm[0])
        except Exception as e:
            log.warning("hand-eye rotation for the stitch not available: %s", e)
        log.info("Stitch layout: %s", "hand-eye camera axes" if cam_R is not None else "axes formula")
        try:
            self.result, abs_poses = stitch_serpentine_grid_parallel(
                clouds, self._poses_mm, rows=self.y_steps, cols=self.x_steps,
                x_axis=self.x_axis, x_sign=self.x_sign, y_axis=self.y_axis,
                dist_axis=self.dist_axis, dist_sign=self.dist_sign, return_poses=True, cam_R=cam_R,
            )
        except Exception as e:
            self._fail(f"stitch failed: {e}")
            return
        # Seam removal: per-frame offset/tilt along the wall normal solved from
        # the overlaps (seam_adjust.py). Optional -- a failure keeps the plain merge.
        intr = next((r.get("intrinsics") for r in self._raws if isinstance(r, dict) and r.get("intrinsics") is not None), None)
        if SEAM_ADJUST and intr is not None and len(clouds) > 1:
            self.timings["сшивка"] = _time.monotonic() - _t0
            _t0 = _time.monotonic()
            try:
                from seam_adjust import adjust_and_merge
                self.result, info = adjust_and_merge(clouds, abs_poses, intr, return_info=True)
                self.result_weights = info["weights"]
            except Exception as e:
                log.warning("seam adjust skipped: %s", e)
        self.timings["швы"] = _time.monotonic() - _t0
        self.state = PHASE_DONE
        log.info("Grid scan done: %d captures (%d x %d), %d total points",
                  self._shot_index, self.x_steps, self.y_steps, len(self.result.points))

    def _dump_debug_data(self):
        """Saves the just-finished capture's raw depth map (.npy, full
        float32 precision -- not the lossy 8-bit colour-mapped preview) and
        colour frame to a per-shot subdirectory of self.debug_dir. Only
        runs if debug_dir was set on construction -- opt-in, not default
        behaviour. Unlike the previous (incremental-stitch) version of this
        module, there's no per-pair stitch diagnostics to dump here (TCP
        shift / ICP intermediate clouds, fitness, etc.) -- that's now
        internal to pose_graph_stitch.py's batch stitch, which has its own
        logging (see that module's register_pair()/adaptive_gicp()).
        """
        import os
        import threading

        step_dir = os.path.join(self.debug_dir, f"shot_{self._shot_index:02d}")
        os.makedirs(step_dir, exist_ok=True)

        raw = self._raws[-1]
        # The actual TCP pose at capture (not the planned grid point) -- the
        # stitch seeds every pair from these, so an offline re-stitch of this
        # run (tests/offline_restitch_grid.py) needs them to be exact.
        intr = raw.get("intrinsics")
        meta = dict(
            shot=self._shot_index, row=self._row, col=self._col,
            pose=list(self._poses_mm[-1]),
            x_axis=self.x_axis, x_sign=self.x_sign, y_axis=self.y_axis, y_sign=self.y_sign,
            dist_axis=self.dist_axis, dist_sign=self.dist_sign,
            step_mm=self.step_mm, y_step_mm=self.y_step_mm, x_steps=self.x_steps, y_steps=self.y_steps,
            intrinsics=(dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy, cx=intr.cx, cy=intr.cy)
                        if intr is not None else None),
        )
        # Disk writes (~0.3s: 4MB .npy + two PNGs) run on a background thread
        # so the arm can start its next move right away; _stitch_all() joins
        # them before anything reads the folder.
        t = threading.Thread(target=_write_debug_files, args=(step_dir, meta, raw), daemon=True)
        t.start()
        self._dump_threads.append(t)

    def _join_dumps(self):
        for t in self._dump_threads:
            t.join(timeout=30.0)
        self._dump_threads = []

    def _fail(self, reason: str):
        self.state = PHASE_FAILED
        self.fail_reason = reason
        log.error("Checkpoint 1 failed: %s", reason)
