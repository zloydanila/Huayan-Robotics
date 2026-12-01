"""Manual jog-and-detect calibration for the two wall-plane movement axes
(left/right, up/down) used by the wall-scanning test pipeline -- which of
the 6 TCP axes (X/Y/Z/Rx/Ry/Rz) moves the robot sideways along the wall, and
which moves it up/down, plus the sign of each (which jog direction means
"right"/"up").

Unlike rawshan/motion.py's distance-axis calibration, there is no
external sensor signal to correlate against here -- the operator just jogs
one axis at a time from the Elfin pendant, and this module picks whichever
TCP axis moved the most during that jog (see find_moved_axis()). This is
deliberately NOT merged into StandoffController: see this module's README.md
for why it's being kept as a separate, explicitly test-only module for now.
"""
import logging
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

log = logging.getLogger("wall_axis_calibration")
if not log.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s", "%H:%M:%S"))
    log.addHandler(_handler)
    log.setLevel(logging.INFO)

AXIS_NAMES = ("X", "Y", "Z", "Rx", "Ry", "Rz")
AXIS_RANGE_RATIO_MIN = 0.1  # ignore axes that moved less than this fraction of the most-moved axis's range (encoder noise/coupling, not the jogged axis)
MOVED_THRESHOLD_MM = 2.0  # total pose displacement (across all axes) beyond this counts as "the operator has started jogging"
STOPPED_FRAMES = 15  # consecutive near-identical samples (after movement was seen) before declaring "stopped, prompt for the second phase"
STOPPED_EPSILON_MM = 0.5  # frame-to-frame movement below this counts as "not moving" for the STOPPED_FRAMES count
CONFIRMED_DISPLAY_SECONDS = 2.5  # how long the "OK, calibration complete" message stays up after confirm_x()/confirm_y()


@dataclass
class AxisCalibration:
    axis: int
    sign: int  # +1 if the positive jog direction increases this axis's coordinate, -1 otherwise
    origin_mm: float  # this axis's coordinate at the moment calibration was confirmed


def find_moved_axis(samples: list) -> tuple:
    """Given a list of 6-tuples (TCP pose samples recorded during a manual
    jog session), returns (axis_index, sign) for whichever axis moved the
    most -- that's presumably the one the operator was jogging. sign is +1
    if the axis's value increased from the first to the last sample
    (net direction of the jog), -1 if it decreased.

    No correlation against an external signal (unlike
    standoff_safety._axis_correlation()) -- there's nothing to correlate
    against here, this purely answers "which axis moved, and which way".
    Still applies the AXIS_RANGE_RATIO_MIN filter so a barely-moved axis
    (sub-mm coupling/noise from jogging a different axis) can't be
    mistaken for the real one, the same failure mode documented in
    standoff_safety.py's _axis_correlation().

    Returns (None, 0) if fewer than 5 samples, or no axis moved meaningfully.
    """
    if len(samples) < 5:
        return None, 0
    poses = np.array(samples)  # (N, 6)
    ranges = poses.max(axis=0) - poses.min(axis=0)
    max_range = ranges.max()
    if max_range < 1e-3:
        return None, 0

    candidates = [a for a in range(6) if ranges[a] >= AXIS_RANGE_RATIO_MIN * max_range]
    # Among candidates, the true jogged axis is the one with the largest range
    # (candidates are already restricted to "comparable to the max", but the
    # max itself is unambiguous -- this just picks it back out).
    axis = max(candidates, key=lambda a: ranges[a])
    net_change = poses[-1, axis] - poses[0, axis]
    sign = 1 if net_change >= 0 else -1
    return axis, sign


@dataclass
class WallAxisCalibrator:
    """Manual calibration session for the two wall-plane axes (X=left/right,
    Y=up/down). Each axis's calibration runs as two prompted phases:

      "waiting_move" -- operator hasn't jogged yet (or hasn't moved far
        enough -- see MOVED_THRESHOLD_MM); caller should show a generic
        "jog the robot" prompt (phase_prompt() handles this).
      "waiting_second_move" -- the robot has moved and then come to rest
        (STOPPED_FRAMES consecutive near-identical samples, see
        STOPPED_EPSILON_MM) after that initial movement; caller should now
        show a specific "jog right"/"jog up" prompt. This second nudge isn't
        strictly required for find_moved_axis() to work (it already has
        enough samples from the first movement) -- it exists purely to walk
        the operator through a clear two-step interaction instead of one
        ambiguous "jog it" instruction, per the project's requested UX.

    confirm_x()/confirm_y() can be called any time samples exist (doesn't
    require having reached "waiting_second_move") -- if the operator presses
    confirm right after the first movement, calibration still succeeds, it
    just skips the second-phase prompt.

    Typical caller loop (see experiments/wall_scan/run_wall_scan.py for the full UI):
        cal = WallAxisCalibrator()
        cal.begin_x()                      # on keypress
        cal.add_sample(pose)                # every frame while jogging X
        prompt = cal.phase_prompt()          # read each frame to drive the UI text
        cal.confirm_x()                     # on keypress
        cal.begin_y()
        cal.add_sample(pose)
        cal.confirm_y()
        # cal.x, cal.y now hold AxisCalibration for each
    """
    step: str = "idle"  # "idle", "x", "y", "done"
    phase: str = "waiting_move"  # "waiting_move" or "waiting_second_move", meaningful only while step in ("x","y")
    samples: list = field(default_factory=list)
    x: Optional[AxisCalibration] = None
    y: Optional[AxisCalibration] = None

    _has_moved: bool = field(default=False, init=False)
    _stopped_streak: int = field(default=0, init=False)
    last_confirmed_axis_label: str = field(default="", init=False)  # "x" or "y", for the UI's "OK, calibration complete" message
    last_confirmed_time: float = field(default=0.0, init=False)

    def begin_x(self):
        self.step = "x"
        self.phase = "waiting_move"
        self.samples = []
        self._has_moved = False
        self._stopped_streak = 0
        log.info("X-axis (left/right) calibration started -- jog the robot from the pendant")

    def begin_y(self):
        self.step = "y"
        self.phase = "waiting_move"
        self.samples = []
        self._has_moved = False
        self._stopped_streak = 0
        log.info("Y-axis (up/down) calibration started -- jog the robot from the pendant")

    def add_sample(self, pose: tuple):
        if self.step not in ("x", "y"):
            return
        pose = tuple(pose)
        self.samples.append(pose)

        if not self._has_moved:
            if len(self.samples) >= 2:
                total_move = max(abs(pose[a] - self.samples[0][a]) for a in range(6))
                if total_move >= MOVED_THRESHOLD_MM:
                    self._has_moved = True
                    log.info("Movement detected -- waiting for robot to stop before prompting for phase 2")
            return

        if self.phase == "waiting_move":
            # Already past _has_moved -- now watch for the robot coming to
            # rest (frame-to-frame delta below STOPPED_EPSILON_MM for
            # STOPPED_FRAMES in a row) before switching to the specific
            # "jog right"/"jog up" prompt.
            if len(self.samples) >= 2:
                frame_delta = max(abs(self.samples[-1][a] - self.samples[-2][a]) for a in range(6))
                self._stopped_streak = self._stopped_streak + 1 if frame_delta < STOPPED_EPSILON_MM else 0
                if self._stopped_streak >= STOPPED_FRAMES:
                    self.phase = "waiting_second_move"
                    log.info("Robot stopped -- prompting for second, directional nudge")

    def phase_prompt(self) -> str:
        """Returns which prompt text key the caller's UI should show right
        now: "waiting_move", "waiting_second_move", or "" if no calibration
        is in progress (step == "idle"/"done")."""
        return self.phase if self.step in ("x", "y") else ""

    def just_confirmed(self) -> str:
        """Returns "x"/"y" if that axis's calibration was confirmed within
        the last CONFIRMED_DISPLAY_SECONDS (caller's UI should show "OK,
        calibration complete" for that axis), else ""."""
        if self.last_confirmed_axis_label and time.monotonic() - self.last_confirmed_time < CONFIRMED_DISPLAY_SECONDS:
            return self.last_confirmed_axis_label
        return ""

    def confirm_x(self) -> bool:
        axis, sign = find_moved_axis(self.samples)
        if axis is None:
            log.warning("X-axis calibration failed: no clear axis movement detected")
            self.step = "idle"
            return False
        origin_mm = self.samples[-1][axis]
        self.x = AxisCalibration(axis=axis, sign=sign, origin_mm=origin_mm)
        self.step = "idle"
        self.last_confirmed_axis_label = "x"
        self.last_confirmed_time = time.monotonic()
        log.info("X-axis calibrated: axis=%s sign=%+d origin=%+.2fmm -- OK, calibration complete",
                  AXIS_NAMES[axis], sign, origin_mm)
        return True

    def confirm_y(self) -> bool:
        axis, sign = find_moved_axis(self.samples)
        if axis is None:
            log.warning("Y-axis calibration failed: no clear axis movement detected")
            self.step = "idle"
            return False
        origin_mm = self.samples[-1][axis]
        self.y = AxisCalibration(axis=axis, sign=sign, origin_mm=origin_mm)
        self.step = "done"
        self.last_confirmed_axis_label = "y"
        self.last_confirmed_time = time.monotonic()
        log.info("Y-axis calibrated: axis=%s sign=%+d origin=%+.2fmm -- OK, calibration complete",
                  AXIS_NAMES[axis], sign, origin_mm)
        return True

    @property
    def is_complete(self) -> bool:
        return self.x is not None and self.y is not None
