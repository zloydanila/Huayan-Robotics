"""Standoff distance measurement + safety/decision logic: how close is the
wall, is anything about to be hit, which axis controls distance, and what
correction (if any) should happen next. Built on a Ferret-style depth frame
(HxW float32/uint16 array in millimetres, 0 = invalid) and, for the
calibration/correction pieces, a 6-value TCP pose tuple (X,Y,Z,Rx,Ry,Rz).

This module is the single place for "is it safe to move, and how" logic --
everything that decides WHETHER and HOW FAR to move. It deliberately does
NOT talk to the robot controller: it never imports CPS.py or calls an
HRIF_* function. That boundary belongs to modules/elfin/elfin_arm.py, which
only knows how to connect/read-pose/move/stop and nothing about calibration,
targets, or limits. A caller (a test script, later a real robot.py) wires
the two together: read sensors -> ask this module what to do -> execute it
via elfin_arm. See modules/elfin/README.md and this module's README.md for
the split.

Used by:
  - modules/ferret/tests/single_shot/capture_ui.py (center_distance_mm +
    check_protrusion + SafetyMonitor, no robot involved -- just the live
    distance readout and visual obstacle warning)
  - modules/ferret/tests/single_shot/standoff_calibrate_ui.py (all of the
    above, plus StandoffController for the axis-calibration/closed-loop
    hold/recovery-sweep state machine -- the project roadmap's step 2)
  - a future modules/elfin/ integration, where SafetyMonitor's on_warning
    hook and StandoffController's fault state are where a caller wires in
    an actual HRIF_GrpStop (see vendor/elfin-sdk/CPS_API_REFERENCE.md)
"""
import logging
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np

log = logging.getLogger("standoff_safety")
if not log.handlers:
    # Default to a plain console handler so `import standoff_safety` alone
    # (no logging config done by the caller) still prints warnings -- this
    # is explicitly meant to degrade to "write to console" per the project's
    # current ask, with on_warning as the upgrade path once there's a real
    # robot motion API to call instead.
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s", "%H:%M:%S"))
    log.addHandler(_handler)
    log.setLevel(logging.INFO)


# --- Target distance (centre patch) -----------------------------------------

CENTER_DISTANCE_ROI = 0.1  # fraction of width/height kept, centered -- small patch, not a full-frame analysis


def center_distance_mm(depth_mm: np.ndarray, roi: float = CENTER_DISTANCE_ROI) -> Optional[float]:
    """Robust live distance readout for the small patch of frame dead-centre
    of the sensor -- the value a future standoff-hold controller would treat
    as "current distance to the wall", updated on every frame. NOT a RANSAC
    plane fit (too slow for live framerate; see
    modules/ferret/tests/single_shot/plane_deviation.py for the accurate
    offline version used after a real capture, which is also robust to the
    sensor not being perfectly perpendicular to the wall -- this centre-patch
    reading is raw depth along the camera's Z axis, so it has a small cosine
    error if the sensor is tilted).

    Median of the nonzero pixels in a small centred square tolerates the odd
    invalid/glitched pixel without needing a full frame average. Returns
    None if the patch has no valid depth at all (e.g. camera pointed at
    nothing in range).
    """
    h, w = depth_mm.shape
    keep_h, keep_w = max(1, int(h * roi)), max(1, int(w * roi))
    y0, x0 = (h - keep_h) // 2, (w - keep_w) // 2
    patch = depth_mm[y0:y0 + keep_h, x0:x0 + keep_w]
    valid = patch[patch > 0]
    if valid.size == 0:
        return None
    return float(np.median(valid))


# --- Full-frame protrusion / collision check --------------------------------

PROTRUSION_MARGIN_MM = 150.0  # anything in-frame closer than (target - this) trips the warning -- leaves ~100mm of clearance before actual contact at the recommended 260mm target
PROTRUSION_PERCENTILE = 1.0  # low percentile, not the bare min -- see check_protrusion()'s docstring


@dataclass
class ProtrusionResult:
    is_protruding: bool
    closest_mm: Optional[float]
    closest_yx: Optional[tuple]  # (row, col) pixel nearest to closest_mm, for pointing out where in frame
    target_mm: Optional[float]
    margin_mm: float


def check_protrusion(depth_mm: np.ndarray, target_mm: Optional[float],
                      margin_mm: float = PROTRUSION_MARGIN_MM,
                      percentile: float = PROTRUSION_PERCENTILE) -> ProtrusionResult:
    """Full-frame collision/obstacle check for whatever the sensor is being
    held at target_mm from the wall during a scanning pass -- not just the
    centre patch center_distance_mm() tracks for position control. A socket,
    conduit, bracket, or other protruding fixture anywhere in the frame could
    be closer to the sensor than the wall the centre is locked onto, and a
    centre-only reading would never see it coming.

    Uses the `percentile`-th percentile of all valid (nonzero) depth in the
    frame as the "closest point", not the bare np.min() -- a single glitched
    pixel reading near-zero (observed on live preview, see
    single_shot_max_quality.py's _reject_glitched_frames() docstring for this
    exact failure mode) would otherwise trip a false alarm on every frame.
    The percentile tolerates a handful of such noise pixels while still
    catching a real cluster of near points that a genuine protruding object
    would produce.

    Returns a ProtrusionResult; is_protruding is always False if target_mm is
    None or the frame has no valid depth at all.
    """
    if target_mm is None:
        return ProtrusionResult(False, None, None, None, margin_mm)

    valid_mask = depth_mm > 0
    if not valid_mask.any():
        return ProtrusionResult(False, None, None, target_mm, margin_mm)

    valid = depth_mm[valid_mask]
    closest_mm = float(np.percentile(valid, percentile))
    is_protruding = closest_mm < (target_mm - margin_mm)

    # Locate the actual pixel nearest to that percentile value (for an
    # on-screen marker) -- argmin over |depth - closest_mm| among valid
    # pixels only, so an invalid (zero) pixel can't win by being "closest to
    # zero" by construction.
    diff = np.where(valid_mask, np.abs(depth_mm.astype(np.float32) - closest_mm), np.inf)
    closest_yx = tuple(int(v) for v in np.unravel_index(np.argmin(diff), depth_mm.shape))
    return ProtrusionResult(is_protruding, closest_mm, closest_yx, target_mm, margin_mm)


# --- Safety monitor: debounced warnings + a hook for a future motion-stop --

@dataclass
class SafetyMonitor:
    """Stateful wrapper that turns a raw per-frame ProtrusionResult into
    debounced warnings -- logs (and optionally calls on_warning) only on the
    *transition* into/out of a protruding state, not every single frame
    while it persists, so a real obstacle sitting in frame doesn't spam the
    console/callback at preview framerate (confirmed this would otherwise
    fire ~30x/second).

    This is intentionally just a console/callback notifier for now -- no
    actual motion stop happens here, since modules/elfin/ doesn't exist yet
    (see vendor/elfin-sdk/CPS_API_REFERENCE.md for the HRIF_GrpStop/
    HRIF_GrpInterrupt calls that would eventually back on_warning). Wiring in
    a real e-stop later should only require passing an on_warning callback in,
    not changing this class.

    on_warning(result: ProtrusionResult), if given, is called once per
    transition into the protruding state (not on recovery) -- this is the
    hook a future caller (e.g. a robot motion loop) would use to actually
    halt movement.
    on_clear(result: ProtrusionResult), if given, is called once per
    transition back to safe.
    """
    on_warning: Optional[Callable[[ProtrusionResult], None]] = None
    on_clear: Optional[Callable[[ProtrusionResult], None]] = None
    _was_protruding: bool = field(default=False, init=False)
    _warning_since: Optional[float] = field(default=None, init=False)

    def update(self, result: ProtrusionResult) -> ProtrusionResult:
        """Feed one frame's ProtrusionResult in; logs/calls hooks on state
        transitions. Returns the same result unchanged (passthrough), so
        callers can do `result = monitor.update(check_protrusion(...))`.
        """
        if result.is_protruding and not self._was_protruding:
            self._warning_since = time.monotonic()
            log.warning(
                "Obstacle/protrusion in frame: closest point %.1f mm, target %.1f mm, "
                "margin %.1f mm, pixel %s -- motion should stop/not proceed here",
                result.closest_mm, result.target_mm, result.margin_mm, result.closest_yx,
            )
            if self.on_warning is not None:
                self.on_warning(result)
        elif not result.is_protruding and self._was_protruding:
            duration_s = time.monotonic() - self._warning_since if self._warning_since else 0.0
            log.info("Obstacle/protrusion cleared after %.1fs", duration_s)
            if self.on_clear is not None:
                self.on_clear(result)

        self._was_protruding = result.is_protruding
        return result


# --- Axis calibration + closed-loop standoff hold ---------------------------
#
# Everything below is pure decision logic: given the robot's current TCP
# pose (a 6-tuple, X/Y/Z/Rx/Ry/Rz) and the current distance reading, it
# decides what should happen -- take a calibration sample, confirm a
# calibration, take a correction step, run a recovery sweep, or declare a
# fault. It never calls a motion function itself. The caller (e.g.
# modules/ferret/tests/single_shot/standoff_calibrate_ui.py) reads the
# decision back out of the StandoffController and is the one that actually
# calls into modules/elfin/elfin_arm.py to move the robot.
#
# On any fault (safety limit exceeded, recovery sweep exhausted, a bad
# reading, etc.) the only action this module ever recommends is a plain
# motion stop -- never anything resembling an emergency-stop/safeguard call
# (HRIF_EnterSafeGuard and similar in CPS_API_REFERENCE.md are a distinct,
# harder-to-recover safety-circuit action and out of scope here by explicit
# project decision). "Stop and demand recalibration" is the ceiling of what
# this module ever asks for.

AXIS_NAMES = ("X", "Y", "Z", "Rx", "Ry", "Rz")

TARGET_DISTANCE_MM = 260.0  # recommended standoff, see modules/ferret/tests/precision/PRECISION_FINDINGS.md
SAFETY_LIMIT_MM = 150.0  # max travel from the calibration origin during normal RUNNING correction, either direction
RETREAT_LIMIT_MM = 300.0  # separate, larger limit for the retreat phase of RECOVERING/AVOIDING -- more room to back away from an obstacle or hunt for a lost signal than normal correction ever needs
TOLERANCE_MM = 2.0  # within this of target, command zero speed (holding, not stepping)
MAX_CORRECTION_SPEED_MM_S = 75.0  # correction speed cap -- distance-error P-regulator clamps to this
CORRECTION_GAIN = 1.0  # speed_mm_s = clip(CORRECTION_GAIN * error_mm, +/-MAX_CORRECTION_SPEED_MM_S) -- gain=1.0 means a 75mm error alone reaches max speed, not ~250mm
UPDATE_PERIOD_S = 0.15  # how often the speed command is refreshed -- must stay well under elfin_arm's SpeedL runtime_s watchdog
RECOVERY_SPEED_MM_S = 40.0  # slower, constant speed while blindly sweeping for a lost signal
LOST_SIGNAL_FRAMES = 5  # consecutive None distance readings before declaring the signal lost
BRAKING_ZONE_MM = 60.0  # within this distance of safety_limit_mm, linearly taper speed towards 0 instead of hard-stopping at the limit -- used for normal RUNNING correction
RETREAT_BRAKING_ZONE_MM = 20.0  # same idea but for the retreat phase against retreat_limit_mm -- kept narrow so the final approach to the limit doesn't crawl: a wide braking zone makes speed asymptotically approach 0, so the last few mm take disproportionately long (confirmed on real hardware as a noticeable "dawdling" near the end of a retreat)
LIMIT_REACHED_TOLERANCE_MM = 3.0  # "close enough" to a limit during recovery -- braking makes true 0mm unreachable in finite time
PROTRUSION_ALIGNMENT_THRESHOLD_MM = 50.0  # how much closer than the centre reading a protrusion must be to count as "not yet aligned" -- below this, treat the gap as ordinary wall unevenness (a real wall is rarely perfectly flat) and hold on the centre's average, not chase every few-cm bump

STATE_IDLE = "IDLE"
STATE_CALIBRATING = "CALIBRATING"
STATE_READY = "READY"
STATE_RUNNING = "RUNNING"
STATE_RECOVERING = "RECOVERING"
STATE_AVOIDING = "AVOIDING"
STATE_FAULT = "FAULT"

AVOID_APPROACH_SPEED_SCALE = 0.5  # re-approach after dodging an obstacle at this fraction of the normal correction speed


@dataclass
class CalibrationSample:
    axis_mm: tuple  # all 6 TCP values at this sample
    distance_mm: float


@dataclass
class Calibration:
    axis: int
    sign: int  # +1 if increasing this axis increases distance, -1 if it decreases it
    origin_mm: float  # this axis's coordinate when calibration was confirmed (centre of the safe travel range)
    correlation: float  # diagnostics only -- strength of the winning axis's correlation


@dataclass
class Decision:
    """What the caller should do this cycle. `action` is one of:
      "none"    -- do nothing this cycle (e.g. rate-limited -- a speed
                   command from a previous cycle is still running and
                   doesn't need refreshing yet)
      "speed"   -- call elfin_arm.set_speed_along_axis(axis, speed_mm_s);
                   continuous velocity-mode correction, ramps smoothly
                   (including down to 0, e.g. when entering tolerance) --
                   see elfin_arm.py's set_speed_along_axis() docstring.
      "stop"    -- call elfin_arm.stop(); a fault has just been raised (see reason)
    """
    action: str
    axis: Optional[int] = None
    speed_mm_s: Optional[float] = None
    reason: str = ""


AXIS_RANGE_RATIO_MIN = 0.1  # an axis must have moved at least this fraction of the most-moved axis's range to even be considered


def _axis_correlation(samples: list):
    """Given calibration samples (each carrying all 6 TCP axis values and
    the distance reading at that moment), returns (best_axis, sign,
    correlation) -- the axis whose change correlates most strongly
    (magnitude) with the distance change, and the sign of that relationship.

    Uses correlation rather than comparing raw deltas directly because the
    operator may jog back and forth an arbitrary number of times at
    arbitrary speeds during calibration -- correlation across all samples is
    robust to that, whereas e.g. "first sample vs last sample" would be
    thrown off by ending the jog mid-stroke.

    Correlation alone is NOT enough to pick the right axis: it's scale-
    invariant, so an axis that barely moved (a fraction of a mm of encoder
    noise/mechanical coupling from jogging a *different* axis by hand) can
    still show a high correlation coefficient purely by coincidence, and
    would otherwise outrank the axis that actually moved tens of mm on the
    pendant -- this is exactly what was observed on real hardware (operator
    jogged Y, axis X "won" calibration because it happened to wobble by
    ~0.01mm in a way that correlated with the noisy distance reading).

    Fix: first find the axis with the largest movement range (that's
    presumably the one actually jogged), then only consider axes whose own
    range is at least AXIS_RANGE_RATIO_MIN of that -- i.e. "moved a
    comparable amount", not just "moved a statistically detectable amount".
    Pick the best correlation among THOSE, not among all six.

    Returns (None, 0, 0.0) if there aren't enough samples, or no axis moved
    enough to correlate against.
    """
    if len(samples) < 5:
        return None, 0, 0.0
    axes = np.array([s.axis_mm for s in samples])  # (N, 6)
    dist = np.array([s.distance_mm for s in samples])  # (N,)
    if dist.std() < 1e-6:
        return None, 0, 0.0

    ranges = axes.max(axis=0) - axes.min(axis=0)  # (6,) -- peak-to-peak movement per axis
    max_range = ranges.max()
    if max_range < 1e-3:  # nothing moved at all (sub-micron) -- no real jog happened
        return None, 0, 0.0

    best_axis, best_corr, best_sign = None, 0.0, 1
    for axis in range(6):
        if ranges[axis] < AXIS_RANGE_RATIO_MIN * max_range:
            continue  # moved too little relative to the dominant axis -- noise/coupling, not the jogged axis
        col = axes[:, axis]
        corr = np.corrcoef(col, dist)[0, 1]
        if abs(corr) > abs(best_corr):
            best_axis, best_corr, best_sign = axis, corr, (1 if corr > 0 else -1)
    if best_axis is None:
        return None, 0, 0.0
    return best_axis, best_sign, best_corr


@dataclass
class StandoffController:
    """State machine for the calibrate -> hold -> (recover|fault) workflow.
    Pure decision logic -- see this file's "Axis calibration" section
    docstring for the module-level contract. Typical caller loop:

        controller = StandoffController()
        ...
        controller.begin_calibration()                  # on 'r' keypress
        ...
        controller.add_calibration_sample(pose, dist_mm) # every frame while CALIBRATING
        ...
        controller.confirm_calibration(pose)             # on 'e' keypress
        ...
        controller.start()                               # on 's' keypress
        ...
        decision = controller.update(pose, dist_mm)       # every frame while RUNNING/RECOVERING
        if decision.action == "speed":
            arm.set_speed_along_axis(decision.axis, decision.speed_mm_s)
        elif decision.action == "stop":
            arm.stop()  # plain stop only -- see module docstring on e-stop scope

    Motion is continuous velocity-mode (HRIF_SpeedL via
    elfin_arm.set_speed_along_axis()), not discrete steps: update() must be
    called at least as often as update_period_s to keep refreshing the speed
    command before elfin_arm's SpeedL runtime_s watchdog lapses and the
    controller stops the motion on its own.

    target_mm/safety_limit_mm/tolerance_mm/etc. are exposed as fields (not
    just module constants) so a caller can override them per instance (e.g.
    a different target distance for a different camera/lens) without
    monkeypatching module globals.
    """
    target_mm: float = TARGET_DISTANCE_MM
    safety_limit_mm: float = SAFETY_LIMIT_MM
    retreat_limit_mm: float = RETREAT_LIMIT_MM
    tolerance_mm: float = TOLERANCE_MM
    max_correction_speed_mm_s: float = MAX_CORRECTION_SPEED_MM_S
    correction_gain: float = CORRECTION_GAIN
    update_period_s: float = UPDATE_PERIOD_S
    recovery_speed_mm_s: float = RECOVERY_SPEED_MM_S
    lost_signal_frames: int = LOST_SIGNAL_FRAMES
    braking_zone_mm: float = BRAKING_ZONE_MM
    retreat_braking_zone_mm: float = RETREAT_BRAKING_ZONE_MM
    limit_reached_tolerance_mm: float = LIMIT_REACHED_TOLERANCE_MM
    protrusion_alignment_threshold_mm: float = PROTRUSION_ALIGNMENT_THRESHOLD_MM

    state: str = STATE_IDLE
    samples: list = field(default_factory=list)
    calibration: Optional[Calibration] = None
    fault_reason: str = ""

    _last_update_time: float = field(default=0.0, init=False)
    _none_streak: int = field(default=0, init=False)
    _recovery_phase: str = field(default="", init=False)  # "retreat" or "approach"
    _align_by_protrusion: bool = field(default=True, init=False)

    # --- Calibration lifecycle ---

    def begin_calibration(self):
        self.state = STATE_CALIBRATING
        self.samples = []
        self.calibration = None
        self.fault_reason = ""
        log.info("Calibration started")

    def add_calibration_sample(self, pose: tuple, distance_mm: Optional[float]):
        if self.state == STATE_CALIBRATING and distance_mm is not None:
            self.samples.append(CalibrationSample(axis_mm=tuple(pose), distance_mm=distance_mm))

    def confirm_calibration(self, pose: tuple) -> bool:
        """Call on the 'ready' signal. Returns True if calibration succeeded
        (state becomes READY), False if there weren't enough/clear enough
        samples (state falls back to IDLE, caller should recalibrate)."""
        axis, sign, corr = _axis_correlation(self.samples)
        if axis is None:
            log.warning("Calibration failed: no axis movement correlated clearly with distance change")
            self.state = STATE_IDLE
            return False
        self.calibration = Calibration(axis=axis, sign=sign, origin_mm=pose[axis], correlation=corr)
        self.state = STATE_READY
        log.info("Calibration done: axis=%s sign=%+d corr=%+.2f origin=%+.2fmm",
                  AXIS_NAMES[axis], sign, corr, pose[axis])
        return True

    def start(self):
        if self.state != STATE_READY:
            raise ValueError(f"Cannot start from state {self.state}; must confirm_calibration() first")
        self.state = STATE_RUNNING
        self._last_update_time = 0.0
        self._align_by_protrusion = True  # initial alignment targets the worst protrusion first, see _correction_decision()
        log.info("Standoff hold started")

    # --- Per-frame update ---

    def report_obstacle(self):
        """Call when the caller's own obstacle check (e.g.
        standoff_safety.check_protrusion() on the full depth frame, as
        opposed to this controller's own centre-distance signal) sees
        something too close anywhere in frame. Unlike a lost distance signal
        (STATE_RECOVERING) or an exceeded travel limit (STATE_FAULT), an
        obstacle does NOT indicate anything wrong with the calibration
        itself -- the calibrated axis/sign/origin are still correct, so
        there's no reason to demand recalibration. Instead: retreat to the
        far safety limit (same mechanism as recovery's retreat phase), then
        smoothly re-approach the target distance at
        AVOID_APPROACH_SPEED_SCALE of the normal correction speed (slower,
        more cautious re-approach after a close call).

        Safe/idempotent to call repeatedly while already AVOIDING or
        RECOVERING (does nothing) -- only acts from RUNNING, and only takes
        effect once per obstacle episode (debounce this at the call site, or
        rely on this no-op behaviour: calling it every frame while the
        obstacle is still in view is fine).
        """
        if self.state == STATE_RUNNING:
            self.state = STATE_AVOIDING
            self._recovery_phase = "retreat"
            self._align_by_protrusion = True  # re-approach after dodging re-targets the worst protrusion first, same as initial alignment
            log.warning("Obstacle detected -- retreating to safety limit, will re-approach slowly")

    def update(self, pose: tuple, distance_mm: Optional[float],
               protrusion_mm: Optional[float] = None) -> Decision:
        """Call once per frame while RUNNING, RECOVERING, or AVOIDING
        (harmless to call in other states -- returns a "none" decision).
        Returns a Decision the caller should execute via elfin_arm; never
        calls a motion function itself.

        protrusion_mm (optional): the closest-point-in-frame reading from
        standoff_safety.check_protrusion()'s ProtrusionResult.closest_mm, NOT
        just center_distance_mm()'s centre-patch reading. When given, initial
        alignment (right after start(), and again after re-approaching post-
        obstacle-dodge) targets whichever off-centre point is closest to the
        sensor first, not the centre -- a protrusion away from the centre
        (e.g. a corner of the frame) could otherwise collide with the sensor
        while the centre reading still looks perfectly fine, since the
        centre-only P-regulator has no way to see it. See
        _correction_decision()'s docstring for the switchover rule back to
        centre-only tracking once the surface is flat (no protrusion
        meaningfully closer than the centre). If omitted, behaves exactly
        like before -- centre-only correction throughout.
        """
        self._none_streak = self._none_streak + 1 if distance_mm is None else 0

        if self.state == STATE_RUNNING:
            if self._none_streak >= self.lost_signal_frames:
                self.state = STATE_RECOVERING
                self._recovery_phase = "retreat"
                log.warning("Distance signal lost -- starting recovery sweep")
                return Decision(action="none", reason="signal lost, entering recovery")
            return self._correction_decision(pose, distance_mm, protrusion_mm)

        if self.state == STATE_RECOVERING:
            return self._recovery_decision(pose, distance_mm)

        if self.state == STATE_AVOIDING:
            return self._avoid_decision(pose, distance_mm, protrusion_mm)

        return Decision(action="none")

    def _braking_scale(self, pose: tuple, limit_mm: float = None, zone_mm: float = None) -> float:
        """Returns a 0..1 factor that tapers linearly to 0 as the current
        position along the calibrated axis nears +/-limit_mm from
        origin_mm, within the last zone_mm of travel -- this is what makes
        the robot ramp down smoothly approaching the limit instead of
        cruising at full speed and then slamming into a hard Decision="stop"
        at the boundary. 1.0 everywhere outside the braking zone.

        Defaults to safety_limit_mm/braking_zone_mm (normal RUNNING
        correction); retreat phases pass retreat_limit_mm/
        retreat_braking_zone_mm instead -- a wider limit needs its own,
        narrower braking zone, otherwise the linear taper makes the last
        stretch asymptotically slow (see RETREAT_BRAKING_ZONE_MM's comment).
        """
        limit_mm = self.safety_limit_mm if limit_mm is None else limit_mm
        zone_mm = self.braking_zone_mm if zone_mm is None else zone_mm
        cal = self.calibration
        distance_to_limit = limit_mm - abs(pose[cal.axis] - cal.origin_mm)
        if distance_to_limit <= 0:
            return 0.0
        return float(np.clip(distance_to_limit / zone_mm, 0.0, 1.0))

    def _correction_decision(self, pose: tuple, distance_mm: Optional[float],
                              protrusion_mm: Optional[float] = None) -> Decision:
        """Proportional correction towards target_mm, using either the
        centre-patch distance_mm or, during initial alignment, the
        worst-in-frame protrusion_mm -- whichever currently needs it more.

        Why: a real protrusion away from the centre of frame (e.g. a bracket
        near a corner) can be closer to the sensor than the wall under the
        centre patch. A centre-only P-regulator has no way to see that and
        could keep approaching based on a centre reading that still looks
        fine, right up until the sensor collides with the off-centre point.
        So while self._align_by_protrusion is True (set on start() and after
        re-approaching post-obstacle-dodge -- see those methods' docstrings),
        this targets protrusion_mm instead of distance_mm, but ONLY once the
        gap is bigger than protrusion_alignment_threshold_mm (50mm by
        default). A real wall is rarely perfectly flat -- a few cm of
        difference between the centre and the frame's single closest point
        is ordinary unevenness, not a hazard, and chasing it would mean
        never actually settling on the centre's average distance (confirmed
        on real hardware: with too small a threshold, the regulator latched
        onto a slightly-closer point elsewhere in frame and held there
        indefinitely while the centre sat tens of mm off target). Once the
        gap is at/below the threshold, it latches _align_by_protrusion to
        False and behaves exactly like plain centre-only correction from
        then on -- including after transient protrusion readings reappear
        later (that's check_protrusion's/report_obstacle's job, handled
        separately via AVOIDING, which has its own much tighter margin_mm).
        """
        now = time.monotonic()
        if distance_mm is None or now - self._last_update_time < self.update_period_s:
            return Decision(action="none")

        cal = self.calibration
        if abs(pose[cal.axis] - cal.origin_mm) > self.safety_limit_mm:
            self.state = STATE_FAULT
            self.fault_reason = (f"axis {AXIS_NAMES[cal.axis]} exceeded +/-{self.safety_limit_mm:.0f}mm "
                                  f"limit from origin ({pose[cal.axis] - cal.origin_mm:+.1f}mm)")
            log.error("Safety limit exceeded: %s -- stopping, recalibration required", self.fault_reason)
            return Decision(action="stop", reason=self.fault_reason)

        reference_mm = distance_mm
        if self._align_by_protrusion and protrusion_mm is not None:
            if distance_mm - protrusion_mm > self.protrusion_alignment_threshold_mm:
                reference_mm = protrusion_mm
            else:
                self._align_by_protrusion = False
                log.info("Protrusion no longer closer than centre (surface flat/aligned) -- "
                         "switching to centre-only tracking")
        elif self._align_by_protrusion:
            self._align_by_protrusion = False  # no protrusion reading given -- nothing to align to, fall back immediately

        error_mm = reference_mm - self.target_mm
        self._last_update_time = now
        if abs(error_mm) <= self.tolerance_mm:
            # Within tolerance: hold position with an explicit zero-speed
            # command (ramps down smoothly per elfin_arm's docstring) rather
            # than just stopping to refresh it -- lets the watchdog see a
            # fresh "stay put" command instead of silently timing out.
            return Decision(action="speed", axis=cal.axis, speed_mm_s=0.0, reason="within tolerance")

        # error_mm > 0 means too far (need to move closer); cal.sign is +1 if
        # increasing the axis increases distance, so moving along -sign
        # reduces the error. Proportional speed, clamped to
        # max_correction_speed_mm_s, then tapered by _braking_scale() so it
        # ramps down smoothly near the safety limit instead of cruising at
        # full speed right up to it.
        raw_speed = -cal.sign * self.correction_gain * error_mm
        speed = float(np.clip(raw_speed, -self.max_correction_speed_mm_s, self.max_correction_speed_mm_s))
        speed *= self._braking_scale(pose)
        return Decision(action="speed", axis=cal.axis, speed_mm_s=speed)

    def _recovery_decision(self, pose: tuple, distance_mm: Optional[float]) -> Decision:
        if distance_mm is not None:
            self.state = STATE_RUNNING
            self._recovery_phase = ""
            log.info("Distance signal reacquired -- resuming standoff hold")
            return Decision(action="speed", axis=self.calibration.axis, speed_mm_s=0.0, reason="signal reacquired")

        now = time.monotonic()
        if now - self._last_update_time < self.update_period_s:
            return Decision(action="none")

        cal = self.calibration
        current_offset = pose[cal.axis] - cal.origin_mm

        if self._recovery_phase == "retreat":
            # Retreating = away from the wall = the direction that increases
            # distance = +cal.sign along the axis. "Reached" uses
            # LIMIT_REACHED_TOLERANCE_MM, not an exact match -- _braking_scale()
            # tapers speed towards 0 approaching the limit, so the position
            # asymptotically approaches but never exactly equals it in finite
            # time/steps (confirmed: an exact-equality check here spun
            # indefinitely a few mm short of the limit in testing).
            direction_sign = cal.sign
            if current_offset * cal.sign >= self.safety_limit_mm - self.limit_reached_tolerance_mm:
                self._recovery_phase = "approach"
                self._last_update_time = now
                return Decision(action="speed", axis=cal.axis, speed_mm_s=0.0,
                                 reason="reached far limit, switching to approach sweep")
        else:  # "approach"
            direction_sign = -cal.sign
            if current_offset * cal.sign <= -self.safety_limit_mm + self.limit_reached_tolerance_mm:
                self.state = STATE_FAULT
                self.fault_reason = "lost distance signal, swept both safety limits, could not reacquire"
                log.error("%s -- stopping, recalibration required", self.fault_reason)
                return Decision(action="stop", reason=self.fault_reason)

        speed = direction_sign * self.recovery_speed_mm_s * self._braking_scale(
            pose, zone_mm=self.retreat_braking_zone_mm)
        self._last_update_time = now
        return Decision(action="speed", axis=cal.axis, speed_mm_s=speed)

    def _avoid_decision(self, pose: tuple, distance_mm: Optional[float],
                         protrusion_mm: Optional[float] = None) -> Decision:
        """Obstacle-dodge state: retreat to retreat_limit_mm (a separate,
        larger limit than safety_limit_mm's normal-correction range -- more
        room to get away from an obstacle; same braking mechanics, but its
        own narrower retreat_braking_zone_mm so the final stretch doesn't
        crawl -- see RETREAT_BRAKING_ZONE_MM's module comment), then
        re-approach the target distance smoothly at
        AVOID_APPROACH_SPEED_SCALE of normal correction speed. No
        calibration data is touched or invalidated -- this never raises
        FAULT and never requires recalibration, since the calibrated
        axis/sign/origin remain valid; only movement is paused and
        redirected.

        Always sweeps the full retreat-to-limit distance before starting the
        re-approach, regardless of how soon the obstacle itself clears (per
        project decision) -- a momentary obstacle reading shouldn't cause an
        immediate reversal back towards the wall.

        The re-approach has two sub-phases, because the distance sensor has
        a finite range: right after retreating to the far safety limit, the
        wall can be too far away for center_distance_mm() to read anything
        at all (confirmed on real hardware -- the robot sat retreated
        indefinitely because _correction_decision() just returns "none"
        when distance_mm is None, with nothing driving it back towards the
        wall). So:
          "approach_blind": no distance reading yet -- drive back towards
            origin_mm (the position where calibration was confirmed, so the
            wall was known to be visible there) at recovery_speed_mm_s,
            tapered by the same braking logic as it nears origin_mm. As soon
            as a distance reading appears, switch to "approach_pid" early
            (don't wait to actually reach origin_mm) -- origin_mm is just a
            safe fallback target, not a mandatory waypoint.
          "approach_pid": a distance reading is available -- normal
            proportional correction towards target_mm, same logic as RUNNING,
            just capped to AVOID_APPROACH_SPEED_SCALE of normal speed.
        """
        now = time.monotonic()
        cal = self.calibration
        current_offset = pose[cal.axis] - cal.origin_mm

        if self._recovery_phase == "retreat":
            if now - self._last_update_time < self.update_period_s:
                return Decision(action="none")
            direction_sign = cal.sign  # away from the wall, same convention as recovery's retreat
            if current_offset * cal.sign >= self.retreat_limit_mm - self.limit_reached_tolerance_mm:
                self._recovery_phase = "approach_blind"
                self._last_update_time = now
                log.info("Reached retreat limit while avoiding obstacle -- driving back towards "
                         "calibration origin until distance becomes readable again")
                return Decision(action="speed", axis=cal.axis, speed_mm_s=0.0,
                                 reason="reached far limit, starting blind return to origin")
            speed = direction_sign * self.recovery_speed_mm_s * self._braking_scale(
                pose, limit_mm=self.retreat_limit_mm, zone_mm=self.retreat_braking_zone_mm)
            self._last_update_time = now
            return Decision(action="speed", axis=cal.axis, speed_mm_s=speed)

        if self._recovery_phase == "approach_blind":
            if distance_mm is not None:
                self._recovery_phase = "approach_pid"
                log.info("Distance signal reacquired during blind return -- switching to proportional re-approach")
                # fall through to approach_pid logic below this cycle
            else:
                if now - self._last_update_time < self.update_period_s:
                    return Decision(action="none")
                if abs(current_offset) <= self.limit_reached_tolerance_mm:
                    # Reached origin and still no reading -- hold here rather
                    # than overshooting towards/past the wall blindly. Stay
                    # in approach_blind; keep commanding zero until either a
                    # reading appears or the operator intervenes.
                    self._last_update_time = now
                    return Decision(action="speed", axis=cal.axis, speed_mm_s=0.0,
                                     reason="back at origin, still no distance reading")
                # Drive towards origin_mm (direction_sign = -sign(current_offset)),
                # tapering as it nears origin the same way braking tapers near
                # the safety limit -- reuse _braking_scale() centred on the
                # distance-to-origin instead of distance-to-limit by treating
                # the remaining offset itself as the brake window.
                direction_sign = -1 if current_offset > 0 else 1
                taper = float(np.clip(abs(current_offset) / self.retreat_braking_zone_mm, 0.0, 1.0))
                speed = direction_sign * self.recovery_speed_mm_s * taper
                self._last_update_time = now
                return Decision(action="speed", axis=cal.axis, speed_mm_s=speed)

        # "approach_pid": same proportional controller as normal RUNNING
        # correction, just capped to a slower speed -- reuses
        # _correction_decision()'s error/braking logic rather than
        # duplicating it, then scales the result down. Passing
        # protrusion_mm through means the slow re-approach after dodging an
        # obstacle targets the worst protrusion first too, same alignment
        # rule as the initial approach (see _correction_decision()'s
        # docstring) -- report_obstacle() already reset
        # _align_by_protrusion=True for this re-approach.
        decision = self._correction_decision(pose, distance_mm, protrusion_mm)
        if decision.action != "speed":
            return decision  # "none" (rate-limited) or "stop" (limit exceeded -- still a real fault)
        scaled_speed = decision.speed_mm_s * AVOID_APPROACH_SPEED_SCALE
        if distance_mm is not None and abs(distance_mm - self.target_mm) <= self.tolerance_mm:
            self.state = STATE_RUNNING
            self._recovery_phase = ""
            log.info("Back within tolerance after avoiding obstacle -- resuming normal standoff hold")
        return Decision(action="speed", axis=decision.axis, speed_mm_s=scaled_speed)
