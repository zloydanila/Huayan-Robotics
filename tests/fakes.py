"""Fake Elfin arm + fake Ferret camera for running RawshanService without hardware.

The fake world: a flat, slightly tilted, textured wall. Distance to it shrinks
when the TCP moves along DIST_AXIS in the + direction (towards the wall);
along the other two base axes the colour texture slides like a real camera
view would (camera "right" = -Y, "up" = +Z), so auto-calibration and texture
joins have something to work with.
"""
import multiprocessing
import os
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from rawshan.station import service as S  # noqa: E402
from rawshan.hw.camera.intrinsics import Intrinsics  # noqa: E402
from rawshan.station.sim.arm import SimArm  # noqa: E402
import tempfile  # noqa: E402

# worker processes are spawned as on the robot's Windows laptop: forked ones (Linux) can hang on Open3D
try:
    multiprocessing.set_start_method("spawn")
except RuntimeError:
    pass

# NEVER let a test touch the operator's real calibration: auto-calibration saves to
# S.CALIBRATION_FILE, and the page's "load saved calibration" reads the axes from it.
_TMP = tempfile.mkdtemp(prefix="rawshan_test_")
S.CALIBRATION_FILE = os.path.join(_TMP, "saved_calibration.json")
# ... nor the scan history the page lists (a test scan that dies half-way would stay there)
S.RUNS_DIR = os.path.join(_TMP, "debug_runs")
os.makedirs(S.RUNS_DIR, exist_ok=True)

DIST_AXIS = 0            # +X base = towards the wall
WALL_AT_MM = 360.0       # wall distance when TCP X = 0
PX_PER_MM = 956.29 / 260.0


class FakeArm(SimArm):
    """The simulated arm of the station (rawshan/station/sim/arm.py): SpeedL with a watchdog, MoveL at a
    constant speed, the MoveL/MoveC queue, ServoEsJ, box DO; IK = a reach sphere of 1.5 m (kin = None: not
    the Elfin's kinematics -- the station simulation switches those on, tests/test_elfin_kinematics.py)."""


class _Frame:
    pass


class FakeCam:
    intrinsics = Intrinsics(width=1280, height=800, fx=956.29, fy=956.29, cx=635.47, cy=395.57)

    def __init__(self, arm: FakeArm, seed: int = 1):
        import cv2
        self.arm = arm
        self.t_next = time.monotonic()
        rng = np.random.default_rng(seed)
        self.tex = cv2.GaussianBlur((rng.random((1800, 2600)) * 255).astype(np.uint8), (0, 0), 3)
        yy, xx = np.mgrid[0:800, 0:1280]
        self.ripple = (0.2 * np.sin(xx / 40.0) * np.cos(yy / 55.0)).astype(np.float32)

    def wall_dist(self):
        p = self.arm.p
        return WALL_AT_MM - p[DIST_AXIS] + 0.05 * p[1] - 0.03 * p[2]

    def read(self, timeout_ms=200):
        import cv2
        now = time.monotonic()
        if now < self.t_next:
            time.sleep(self.t_next - now)
        self.t_next = max(self.t_next + 1 / 30, time.monotonic())
        self.arm.physics()
        f = _Frame()
        f.depth_mm = (self.wall_dist() + self.ripple + np.random.normal(0, 0.05, (800, 1280))).astype(np.float32)
        f.ir_gray = np.full((800, 1280), 100, np.uint8)
        ox = int(round(650 - self.arm.p[1] * PX_PER_MM))   # camera right = -Y -> view slides right
        oy = int(round(500 - self.arm.p[2] * PX_PER_MM))   # camera up = +Z -> view slides up
        ox, oy = int(np.clip(ox, 0, 2600 - 1280)), int(np.clip(oy, 0, 1800 - 800))
        f.color_bgr = cv2.cvtColor(self.tex[oy:oy + 800, ox:ox + 1280], cv2.COLOR_GRAY2BGR)
        return f

    def device_name(self):
        return "FakeCam"

    def stop(self):
        pass


def make_service(calibrated: bool = True, start_dist_mm: float = 260.0):
    """A started RawshanService on the fake hardware. calibrated: distance + wall axes set
    (towards the wall = +X, right = -Y, up = +Z)."""
    arm = FakeArm()
    arm.p[DIST_AXIS] = WALL_AT_MM - start_dist_mm
    svc = S.RawshanService()
    svc.arm, svc.cam = arm, FakeCam(arm)
    svc._status = "ready"
    # the fake wall is along +X with the flange at rpy 0 -- the real hand-eye (camera along the flange's z) does
    # not match that world: the jog goes by the wall calibration only here (camera-aware jog: test_object_jog)
    svc._jog_X = None
    if calibrated:
        svc.controller.calibration = S.Calibration(axis=DIST_AXIS, sign=-1, origin_mm=float(arm.p[DIST_AXIS]),
                                                   correlation=-0.99)
        svc.controller.state = S.STATE_READY
        svc.wall_cal.x = S.AxisCalibration(axis=1, sign=-1, origin_mm=0.0)
        svc.wall_cal.y = S.AxisCalibration(axis=2, sign=1, origin_mm=0.0)
    svc.start()
    return svc, arm


def hold_jog(svc, direction, seconds, speed=50.0):
    """Like the panel: repeat the jog command every 100 ms while 'held', then release."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        svc.heartbeat()
        svc.command("jog", dir=direction, speed=speed)
        time.sleep(0.1)
    svc.command("jog_stop")
    time.sleep(0.5)


def wait_for(cond, timeout, svc=None, step=0.1):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if svc is not None:
            svc.heartbeat()
        if cond():
            return True
        time.sleep(step)
    return False


def last_messages(svc, n=3):
    return [m["text"] for m in svc.snapshot()["messages"][-n:]]
