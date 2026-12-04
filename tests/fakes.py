"""Fake Elfin arm + fake Ferret camera for running RawshanService without hardware.

The fake world: a flat, slightly tilted, textured wall. Distance to it shrinks
when the TCP moves along DIST_AXIS in the + direction (towards the wall);
along the other two base axes the colour texture slides like a real camera
view would (camera "right" = -Y, "up" = +Z), so auto-calibration and texture
joins have something to work with.
"""
import os
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from rawshan.station import service as S  # noqa: E402
from rawshan.hw.camera.ferret_camera import Intrinsics  # noqa: E402
import tempfile  # noqa: E402

# NEVER let a test touch the operator's real calibration: auto-calibration saves to
# S.CALIBRATION_FILE, and the page's "load saved calibration" reads the axes from it.
_TMP = tempfile.mkdtemp(prefix="rawshan_test_")
S.CALIBRATION_FILE = os.path.join(_TMP, "saved_calibration.json")
# ... nor the scan history the page lists (a test scan that dies half-way would stay there)
S.RUNS_DIR = os.path.join(_TMP, "debug_runs")
os.makedirs(S.RUNS_DIR, exist_ok=True)

DIST_AXIS = 0            # +X base = towards the wall
WALL_AT_MM = 360.0       # wall distance when TCP X = 0
ACC = 500.0
PX_PER_MM = 956.29 / 260.0


class _Pose(tuple):
    def as_tuple(self):
        return tuple(self)


class _State:
    error = False
    emergency_stop = False
    error_code = 0


class FakeArm:
    """SpeedL with a watchdog (like the controller: runtime_s), MoveL with a constant speed."""

    def __init__(self):
        self.p = np.zeros(6)
        self.vel = np.zeros(6)
        self.cmd = np.zeros(6)
        self.t_cmd = self.t = time.monotonic()
        self.runtime = 0.5
        self.target = None
        self.move_speed = 0.0
        self.moves = []          # every MoveL target (for tests)
        self.queue = []          # queued MoveL / MoveC: [(cmd_id, [targets], speed)]
        self.cur_id = -1
        self.held = False
        self.queued = []         # every queued command (kind, cmd_id, radius) -- for tests
        self.queue_max = 1000
        self.servo = None        # ServoEsJ: dict(dt, pts [joints], t0) -- the arm at pts[(now - t0) / dt]
        self.servo_log = []      # every pushed joint point -- for tests
        self.do = {}             # box DO bit -> state
        self.io_log = []         # (time, "now" | "armed", bit, state, xyz of the flange, cmd id running, dist mm)

    def physics(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        if self.held:
            return
        if self.servo is not None:                          # ServoEsJ: the point of now (joints -> pose: _fake_joints)
            sv = self.servo
            if sv["pts"]:
                if sv["t0"] is None:
                    sv["t0"] = now
                k = min(int((now - sv["t0"]) / sv["dt"]), len(sv["pts"]) - 1)
                self.p[:3] = np.asarray(sv["pts"][k][:3], dtype=float) / 0.05
            return
        if self.target is None and self.queue:              # next queued command (an arc: via, then end)
            cid, targets, speed = self.queue[0]
            self.cur_id = cid
            self.target = np.array(targets.pop(0), dtype=float)
            self.move_speed = speed
            if not targets:
                self.queue.pop(0)
        if self.target is None and not self.queue:
            self.cur_id = -1
        if self.target is not None:
            d = self.target[:3] - self.p[:3]
            n = np.linalg.norm(d)
            step = self.move_speed * dt
            if n <= step:
                self.p[:3] = self.target[:3]
                self.p[3:6] = self.target[3:6]          # the wrist turns too (object scans look from all sides)
                self.target = None
                self.vel[:] = 0
            else:
                self.p[:3] += d / n * step
            return
        tgt = self.cmd if now - self.t_cmd <= self.runtime else np.zeros(6)
        self.vel += np.clip(tgt - self.vel, -ACC * dt, ACC * dt)
        self.p[:3] += self.vel[:3] * dt

    def read_tcp_pose(self):
        self.physics()
        return _Pose(self.p.tolist())

    def read_state(self):
        return _State()

    def set_speed_along_axis(self, axis, speed, linear_acc=500, angular_acc=150, runtime_s=0.5):
        self.cmd = np.zeros(6)
        self.cmd[axis] = speed
        self.runtime = runtime_s
        self.t_cmd = time.monotonic()

    def set_speed_vector(self, speeds, **kw):
        self.cmd = np.zeros(6)
        for a, v in speeds.items():
            self.cmd[a] = v
        self.runtime = kw.get("runtime_s", 0.5)
        self.t_cmd = time.monotonic()

    def stop(self):
        self.cmd = np.zeros(6)
        self.t_cmd = time.monotonic()
        self.target = None
        self.queue = []
        self.cur_id = -1
        self.held = False
        self.servo = None

    def servo_start(self, dt_s, lookahead_s):
        self.servo = dict(dt=float(dt_s), pts=[], t0=None)

    def servo_can_push(self):
        sv = self.servo
        if sv is None:
            return False
        done = 0 if sv["t0"] is None else int((time.monotonic() - sv["t0"]) / sv["dt"])
        return len(sv["pts"]) - done < 400                  # a buffer of ~4 s, like a controller's

    def servo_push(self, joints_list):
        assert self.servo is not None and 1 <= len(joints_list) <= 500
        self.servo["pts"].extend(list(q) for q in joints_list)
        self.servo_log.extend(list(q) for q in joints_list)

    def queue_line(self, pose, seed, speed_mm_s, acc_mm_s2, radius_mm, cmd_id):
        if len(self.queue) >= self.queue_max:
            return 20099
        self.queue.append((int(cmd_id), [list(pose[:6])], speed_mm_s))
        self.queued.append(("L", int(cmd_id), radius_mm))
        self.physics()
        return 0

    def queue_arc(self, start, via, end, speed_mm_s, acc_mm_s2, radius_mm, cmd_id):
        if len(self.queue) >= self.queue_max:
            return 20099
        self.queue.append((int(cmd_id), [list(via[:6]), list(end[:6])], speed_mm_s))
        self.queued.append(("C", int(cmd_id), radius_mm))
        self.physics()
        return 0

    def set_box_do(self, bit, on):
        self.physics()
        self.do[int(bit)] = bool(on)
        self.io_log.append((time.monotonic(), "now", int(bit), bool(on), tuple(self.p[:3]), self.cur_id, 0.0))

    def read_box_do(self, bit):
        return self.do.get(int(bit), False)

    def box_do_before_target(self, bit, on, dist_mm):
        self.physics()
        self.io_log.append((time.monotonic(), "armed", int(bit), bool(on), tuple(self.p[:3]), self.cur_id, dist_mm))

    def current_cmd_id(self):
        self.physics()
        return self.cur_id

    def hold(self):
        self.physics()
        self.held = True

    def resume(self):
        self.held = False
        self.t = time.monotonic()

    def error_text(self, code):
        return "очередь полна" if code == 20099 else ""

    def wait_until_ready(self, timeout_s=10):
        t0 = time.monotonic()
        while (np.abs(self.vel).max() > 1e-6 or self.target is not None) and time.monotonic() - t0 < timeout_s:
            time.sleep(0.005)
            self.physics()

    def move_to_pose(self, pose, speed_mm_s=50.0, acc_mm_s2=50.0, radius_mm=0.0):
        self.target = np.array(pose, dtype=float)
        self.move_speed = speed_mm_s
        self.moves.append(tuple(pose))

    def move_joints(self, joints, speed_deg_s=30.0, acc_deg_s2=100.0, pose=None):
        """MoveJ: here -- straight to `pose` at speed_deg_s * 10 mm/s (good enough for tests)."""
        self.target = np.array(pose, dtype=float)
        self.move_speed = speed_deg_s * 10.0
        self.moves.append(tuple(pose))

    def is_motion_done(self):
        self.physics()
        if self.servo is not None and self.servo["pts"]:
            sv = self.servo
            return sv["t0"] is not None and time.monotonic() - sv["t0"] >= len(sv["pts"]) * sv["dt"]
        return self.target is None and not self.queue and not self.held and np.abs(self.vel).max() < 1e-6

    # --- kinematics (the reachability check before a scan) ---
    # A smooth fake: J5 = FAKE_J5_DEG everywhere unless a test sets ik_j5 to a function of
    # the pose; poses farther than FAKE_REACH_MM from the base are unreachable.
    FAKE_J5_DEG = 60.0
    FAKE_REACH_MM = 1500.0
    ik_j5 = None

    def read_joint_pose(self):
        return tuple(self._fake_joints(self.read_tcp_pose()))

    def read_cur_tcp(self):
        return (0.0,) * 6

    def read_joint_max_vel(self):
        return (120.0, 120.0, 150.0, 180.0, 180.0, 180.0)

    def read_linear_max_vel(self):
        return 250.0

    def read_joint_max_acc(self):
        return (300.0, 300.0, 400.0, 600.0, 600.0, 600.0)

    def read_joint_limits(self):
        return (-360.0, -135.0, -153.0, -360.0, -180.0, -360.0), (360.0, 135.0, 153.0, 360.0, 180.0, 360.0)

    def _fake_joints(self, pose):
        j5 = self.ik_j5(pose) if self.ik_j5 is not None else self.FAKE_J5_DEG
        return [pose[0] * 0.05, pose[1] * 0.05, pose[2] * 0.05, 0.0, j5, 0.0]

    def inverse_kin(self, pose, seed, tcp=None):
        if float(np.linalg.norm(np.asarray(pose[:3], dtype=float))) > self.FAKE_REACH_MM:
            return None
        return tuple(self._fake_joints(pose))

    def close(self):
        pass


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
