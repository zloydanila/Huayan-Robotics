"""The simulated Elfin arm: the same methods as rawshan/hw/arm/elfin_arm.ElfinArm that the station and the
processes call, with a simple physics instead of the controller.

  * SpeedL (set_speed_along_axis / set_speed_vector) with the controller's watchdog (runtime_s) and an
    acceleration limit;
  * MoveL / MoveJ (move_to_pose / move_joints) at a constant speed, the wrist turning along the way (slerp);
  * the controller's queue of MoveL / MoveC (queue_line / queue_arc, current_cmd_id, hold / resume);
  * ServoEsJ (servo_start / servo_push): the arm at the point of now;
  * box DO (set_box_do) and "switch dist_mm before the end of a move" (box_do_before_target): the bit
    really switches when the move being run comes that close to its target -- io_log keeps every switch
    with where the flange was, so a run can be checked afterwards;
  * kinematics, two kinds:
      - kin = None (the tests' FakeArm): a smooth fake -- joints = position * 0.05, J5 = 60 deg; poses farther
        than REACH_MM from the base are unreachable;
      - kin = rawshan.hw.arm.elfin_kinematics (the station simulation, make_hardware): the Elfin E10-L's own
        geometry and joint limits. inverse_kin / read_joint_pose / ServoEsJ / MoveJ go through it, and every
        move is followed in joints as the controller follows it -- a move that runs into a joint limit, out
        of reach or through a singularity (a joint turning faster than its limit, J5 or J3 ~ 0) stops the arm
        in an error like the controller's: read_state().error, the code (20031 / 49503 / SIM_JOINT_LIMIT),
        and every next motion command raises ElfinError -- what the station's fault handling sees on the robot.

on_io(text) -- called on every DO switch (the station puts it into its messages in the simulation).
This class is also the fake arm of the tests (tests/fakes.py).
"""
import math
import time

import numpy as np

ACC = 500.0                  # SpeedL acceleration, mm/s^2
ROT_DEG_S = 60.0             # how fast the wrist turns on a move that is (almost) a pure rotation

# the controller's codes the simulation stops with (kin set)
IK_UNREACHABLE = 20031       # HRIF_GetInverseKin / MoveL: no solution (measured, ik_probe 2026-11-23)
SINGULAR = 49503             # "error point of singularity" -- the controller stopped a MoveL with it (2026-11-27)
SIM_JOINT_LIMIT = 49900      # a joint ran into its limit: the controller's own code is not known -- a sim code
CODE_TEXT = {IK_UNREACHABLE: "точка недостижима (нет решения IK)",
             SINGULAR: "особая точка (сингулярность)",
             SIM_JOINT_LIMIT: "сустав за пределом (код симуляции)"}
TRACK_MM = 4.0               # a move is followed in joints every this many mm ...
TRACK_DEG = 2.0              # ... and degrees of wrist turn
SINGULAR_DEG = 0.5           # |J5| or |J3| this close to 0 on a Cartesian move = the controller's singularity stop


class _Pose(tuple):
    def as_tuple(self):
        return tuple(self)


class _State:
    error = False
    emergency_stop = False
    error_code = 0

    def __init__(self, fault=None):
        if fault is not None:
            self.error, self.error_code = True, int(fault[0])


def _elfin_error(text):
    from rawshan.hw.arm.elfin_arm import ElfinError
    return ElfinError(text)


def _rpy_to_R(rx, ry, rz):
    from rawshan.calib.collect import rpy_to_R
    return rpy_to_R(rx, ry, rz)


def _quat(rpy):
    from rawshan.calib.collect import R_to_quat
    return np.asarray(R_to_quat(_rpy_to_R(*rpy)), dtype=float)       # (w, x, y, z)


def _quat_to_rpy(q):
    from rawshan.scan.object.geometry import R_to_rpy
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R_to_rpy(R)


def _slerp(q0, q1, s):
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + s * (q1 - q0)
        return q / np.linalg.norm(q)
    a = math.acos(min(1.0, d))
    return (math.sin((1 - s) * a) * q0 + math.sin(s * a) * q1) / math.sin(a)


class SimArm:
    REACH_MM = 1500.0        # farther from the base: no IK solution (the simulation sets the arm's own)
    J5_DEG = 60.0
    ik_j5 = None             # a test may set: pose -> J5 (deg)
    kin = None               # rawshan.hw.arm.elfin_kinematics -> the real arm's kinematics (see the module doc)
    # the controller's joint speed limits (ReadJointMaxVel on our robot, PROJECT_LOG 2026-11-23: J1/J2 100,
    # J3/J4 150, J5/J6 180 deg/s) and accelerations (180 deg/s^2)
    JOINT_VMAX = (100.0, 100.0, 150.0, 150.0, 180.0, 180.0)
    JOINT_AMAX = (180.0,) * 6

    def __init__(self, start_pose=None, on_io=None):
        self.p = np.zeros(6)
        if start_pose is not None:
            self.p[:] = np.asarray(start_pose, dtype=float)[:6]
        self.on_io = on_io
        self.vel = np.zeros(6)
        self.cmd = np.zeros(6)
        self.t_cmd = self.t = time.monotonic()
        self.runtime = 0.5
        self.target = None
        self.move_speed = 0.0
        self._m = None           # the move under way: dict(p0, q0, q1, L, A, s)
        self.moves = []          # every MoveL / MoveJ target
        self.queue = []          # queued MoveL / MoveC: [(cmd_id, [targets], speed)]
        self.cur_id = -1
        self.held = False
        self.queued = []         # every queued command (kind, cmd_id, radius)
        self.queue_max = 1000
        self.servo = None        # ServoEsJ: dict(dt, pts [joints], t0) -- the arm at pts[(now - t0) / dt]
        self.servo_log = []      # every pushed joint point
        self.do = {}             # box DO bit -> state
        self.armed = []          # box_do_before_target not fired yet: dict(bit, on, dist, cmd)
        self.io_log = []         # (time, "now" | "armed" | "fired", bit, state, xyz of the flange, cmd id, dist mm)
        self.closed = False
        self.q = None            # kin: the joints now (deg)
        self.fault = None        # kin: (code, text) -- the arm stopped in an error, like the controller
        self.faults = []         # every fault: (code, text, joints, pose)
        self._mj = None          # kin: a MoveJ under way: dict(q0, q1, T, t)

    # --- the real kinematics (kin set) ------------------------------------------------------------------
    def use_kinematics(self, kin, seed=(0.0, 0.0, 120.0, 0.0, 60.0, 0.0)):
        """Switch to the arm's own kinematics; the joints now -- the branch of the start pose nearest seed (elbow
        up, the wrist bent). Raises ValueError when the start pose cannot be reached at all."""
        q = kin.ik(self.p.tolist(), seed)
        if q is None:
            raise ValueError(f"поза старта {[round(v) for v in self.p]} недостижима для {kin.MODEL}")
        self.kin, self.q = kin, list(q)

    def _fail(self, code, detail):
        """Stop as the controller does on an error: everything dropped, the error state up."""
        text = f"{CODE_TEXT.get(code, '')}: {detail}"
        self.fault = (int(code), text)
        self.faults.append((int(code), text, None if self.q is None else list(self.q), self.p.tolist()))
        self.stop()
        self.vel[:] = 0
        if self.on_io is not None:
            self.on_io(f"СИМ: рука встала с ошибкой {code} -- {text}")

    def _refuse_if_faulted(self, what):
        if self.fault is not None:
            raise _elfin_error(f"{what}: рука в ошибке {self.fault[0]} ({self.fault[1]}) -- код {self.fault[0]}")

    def reset_fault(self):
        """The operator cleared the error on the pendant."""
        self.fault = None

    def _follow(self, p_new, dt):
        """kin: the joints that take the flange from where it was (self.p) to p_new, followed in small steps as
        the controller follows a Cartesian move; False (and the arm faulted) when it cannot."""
        if self.kin is None:
            return True
        p0 = self.p.copy()
        if np.array_equal(p0, p_new):
            return True
        q0, q1 = _quat(p0[3:6]), _quat(p_new[3:6])
        ang = 2.0 * math.degrees(math.acos(min(1.0, abs(float(np.dot(q0, q1))))))
        n = max(1, int(math.ceil(max(float(np.linalg.norm(p_new[:3] - p0[:3])) / TRACK_MM, ang / TRACK_DEG))))
        q = list(self.q)
        lo, hi = self.read_joint_limits()
        for k in range(1, n + 1):
            s = k / n
            pk = np.empty(6)
            pk[:3] = p0[:3] + s * (p_new[:3] - p0[:3])
            pk[3:6] = p_new[3:6] if ang < 1e-6 else _quat_to_rpy(_slerp(q0, q1, s))
            # the branch the arm is on (nearest to where it is, limits aside: the controller does not jump branch)
            qk = self.kin.ik(pk.tolist(), q, limits=((-1e9,) * 6, (1e9,) * 6))
            if qk is None:
                self._fail(IK_UNREACHABLE, f"фланец ({pk[0]:.0f}, {pk[1]:.0f}, {pk[2]:.0f}) вне досягаемости")
                return False
            out = [i for i in range(6) if not lo[i] <= qk[i] <= hi[i]]
            if out:
                j = out[0]
                self._fail(SIM_JOINT_LIMIT, f"J{j + 1} = {qk[j]:.0f}° (предел {lo[j]:.0f}..{hi[j]:.0f}°), "
                                            f"фланец ({pk[0]:.0f}, {pk[1]:.0f}, {pk[2]:.0f})")
                return False
            sg = self.kin.singularity(qk)
            step_dt = max(dt / n, 1e-3)
            fast = [i for i in range(6) if abs(qk[i] - q[i]) / step_dt > self.JOINT_VMAX[i] * 1.05
                    and abs(qk[i] - q[i]) > 1.0]
            if sg["wrist"] < SINGULAR_DEG or sg["elbow"] < SINGULAR_DEG or fast:
                why = (f"J5 = {qk[4]:.1f}°" if sg["wrist"] < SINGULAR_DEG else
                       f"J3 = {qk[2]:.1f}°" if sg["elbow"] < SINGULAR_DEG else
                       ", ".join(f"J{i + 1} {abs(qk[i] - q[i]) / step_dt:.0f}°/с (предел {self.JOINT_VMAX[i]:.0f})"
                                 for i in fast))
                self._fail(SINGULAR, f"{why}, фланец ({pk[0]:.0f}, {pk[1]:.0f}, {pk[2]:.0f})")
                return False
            q = list(qk)
            self.p[:], self.q = pk, q          # the arm stops where it last could be (a fault keeps it there)
        return True

    # --- physics -----------------------------------------------------------------------------------
    def _begin(self, target, speed):
        self.target = np.array(target[:6], dtype=float)
        self.move_speed = float(speed)
        q0, q1 = _quat(self.p[3:6]), _quat(self.target[3:6])
        ang = 2.0 * math.degrees(math.acos(min(1.0, abs(float(np.dot(q0, q1))))))
        self._m = dict(p0=self.p.copy(), q0=q0, q1=q1, L=float(np.linalg.norm(self.target[:3] - self.p[:3])),
                       A=ang, s=0.0)

    def _remaining_mm(self):
        m = self._m
        return 0.0 if m is None else m["L"] * (1.0 - m["s"])

    def physics(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        if self.held:
            return
        if self.servo is not None:                          # ServoEsJ: the point of now (joints -> pose: _joints)
            sv = self.servo
            if sv["pts"] and sv["dt"] is not None:
                if sv["t0"] is None:
                    sv["t0"] = now
                k = min(int((now - sv["t0"]) / sv["dt"]), len(sv["pts"]) - 1)
                if self.kin is not None:
                    self.q = [float(v) for v in sv["pts"][k][:6]]
                    self.p[:] = self.kin.fk(self.q)
                else:
                    self.p[:3] = np.asarray(sv["pts"][k][:3], dtype=float) / 0.05
            return
        if self._mj is not None:                            # kin: MoveJ, all joints at once in joint space
            mj = self._mj
            mj["t"] += dt
            s = 1.0 if mj["T"] <= 0 else min(1.0, mj["t"] / mj["T"])
            self.q = [a + s * (b - a) for a, b in zip(mj["q0"], mj["q1"])]
            self.p[:] = self.kin.fk(self.q)
            if s >= 1.0:
                self._mj, self.target, self._m = None, None, None
            self._fire_armed()
            return
        if self.target is None and self.queue:              # next queued command (an arc: via, then end)
            cid, targets, speed = self.queue[0]
            self.cur_id = cid
            self._begin(targets.pop(0), speed)
            if not targets:
                self.queue.pop(0)
        if self.target is None and not self.queue:
            self.cur_id = -1
        if self.target is not None:
            if self._m is None:                             # a target set from outside (a test)
                self._begin(self.target, self.move_speed)
            m = self._m
            rate = math.inf
            if m["L"] > 1e-6:
                rate = min(rate, max(self.move_speed, 1e-6) / m["L"])
            if m["A"] > 1e-3:
                rate = min(rate, ROT_DEG_S / m["A"])
            m["s"] = 1.0 if rate == math.inf else min(1.0, m["s"] + rate * dt)
            if m["s"] >= 1.0:
                if not self._follow(self.target.copy(), dt):
                    return
                self.p[:] = self.target
                self.target, self._m = None, None
                self.vel[:] = 0
            else:
                pn = self.p.copy()
                pn[:3] = m["p0"][:3] + m["s"] * (self.target[:3] - m["p0"][:3])
                if m["A"] > 1e-3:
                    pn[3:6] = _quat_to_rpy(_slerp(m["q0"], m["q1"], m["s"]))
                if not self._follow(pn, dt):
                    return
                self.p[:] = pn
            self._fire_armed()
            return
        self._fire_armed()
        tgt = self.cmd if now - self.t_cmd <= self.runtime else np.zeros(6)
        self.vel += np.clip(tgt - self.vel, -ACC * dt, ACC * dt)
        pn = self.p.copy()
        pn[:3] += self.vel[:3] * dt
        if self._follow(pn, dt):
            self.p[:] = pn

    # --- reading -----------------------------------------------------------------------------------
    def read_tcp_pose(self):
        self.physics()
        return _Pose(self.p.tolist())

    def read_state(self):
        self.physics()
        return _State(self.fault)

    def is_motion_done(self):
        self.physics()
        if self.servo is not None and self.servo["pts"]:
            sv = self.servo
            return sv["t0"] is not None and time.monotonic() - sv["t0"] >= len(sv["pts"]) * sv["dt"]
        return self.target is None and not self.queue and not self.held and np.abs(self.vel).max() < 1e-6

    def wait_until_ready(self, timeout_s=10, poll_interval_s=0.005):
        t0 = time.monotonic()
        while (np.abs(self.vel).max() > 1e-6 or self.target is not None) and time.monotonic() - t0 < timeout_s:
            time.sleep(0.005)
            self.physics()
        if self.fault is not None:
            raise _elfin_error(f"Motion aborted: robot state error during wait: код {self.fault[0]} ({self.fault[1]})")

    wait_motion_done = wait_until_ready

    # --- motion ------------------------------------------------------------------------------------
    def set_speed_along_axis(self, axis, speed, linear_acc=500, angular_acc=150, runtime_s=0.5):
        self._refuse_if_faulted("SpeedL")
        self.cmd = np.zeros(6)
        self.cmd[axis] = speed
        self.runtime = runtime_s
        self.t_cmd = time.monotonic()

    def set_speed_vector(self, speeds, **kw):
        self._refuse_if_faulted("SpeedL")
        self.cmd = np.zeros(6)
        for a, v in speeds.items():
            self.cmd[a] = v
        self.runtime = kw.get("runtime_s", 0.5)
        self.t_cmd = time.monotonic()

    def stop(self):
        self.cmd = np.zeros(6)
        self.t_cmd = time.monotonic()
        self.target, self._m = None, None
        self.queue = []
        self.cur_id = -1
        self.held = False
        self.servo = None
        self.armed = []
        self._mj = None

    def _target_ok(self, pose, what):
        """kin: the controller solves the target's IK when it takes the command -- no solution, a refusal."""
        if self.kin is not None and self.inverse_kin(pose, self.q) is None:
            raise _elfin_error(f"{what}: код {IK_UNREACHABLE} ({CODE_TEXT[IK_UNREACHABLE]}), цель "
                               f"{[round(float(v)) for v in pose[:3]]}")

    def move_to_pose(self, pose, speed_mm_s=50.0, acc_mm_s2=50.0, radius_mm=0.0):
        self.physics()
        self._refuse_if_faulted("MoveL")
        self._target_ok(pose, "MoveL")
        self._begin(pose, speed_mm_s)
        self.moves.append(tuple(pose))

    def move_joints(self, joints, speed_deg_s=30.0, acc_deg_s2=100.0, pose=None):
        """MoveJ: here -- straight to `pose` (or the pose of these fake joints) at speed_deg_s * 10 mm/s."""
        self.physics()
        self._refuse_if_faulted("MoveJ")
        if self.kin is not None:
            q1 = [float(v) for v in joints[:6]]
            lo, hi = self.read_joint_limits()
            bad = [i for i in range(6) if not lo[i] <= q1[i] <= hi[i]]
            if bad:
                raise _elfin_error(f"MoveJ: код {SIM_JOINT_LIMIT} ({CODE_TEXT[SIM_JOINT_LIMIT]}), J{bad[0] + 1} = "
                                   f"{q1[bad[0]]:.0f}°")
            # the slowest joint sets the time: |dq| / v, v = speed_deg_s capped by the joint's limit
            T = max(abs(b - a) / max(1e-6, min(float(speed_deg_s), vm))
                    for a, b, vm in zip(self.q, q1, self.JOINT_VMAX))
            self._mj = dict(q0=list(self.q), q1=q1, T=T, t=0.0)
            self.target, self._m = np.array(self.kin.fk(q1)), None
            self.moves.append(tuple(self.target))
            return
        if pose is None:
            pose = list(np.asarray(joints[:3], dtype=float) / 0.05) + list(self.p[3:6])
        self._begin(pose, speed_deg_s * 10.0)
        self.moves.append(tuple(pose))

    def queue_line(self, pose, seed, speed_mm_s, acc_mm_s2, radius_mm, cmd_id):
        if len(self.queue) >= self.queue_max:
            return 20099
        if self.fault is not None:
            return self.fault[0]
        if self.kin is not None and self.inverse_kin(pose, self.q) is None:
            return IK_UNREACHABLE
        self.queue.append((int(cmd_id), [list(pose[:6])], speed_mm_s))
        self.queued.append(("L", int(cmd_id), radius_mm))
        self.physics()
        return 0

    def queue_arc(self, start, via, end, speed_mm_s, acc_mm_s2, radius_mm, cmd_id):
        if len(self.queue) >= self.queue_max:
            return 20099
        if self.fault is not None:
            return self.fault[0]
        if self.kin is not None and any(self.inverse_kin(p, self.q) is None for p in (via, end)):
            return IK_UNREACHABLE
        self.queue.append((int(cmd_id), [list(via[:6]), list(end[:6])], speed_mm_s))
        self.queued.append(("C", int(cmd_id), radius_mm))
        self.physics()
        return 0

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
        return "очередь полна" if code == 20099 else CODE_TEXT.get(int(code), "")

    def servo_prepare(self):
        self._refuse_if_faulted("ServoEsJ")
        self.servo = dict(dt=None, pts=[], t0=None)

    def servo_begin(self, dt_s, lookahead_s):
        self._refuse_if_faulted("StartServoEsJ")
        if not self.servo or not self.servo["pts"] or self.servo["dt"] is not None:
            raise RuntimeError("StartServoEsJ: нет подготовленного пакета точек")
        self.servo.update(dt=float(dt_s), t0=time.monotonic())

    def servo_start(self, dt_s, lookahead_s):
        # Legacy callers start first and supply the first point on a later tick.
        self.servo_prepare()
        self.servo["dt"] = float(dt_s)

    def servo_can_push(self, size=1):
        sv = self.servo
        if sv is None:
            return False
        done = 0 if sv["t0"] is None else int((time.monotonic() - sv["t0"]) / sv["dt"])
        return len(sv["pts"]) - done + size <= 400                  # a buffer of ~4 s, like a controller's

    def servo_push(self, joints_list):
        assert self.servo is not None and 1 <= len(joints_list) <= 500
        self._refuse_if_faulted("PushServoEsJ")
        if self.kin is not None:
            lo, hi = self.read_joint_limits()
            for q in joints_list:
                bad = [i for i in range(6) if not lo[i] <= q[i] <= hi[i]]
                if bad:
                    raise _elfin_error(f"PushServoEsJ: код {SIM_JOINT_LIMIT} ({CODE_TEXT[SIM_JOINT_LIMIT]}), "
                                       f"J{bad[0] + 1} = {q[bad[0]]:.0f}°")
        self.servo["pts"].extend(list(q) for q in joints_list)
        self.servo_log.extend(list(q) for q in joints_list)

    # --- box IO ------------------------------------------------------------------------------------
    def _switch(self, bit, on, kind, dist=0.0):
        self.do[int(bit)] = bool(on)
        self.io_log.append((time.monotonic(), kind, int(bit), bool(on), tuple(self.p[:3]), self.cur_id, float(dist)))
        if self.on_io is not None and kind != "armed":
            x, y, z = (float(v) for v in self.p[:3])
            how = "сразу" if kind == "now" else f"за {dist:.0f} мм до конца хода"
            self.on_io(f"СИМ: выход DO{int(bit)} {'ВКЛ' if on else 'выкл'} ({how}), фланец ({x:.0f}, {y:.0f}, {z:.0f})")

    def set_box_do(self, bit, on):
        self.physics()
        self._switch(bit, on, "now")

    def read_box_do(self, bit):
        return self.do.get(int(bit), False)

    def box_do_before_target(self, bit, on, dist_mm):
        """Armed for the move being run now (or the next one when the arm stands): switches when that move
        is dist_mm from its end; the arm standing with nothing queued -- at once (like the controller)."""
        self.physics()
        self.io_log.append((time.monotonic(), "armed", int(bit), bool(on), tuple(self.p[:3]), self.cur_id,
                            float(dist_mm)))
        self.armed.append(dict(bit=int(bit), on=bool(on), dist=float(dist_mm), cmd=None))
        self._fire_armed()

    def _fire_armed(self):
        if not self.armed:
            return
        keep = []
        for a in self.armed:
            if self.target is None and not self.queue:
                self._switch(a["bit"], a["on"], "fired", a["dist"])
                continue
            if self.target is None:
                keep.append(a)
                continue
            if a["cmd"] is None:
                a["cmd"] = (self.cur_id, id(self._m))
            if a["cmd"] == (self.cur_id, id(self._m)) and self._remaining_mm() <= a["dist"]:
                self._switch(a["bit"], a["on"], "fired", a["dist"])
                continue
            if a["cmd"] != (self.cur_id, id(self._m)):         # its move ended between two looks: switch now
                self._switch(a["bit"], a["on"], "fired", a["dist"])
                continue
            keep.append(a)
        self.armed = keep

    # --- kinematics (the reachability check before a scan) -------------------------------------------
    def read_joint_pose(self):
        if self.kin is not None:
            self.physics()
            return tuple(self.q)
        return tuple(self._joints(self.read_tcp_pose()))

    def read_cur_tcp(self):
        return (0.0,) * 6

    def read_joint_max_vel(self):
        return self.JOINT_VMAX if self.kin is not None else (120.0, 120.0, 150.0, 180.0, 180.0, 180.0)

    def read_linear_max_vel(self):
        return 250.0

    def read_joint_max_acc(self):
        return (300.0, 300.0, 400.0, 600.0, 600.0, 600.0)

    def read_joint_limits(self):
        if self.kin is not None:
            return tuple(self.kin.JOINT_MIN), tuple(self.kin.JOINT_MAX)
        return (-360.0, -135.0, -153.0, -360.0, -180.0, -360.0), (360.0, 135.0, 153.0, 360.0, 180.0, 360.0)

    def read_safety_space(self):
        return dict(xyz_max=(1800.0, 1800.0, 1800.0), xyz_min=(-1800.0, -1800.0, -1800.0), planes=[])

    def _joints(self, pose):
        j5 = self.ik_j5(pose) if self.ik_j5 is not None else self.J5_DEG
        return [pose[0] * 0.05, pose[1] * 0.05, pose[2] * 0.05, 0.0, j5, 0.0]

    _fake_joints = _joints

    def inverse_kin(self, pose, seed, tcp=None):
        if self.kin is not None:
            return self.kin.ik(pose, seed if seed is not None else self.q, tcp, self.read_joint_limits())
        if float(np.linalg.norm(np.asarray(pose[:3], dtype=float))) > self.REACH_MM:
            return None
        return tuple(self._joints(pose))

    def close(self):
        self.closed = True
