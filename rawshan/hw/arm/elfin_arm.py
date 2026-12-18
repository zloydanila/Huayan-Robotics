"""Thin, safety-conscious wrapper around vendor/elfin-sdk/CPS.py's CPSClient
for the Elfin robot arm. First piece of rawshan/hw/arm/ (see project
docs/architecture.md) -- deliberately small: connect/bring-up, read TCP
pose, a bounded relative step along one TCP axis, and a stop. Scripts needing
raw HRIF_* calls not wrapped here should still go through CPSClient directly
(see vendor/elfin-sdk/CPS_API_REFERENCE.md) rather than extending this file
speculatively -- grow it when a second caller actually needs the same thing.

Deliberately does NOT use CPSClient's own waitMoveDone()/waitBlendingDone():
those call os._exit(0) on an error/e-stop condition during the wait (see
CPS_API_REFERENCE.md section 1's "Internal wait helpers" warning) -- killing
the whole process, including whatever is driving the Ferret scanner in the
same session, is not an acceptable failure mode here. This module raises
ElfinError instead so a caller can catch it and decide what to do.
"""
import math
import sys
import time
from dataclasses import dataclass
from typing import Optional

import os  # noqa: E402

import rawshan.hw.arm  # noqa: F401,E402  (puts vendor/elfin-sdk on sys.path for CPS)
from CPS import CPSClient  # noqa: E402

BOX_ID = 0
ROBOT_ID = 0

AXIS_X, AXIS_Y, AXIS_Z, AXIS_RX, AXIS_RY, AXIS_RZ = range(6)
AXIS_NAMES = ("X", "Y", "Z", "Rx", "Ry", "Rz")

DIR_NEGATIVE, DIR_POSITIVE = 0, 1
TOOL_MOTION_UCS, TOOL_MOTION_TCP = 0, 1


class ElfinError(RuntimeError):
    """Raised on any HRIF_* nonzero return code, or on an unsafe robot state
    noticed while polling -- never os._exit(). Callers get a normal Python
    exception to catch/log/retry."""


def servo_esj_points(first, joints_list):
    """CPS serializes this list verbatim. Each point starts with its session index."""
    if first < 0 or not 1 <= len(joints_list) <= 500:
        raise ElfinError("PushServoEsJ: неверный индекс или размер пакета")
    flat = []
    for index, joints in enumerate(joints_list, first):
        if len(joints) != 6 or not all(math.isfinite(v) for v in joints):
            raise ElfinError(f"PushServoEsJ: точка {index} должна содержать шесть конечных углов")
        flat.append(index)
        flat.extend(round(float(v), 4) for v in joints)
    return flat


SERVO_PENDING_MAX_S = 0.5   # пачка PushServoEsJ должна появиться в nCount за это время (обычно -- за один опрос)


def _servo_esj_status(result, sent, size, base=0):
    """Parse the documented [nState,nIndex,nCount] or legacy [nState] reply.

    nCount < sent: the controller has not counted the last packet yet (PushServoEsJ returns before nCount
    updates -- seen on the robot 2026-12-15: «принято 75, отправлено 100» before start). Not an error by
    itself: no new packets until it catches up; ElfinArm.servo_can_push limits the wait.

    base -- nCount right after InitServoEsJ: the controller keeps counting across sessions (2026-12-15: after
    a finished chunk, GrpStop and Init it reported 33/33, then 299/299), so the counters are compared from
    there. Returns the index from base."""
    if not 1 <= size <= 500:
        raise ElfinError("ReadServoEsJState: неверный размер пакета")
    if len(result) not in (1, 3):
        raise ElfinError(f"ReadServoEsJState: неверный ответ {result}")
    try:
        state = float(result[0])
        if state not in (0, 1):
            raise ValueError
        if len(result) == 1:
            return state == 0, None
        index, count = map(int, result[1:3])
        if index != float(result[1]) or count != float(result[2]):
            raise ValueError
        index, count = index - base, count - base
    except (ValueError, TypeError, OverflowError) as exc:
        raise ElfinError(f"ReadServoEsJState: неверный ответ {result}") from exc
    if not 0 <= index <= count or count > sent or count - index > 5000:
        raise ElfinError(f"ReadServoEsJState: индекс {index + base}, принято {count + base}, отправлено {sent}"
                         + (f" (с начала сеанса {base})" if base else ""))
    if count < sent:
        return False, index
    return state == 0 and count - index + size <= 5000, index


def servo_esj_ready(result, sent, size):
    """Older controllers expose only the permission flag. Check counters when present."""
    return _servo_esj_status(result, sent, size)[0]


@dataclass
class TcpPose:
    x: float
    y: float
    z: float
    rx: float
    ry: float
    rz: float

    def as_tuple(self):
        return (self.x, self.y, self.z, self.rx, self.ry, self.rz)

    def __getitem__(self, axis: int) -> float:
        return self.as_tuple()[axis]


def tune_link(cps, box_id):
    """Короткие запросы к контроллеру (IK, поза, ServoEsJ) -- без задержек ОС (2026-12-18: на Windows IK шёл
    ~13-15 мс на вызов против ~1,4 мс на Mac, проверка G-code в 10 раз дольше, поток не успевал 100 точек/с).
    TCP_NODELAY на обоих сокетах CPS и, на Windows, таймер 1 мс (timeBeginPeriod). RAWSHAN_NO_NET_TUNE=1 --
    выключить (для сравнения в experiments/milling/ik_rate.py). -> что включено, для журнала."""
    import os
    import socket
    if os.environ.get("RAWSHAN_NO_NET_TUNE") == "1":
        return "off"
    done = []
    try:
        rc = cps.g_clients[box_id]
    except (AttributeError, IndexError, TypeError):
        rc = None
    for name in ("tcp", "tcp_fast"):
        sock = getattr(rc, name, None)
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                done.append(f"nodelay:{name}")
            except OSError:
                pass
    if os.name == "nt":
        global _WIN_TIMER
        if not _WIN_TIMER:
            try:
                import ctypes
                _WIN_TIMER = ctypes.windll.winmm.timeBeginPeriod(1) == 0
            except Exception:      # noqa: BLE001 -- без точного таймера работает как раньше
                _WIN_TIMER = False
        if _WIN_TIMER:
            done.append("timer1ms")
    return ",".join(done) or "none"


_WIN_TIMER = False


class ElfinArm:
    """One Elfin control box/robot, opened and brought up to Enabled/StandBy
    on construction, torn down with close()/the context manager. See
    vendor/elfin-sdk/CPS_API_REFERENCE.md section 1 for the bring-up sequence
    this follows (Connect -> Connect2Box -> Electrify -> Connect2Controller
    -> GrpEnable).
    """

    def __init__(self, host: str, port: int = 10003, box_id: int = BOX_ID, rbt_id: int = ROBOT_ID,
                 connect_timeout_s: float = 15.0):
        self.host = host
        self.port = port
        self.box_id = box_id
        self.rbt_id = rbt_id
        self.cps = CPSClient()
        self._connected = False
        try:
            self._bring_up(connect_timeout_s)
        except Exception:
            # A failed bring-up must not leave the CPS socket (and its
            # heartbeat thread) open -- the caller never gets this object, so
            # nobody else could close it, and a leaked connection was seen to
            # block every following connect attempt from the same process.
            try:
                self.close()
            except Exception:
                pass
            raise

    def _check(self, nret: int, what: str):
        if nret != 0:
            result = []
            self.cps.HRIF_GetErrorCodeStr(self.box_id, nret, result)
            desc = result[0] if result else "?"
            raise ElfinError(f"{what} failed: code={nret} ({desc})")

    def _reset_sdk_client(self):
        """Work-around for a vendor SDK bug that breaks a SECOND connect in
        the same process (seen in the web server: a failed first attempt,
        then every reconnect died with code 39503 / "'NoneType' object has
        no attribute 'send'"). CPSClient keeps one RbtClient per box in a
        CLASS-level list, and after HRIF_DisConnect that client still holds:
          - fast_cmd_list from the previous session -> on reconnect,
            Connect2CPS's own 'ReadFastCmdPort' is routed to the (closed,
            None) fast socket, fails, and Connect2CPS returns 0 anyway without
            opening a new fast socket -> every "fast" command (ReadCurFSM, ...)
            then fails;
          - hb_thread = the finished heartbeat thread -> no new heartbeat is
            started, and stop_heartbeat stays True.
        Reset those before connecting so every connect starts like the first
        one in a fresh process. CPS.py itself is left untouched."""
        try:
            rc = self.cps.g_clients[self.box_id]
        except (AttributeError, IndexError):
            return
        old = getattr(rc, "hb_thread", None)
        if old is not None and old.is_alive():
            rc.stop_heartbeat = True      # it exits on its next loop check (sleeps 1s between beats)
            old.join(timeout=2.5)
        rc.hb_thread = None
        rc.stop_heartbeat = False
        rc.fast_cmd_list = []
        rc.fast_port = None
        for name in ("tcp", "tcp_fast"):
            sock = getattr(rc, name, None)
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass
            setattr(rc, name, None)

    def _read_fsm(self) -> int:
        result = []
        self._check(self.cps.HRIF_ReadCurFSM(self.box_id, self.rbt_id, result), "ReadCurFSM")
        return int(result[0])

    def _bring_up(self, connect_timeout_s: float):
        """Runs only the bring-up steps the robot actually still needs,
        rather than blindly replaying the full Connect2Box->Electrify->
        Connect2Controller->GrpEnable chain every time. A controller that's
        already powered/connected (e.g. left running from a previous
        session, or brought up from its own pendant) rejects steps it
        considers already done -- e.g. Connect2Box returns error 20018
        ("prohibited in current state") when the robot is already at
        FSM 33 (StandBy, fully enabled) -- confirmed on real hardware. See
        CPS_API_REFERENCE.md section 1's RbtFSM table for the full state
        list this switches on.
        """
        self._reset_sdk_client()
        self._check(self.cps.HRIF_Connect(self.box_id, self.host, self.port), "Connect")
        self._connected = True
        self.net_tuning = tune_link(self.cps, self.box_id)

        if not self.cps.HRIF_IsConnected(self.box_id):
            raise ElfinError("Connect reported success but IsConnected is False")

        fsm = self._read_fsm()
        log_state = self.read_state()
        if log_state.error or log_state.emergency_stop:
            raise ElfinError(f"Robot is in an error/e-stop state (FSM={fsm}) -- clear it "
                              f"from the pendant before connecting from this module")

        if fsm in (0, 1, 2, 3):  # PreInitialize/Initialize/ElectricBoxDisconnect(ing)
            self._check(self.cps.HRIF_Connect2Box(self.box_id), "Connect2Box")
            fsm = self._read_fsm()
        if fsm in (6, 7):  # Blackouting48V/Blackout48V -- box connected but not powered
            self._check(self.cps.HRIF_Electrify(self.box_id), "Electrify")
            fsm = self._read_fsm()
        if fsm in (13, 14, 15, 16, 17):  # Controller(Disconnecting/Disconnect/Connecting/VersionError/EtherCATError)
            self._check(self.cps.HRIF_Connect2Controller(self.box_id), "Connect2Controller")
            fsm = self._read_fsm()
        if fsm == 24:  # Disable -- connected/powered but not yet enabled
            self._check(self.cps.HRIF_GrpEnable(self.box_id, self.rbt_id), "GrpEnable")

        # Confirm we actually reached a sane enabled state rather than
        # trusting whatever step ran last's nRet==0 alone -- see
        # read_state()'s fields. Also covers the case where fsm was already
        # 33 (StandBy) above and none of the steps ran at all.
        deadline = time.monotonic() + connect_timeout_s
        while time.monotonic() < deadline:
            state = self.read_state()
            if state.enabled and not state.error and not state.emergency_stop:
                return
            time.sleep(0.2)
        raise ElfinError(f"Robot did not reach an enabled, error-free state within {connect_timeout_s:.0f}s "
                          f"(FSM={self._read_fsm()}) -- last state: {self.read_state()}")

    def close(self):
        self._servo_phase = None
        if self._connected:
            try:
                self.cps.HRIF_DisConnect(self.box_id)
            finally:
                self._connected = False

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    # --- Reads ---------------------------------------------------------

    def read_tcp_pose(self) -> TcpPose:
        result = []
        self._check(self.cps.HRIF_ReadActTcpPos(self.box_id, self.rbt_id, result), "ReadActTcpPos")
        return TcpPose(*(float(v) for v in result[0:6]))

    def read_pose_with_joints(self):
        """One ReadActPos, just like HRIF_ReadActTcpPos, retaining the first six fields."""
        result = []
        self._check(self.cps.HRIF_ReadActPos(self.box_id, self.rbt_id, result), "ReadActPos")
        return tuple(map(float, result[6:12])), tuple(map(float, result[:6]))

    def read_joint_pose(self) -> tuple:
        """Current joint angles [J1..J6] in degrees -- used as the IK seed
        for move_to_pose() (see HRIF_ReadActJointPos in CPS_API_REFERENCE.md
        section 1), not generally needed outside that."""
        result = []
        self._check(self.cps.HRIF_ReadActJointPos(self.box_id, self.rbt_id, result), "ReadActJointPos")
        return tuple(float(v) for v in result[0:6])

    IK_UNREACHABLE = 20031  # HRIF_GetInverseKin: "Point calculation failed" (measured 2026-11-23, ik_probe.py)

    def read_cur_tcp(self) -> tuple:
        """The tool (TCP) the controller currently applies -- needed by inverse_kin(),
        because read_tcp_pose() and move_to_pose() use this TCP."""
        result = []
        self._check(self.cps.HRIF_ReadCurTCP(self.box_id, self.rbt_id, result), "ReadCurTCP")
        return tuple(float(v) for v in result[0:6])

    def read_cur_ucs(self) -> tuple:
        result = []
        self._check(self.cps.HRIF_ReadCurUCS(self.box_id, self.rbt_id, result), "ReadCurUCS")
        return tuple(float(v) for v in result[:6])

    def read_joint_limits(self) -> tuple:
        """(joint_min[6], joint_max[6]) in degrees, as set on the controller (HRIF_ReadMaxRange)."""
        result = []
        self._check(self.cps.HRIF_ReadMaxRange(self.box_id, self.rbt_id, result), "ReadMaxRange")
        vals = [float(v) for v in result[0:12]]
        return tuple(vals[6:12]), tuple(vals[0:6])

    def read_joint_max_vel(self) -> tuple:
        """Max joint speeds (deg/s) set on the controller (HRIF_ReadJointMaxVel)."""
        result = []
        self._check(self.cps.HRIF_ReadJointMaxVel(self.box_id, self.rbt_id, result), "ReadJointMaxVel")
        return tuple(float(v) for v in result[0:6])

    def read_linear_max_vel(self) -> float:
        """Max linear TCP speed (mm/s) set on the controller (HRIF_ReadLinearMaxSpeed)."""
        result = []
        self._check(self.cps.HRIF_ReadLinearMaxSpeed(self.box_id, self.rbt_id, result), "ReadLinearMaxSpeed")
        return float(result[0])

    def read_joint_max_acc(self) -> tuple:
        """Max joint accelerations (deg/s^2) set on the controller (HRIF_ReadJointMaxAcc); a move asking for
        more is refused with 40083."""
        result = []
        self._check(self.cps.HRIF_ReadJointMaxAcc(self.box_id, self.rbt_id, result), "ReadJointMaxAcc")
        return tuple(float(v) for v in result[0:6])

    def read_safety_space(self) -> dict:
        """The Cartesian space the controller keeps the TCP in: dict(xyz_min, xyz_max, planes).
        xyz from HRIF_ReadMaxRange (result[12:15] max, [18:21] min) -- +-1800 mm on our robot
        (2026-11-23, safety_probe.py), beyond its reach. planes: the pendant's safe planes -- none
        are set on our robot (ReadSafePlaneList is empty), so their format is unknown: left empty."""
        result = []
        self._check(self.cps.HRIF_ReadMaxRange(self.box_id, self.rbt_id, result), "ReadMaxRange")
        v = [float(x) for x in result[0:24]]
        return dict(xyz_max=tuple(v[12:15]), xyz_min=tuple(v[18:21]), planes=[])

    def ik_channel(self):
        """Report how CPS routes PCS2ACS using connection metadata only. Never open or change a socket."""
        try:
            client = self.cps.g_clients[self.box_id]
            fast = client.fast_port
            if fast and (fast == client.clientPort or "PCS2ACS" in client.fast_cmd_list):
                return "fast"
            return "standard" if fast and client.fast_cmd_list else "unknown"
        except (AttributeError, IndexError, KeyError, TypeError):
            return "unknown"

    def inverse_kin(self, pose, seed_joints, tcp=None):
        """Joints [J1..J6] (deg) that put the TCP at `pose` [X,Y,Z,Rx,Ry,Rz] (base frame, like
        read_tcp_pose / move_to_pose), on the branch nearest `seed_joints`; None if the
        controller finds no solution. Pure calculation on the controller (HRIF_GetInverseKin):
        the arm does not move, works even with the drives off."""
        tcp = list(tcp) if tcp is not None else list(self.read_cur_tcp())
        result = []
        nret = self.cps.HRIF_GetInverseKin(self.box_id, self.rbt_id, list(pose[0:6]), list(seed_joints[0:6]),
                                           tcp, [0.0] * 6, result)
        if nret == self.IK_UNREACHABLE:
            return None
        self._check(nret, "GetInverseKin")
        return tuple(float(v) for v in result[0:6])

    @dataclass
    class RobotState:
        moving: bool
        enabled: bool
        error: bool
        error_code: int
        brake_released: bool
        paused: bool
        emergency_stop: bool
        light_curtain_tripped: bool
        powered: bool
        box_connected: bool

    def read_state(self) -> "ElfinArm.RobotState":
        """See CPS_API_REFERENCE.md section 1's HRIF_ReadRobotState table for
        the full field layout this maps from."""
        result = []
        self._check(self.cps.HRIF_ReadRobotState(self.box_id, self.rbt_id, result), "ReadRobotState")
        return ElfinArm.RobotState(
            moving=result[0] == "1", enabled=result[1] == "1", error=result[2] == "1",
            error_code=int(result[3]) if result[3] else 0,
            brake_released=result[5] == "1", paused=result[6] == "1", emergency_stop=result[7] == "1",
            light_curtain_tripped=result[8] == "1", powered=result[9] == "1", box_connected=result[10] == "1",
        )

    def is_motion_done(self) -> bool:
        result = []
        self._check(self.cps.HRIF_IsMotionDone(self.box_id, self.rbt_id, result), "IsMotionDone")
        return bool(result[0])

    # --- Motion ----------------------------------------------------------

    def move_rel_tcp_axis(self, axis: int, distance_mm: float, tool_motion: int = TOOL_MOTION_UCS):
        """One relative step of |distance_mm| along `axis` (AXIS_X..AXIS_RZ)
        -- see HRIF_MoveRelL in CPS_API_REFERENCE.md part 4. Sign of
        distance_mm picks DIR_POSITIVE/DIR_NEGATIVE; magnitude is sent as a
        positive value either way (that's what the wire protocol expects).

        Defaults to tool_motion=TOOL_MOTION_UCS (axis read in the robot's
        base/UCS frame), NOT TCP. This matters: read_tcp_pose() (via
        HRIF_ReadActTcpPos -> HRIF_ReadActPos's result[6:12], labelled just
        "pose" in CPS.py, not the separate result[12:18] "TCP pose" block)
        reports the Cartesian pose in the base/UCS frame, not the tool's own
        rotated frame. Confirmed on real hardware: calibrating against a
        UCS-frame reading while moving with tool_motion=TOOL_MOTION_TCP
        picked the wrong-looking axis whenever the TCP frame was rotated
        relative to the base -- "Y" in one frame isn't "Y" in the other.
        Keep the axis used for calibration and the axis used for correction
        in the same frame; TOOL_MOTION_TCP is only safe to pass here if the
        caller's own calibration/reference reading is also expressed in the
        TCP frame.

        Fire-and-forget at the protocol level (HRIF_MoveRelL returns once
        the command is accepted, not once the robot arrives) -- callers
        doing repeated small steps in a control loop (this module's intended
        use) don't need to wait_for_motion_done() between every single step,
        but should before trusting a final/last position.
        """
        direction = DIR_POSITIVE if distance_mm >= 0 else DIR_NEGATIVE
        self._check(
            self.cps.HRIF_MoveRelL(self.box_id, self.rbt_id, axis, direction, abs(distance_mm), tool_motion),
            f"MoveRelL(axis={AXIS_NAMES[axis]}, dist={distance_mm:+.2f}mm)",
        )

    def move_to_pose(self, pose, speed_mm_s: float = 50.0, acc_mm_s2: float = 50.0, radius_mm: float = 0.0):
        """Absolute linear move (HRIF_MoveL, see CPS_API_REFERENCE.md part 4)
        to a Cartesian pose in the base/UCS frame -- same frame
        read_tcp_pose() reads from (see move_rel_tcp_axis()'s docstring for
        why that match matters). pose: a 6-tuple/TcpPose-like
        [X,Y,Z,Rx,Ry,Rz] (mm/degrees), e.g. a previously saved
        read_tcp_pose().as_tuple().

        Seeds the IK with the robot's own CURRENT joint angles
        (read_joint_pose()) rather than a fixed guess -- the manual
        recommends seeding close to the expected target to avoid an
        unexpected elbow-up/down configuration jump near a singularity (see
        CPS_API_REFERENCE.md's isJoint note); the current pose is normally
        the best available estimate of that without maintaining a separate
        saved joint seed per calibration point.

        Fire-and-forget like move_rel_tcp_axis() -- call wait_motion_done()
        after this to block until the robot actually arrives. radius_mm=0.0
        means a full stop at the target (no blending into a next point),
        the right default for a standalone move-to-saved-calibration call.
        """
        point = list(pose[0:6]) if not isinstance(pose, TcpPose) else list(pose.as_tuple())
        seed = list(self.read_joint_pose())
        # NB: this SDK's HRIF_MoveL signature (CPS.py) is
        # (boxID, rbtID, points, RawACSpoints, tcp, ucs, speed, Acc, radius,
        # isSeek, bit, state, cmdID) -- no separate isJoint parameter, unlike
        # the PDF manual's generic HRIF_WayPoint table. isSeek=0 (no DI-based
        # early stop) with bit/state left at 0.
        self._check(
            self.cps.HRIF_MoveL(self.box_id, self.rbt_id, point, seed, "TCP", "Base",
                                 speed_mm_s, acc_mm_s2, radius_mm, 0, 0, 0, "0"),
            f"MoveL(target={['%.1f' % v for v in point]})",
        )

    def move_joints(self, joints, speed_deg_s: float = 30.0, acc_deg_s2: float = 100.0, pose=None):
        """Joint move (HRIF_MoveJ, isJoint=1) to the joint angles `joints` (degrees): all joints at once,
        the fastest and widest move -- the tip goes along an arc, not a line. speed / acc in deg/s, deg/s^2
        (above the controller's limit -> 40083). `pose` (the same point as a TCP pose) is only passed along:
        with isJoint=1 the controller takes the joints. Fire-and-forget like move_to_pose()."""
        target = list(pose[:6]) if pose is not None else list(self.read_tcp_pose().as_tuple())
        self._check(
            self.cps.HRIF_MoveJ(self.box_id, self.rbt_id, target, [float(v) for v in joints[:6]], "TCP", "Base",
                                float(speed_deg_s), float(acc_deg_s2), 0, 1, 0, 0, 0, "0"),
            f"MoveJ(joints={['%.1f' % v for v in joints[:6]]})",
        )

    # --- command queue (milling): MoveL / MoveC sent ahead, the controller blends them ------------------
    # Checked on the robot 2026-12-03 (experiments/milling/path_try.py): 158 MoveL accepted at once,
    # MoveL + MoveC in one queue blend without stopping, GrpInterrupt / GrpContinue pause and resume the
    # queue, GrpStop clears it. These return the controller code instead of raising: a refusal may only
    # mean a full queue -- the caller retries later.

    def queue_line(self, pose, seed, speed_mm_s: float, acc_mm_s2: float, radius_mm: float, cmd_id: int) -> int:
        """MoveL to `pose` without waiting (radius_mm > 0: blend into the next command)."""
        return self.cps.HRIF_MoveL(self.box_id, self.rbt_id, list(pose[:6]), list(seed), "TCP", "Base",
                                   speed_mm_s, acc_mm_s2, radius_mm, 0, 0, 0, str(int(cmd_id)))

    def queue_arc(self, start, via, end, speed_mm_s: float, acc_mm_s2: float, radius_mm: float, cmd_id: int) -> int:
        """MoveC: arc start -> via -> end without waiting. fixedPosure 0 = orientation kept (with 1 the arc
        crawls at ~2 mm/s -- the CPS.py docstring has 0/1 swapped), nMoveCType 1 = arc (not a full circle)."""
        return self.cps.HRIF_MoveC(self.box_id, self.rbt_id, list(start[:6]), list(via[:6]), list(end[:6]),
                                   0, 1, 0, speed_mm_s, acc_mm_s2, radius_mm, "TCP", "Base", str(int(cmd_id)))

    # --- control box outputs (docs/tool_io.md: valves, spindle start -- 24 V PNP outputs of the box) ---------

    def set_box_do(self, bit: int, on: bool):
        """Box digital output `bit` on / off now (HRIF_SetBoxDO)."""
        self._check(self.cps.HRIF_SetBoxDO(self.box_id, int(bit), 1 if on else 0), "SetBoxDO")

    def read_box_do(self, bit: int) -> bool:
        result = []
        self._check(self.cps.HRIF_ReadBoxDO(self.box_id, int(bit), result), "ReadBoxDO")
        return bool(int(float(result[0]))) if result else False

    def box_do_before_target(self, bit: int, on: bool, dist_mm: float):
        """Box DO `bit` switched by the controller itself dist_mm before the end of a move
        (HRIF_SetIOBeforeTarget, mode 1 = distance, 1..1000 mm; the robot standing -- at once). WHICH move
        (the one running or the next queued) is not checked on the robot yet -- docs/tool_io.md."""
        m = 1 << int(bit)
        d = int(round(min(1000.0, max(1.0, float(dist_mm)))))
        self._check(self.cps.HRIF_SetIOBeforeTarget(self.box_id, self.rbt_id, 0, 0, m, m if on else 0, 0, 0,
                                                    0, 0, 0, 0, 0.0, 0.0, 1, d), "SetIOBeforeTarget")

    def current_cmd_id(self) -> int:
        """cmd_id of the queued command being executed now (-1 when the queue is empty)."""
        result = []
        self._check(self.cps.HRIF_ReadCurWaypointID(self.box_id, self.rbt_id, result), "ReadCurWaypointID")
        try:
            return int(float(result[0]))
        except (ValueError, IndexError):
            return -1

    # ServoEsJ: the arm follows joint points we give it every dServoTime seconds (our own timing of the path,
    # not the controller's MoveL planner) -- milling of dense CAM G-code (rawshan/processes/milling/servo.py).
    # GrpStop ends it (stop()).

    _servo_phase = None

    def servo_prepare(self):
        """Clear the controller buffer once. Push a checked batch before servo_begin."""
        self._servo_phase = None
        self._check(self.cps.HRIF_InitServoEsJ(self.box_id, self.rbt_id), "InitServoEsJ")
        # Counters after Init (robot, 2026-12-15): right after Init they may still show the previous session
        # (33/33, 299/299, 5/5) and drop to 0/0 a moment later -- or stay. Read until 0/0 or stable.
        self._servo_base = self._servo_settle()
        self._servo_sent = 0
        self._servo_index = None
        self._servo_pending_since = None
        self.servo_state_before = None
        self.servo_count_verified = False
        self._servo_phase = "prefill"

    def _servo_settle(self, stable=4, max_reads=30):
        """nCount to count this session from: 0 once the controller has reset after Init, or the value it
        keeps (same reply `stable` times in a row, 30 ms apart). A busy buffer (index < count) -- refuse."""
        last, same = None, 0
        for _ in range(max_reads):
            result = []
            self._check(self.cps.HRIF_ReadServoEsJState(self.box_id, self.rbt_id, result), "ReadServoEsJState")
            if len(result) != 3:
                return 0
            try:
                index, count = int(float(result[1])), int(float(result[2]))
            except (TypeError, ValueError) as exc:
                raise ElfinError(f"ReadServoEsJState после InitServoEsJ: неверный ответ {result}") from exc
            if index != count or count < 0:
                raise ElfinError(f"после InitServoEsJ буфер не пуст: индекс {index}, принято {count}. "
                                 "Участок не запущен")
            time.sleep(0.03)                  # ReadServoEsJState -- не чаще раза в 20 мс (SDK)
            if count == 0:
                return 0
            same = same + 1 if count == last else 1
            last = count
            if same >= stable:
                return count
        return last or 0

    def _servo_launch(self, dt_s, lookahead_s):
        if not 0 < dt_s <= 1 or not 0 <= lookahead_s <= 1:
            raise ElfinError("StartServoEsJ: неверный период или время упреждения")
        # A failed Start has an uncertain outcome. Do not retry without a fresh Init.
        self._servo_phase = None
        self._check(self.cps.HRIF_StartServoEsJ(self.box_id, self.rbt_id, float(dt_s), float(lookahead_s)),
                    "StartServoEsJ")
        self._servo_phase = "running"

    def servo_begin(self, dt_s: float, lookahead_s: float):
        """Start the preloaded session, preserving the next point index."""
        if self._servo_phase != "prefill" or not self._servo_sent:
            raise ElfinError("StartServoEsJ: нет подготовленного пакета точек")
        self._servo_launch(dt_s, lookahead_s)

    def servo_start(self, dt_s: float, lookahead_s: float):
        """Compatibility entry point. Milling uses servo_prepare, prefill, servo_begin."""
        self.servo_prepare()
        self._servo_launch(dt_s, lookahead_s)

    def servo_can_push(self, size=1) -> bool:
        """Call ReadServoEsJState at intervals strictly greater than 20 ms."""
        if self._servo_phase is None or not 1 <= size <= 500:
            raise ElfinError("ReadServoEsJState: нет сеанса или неверный размер пакета")
        result = []
        self._check(self.cps.HRIF_ReadServoEsJState(self.box_id, self.rbt_id, result), "ReadServoEsJState")
        base = getattr(self, "_servo_base", 0)
        if not self._servo_sent and len(result) == 3:
            # Nothing sent yet and the buffer is empty at another count: the controller finished its reset late.
            try:
                raw_index, raw_count = int(float(result[1])), int(float(result[2]))
            except (TypeError, ValueError):
                raw_index = raw_count = None
            if raw_index is not None and raw_index == raw_count >= 0 and raw_count != base:
                self._servo_base = base = raw_count
        allowed, index = _servo_esj_status(result, self._servo_sent, size, base)
        count = int(float(result[2])) - base if len(result) == 3 else self._servo_sent
        if count < self._servo_sent:
            now = time.monotonic()
            since = getattr(self, "_servo_pending_since", None)
            if since is None:
                self._servo_pending_since = now
            elif now - since > SERVO_PENDING_MAX_S:
                raise ElfinError(f"ReadServoEsJState: контроллер за {SERVO_PENDING_MAX_S:g} с не учёл пачку -- "
                                 f"индекс {index}, принято {count}, отправлено {self._servo_sent}")
        else:
            self._servo_pending_since = None
        if index is None and self.servo_count_verified:
            raise ElfinError("ReadServoEsJState: контроллер перестал возвращать счётчики")
        if index is not None:
            if self._servo_index is not None and index < self._servo_index:
                raise ElfinError(f"ReadServoEsJState: индекс уменьшился с {self._servo_index} до {index}")
            self._servo_index = index
            self.servo_count_verified = True
        # the panel compares the index with its own count of points pushed in this chunk: give it from base
        self.servo_state_before = (list(result) if len(result) != 3 else
                                   [result[0], str(int(float(result[1])) - base), str(int(float(result[2])) - base)])
        self.servo_state_raw = list(result)
        return allowed

    def servo_push(self, joints_list):
        """Up to 500 joint points [J1..J6] (deg), dServoTime apart."""
        if self._servo_phase is None:
            raise ElfinError("PushServoEsJ: сеанс не подготовлен")
        flat = servo_esj_points(getattr(self, "_servo_base", 0) + self._servo_sent, joints_list)
        self._check(self.cps.HRIF_PushServoEsJ(self.box_id, self.rbt_id, len(joints_list), flat), "PushServoEsJ")
        self._servo_sent += len(joints_list)

    def hold(self):
        """Pause the motion (GrpInterrupt): decelerate on the path, the queue is kept."""
        self._check(self.cps.HRIF_GrpInterrupt(self.box_id, self.rbt_id), "GrpInterrupt")

    def resume(self):
        """Continue after hold() (GrpContinue)."""
        self._check(self.cps.HRIF_GrpContinue(self.box_id, self.rbt_id), "GrpContinue")

    def error_text(self, code: int) -> str:
        result = []
        try:
            self.cps.HRIF_GetErrorCodeStr(self.box_id, code, result)
        except Exception:
            pass
        return result[0] if result else ""

    def set_speed_along_axis(self, axis: int, speed_mm_s: float, linear_acc: float = 500.0,
                              angular_acc: float = 150.0, runtime_s: float = 0.5):
        """Continuous velocity-mode motion along one base/UCS-frame axis
        (AXIS_X..AXIS_RZ) -- see HRIF_SpeedL in CPS_API_REFERENCE.md part 5.
        Unlike move_rel_tcp_axis()'s discrete HRIF_MoveRelL steps, this
        commands a target velocity rather than a target displacement: the
        robot ramps smoothly towards cmdVel using linear_acc/angular_acc
        (mm/s^2 / deg/s^2) instead of starting and stopping for every step --
        the right primitive for continuous standoff-hold correction instead
        of the repeated-small-step jitter move_rel_tcp_axis() produces when
        called every control cycle.

        linear_acc defaults high enough (500 mm/s^2) to reach a ~75mm/s
        target within one standoff_safety.StandoffController update cycle
        (update_period_s=0.15s default -> 500*0.15=75mm/s) -- confirmed on
        real hardware that the previous default (100 mm/s^2) left the robot
        perpetually re-ramping from near-zero every cycle instead of ever
        reaching the commanded speed, since a fresh (lower, re-chasing a
        still-converging error) speed command arrives before the ramp
        finishes. The ramp itself still makes each individual speed change
        smooth -- this isn't disabling smoothing, just sizing it so cruising
        speed is reachable at all within the control loop's own cadence.

        Both acc params are validated by the controller even for a purely
        linear move -- confirmed on real hardware (error 40034 "Input
        parameter error") that an angular_acc above the pendant's configured
        limit rejects the whole call, even though this module only ever
        drives one linear axis at a time. Per this robot's pendant settings:
        max linear accel 2500 mm/s^2, max linear speed 250 mm/s, max angular
        accel 180 deg/s^2, max angular speed 100 deg/s -- angular_acc's
        default (150) stays under that 180 ceiling with margin; don't push
        either default near its respective limit without checking the
        pendant's configured values first, they're not hardcoded physical
        constants and may differ per robot/installation.

        runtime_s is a built-in safety watchdog, not a duration to wait for:
        per the manual, the controller stops this motion on its own if no
        new HRIF_SpeedL call refreshes it within runtime_s. Callers doing
        continuous correction (this module's intended use) should call this
        again well before runtime_s elapses on every control cycle; calling
        it again before the previous runtime_s expires smoothly updates the
        target velocity rather than restarting the motion abruptly (per the
        manual). To stop smoothly, call this again with speed_mm_s=0.0 --
        the controller ramps down using the same linear_acc, rather than a
        hard stop.

        No tool_motion parameter exists for HRIF_SpeedL (unlike MoveRelL) --
        it's always in the base/UCS frame, which conveniently matches
        read_tcp_pose()'s frame (see move_rel_tcp_axis()'s docstring for why
        that match matters).

        HRIF_SpeedL and HRIF_MoveRelL/waypoint motions cannot be mixed while
        one is active (per the manual) -- don't call move_rel_tcp_axis()
        while a SpeedL motion is still ramping/running without stopping it
        (speed_mm_s=0.0, then let runtime_s lapse or confirm via
        is_motion_done()) first.
        """
        cmd_vel = [0.0] * 6
        cmd_vel[axis] = speed_mm_s
        self._check(
            self.cps.HRIF_SpeedL(self.box_id, self.rbt_id, cmd_vel, linear_acc, angular_acc, runtime_s),
            f"SpeedL(axis={AXIS_NAMES[axis]}, speed={speed_mm_s:+.2f}mm/s)",
        )

    def set_speed_vector(self, speeds: dict, linear_acc: float = 500.0, angular_acc: float = 150.0,
                         runtime_s: float = 0.5):
        """Like set_speed_along_axis(), but several axes in ONE HRIF_SpeedL
        command, e.g. {AXIS_Z: -100.0, AXIS_X: 4.0}. Needed whenever two
        things drive the arm at once (a row change in the wall scan moves
        down AND holds distance): HRIF_SpeedL always sets the WHOLE velocity
        vector, so two separate single-axis calls per cycle just overwrite
        each other and the arm stutters between them. Same watchdog/limits
        notes as set_speed_along_axis()."""
        cmd_vel = [0.0] * 6
        for axis, v in speeds.items():
            cmd_vel[axis] = float(v)
        self._check(
            self.cps.HRIF_SpeedL(self.box_id, self.rbt_id, cmd_vel, linear_acc, angular_acc, runtime_s),
            "SpeedL(" + ", ".join(f"{AXIS_NAMES[a]}={v:+.1f}" for a, v in speeds.items()) + " mm/s)",
        )

    def wait_motion_done(self, timeout_s: float = 10.0, poll_interval_s: float = 0.05):
        """Polls is_motion_done() -- NOT CPSClient.waitMoveDone(), which
        os._exit()s the process on error (see this module's docstring).
        Raises ElfinError on timeout or on a state read showing error/e-stop
        while waiting, instead of exiting."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            state = self.read_state()
            if state.error or state.emergency_stop:
                raise ElfinError(f"Motion aborted: robot state error/e-stop during wait: {state}")
            if self.is_motion_done():
                return
            time.sleep(poll_interval_s)
        raise ElfinError(f"wait_motion_done timed out after {timeout_s:.1f}s")

    FSM_STANDBY = 33
    FSM_FAULTS = {4: "EmergencyStopHandling", 5: "EmergencyStop", 9: "SafetyGuardErrorHandling",
                  10: "SafetyGuardError", 20: "RobotOutofSafeSpace", 21: "RobotCollisionStop", 22: "Error"}

    def wait_until_ready(self, timeout_s: float = 10.0, poll_interval_s: float = 0.05):
        """Blocks until the controller is back in StandBy (FSM 33) -- the
        only state that accepts a new motion command. Needed right after
        stop(): HRIF_GrpStop returns immediately while the robot is still
        decelerating (FSM 27 RobotStopping), and a MoveL sent then is
        rejected with code 20018 "prohibited in the current robot state"
        (confirmed on real hardware). Also covers a pendant jog that hasn't
        finished yet (26 LongJogMoving / 25 Moving). Raises ElfinError on a
        fault state, on Disable (24, servos off) or on timeout."""
        deadline = time.monotonic() + timeout_s
        fsm = self._read_fsm()
        while time.monotonic() < deadline:
            fsm = self._read_fsm()
            if fsm == self.FSM_STANDBY:
                return
            if fsm in self.FSM_FAULTS:
                raise ElfinError(f"Robot is in fault state {fsm} ({self.FSM_FAULTS[fsm]}) -- clear it from the pendant")
            if fsm == 24:
                raise ElfinError("Robot is disabled (FSM 24) -- servos are off, enable it from the pendant")
            time.sleep(poll_interval_s)
        raise ElfinError(f"Robot did not return to StandBy within {timeout_s:.0f}s (FSM={fsm})")

    def stop(self):
        """Hard stop (HRIF_GrpStop) -- call on any safety violation."""
        self._servo_phase = None
        self.cps.HRIF_GrpStop(self.box_id, self.rbt_id)  # best-effort; don't raise from a stop() call
