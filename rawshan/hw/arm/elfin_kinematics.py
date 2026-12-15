"""Kinematics of OUR arm, the Huayan (Han's Robot) Elfin E10-L -- forward and inverse, joint limits,
singularities. Used by the station simulation (rawshan/station/sim) in place of the controller's own
HRIF_GetForwardKin / HRIF_GetInverseKin; the robot itself always uses the controller.

Which model: the controller names itself E10-L (PROJECT_LOG 2026-11-23, ik_probe; README said E12 --
the controller is what counts). Spec: reach 1300 mm, payload 8 kg, 45 kg.

Geometry -- Huayan's own ROS description, hans-robot/elfin_robot, branch melodic,
elfin_description/urdf/elfin10_l.urdf.xacro (https://github.com/hans-robot/elfin_robot):
    base -> J2 axis       260 mm up              (joint2 origin z 0.26)
    J2 -> J3 (upper arm)  600 mm                 (joint3 origin y 0.6)
    J3 -> wrist centre    700 mm (forearm)       (joint5 origin z 0.7)
    wrist centre -> flange 168 mm                (elfin_end_joint z 0.168)
No side offsets: J4, J5, J6 cross in one point (a spherical wrist), J2 and J3 are parallel -- so the IK is
closed-form, up to 8 solutions (shoulder left/right x elbow up/down x wrist flip). 600 + 700 = 1300 mm from
the shoulder to the wrist centre = the spec's reach. All joints zero = the arm straight up, the flange at
z = 1728 mm looking up (+Z), a wrist singularity (J4 and J6 on one line).

The chain below is the URDF's, joint for joint (same zero, same positive direction): the ROS driver passes
these angles to the controller as they are. NOT checked against our controller's own FK yet -- run
experiments/elfin/kin_check.py (the arm does not move) to compare; until then a few degrees on J6 (the
flange's zero turn) and the sign conventions are the open questions.

Joint limits, deg -- what OUR controller reports (HRIF_ReadMaxRange, 2026-11-23): J1/J4/J6 +-360, J2 +-135,
J3 +-153, J5 +-180. The URDF says narrower (J1/J4/J6 +-180, J2 +-134.6, J3 +-149.5, J5 +-146.7): the URDF's
are ROS's own safety margins, the controller's are what it actually refuses on.

Singularities (where the controller stops a MoveL with 49503 -- PROJECT_LOG 2026-11-23 / 11-27):
    wrist     J5 = 0: J4 and J6 on one line;
    elbow     J3 = 0: the arm straight, at the edge of its reach;
    shoulder  the wrist centre on the J1 axis.
singularity() gives how far a joint set is from each, in the units the station's checks use.

Poses: [x, y, z (mm), rx, ry, rz (deg)] in the base frame, fixed axes X then Y then Z (R = Rz Ry Rx) -- the
controller's convention (rawshan.calib.collect.rpy_to_R). tcp: [x, y, z, rx, ry, rz] of the tool on the
flange, like the controller's TCP (zeros = the flange).
"""
import math

import numpy as np

MODEL = "Elfin E10-L"
SOURCE = ("hans-robot/elfin_robot (branch melodic), elfin_description/urdf/elfin10_l.urdf.xacro -- "
          "https://github.com/hans-robot/elfin_robot")

D1 = 260.0          # base -> shoulder (J2), mm
A2 = 600.0          # upper arm J2 -> J3
D4 = 700.0          # forearm J3 -> wrist centre
D6 = 168.0          # wrist centre -> flange

# the controller's limits (HRIF_ReadMaxRange on our robot, 2026-11-23), deg
JOINT_MIN = (-360.0, -135.0, -153.0, -360.0, -180.0, -360.0)
JOINT_MAX = (360.0, 135.0, 153.0, 360.0, 180.0, 360.0)
# the URDF's, rad -> deg (for reference only)
URDF_MIN = (-179.9, -134.6, -149.5, -179.9, -146.7, -179.9)
URDF_MAX = (179.9, 134.6, 149.5, 179.9, 146.7, 179.9)

# the URDF chain: (origin xyz in m, origin rpy in rad) of joints 1..6, each turning about its own z. The URDF
# writes the right angles rounded (1.5708, 3.1416, 1.570797); here they are exact -- the closed-form IK needs
# the axes truly square (the rounding moves the flange by < 0.05 mm)
_H, _P = math.pi / 2, math.pi
_URDF_JOINTS = (((0.0, 0.0, 0.0), (_H, 0.0, 0.0)),
                ((0.0, 0.0, 0.26), (_H, 0.0, 0.0)),
                ((0.0, 0.6, 0.0), (_P, 0.0, _H)),
                ((0.0, 0.0, 0.0), (_H, 0.0, _H)),
                ((0.0, 0.0, 0.7), (-_H, 0.0, 0.0)),
                ((0.0, 0.0, 0.0), (_H, 0.0, 0.0)))
_URDF_BASE_RPY = (_H, _P, _P)                                  # elfin_base_link -> elfin_base
_URDF_END_Z = 0.168                                            # link6 -> elfin_end_link


# --- rotations ---------------------------------------------------------------------------------------------
def _rpy_rad(r, p, y):
    """URDF rpy (rad): R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rpy_to_R(rx, ry, rz):
    """The controller's Rx/Ry/Rz (deg) -> rotation matrix, R = Rz Ry Rx (as rawshan.calib.collect)."""
    return _rpy_rad(*np.radians([rx, ry, rz]))


def R_to_rpy(R):
    """Inverse of rpy_to_R: (rx, ry, rz) deg (as rawshan.calib.to_base.R_to_rpy)."""
    R = np.asarray(R, dtype=float)
    ry = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0]))))
    if math.hypot(R[0, 0], R[1, 0]) < 1e-9:                    # ry = +-90: only rz -+ rx is defined -- rx = 0
        return [0.0, ry, math.degrees(math.atan2(-R[0, 1], R[1, 1]))]
    rx = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    rz = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return [rx, ry, rz]


def pose_to_T(pose):
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*pose[3:6])
    T[:3, 3] = pose[:3]
    return T


def T_to_pose(T):
    return [float(v) for v in T[:3, 3]] + R_to_rpy(T[:3, :3])


def _origin(xyz_m, rpy):
    T = np.eye(4)
    T[:3, :3] = _rpy_rad(*rpy)
    T[:3, 3] = np.asarray(xyz_m, dtype=float) * 1000.0
    return T


def _Rz(q):
    T = np.eye(4)
    c, s = math.cos(q), math.sin(q)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


_BASE = _origin((0, 0, 0), _URDF_BASE_RPY)
_ORIGINS = [_origin(x, r) for x, r in _URDF_JOINTS]
_END = _origin((0, 0, _URDF_END_Z), (0, 0, 0))


# --- forward -----------------------------------------------------------------------------------------------
def joint_frames(q_deg):
    """The frame of each joint (4x4, base, mm) with joints q (deg): frames[i][:3, 2] = joint i+1's axis,
    frames[i][:3, 3] = a point on it; frames[6] = the flange."""
    M = _BASE.copy()
    out = []
    for O, q in zip(_ORIGINS, q_deg):
        M = M @ O @ _Rz(math.radians(q))
        out.append(M.copy())
    out.append(M @ _END)
    return out


def fk_T(q_deg, tcp=None):
    """The flange (or tcp on it) as 4x4 in the base frame, mm."""
    T = joint_frames(q_deg)[6]
    return T if tcp is None or not any(tcp) else T @ pose_to_T(tcp)


def fk(q_deg, tcp=None):
    """[x, y, z, rx, ry, rz] (mm, deg) of the flange (or tcp) with joints q (deg)."""
    return T_to_pose(fk_T(q_deg, tcp))


# --- inverse -----------------------------------------------------------------------------------------------
def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik_all(pose, tcp=None, q4_hint=0.0, q6_hint=0.0):
    """All solutions (deg, each joint in -180..180) for the flange / tcp at pose -- up to 8; [] when the
    wrist centre is out of reach. At a wrist singularity (J5 = 0) J4 is taken = q4_hint (deg)."""
    T = pose_to_T(pose)
    if tcp is not None and any(tcp):
        T = T @ np.linalg.inv(pose_to_T(tcp))
    R, p = T[:3, :3], T[:3, 3]
    w = p - D6 * R[:, 2]                                       # wrist centre
    rho = math.hypot(w[0], w[1])
    zs = w[2] - D1
    out = []
    for shoulder in (1, -1):                                   # the arm's plane faces the wrist or away
        if rho < 1e-6:
            q1 = math.radians(q4_hint) * 0.0                   # wrist on the J1 axis: any J1 -- keep 0
        else:
            q1 = math.atan2(w[1], w[0]) + (0.0 if shoulder == 1 else math.pi)
        x = rho * shoulder
        D2 = x * x + zs * zs
        c3 = (D2 - A2 * A2 - D4 * D4) / (2 * A2 * D4)
        if c3 > 1 + 1e-9 or c3 < -1 - 1e-9:
            continue
        c3 = max(-1.0, min(1.0, c3))
        for elbow in (1, -1):
            q3 = elbow * math.acos(c3)
            # in the arm's plane: x = -A2 sin q2 + D4 sin(q3 - q2), z = A2 cos q2 + D4 cos(q3 - q2)
            phi = math.atan2(x, zs) - math.atan2(D4 * math.sin(q3), A2 + D4 * math.cos(q3))
            q2 = -phi
            # The first three URDF rotations up to the J4 axis reduce to Rz(q1) Ry(q3-q2).
            # The spherical wrist is Rz(q4) Ry(q5) Rz(q6) in this frame. Decompose once per
            # elbow instead of rebuilding all seven joint frames for each possible wrist flip.
            W = _rpy_rad(0., q3 - q2, q1).T @ R
            sin5 = math.hypot(W[0, 2], W[1, 2])
            if sin5 < 1e-9:
                q4 = math.radians(q4_hint)
                q5 = 0. if W[2, 2] >= 0 else math.pi
                axis = _rpy_rad(0., q5, q4).T @ W[:, 0]
                wrists = [(q4, q5, math.atan2(axis[1], axis[0]))]
            else:
                q4 = math.atan2(W[1, 2], W[0, 2])
                q5 = math.atan2(sin5, W[2, 2])
                q6 = math.atan2(W[2, 1], -W[2, 0])
                wrists = [(q4, q5, q6), (q4 + math.pi, -q5, q6 + math.pi)]
            for wrist in wrists:
                out.append([math.degrees(_wrap(v)) for v in (q1, q2, q3, *wrist)])
    return out


def _closest_turn(v, seed, lo, hi):
    """v +- 360 k nearest to seed, inside [lo, hi]; None if no turn of it fits."""
    best = None
    for k in (-2, -1, 0, 1, 2):
        c = v + 360.0 * k
        if lo - 1e-6 <= c <= hi + 1e-6 and (best is None or abs(c - seed) < abs(best - seed)):
            best = c
    return best


def ik(pose, seed_deg, tcp=None, limits=None):
    """Joints (deg) on the branch nearest seed_deg that put the flange / tcp at pose and are inside the
    limits (lo[6], hi[6]); None = no such solution -- like the controller's HRIF_GetInverseKin (20031)."""
    lo, hi = limits if limits is not None else (JOINT_MIN, JOINT_MAX)
    seed = [float(v) for v in seed_deg[:6]]
    best, best_d = None, math.inf
    for q in ik_all(pose, tcp, q4_hint=seed[3], q6_hint=seed[5]):
        cand = []
        for i in range(6):
            c = _closest_turn(q[i], seed[i], lo[i], hi[i])
            if c is None:
                break
            cand.append(c)
        else:
            d = sum((a - b) ** 2 for a, b in zip(cand, seed))
            if d < best_d:
                best, best_d = cand, d
    return None if best is None else tuple(best)


# --- singularities ---------------------------------------------------------------------------------------
def singularity(q_deg):
    """How far joints q are from each singularity: dict(wrist=|J5| folded to 0..90 deg,
    elbow=|J3| folded to 0..90 deg, shoulder=mm from the wrist centre to the J1 axis)."""
    q = [float(v) for v in q_deg]
    F = joint_frames(q)
    wc = F[4][:3, 3]

    def fold(a):
        a = abs(_wrap(math.radians(a)))
        return math.degrees(min(a, math.pi - a))
    return dict(wrist=fold(q[4]), elbow=fold(q[2]), shoulder=float(math.hypot(wc[0], wc[1])))


def within_limits(q_deg, limits=None, margin_deg=0.0):
    lo, hi = limits if limits is not None else (JOINT_MIN, JOINT_MAX)
    return all(l + margin_deg <= v <= h - margin_deg for v, l, h in zip(q_deg, lo, hi))
