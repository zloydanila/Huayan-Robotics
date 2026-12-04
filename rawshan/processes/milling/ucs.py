"""UCS math (no robot): a user coordinate system = a pose [x, y, z, rx, ry, rz] (mm, degrees) of the
part's frame in the robot base, the same convention as the Elfin controller: R = Rz(rz) * Ry(ry) * Rx(rx)
(fixed XYZ), the columns of R are the UCS axes X / Y / Z expressed in the base.

3-point plane, the usual teach order (also on the pendant):
  p1 -- the origin (e.g. a corner of the part),
  p2 -- a point along +X from it (along an edge),
  p3 -- any point on the +Y side of that edge, in the same plane.
Z = X x (p3 - p1), so it comes out of the plane towards the side from which X turns into Y
counter-clockwise; for a part lying on a table with p1->p2->p3 counter-clockwise seen from above, Z is up.
"""
import math

import numpy as np

MIN_SPAN_MM = 30.0          # points closer than this: the plane is too uncertain
MIN_ANGLE_DEG = 10.0        # p3 almost on the p1-p2 line: same


class UcsError(ValueError):
    pass


def rot(rx, ry, rz):
    """Rotation matrix for Elfin angles (degrees)."""
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    rx_ = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]])
    ry_ = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]])
    rz_ = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]])
    return rz_ @ ry_ @ rx_


def rpy(r):
    """Elfin angles (rx, ry, rz) in degrees from a rotation matrix (inverse of rot())."""
    r = np.asarray(r, float)
    ry = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(math.cos(ry)) > 1e-9:
        rx = math.atan2(r[2, 1], r[2, 2])
        rz = math.atan2(r[1, 0], r[0, 0])
    else:                                  # gimbal lock: put everything into rz
        rx = 0.0
        rz = math.atan2(-r[0, 1], r[1, 1])
    return tuple(math.degrees(v) for v in (rx, ry, rz))


def from_3_points(p1, p2, p3):
    """UCS pose [x, y, z, rx, ry, rz] from three taught points (see the module docstring)."""
    p1, p2, p3 = (np.asarray(p[:3], float) for p in (p1, p2, p3))
    vx, v3 = p2 - p1, p3 - p1
    if np.linalg.norm(vx) < MIN_SPAN_MM:
        raise UcsError(f"точки 1 и 2 ближе {MIN_SPAN_MM:.0f} мм -- разнесите их вдоль края")
    if np.linalg.norm(v3) < MIN_SPAN_MM:
        raise UcsError(f"точки 1 и 3 ближе {MIN_SPAN_MM:.0f} мм -- отведите точку 3 дальше")
    cosang = abs(float(vx @ v3)) / (np.linalg.norm(vx) * np.linalg.norm(v3))
    if math.degrees(math.acos(min(1.0, cosang))) < MIN_ANGLE_DEG:
        raise UcsError("точка 3 почти на линии 1-2 -- возьмите её в стороне от края")
    x = vx / np.linalg.norm(vx)
    z = np.cross(x, v3)
    z /= np.linalg.norm(z)
    y = np.cross(z, x)
    r = np.column_stack([x, y, z])
    return [*p1.tolist(), *rpy(r)]


def to_ucs(ucs, p_base):
    """A base point (x, y, z) -> its coordinates in the UCS."""
    r = rot(*ucs[3:6])
    return (r.T @ (np.asarray(p_base[:3], float) - np.asarray(ucs[:3], float))).tolist()


def from_ucs(ucs, p_ucs):
    """A UCS point (x, y, z) -> base coordinates."""
    r = rot(*ucs[3:6])
    return (np.asarray(ucs[:3], float) + r @ np.asarray(p_ucs[:3], float)).tolist()


def axis_angle_deg(ucs_a, ucs_b):
    """How far apart two UCS orientations are, degrees (to compare ours with the controller's)."""
    d = rot(*ucs_a[3:6]).T @ rot(*ucs_b[3:6])
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(d) - 1) / 2))))


def face_tool(ucs, tool_dir):
    """Make the UCS Z point OUT of the material, towards the tool: against `tool_dir` (the direction the
    tool points, e.g. the flange's Z). Three points give Z by the right-hand rule of their order; taken
    the other way round it points into the part, and G-code's "Z5 = above the part" would drive into it.
    Flips by 180 deg about X (X stays along p1 -> p2, Y and Z turn over). -> (ucs, flipped)."""
    r = rot(*ucs[3:6])
    if float(r[:, 2] @ np.asarray(tool_dir, float)) <= 0:
        return list(ucs), False
    return [*ucs[:3], *rpy(r @ np.diag([1.0, -1.0, -1.0]))], True

