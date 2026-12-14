"""Simulated E10-L envelope against the part, table and pedestal. Units: mm.

Dimensions bound the schematic viewer, not a measured robot. The base is bolted
to the table. The shoulder housing and the first 200 mm of the upper arm meet
the pedestal by design. Only that attachment is exempt from the pedestal test.
"""
import numpy as np
import open3d as o3d

from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.processes.paint import collide


def pedestal(points):
    """Distance to a union of two capped cylinders, negative inside."""
    rho = np.linalg.norm(points[..., :2], axis=-1)
    z = points[..., 2]

    def cylinder(r, height):
        x, y = rho-r, np.abs(z-height/2)-height/2
        return np.hypot(np.maximum(x, 0), np.maximum(y, 0)) + np.minimum(np.maximum(x, y), 0)

    return np.minimum(cylinder(151, 18), cylinder(111, 248))


def check(poses, scene, shift, fit):
    """Check all IK samples including approach and withdrawal. Same poses as the player."""
    poses = np.asarray(poses, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 12 or not len(poses) or not np.isfinite(poses).all():
        raise ValueError("Нет полной записи положений звеньев")
    elbow, wrist, flange, fan = np.split(poses, 4, axis=1)
    shoulder = np.broadcast_to([0., 0., kin.D1], elbow.shape)
    limits = {"table": collide.TABLE_GAP_MM, "part": collide.PART_GAP_MM, "base": collide.PART_GAP_MM}
    nearest = {}

    def record(obstacle, link, gap):
        i = int(np.argmin(gap))
        value = float(gap.flat[i])
        if not np.isfinite(value):
            raise ValueError("Не удалось вычислить зазор звена")
        if obstacle not in nearest or value < nearest[obstacle][0]:
            nearest[obstacle] = (value, link, i // gap.shape[1])

    # The inflated spheres cover the straight capsule between adjacent samples.
    def capsule(name, a, b, radius, skip=0):
        length = np.linalg.norm(b-a, axis=1).max()
        n = int(np.ceil(length/20))
        t = np.linspace(0, 1, n+1)
        p = a[:, None] + t[None, :, None]*(b-a)[:, None]
        r = np.hypot(radius, length/(2*max(n, 1)))
        record("table", name, p[..., 2]-r)
        distance = scene.compute_signed_distance(o3d.core.Tensor((p-shift).astype(np.float32))).numpy()
        record("part", name, distance-r)
        if skip is not None:
            record("base", name, pedestal(p[:, t*length >= skip-1e-6])-r)

    capsule("Плечевой сустав", shoulder, shoulder, 145, None)
    capsule("Плечо", shoulder, elbow, 70, 200)
    capsule("Локоть", elbow, elbow, 125)
    capsule("Предплечье", elbow, wrist, 58)
    capsule("Запястье", wrist, wrist, 95)
    capsule("Фланец", wrist, flange, 55)
    # Tool and camera vs. pedestal. Their part/table check is in _verify_geometry.
    axis = (flange-wrist)/kin.D6
    rotation = np.stack((fan, np.cross(axis, fan), axis), axis=-1)
    centres = np.einsum("kij,nj->kni", rotation, fit.body.pts) + flange[:, None]
    record("base", "Оснастка", pedestal(centres)-fit.body.r)
    # Stationary base vs. part, including the flange bolted to the table.
    for radius, height in ((151, 18), (111, 248)):
        z = np.linspace(0, height, int(np.ceil(height/10))+1)
        p = np.zeros((len(z), 3))
        p[:, 2] = z
        dist = scene.compute_signed_distance(o3d.core.Tensor((p-shift).astype(np.float32))).numpy()
        record("part", "Основание", (dist-np.hypot(radius, 5))[None])
    gaps = {k: dict(mm=round(v, 2), link=name, frame=i, limit=limits[k], ok=bool(v >= limits[k]))
            for k, (v, name, i) in nearest.items()}
    return dict(ok=all(g["ok"] for g in gaps.values()), samples=len(poses), gaps=gaps)
