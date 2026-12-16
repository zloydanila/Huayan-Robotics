"""Synthetic Ferret and operator for servo_cycle_sim. No hardware backend or camera SDK."""
import math
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from rawshan.calib.to_base import calibration
from rawshan.processes.milling import guided, scan_map, surface_camera, ucs as U
from rawshan.station.sim.arm import SimArm


SCENES = ("reference", "foam", "foam_gap", "wave", "bow", "seam", "flat", "pit", "hole", "bad_calibration")


def scan_and_touch(m, clock, tmp, log, *, scene="reference", adaptive=0, seed=16, verify=0):
    """Run panel commands against a surface with known twist and a smooth 0.6 mm bump."""
    if scene not in SCENES:
        raise ValueError(scene)
    arm = m.arm
    if not isinstance(arm, SimArm):
        raise TypeError("Only SimArm is supported")
    owner = 42

    def cmd(action, **kw):
        m.command("surface_" + action, rev=m.surface_rev, **kw)

    cmd("mode", mode="scan")
    s = m.survey
    lo, hi = s.prog_lo, s.prog_hi
    center = (lo + hi) / 2
    twist = m.twist

    def actual(x, y):
        z = 0.
        if twist is not None:
            u, v = twist._uv(x, y)
            z = twist._k * np.clip(u, 0, twist._umax) * np.clip(v, 0, twist._vmax)
        dx, dy = x-center[0], y-center[1]
        if scene == "flat":
            return 0*x
        # Outside the interior, taper the extra relief to the four taught contacts.
        # Otherwise a synthetic surface can contradict its own reference points.
        taper = 1.
        if scene in ("wave", "bow", "seam", "pit"):
            for q in s.corners:
                if q is not None:
                    taper = np.minimum(taper, ((x-q[0])**2+(y-q[1])**2)/2500)
            taper = taper**2 * (3-2*taper)
        if scene == "wave":
            return z + taper*.35*np.sin(dx/15)*np.sin(dy/19)
        if scene == "bow":
            return z + taper*.85*np.exp(-(dx**2+dy**2)/12000)
        if scene == "seam":
            return z + taper*.3*np.tanh(dx/4)
        if scene == "pit":
            return z - taper*.65*np.exp(-((dx-30)**2+(dy+15)**2)/220)
        return z + .6 * np.exp(-((x - center[0])**2 + (y - center[1])**2) / 1800.)

    cal = calibration()
    rng = np.random.default_rng(seed)
    intr = SimpleNamespace(width=640, height=400, fx=478., fy=478., cx=320., cy=200.)
    v, u = np.indices((intr.height, intr.width))
    rays = np.stack(((u-intr.cx)/intr.fx, (v-intr.cy)/intr.fy, np.ones_like(u)), axis=-1)

    def capture(ucs, pose, cancel):
        transform = surface_camera.transform_for(ucs, pose, cal)
        ray = rays @ transform[:3, :3].T
        origin = transform[:3, 3] - s.offset
        depth = -origin[2] / ray[:, :, 2]
        for _ in range(4):
            x = origin[0] + depth * ray[:, :, 0]
            y = origin[1] + depth * ray[:, :, 1]
            # A common registration tilt, small per-view bias and independent measurement noise.
            z = actual(x, y) + .002*x - .001*y + .1*math.sin(s.views)
            depth = (z - origin[2]) / ray[:, :, 2]
        if scene == "reference":
            depth += rng.normal(0, .05, depth.shape)
        else:
            # Synthetic radial noise, local common bias, calibration drift, missing and outlying pixels.
            radial = ((u-intr.cx)/intr.cx)**2 + ((v-intr.cy)/intr.cy)**2
            bias = .16*np.exp(-((x-center[0]+50)**2 + (y-center[1]+70)**2)/3000.)
            depth += bias + rng.normal(0, .09 + .08*radial, depth.shape)
            depth = np.round(depth*20)/20
            depth[rng.random(depth.shape) < .001] += 3
            depth[rng.random(depth.shape) < .08 + .04*radial] = 0
            # Same fixture as foam, but a temporary loss of depth until a real
            # supplementary tour starts. A permanent hole remains a refusal case.
            if scene == "foam_gap" and not s.extra_rounds:
                depth[(x-center[0])**2 + (y-center[1])**2 < 15**2] = 0
            if scene == "hole":
                depth[(x-center[0])**2 + (y-center[1])**2 < 48**2] = 0
            transform = transform.copy()
            transform[:3, 3] += [.25, -.15, 1.5*s.views if scene == "bad_calibration" else .08]
        return surface_camera.Shot(depth.astype(np.float32), intr, transform, b"")

    def tick():
        if m.guide:
            m.guide.heartbeat(owner)
        if m.scanning:
            time.sleep(.002)
        clock.sleep(.05)
        m.tick()

    def walk():
        for _ in range(30000):
            if not m.guide or m.guide.phase == "wait":
                return
            tick()
        raise RuntimeError("Обход превысил время симуляции")

    def contacts(count, kind):
        cmd("start", owner=owner)
        for k in range(count):
            walk()
            if not m.guide or m.guide.index != k:
                raise RuntimeError(m.surface_notice or "Нет ожидания контрольной точки")
            x, y, z = U.to_ucs(m.ucs, arm.p[:3])
            height = float(actual(x, y))
            # Only the test operator knows the true height. Release when the simulated
            # hand reaches it. No contact detector is assumed on a real arm.
            rev = m.surface_rev
            cmd("hold", owner=owner, dir="z-", speed=10)
            duration = (z - height) / 10
            while duration > .1:
                clock.sleep(.1)
                m.guide.heartbeat(owner)
                m.tick()
                m.command("surface_hold", owner=owner, rev=rev, dir="z-", speed=10)
                duration -= .1
            clock.sleep(duration)
            cmd("release", owner=owner)
            m.tick()
            walk()
            cmd("next", owner=owner)
            log(f"СИМ {kind} {k+1}/{count}, X {x:.2f} Y {y:.2f} Z {height:.3f}")
        walk()

    # The simulated operator places the camera over the drawing before starting the survey.
    rpy = s.cut_rpy
    base = (*U.from_ucs(m.ucs, (*center, 130.)), *rpy)
    t = surface_camera.transform_for(m.ucs, base, cal)
    o, axis = t[:3, 3] - s.offset, t[:3, 2]
    look = (o - axis * o[2] / axis[2])[:2]
    xy = center + (center - look)
    arm.p[:] = (*U.from_ucs(m.ucs, (*xy, 130.)), *rpy)
    arm.q = list(arm.inverse_kin(arm.p, arm.q))
    with patch.object(scan_map, "OUT", tmp), patch.object(guided, "time", clock), \
            patch.object(scan_map, "time", clock), patch.object(surface_camera, "capture", capture):
        tick()
        cmd("plan", clearance=20)
        cmd("start", owner=owner)
        walk()
        tick()
        first_views = s.views
        first_quality = dict(s.quality)
        # Each rescan must be offered by the planner. Never bypass a blocked map.
        while s.quality["can_rescan"] and not m.guide:
            before = s.views
            cmd("rescan", clearance=20)
            cmd("start", owner=owner)
            walk()
            tick()
            if s.views <= before:
                raise RuntimeError(m.surface_notice or s.error or "Нет кадров досъёмки")
            log(f"СИМ досъёмка, добавлено {s.views - before} кадров")
        if not s.can_control or m.guide:
            raise RuntimeError(m.surface_notice or s.error or "Скан не завершён")
        log(f"СИМ Ferret, кадров {s.views}. {s.error or 'Обход завершён'}")
        if adaptive:
            cmd("adaptive", clearance=20, count=adaptive)
        else:
            cmd("control", clearance=20)
        contacts(adaptive or 5, "касание")
        if s.error or len(s.control) != (adaptive or 5):
            raise RuntimeError(m.surface_notice or s.error or "Не завершены касания")
        if verify:
            fitted = tuple(map(tuple, s.control))
            cmd("verify", clearance=20, count=verify)
            contacts(verify, "независимое касание")
            if s.error or not s.verification or not s.verification["passed"] or m.guide:
                raise RuntimeError(s.error or m.surface_notice or "Контроль высоты не завершён")
            if tuple(map(tuple, s.control)) != fitted:
                raise AssertionError("Проверочные точки изменили набор касаний подгонки")
        cmd("apply", reset_z=1)
        errors = np.array([s.grid(x, y) for x, y in s.path]) - actual(*s.path.T)
        result = dict(frames=s.views, controls=len(s.control), coverage=s.result["cover"],
                      loo=s.result["loo"], path_samples=len(errors),
                      max_z_error=float(abs(errors).max()), rms_z_error=float(np.mean(errors**2)**.5))
        result.update(initial_frames=first_views, extra_frames=s.views-first_views,
                      initial_missing=first_quality["weak"], missing=s.quality["weak"],
                      path_nodes=s.quality["path_nodes"], measured=s.quality["measured"],
                      edge_missing=s.quality["edge_missing"], verification=s.verification)
        if adaptive or scene != "reference":
            result.update(scene=scene, seed=seed, contacts=s.control, adaptive=adaptive,
                          p95_z_error=float(np.percentile(abs(errors),95)))
        log(f"СИМ карта Z {result}")
        return result
