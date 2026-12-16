"""Reproducible hole and independent measurements. No service state, files or robot."""
from types import SimpleNamespace

import numpy as np

from rawshan.processes.milling import gcode, scan_map as SM


def surface_example(program=None):
    """Feed synthetic height samples to the actual planner, solver and verification."""
    prog = program or gcode.parse("G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X120\nY80\nX0\nY0\nX120 Y80\nG0 Z5\nM30")
    lo, hi = prog.bounds()
    width, height = hi[:2]
    corners = [[x, y, 0.] for y in (0., height) for x in (0., width)]
    s = SM.ScanSurvey(prog, "example", [0.]*3, corners, [0.]*6, [0.]*3, np.zeros(3))
    X, Y = np.meshgrid(s.xe, s.ye)
    rng = np.random.default_rng(16)

    def truth(x, y):
        return float(.5 * np.sin(x*np.pi/width) * np.sin(2*y*np.pi/height))

    # Height samples at the grid nodes. A small calibration tilt is common to all frames.
    model = .5*np.sin(X*np.pi/width)*np.sin(2*Y*np.pi/height)
    s.start_pose = [width/2, height/2, 150., 0., 0., 0.]
    half = np.minimum([100., 80.], [width*.4, height*.46])
    s.fp = (np.array(s.start_pose[:2])-half, np.array(s.start_pose[:2])+half)

    def observe(x, y, gap):
        valid = (np.abs(X-x) <= half[0]) & (np.abs(Y-y) <= half[1])
        if gap:
            valid &= np.hypot(X-width*.48, Y-height*.48) > 13.
        readings = model + .001*X - .0005*Y + rng.normal(0, .012, X.shape) + rng.normal(0, .03)
        s.H.append(np.where(valid, readings, np.nan))
        s.shots.append(SimpleNamespace(info="Учебная поверхность"))
        s.poses.append([x, y, *s.start_pose[2:]])

    observe(*s.start_pose[:2], True)
    for _, (x, y, z) in s.plan_stops():
        observe(x, y, True)
    s.solve()
    before = s.snapshot()
    for _, (x, y, z) in s.plan_stops(rescan=True):
        observe(x, y, False)
    s.solve()
    if s.error:
        raise RuntimeError(s.error)
    s.control = [[x, y, truth(x, y)] for x, y in SM.control_targets(s)]
    s.solve()
    if s.error:
        raise RuntimeError(s.error)
    s.verify([[x, y, truth(x, y)] for x, y in SM.verify_targets(s)])
    return dict(example=True, before=before, after=s.snapshot(), band=s.band.tolist())
