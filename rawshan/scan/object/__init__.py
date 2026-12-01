"""Scanning an OBJECT from all sides by itself (a car part on a table now, a whole car later).

Unlike the wall scan (rawshan/scan/: a grid over a plane, two corners from the operator) the robot decides
where to look: every frame goes into a 3D model, the model says what is still unseen (the frontier), the
next view is the one that sees most of it and that the arm can reach safely. When the top of a part ends
the frontier runs down its sides and the views turn towards them.

    geometry.py  camera <-> flange (hand-eye), look-at, rays, depth -> points
    table.py     the table plane (taught once: "Запомнить стол")
    voxels.py    what is known about the space: unknown / looked-at-nothing / free / part / table, frontier
    model.py     frames into the robot base (robot pose + hand-eye, ICP refine), the merged cloud
    planner.py   next best view + safety of poses and moves (work volume, table, part, its column)
    job.py       the station's job: capture -> think -> IK check -> move, search for the part, save
    store.py     files: data/objects/<time>/ (shots, model.ply, preview.png, result.json)
    stands.py    several robot places around a big object (a car) -- the shape for later, not used yet
    sim.py       a simulated table + part + camera for tests and offline tries

Shared by the processes (paint now, milling maybe): the station runs the job for a process with
Process.uses_object_scan. Reused from the rest of the package: hand-eye and pose conventions (calib),
the capture pipeline (scan/capture: frame grab + processing in worker processes), the route check
through the controller's IK (motion/arm_route, through the station).
"""
