"""Simulation of the station: the whole RawshanService (panel, jobs, checks, STOP, heartbeat) on a PC with
NO robot and NO camera. Only the hardware is replaced:

    arm.py      SimArm      -- the Elfin: SpeedL / MoveL / MoveJ / the MoveL+MoveC queue / ServoEsJ / box DO
    camera.py   SimCamera   -- the Ferret: a depth + colour picture rendered from where the arm holds it
    world.py    SimScene    -- what it looks at: a plaster wall, or a part (box / hood / step / panel) on a table
    SimQuickLink (here)     -- the tool lock on the arm's RS485

Switched on ONLY explicitly:  apps/web/server.py --sim [wall|box|hood|step|panel]  (sets RAWSHAN_SIM before
anything is imported) or RawshanService(sim="wall") in tests. Then rawshan.core.paths keeps everything the
simulation writes or learns in data/sim/ (its own calib/, runs/, objects/...) -- the robot's own scans and
calibrations are never touched. With no flag nothing here is imported and the robot code runs as always.

What it is NOT: the Elfin's kinematics (IK = a reach sphere, no singularities, no real joint limits), its
dynamics (constant speed, no blending), the Ferret's real noise and phantoms, the tool's physics (the valve
is a bit in io_log, no paint). Those are checked only on the robot.
"""
import os

from rawshan.station.sim.world import SCENES, make_scene  # noqa: F401

REACH_MM = 1300.0          # the simulated arm reaches this far from its base (the IK says no beyond); the
                           # real Elfin model's reach is not in the repo -- 1.3 m is a guess, not a spec


class SimQuickLink:
    """QuickLink's face for the station (lock / unlock / is_locked / read_status), always works."""

    def __init__(self, on_change=None):
        self.locked = self.powered = False
        self.on_change = on_change

    def lock(self):
        self.locked = self.powered = True
        if self.on_change:
            self.on_change("СИМ: QuickLink -- замок закрыт")

    def unlock(self):
        self.locked = self.powered = False
        if self.on_change:
            self.on_change("СИМ: QuickLink -- замок открыт")

    def is_locked(self):
        return self.locked

    def is_powered(self):
        return self.powered

    def read_status(self):
        from rawshan.hw.tool.quicklink import QuickLinkStatus
        return QuickLinkStatus(locked=self.locked, powered=self.powered, temperature_c=30)


def start_pose(scene, T_flange_depth):
    """The flange pose that puts the camera at the scene's start, looking at its surface."""
    import numpy as np
    from rawshan.scan.object.geometry import flange_pose_for, look_at
    if scene.name == "wall":
        T = look_at(scene.start_cam, scene.look_at, x_hint=np.array([0.0, -1.0, 0.0]))   # image right = -Y
    else:
        T = look_at(scene.start_cam, scene.look_at)
    return flange_pose_for(T, T_flange_depth)


def make_hardware(scene_name: str, msg=None):
    """(arm, camera, quicklink) of a simulated station with the scene scene_name. msg(text): where the
    simulated IO switches are reported (the station's messages)."""
    from rawshan.station.sim.arm import SimArm
    from rawshan.station.sim.camera import SimCamera, flange_depth_or_default
    scene = make_scene(scene_name)
    X = flange_depth_or_default()
    arm = SimArm(start_pose=start_pose(scene, X), on_io=msg)
    arm.REACH_MM = REACH_MM
    cam = SimCamera(arm, scene, X)
    return arm, cam, SimQuickLink(msg)


def scene_from_env() -> str:
    """The scene named by RAWSHAN_SIM ("" = not a simulation)."""
    return os.environ.get("RAWSHAN_SIM", "").strip()
