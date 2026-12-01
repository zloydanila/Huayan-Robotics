"""A big object (a whole car) the arm cannot cover from one place: several STANDS of the robot.

Not used yet -- this fixes the shape of the code for when the robot moves around a car (on a cart / an
AGV, or the operator moves it):

  * WORLD frame = the object's own frame (the first stand's base at the start). The model (cloud + voxel
    grid) lives in the world frame; each stand has T_world_base. On one stand (a part on a table) world =
    base and nothing here is needed.
  * After a move the robot does not know T_world_base: it looks at the already scanned object from the
    new place (2-3 frames) and finds them on the model -- what rawshan/scan/relocalize.py does for walls
    (search on a heightmap); for a 3D object: global registration (FPFH + RANSAC) then ICP on the model.
  * The planner works in the world frame and asks IK through the current stand (pose_world -> base). When
    the frontier still has a lot but nothing is reachable from here, the job ends with need_stand=True
    (it does already) -- next_stand() says where the robot should go: around the object's footprint, the
    place facing the biggest unreached part of the frontier.
  * Safety per stand: the work volume and "only where the camera saw free space" stay; a moving base adds
    the floor and people -- that belongs to the cart / AGV's own safety, not to this code.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Stand:
    name: str
    T_world_base: np.ndarray = field(default_factory=lambda: np.eye(4))
    tied: bool = True                 # T_world_base known (the first stand, or re-found on the model)
    shots: int = 0


@dataclass
class StandPlan:
    """Where to put the robot next: a base position on the floor (world, mm) and which way it faces."""
    position: np.ndarray
    facing_deg: float
    frontier_share: float             # part of the remaining frontier expected to come in reach
    text: str = ""


class Stands:
    """The stands of one scan. One stand (identity) until the robot is moved."""

    def __init__(self):
        self.list = [Stand("1")]

    @property
    def current(self) -> Stand:
        return self.list[-1]

    def to_base(self, T_world):
        """A pose in the world frame -> the current robot base."""
        return np.linalg.inv(self.current.T_world_base) @ np.asarray(T_world, dtype=float)

    def to_world(self, T_base):
        return self.current.T_world_base @ np.asarray(T_base, dtype=float)

    def moved(self, name: str) -> Stand:
        """The robot was moved: a new stand, not tied to the model until relocalized."""
        s = Stand(name, tied=False)
        self.list.append(s)
        return s

    def tie(self, T_world_base):
        self.current.T_world_base = np.asarray(T_world_base, dtype=float)
        self.current.tied = True


def next_stand(frontier_world_pts: np.ndarray, object_box, reach_mm: float = 900.0) -> StandPlan:
    """Where to move the robot so that the most of the remaining frontier comes into reach. Placeholder: the
    side of the object's box facing the frontier's centre, reach * 0.7 out from it. To be replaced by a real
    search (candidate stands around the footprint, scored by frontier within reach and IK) with the car."""
    lo, hi = (np.asarray(v, dtype=float) for v in object_box)
    c = (lo + hi) / 2
    f = np.asarray(frontier_world_pts, dtype=float).mean(axis=0) if len(frontier_world_pts) else c
    d = f[:2] - c[:2]
    d = d / (np.linalg.norm(d) or 1.0)
    half = (hi[:2] - lo[:2]) / 2
    edge = c[:2] + d * float(np.abs(d) @ half)
    pos = edge + d * reach_mm * 0.7
    return StandPlan(position=np.array([pos[0], pos[1], 0.0]),
                     facing_deg=float(np.degrees(np.arctan2(-d[1], -d[0]))), frontier_share=1.0,
                     text=f"переставьте робота к стороне ({pos[0]:.0f}, {pos[1]:.0f}) мм, лицом к объекту")
