"""What a process (a job the robot does: plastering, milling, painting) is to the station.

The station (rawshan/station/service.py) owns the hardware and everything every process shares:
connection, camera + preview, jog, distance / wall-axis calibration, the scan of a surface, re-finding
a scan after the robot was moved, "point the camera at", QuickLink and tool pick-up, safety. The
operator picks ONE process on the website; the station then

  * routes the panel's commands it does not know itself to that process (`cmd_<name>` methods,
    allowed names and arguments in `commands`),
  * merges `snapshot()` into the state the panel polls,
  * calls the hooks below from its control loop.

A process gets the station as `self.st` and drives the arm only through the station's own job
mechanism (`st._scan` = the running arm job, `st._move_step`, `st._long_move_ok`, `st._abort_scan`)
so STOP, the heartbeat watchdog, the obstacle check and fault handling apply to it as to anything else.

Processes never import each other; what two of them need goes down into a shared layer.
"""
import numpy as np


class Process:
    name = ""               # id used by the panel and the API ("plaster")
    title = ""              # shown on the process switch ("Штукатурка")
    summary = ""            # one line under it
    ready = False           # False: in development -- can be selected to look around, does no work yet
    uses_wall_scan = False  # the panel's scan / results / wall sections (grid scan of a wall-like surface)
    uses_object_scan = False  # scan of an object from all sides by itself (rawshan/scan/object: a car part)
    # commands of this process the panel may send: name -> names of the JSON arguments it takes
    commands: dict = {}

    def __init__(self, station):
        self.st = station

    def info(self) -> dict:
        return dict(name=self.name, title=self.title, summary=self.summary, ready=self.ready,
                    uses_wall_scan=self.uses_wall_scan, uses_object_scan=self.uses_object_scan)

    # --- selection ----------------------------------------------------------------------------

    def on_select(self):
        """This process became the active one."""

    def on_deselect(self):
        """Another process is being selected (the arm stands still -- the station checked)."""

    # --- hooks from the station's control loop -------------------------------------------------

    def snapshot(self) -> dict:
        """Extra keys for the panel's state (merged at top level)."""
        return {}

    def frame_tick(self, pose):
        """Every camera frame while an arm job runs (live views of the process's own jobs)."""

    def draw_overlay(self, color_bgr):
        """Draw on the colour preview (in place). Errors are caught and logged by the station."""

    def idle_tick(self) -> bool:
        """From the control loop while no arm job and no station calculation runs (the arm stands still):
        advance a calculation of the process by a little -- e.g. a few inverse-kinematics calls of a path
        check (the controller connection belongs to this thread). True = busy now (the station then skips
        its own live probe this tick)."""
        return False

    def before_route_step(self, job: dict) -> bool:
        """Before each point of a route job: True = wait (e.g. a check of the process is running)."""
        return False

    def route_done_text(self, job: dict) -> str:
        return "Маршрут пройден"

    def stream_tick(self, job: dict) -> bool:
        """A job in phase "stream": the process itself feeds the controller (e.g. a queue of MoveL / MoveC)
        on every station tick. True = finished (the station then clears the job and says route_done_text).
        Raise RuntimeError to abort (the station stops the arm)."""
        return True

    def on_scan_saved(self, run_dir: str, hm: dict, result: dict):
        """A grid scan was stitched and its heightmap saved (heightmap.npz): add what this process makes
        of it -- numbers into `result` (result.json) and heightmap.png for the panel. The default is the
        plain map: deviation from the fitted plane, nothing excluded."""
        import os
        from rawshan.scan.wall_heightmap import save_heightmap_png
        h = np.asarray(hm["heightmap_mm"], dtype=float)
        v = h[np.isfinite(h)]
        if v.size:
            result.update(std_mm=round(float(v.std()), 2), p05_mm=round(float(np.percentile(v, 5)), 2),
                          p95_mm=round(float(np.percentile(v, 95)), 2))
        save_heightmap_png(hm, os.path.join(run_dir, "heightmap.png"))
