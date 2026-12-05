"""Where things live on disk -- the ONE place that knows the repository layout.

    calib/   calibration of THIS robot: camera + hand-eye in git; learnt locally (aim correction,
             point checks, standoff/axis calibration, tool slots) not in git
    data/    what the robot produced, not in git:
               runs/          one folder per scan, <YYYYmmdd_HHMMSS>/
               walls/         walls of several scans (plaster)
               handeye_runs/  hand-eye collection sessions
               objects/       scans of objects (car parts) from all sides
               milling/       milling: programs/ = G-code files loaded from the panel
               sim/           the SIMULATION's own world (RAWSHAN_SIM set: apps/web/server.py --sim):
                              the same layout inside -- sim/calib/, sim/runs/, sim/objects/... The
                              robot's calib/ and data/ are never written by a simulation; sim/calib/
                              starts as a copy of the camera + hand-eye files of calib/ (in git).
"""
import os
import re

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

SIM = os.environ.get("RAWSHAN_SIM", "").strip()      # the simulation's scene, "" = the real robot
ROBOT_CALIB_DIR = os.path.join(REPO, "calib")
if SIM:
    DATA_DIR = os.path.join(REPO, "data", "sim")
    CALIB_DIR = os.path.join(DATA_DIR, "calib")
else:
    CALIB_DIR = ROBOT_CALIB_DIR
    DATA_DIR = os.path.join(REPO, "data")
RUNS_DIR = os.path.join(DATA_DIR, "runs")
WALLS_DIR = os.path.join(DATA_DIR, "walls")
HANDEYE_RUNS_DIR = os.path.join(DATA_DIR, "handeye_runs")
MILLING_DIR = os.path.join(DATA_DIR, "milling")      # milling: programs/ (uploaded G-code), previews, tests
OBJECTS_DIR = os.path.join(DATA_DIR, "objects")      # scans of objects (car parts): <YYYYmmdd_HHMMSS>/
RUN_NAME_RE = re.compile(r"^\d{8}_\d{6}$")   # a scan / a wall folder: <YYYYmmdd_HHMMSS>

ELFIN_SDK_DIR = os.path.join(REPO, "vendor", "elfin-sdk")


def calib_file(name: str) -> str:
    """A calibration file of this robot: calib/<name>."""
    return os.path.join(CALIB_DIR, name)


# calibration files in git (camera + hand-eye): the simulation starts with copies of these
SIM_SEED_CALIB = ("hand_eye.json", "color_depth.json", "color_intrinsics.json", "camera_color.json",
                  "depth_pattern.npz", "camera_body.json")


def _seed_sim_calib():
    import shutil
    os.makedirs(CALIB_DIR, exist_ok=True)
    for name in SIM_SEED_CALIB:
        src, dst = os.path.join(ROBOT_CALIB_DIR, name), os.path.join(CALIB_DIR, name)
        if os.path.isfile(src) and not os.path.exists(dst):
            shutil.copy2(src, dst)


if SIM:
    try:
        _seed_sim_calib()
    except OSError:
        pass
