"""Where things live on disk -- the ONE place that knows the repository layout.

    calib/   calibration of THIS robot: camera + hand-eye in git; learnt locally (aim correction,
             point checks, standoff/axis calibration, tool slots) not in git
    data/    what the robot produced, not in git:
               runs/          one folder per scan, <YYYYmmdd_HHMMSS>/
               walls/         walls of several scans (plaster)
               handeye_runs/  hand-eye collection sessions
               objects/       scans of objects (car parts) from all sides
"""
import os
import re

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

CALIB_DIR = os.path.join(REPO, "calib")
DATA_DIR = os.path.join(REPO, "data")
RUNS_DIR = os.path.join(DATA_DIR, "runs")
WALLS_DIR = os.path.join(DATA_DIR, "walls")
HANDEYE_RUNS_DIR = os.path.join(DATA_DIR, "handeye_runs")
OBJECTS_DIR = os.path.join(DATA_DIR, "objects")      # scans of objects (car parts): <YYYYmmdd_HHMMSS>/
RUN_NAME_RE = re.compile(r"^\d{8}_\d{6}$")   # a scan / a wall folder: <YYYYmmdd_HHMMSS>

ELFIN_SDK_DIR = os.path.join(REPO, "vendor", "elfin-sdk")


def calib_file(name: str) -> str:
    """A calibration file of this robot: calib/<name>."""
    return os.path.join(CALIB_DIR, name)
