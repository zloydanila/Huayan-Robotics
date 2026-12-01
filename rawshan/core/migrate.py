"""One-time move of a computer's local data from the old layout (modules/..., before 2026-12-02) to the
new one (data/, calib/ -- see paths.py). Scans, walls, hand-eye sessions and the calibrations learnt on
this robot are not in git, so every computer has to move its own copy; the web server calls
migrate_old_layout() at start, and it can be run by hand:

    .\\.venv\\Scripts\\python.exe -m rawshan.core.migrate

Moves are renames on the same disk (instant even for the 20+ GB of scans). Nothing is overwritten: if
the new place already has something, the old one stays where it is and a message says so.
"""
import glob
import os
import shutil

from rawshan.core import paths

# (old under modules/, new relative to the repo) -- a directory moves as a whole, a file to the new
# path; '*' in old = every match, moved INTO the new directory
MOVES = [
    ("wall_scan_test/tests/debug_runs", os.path.relpath(paths.RUNS_DIR, paths.REPO)),
    ("wall_scan_test/tests/walls", os.path.relpath(paths.WALLS_DIR, paths.REPO)),
    ("wall_scan_test/tests/saved_calibration.json", "calib/saved_calibration.json"),
    ("hand_eye/runs", os.path.relpath(paths.HANDEYE_RUNS_DIR, paths.REPO)),
    ("hand_eye/aim_correction.json", "calib/aim_correction.json"),
    ("hand_eye/point_checks.json", "calib/point_checks.json"),
    ("hand_eye/hand_eye_*.json", "calib"),                      # dated backups of the hand-eye result
    ("hand_eye/calib_view_*.png", "data/color_calib_views"),
    ("hand_eye/charuco_*.png", "data"),
    ("elfin/tool_slots.json", "calib/tool_slots.json"),
    ("ferret/scans", "experiments/ferret/live_scanner/scans"),
    ("ferret/Log", "data/logs/ferret"),
]


def _move(src: str, dst: str, repo: str, log) -> bool:
    if os.path.exists(dst):
        log(f"[миграция] не перенесено, на новом месте уже есть: {os.path.relpath(dst, repo)} "
            f"(старое осталось: {os.path.relpath(src, repo)})")
        return False
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.move(src, dst)
    return True


def _prune(top: str):
    """Remove directories under top (and top) holding nothing but __pycache__ / empty folders."""
    for d, _, files in os.walk(top, topdown=False):
        if files and os.path.basename(d) != "__pycache__":
            continue
        if not [s for s in os.listdir(d) if s != "__pycache__"]:
            shutil.rmtree(d, ignore_errors=True)


def migrate_old_layout(log=print, repo: str = paths.REPO) -> int:
    """Move what is still in the old places. Returns how many things were moved (0: nothing to do)."""
    old_root = os.path.join(repo, "modules")
    moved = 0
    if os.path.isdir(old_root):
        for old, new in MOVES:
            dst = os.path.join(repo, new)
            if "*" in old:
                srcs = sorted(glob.glob(os.path.join(old_root, old)))
                n = sum(_move(s, os.path.join(dst, os.path.basename(s)), repo, log) for s in srcs)
                if n:
                    log(f"[миграция] modules/{old} ({n} шт.) -> {new}")
            elif os.path.exists(os.path.join(old_root, old)):
                n = int(_move(os.path.join(old_root, old), dst, repo, log))
                if n:
                    log(f"[миграция] modules/{old} -> {new}")
            else:
                n = 0
            moved += n
        _prune(old_root)
        if os.path.isdir(old_root):
            log("[миграция] в modules/ осталось что-то ещё -- посмотрите и перенесите вручную")
    robot = os.path.join(repo, "robot")     # old home of the web server: only __pycache__ can be left
    if os.path.isdir(robot):
        _prune(robot)
    return moved


if __name__ == "__main__":
    n = migrate_old_layout()
    print(f"готово: перенесено {n}" if n else "переносить нечего")
