r"""Re-run a saved relocalization (reloc_frames_*.npz in a scan folder) offline: fast (4 mm coarse pass, as
the robot does) vs slow (2 mm everywhere, the first version), and -- for a self-test with a virtual move --
the error at the wall against the truth.

    .\.venv\Scripts\python.exe modules\wall_scan_test\tests\reloc_replay.py modules\wall_scan_test\tests\debug_runs\<scan>
"""
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "ferret", "tests", "single_shot"))
import relocalize as RL  # noqa: E402


def wall_error(run_dir, T, truth):
    from fill_plan import load_heightmap
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "hand_eye"))
    import to_base as TB
    fr = TB.map_frame(os.path.join(run_dir, "heightmap.npz"))
    _, (u0, u1, v0, v1), _ = load_heightmap(run_dir)
    uu, vv = np.meshgrid(np.linspace(u0, u1, 15), np.linspace(v0, v1, 9))
    P = fr[0] + uu.ravel()[:, None] * fr[1] + vv.ravel()[:, None] * fr[2]
    e = np.linalg.norm((P @ T[:3, :3].T + T[:3, 3]) - (P @ truth[:3, :3].T + truth[:3, 3]), axis=1)
    return e.mean(), e.max()


def main():
    run_dir = sys.argv[1]
    for fn in sorted(glob.glob(os.path.join(run_dir, "reloc_frames_*.npz"))):
        z = np.load(fn)
        intr = json.loads(str(z["intr"]))
        n = len(z["T"])
        raws = [(z[f"depth{i}"], z[f"color{i}"], z[f"ir{i}"], intr, z["T"][i]) for i in range(n)]
        M, T_old = z["M"], z["T_old"]
        virtual = not np.allclose(M, np.eye(4))
        print(os.path.basename(fn), f"{n} frames", "(virtual move)" if virtual else "")
        for name, cell in (("fast 4 mm", 4.0), ("slow 2 mm", 2.0)):
            T, info = RL.relocalize_job(run_dir, raws, T_old, coarse_cell_mm=cell)
            T = np.array(T)
            line = f"  {name}: ok={info['ok']} score={info['score']} margin={info['margin']} {info['seconds']} s"
            if virtual:
                m, x = wall_error(run_dir, T, M @ T_old)
                line += f" | error at the wall mean {m:.1f} mm, max {x:.1f} mm"
            print(line)


if __name__ == "__main__":
    main()
