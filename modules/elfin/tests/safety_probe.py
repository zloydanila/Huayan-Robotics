"""Safety probe: what limits the controller enforces besides inverse kinematics --
the Cartesian range, the safe planes (pendant setting -> RobotOutofSafeSpace), the
joint speed limits. Needed to check a scan route against them BEFORE the arm moves.

Read-only and safe, like ik_probe.py: no power-on, no enable, no motion commands.

Run from the repo root (press "Отключить" on the Rawshan page first, or stop the
server, so only one program talks to the controller):
    .\\.venv\\Scripts\\python.exe modules\\elfin\\tests\\safety_probe.py
and send the whole output.
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(REPO, "vendor", "elfin-sdk"))
from CPS import CPSClient  # noqa: E402

HOST, PORT, BOX, RBT = "192.168.157.2", 10003, 0, 0

cps = CPSClient()


def raw(name, fn, *args):
    res = []
    try:
        ret = fn(BOX, *args, res)
    except Exception as e:      # an older firmware may not know a command
        print(f"{name}: exception {e!r}")
        return None, []
    print(f"{name}: ret={ret} result={res}")
    return ret, res


def main():
    ret = cps.HRIF_Connect(BOX, HOST, PORT)
    print("Connect:", ret)
    if ret != 0:
        return
    raw("ReadCurFSM", cps.HRIF_ReadCurFSM, RBT)
    raw("ReadActPos (joints | pose | tcp | ucs)", cps.HRIF_ReadActPos, RBT)
    raw("ReadCurTCP", cps.HRIF_ReadCurTCP, RBT)
    raw("ReadMaxRange (Jmax | Jmin | XYZmax | XYZmin)", cps.HRIF_ReadMaxRange, RBT)
    raw("ReadJointMaxVel", cps.HRIF_ReadJointMaxVel, RBT)
    for name in ("HRIF_ReadJointMaxAcc", "HRIF_ReadLinearMaxVel", "HRIF_ReadLinearMaxAcc", "HRIF_ReadOverride"):
        fn = getattr(cps, name, None)
        if fn is not None:
            raw(name[5:], fn, RBT)
    ret, planes = raw("ReadSafePlaneList", cps.HRIF_ReadSafePlaneList, RBT)
    for p in planes:
        p = str(p).strip()
        if p:
            raw(f"ReadSafePlane {p!r}", cps.HRIF_ReadSafePlane, RBT, p)
    # anything else safety-related this SDK build has
    others = sorted(n for n in dir(cps) if n.startswith("HRIF_Read") and any(
        k in n for k in ("Safe", "Space", "Zone", "Collision", "Boundary", "Limit", "Range")))
    print("other read functions:", others)
    cps.HRIF_DisConnect(BOX)


if __name__ == "__main__":
    main()
