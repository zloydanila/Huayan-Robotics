"""Full scan through the service on the fake hardware: plan, dry run, STOP, scan,
saved heightmap (~90 s, uses worker processes like the real scan)."""
import concurrent.futures
import multiprocessing
import os
import shutil
import time
import unittest

import fakes
from fakes import S


def press(svc, cmd):
    """Like the operator: press; if the page asks to confirm a long first move, press again."""
    svc.heartbeat()
    svc.command(cmd)
    time.sleep(0.5)
    if svc.snapshot().get("confirm"):
        svc.heartbeat()
        svc.command(cmd)


class ScanFlow(unittest.TestCase):
    def test_dry_run_stop_and_scan(self):
        svc, arm = fakes.make_service(calibrated=True)
        pool = svc._pool = concurrent.futures.ProcessPoolExecutor(max_workers=S.PROCESS_WORKERS, mp_context=multiprocessing.get_context("spawn"))
        run_dir = None
        try:
            for _ in range(S.PROCESS_WORKERS):
                svc._pool.submit(S._warm_up_worker).result()
            x = arm.p[0]
            arm.p[:3] = [x, 0.0, 0.0]
            svc.command("corner", n=1)
            time.sleep(0.3)
            arm.p[:3] = [x, -150.0, 80.0]
            svc.command("corner", n=2)
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("plan") is not None, 5, svc), fakes.last_messages(svc))
            arm.p[:3] = [x, -10.0, 10.0]

            press(svc, "dry_run")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is not None, 3, svc), fakes.last_messages(svc))
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is None, 120, svc), "dry run hung")
            self.assertIn("Сухой прогон завершён", fakes.last_messages(svc, 1)[0])

            press(svc, "scan")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is not None, 5, svc), fakes.last_messages(svc))
            time.sleep(1.0)
            svc.command("stop")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is None, 5, svc))
            time.sleep(0.3)
            self.assertLess(float(abs(arm.cmd).max()), 1e-9, "STOP left a speed command")

            press(svc, "scan")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("result") is not None, 240, svc), "scan hung")
            r = svc.snapshot()["result"]
            run_dir = os.path.join(S.RUNS_DIR, r["run"])
            self.assertNotIn("error", r)
            for f in ("stitched.ply", "heightmap.png", "heightmap.npz", "result.json", "scan_plan.json"):
                self.assertTrue(os.path.isfile(os.path.join(run_dir, f)), f)
            self.assertLess(r["std_mm"], 0.6, "a flat fake wall must come out flat")
        finally:
            svc.shutdown()
            pool.shutdown(cancel_futures=True)
            if run_dir:
                shutil.rmtree(run_dir, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
