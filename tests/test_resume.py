"""Continue an interrupted scan: STOP after a few frames, lose the processing pool
(like a reconnect), continue -> all frames, a finished map (~70 s)."""
import concurrent.futures
import multiprocessing
import os
import shutil
import time
import unittest

import fakes
from fakes import S
from test_scan_flow import press


class ResumeScan(unittest.TestCase):
    def test_stop_reconnect_and_continue(self):
        svc, arm = fakes.make_service(calibrated=True)
        pools = [concurrent.futures.ProcessPoolExecutor(max_workers=S.PROCESS_WORKERS, mp_context=multiprocessing.get_context("spawn"))]
        svc._pool = pools[0]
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
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("plan") is not None, 5, svc))
            arm.p[:3] = [x, -10.0, 10.0]
            total = svc.snapshot()["plan"]["frames"]

            press(svc, "scan")
            got3 = fakes.wait_for(lambda: svc._scan is not None and svc._scan.get("cp") is not None
                                  and svc._scan["cp"]._shot_index >= 3, 120, svc, step=0.05)
            self.assertTrue(got3, fakes.last_messages(svc))
            svc.command("stop")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("resumable") is not None, 5, svc))
            done = svc.snapshot()["resumable"]["done"]
            self.assertGreaterEqual(done, 3)
            self.assertEqual(svc.snapshot()["resumable"]["total"], total)

            # "reconnect": the old worker pool dies with whatever it was still processing
            pools[0].shutdown(wait=False, cancel_futures=True)
            pools.append(concurrent.futures.ProcessPoolExecutor(max_workers=S.PROCESS_WORKERS, mp_context=multiprocessing.get_context("spawn")))
            svc._pool = pools[1]
            arm.p[:3] = [x + 5, -60.0, 30.0]          # the operator jogged around meanwhile

            press(svc, "scan_resume")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is not None, 5, svc), fakes.last_messages(svc))
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("result") is not None, 240, svc), "resumed scan hung")
            r = svc.snapshot()["result"]
            run_dir = os.path.join(S.RUNS_DIR, r["run"])
            self.assertNotIn("error", r)
            self.assertEqual(r["frames"], total)
            shots = [d for d in os.listdir(run_dir) if d.startswith("shot_")]
            self.assertEqual(len(shots), total, "every frame exactly once")
            self.assertTrue(os.path.isfile(os.path.join(run_dir, "heightmap.png")))
            self.assertLess(r["std_mm"], 0.6)
            self.assertIsNone(svc.snapshot().get("resumable"))
        finally:
            svc.shutdown()
            for p in pools:
                p.shutdown(cancel_futures=True)
            if run_dir:
                shutil.rmtree(run_dir, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
