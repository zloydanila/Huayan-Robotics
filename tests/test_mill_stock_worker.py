"""Simulate the Windows camera boundary on any host. No USB or robot access."""
from contextlib import contextmanager
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import patch

from apps.mill import stock_worker


class WorkerTest(unittest.TestCase):
    @contextmanager
    def child(self, script):
        real_popen = subprocess.Popen

        def start(command, **kwargs):
            self.assertEqual(command[-2:], ["-m", "apps.mill.stock_worker"])
            self.proc = real_popen([sys.executable, "-B", "-c", script], **kwargs)
            return self.proc
        with patch.object(stock_worker.subprocess, "Popen", side_effect=start):
            yield

    def test_isolated_detector_with_noisy_sdk(self):
        self.enterContext(self.child("""
from apps.mill import stock_worker
from rawshan.processes.milling import stock, surface_camera
def fake(*args, **kwargs):
    print("SDK output")
    return stock.demo_shot()
surface_camera.capture = fake
stock_worker._worker()
"""))
        report = stock_worker.isolated(threading.Event())
        self.assertAlmostEqual(report["result"]["width_mm"], 297., delta=1)
        self.assertTrue(report["jpeg"].startswith(b"\xff\xd8"))

    def test_cancel_stalled_camera_reaps_child(self):
        self.enterContext(self.child("import time; time.sleep(60)"))
        cancel = threading.Event()
        timer = threading.Timer(.25, cancel.set)
        timer.start()
        self.addCleanup(timer.cancel)
        start = time.monotonic()
        with self.assertRaisesRegex(RuntimeError, "отменена"):
            stock_worker.isolated(cancel)
        self.assertIsNotNone(self.proc.poll())
        self.assertLess(time.monotonic() - start, 5.)

    def test_crash_and_corruption_are_camera_errors(self):
        for script, reason in (("raise SystemExit(23)", "0x00000017"),
                               ("print('SDK noise')", "повреждённый"),
                               ("""print('{"jpeg":"YWJj","info":"","result":{"x":NaN}}')""", "повреждённый")):
            with self.subTest(script=script), self.child(script):
                with self.assertRaisesRegex(RuntimeError, reason):
                    stock_worker.isolated(threading.Event())
