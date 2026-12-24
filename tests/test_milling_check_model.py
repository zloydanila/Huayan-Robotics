"""Проверка G-code: IK моделью E10-L, контроллер сверяет каждую N-ю точку (2026-12-18: Windows 134 с вместо 22 с)."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from experiments.milling.servo_cycle_sim import Clock, M, P, ReplayArm, kin, paths, sim
from rawshan.hw.arm import elfin_arm


class CheckModel(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.clock = Clock()
        for obj, key, value in ((paths, "MILLING_DIR", tmp.name), (sim, "time", self.clock), (M, "time", self.clock),
                                (elfin_arm, "time", self.clock)):
            p = patch.object(obj, key, value)
            p.start()
            self.addCleanup(p.stop)
        self.arm = ReplayArm((600., 0, 300., 180., 0., 0.), 2000.)
        self.messages = []
        self.m = M.Machine(self.arm, lambda text, *a: self.messages.append(text), str(Path(tmp.name) / "s.json"))
        self.m.on_connect()
        P.save("job.nc", "G21 G90\nG0 Z5\nG0 X2 Y2\nG1 Z-0.4 F100\nG1 X50 F420\nY30\nX2\nY2\nG0 Z5\nM30\n")
        self.m.open_program("job.nc")
        for i, p in enumerate(((790, 0, 148), (890, 0, 148), (790, 80, 148), (890, 80, 148)), 1):
            self.arm.p[:3] = p
            self.m.ucs_point(i)
        self.m.tool_axis_from_points()
        self.arm.p[:3] = (600., 0, 300.)
        self.arm.use_kinematics(kin)
        self.calls = 0
        real = self.arm.inverse_kin

        def counted(*a, **k):
            self.calls += 1
            return real(*a, **k)
        self.arm.inverse_kin = counted

    def run_check(self):
        self.m.start_check()
        for _ in range(2000):
            self.clock.sleep(.005)
            self.m.tick()
            if not self.m._check_job:
                return self.m.check
        self.fail("проверка не закончилась")

    def test_model_does_the_bulk_controller_verifies(self):
        check = self.run_check()
        self.assertEqual(check["worst"], "ok")
        model = check["timing"]["model"]
        self.assertFalse(model["full"])
        self.assertLess(self.calls, model["calls"] / M.CHECK_VERIFY_EVERY + 5)
        self.assertGreater(model["verified"], 3)
        self.assertLess(model["worst"], 1e-3)
        self.assertTrue(any("модель сверена с контроллером" in t for t in self.messages))

    def test_factory_calibration_is_not_a_joint_jump(self):
        """Рука отличается от модели на 0,45° по J3: на каждой сверке был ложный «быстрый поворот J3»."""
        real = self.arm.inverse_kin

        def calibrated(p, seed, tcp):
            q = real(p, seed, tcp)
            return None if q is None else (q[0] + .1, q[1] - .2, q[2] + .45 + .0001 * (p[0] - 790), *q[3:])
        self.arm.inverse_kin = calibrated
        check = self.run_check()
        model = check["timing"]["model"]
        self.assertFalse(model["full"], model)
        self.assertGreater(model["worst"], .4)
        self.assertEqual(check["worst"], "ok", check["issues"][:3])
        self.assertLess(self.calls, model["calls"] / M.CHECK_VERIFY_EVERY + 5)

    def test_disagreement_falls_back_to_controller(self):
        real = self.arm.inverse_kin

        n = [0]

        def shifted(*a, **k):
            q = real(*a, **k)
            n[0] += 1
            if q is None or n[0] == 1:                                 # стартовая поза -- как есть
                return q
            return (q[0] + 1.0, *q[1:])                                # калибровка контроллера «другая» на 1°
        self.arm.inverse_kin = shifted
        check = self.run_check()
        model = check["timing"]["model"]
        self.assertTrue(model["full"])
        self.assertIn("расходится", model["reason"])
        self.assertGreater(self.calls, model["calls"] * 0.8)          # дальше -- через контроллер
        self.assertTrue(any("проверен только контроллером" in t for t in self.messages))
