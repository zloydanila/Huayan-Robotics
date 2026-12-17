"""Offline-only checks for the synthetic contact probe."""
import unittest
from unittest.mock import patch

from experiments.milling import probe_sim


class ProbeTest(unittest.TestCase):
    def test_corner_reuse_and_grid(self):
        for size in (3, 5):
            with self.subTest(size=size):
                s = probe_sim.simulate(size)
                self.assertEqual(len(s.controls), size**2 - 4)
                self.assertEqual(s.missing, 0)
                self.assertIsNone(s.grid)
                for x, y, z in s.corners:
                    self.assertAlmostEqual(s.candidate(x, y), z)
                for _, (x, y, z) in s.controls:
                    self.assertAlmostEqual(s.candidate(x, y), z)
                    # Compare the first crossing of 1 N at 20 N/mm with the true surface.
                    # Including the braking distance in the measurement would fail this.
                    self.assertAlmostEqual(probe_sim.height(x, y) - z, .055, delta=.00501)

    def test_soft_surface_bias_survives_repeatability_check(self):
        s = probe_sim.simulate(5, soft=True)
        for _, (x, y, z) in s.controls:
            self.assertGreater(probe_sim.height(x, y) - z, .65)
        self.assertIsNone(s.grid)

    def test_faults_prevent_first_measurement(self):
        cases = {"spindle": "шпинделя", "stop": "остановлен", "preload": "уже нагружен",
                 "lost": "свежего", "stale": "свежего", "overload": "Перегрузка",
                 "miss": "граница", "timeout": "время", "late_stop": "тормозной",
                 "bounce": "импульс", "stuck": "после отвода", "shift": "расходятся"}
        self.assertEqual(set(cases), set(probe_sim.FAULTS) - {"none"})
        for fault, reason in cases.items():
            with self.subTest(fault=fault), patch.object(probe_sim.Survey, "touch") as touch:
                with self.assertRaisesRegex(RuntimeError, reason):
                    probe_sim.simulate(fault=fault)
                touch.assert_not_called()

    def test_recheck_limits_after_braking(self):
        with self.assertRaisesRegex(RuntimeError, "граница"):
            probe_sim._pass(-5.94, 20., "none")
        with self.assertRaisesRegex(RuntimeError, "Перегрузка"):
            probe_sim._pass(0., 150., "none")
