"""Stationary square checks and plan generation only, with no controller or files from a shop."""
from contextlib import contextmanager
from pathlib import Path
import time
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_machine as fixture
from rawshan.processes.milling import check, gcode, optimize, programs, servo, stream


AIR = """(TEST ONLY)
(20 x 20)
(D3)
(SPINDLE OFF)
G21 G17 G90 G94 G40
G91.1
G0 Z10.000
G0 X25.500 Y3.500
G1 X4.500 Y3.500 Z10.000 F300
G2 X3.500 Y4.500 I0 J1 F300
G1 X3.500 Y25.500
G2 X4.500 Y26.500 I1 J0
G1 X25.500 Y26.500
G2 X26.500 Y25.500 I0 J-1
G1 X26.500 Y4.500
G2 X25.500 Y3.500 I-1 J0
G0 Z15.000
M30
"""
ON_SURFACE = AIR.replace("Z10.000", "Z0.00")
CUT = AIR.replace("G1 X4.500 Y3.500 Z10.000 F300", "G1 Z0.2 F30\nG1 X4.500 Y3.500 Z-0.500 F60")


class SquareZ(unittest.TestCase):
    def setUp(self):
        self.rig = fixture.MachineTest()
        self.rig.setUp()
        self.addCleanup(self.rig.tearDown)
        self.m = self.rig.m
        self.rig.teach()
        self.rig.arm.p[:3] = (60., 10., 30.)
        self.m.tick()

    def load(self, source, offset=0.):
        name = programs.save("model.nc", source)
        self.m.open_program(name)
        self.m.zero[2] = offset

    def test_check_queue_and_servo_use_actual_depth(self):
        for source, depth in ((AIR, 10.), (CUT, -.5)):
            with self.subTest(depth=depth):
                self.load(source)
                self.m.command("check")
                self.assertTrue(self.rig.ticks(lambda: self.m.check is not None, 2), self.rig.last())
                self.assertEqual(self.m.check["worst"], "ok")
                self.assertAlmostEqual(self.m.check["min_z"], depth)
                cmds, pauses = stream.build(gcode.parse(source), **self.m._plan_args(self.rig.arm.p))
                self.assertAlmostEqual(min(c["to"][2] for c in cmds), depth)
                blocks = servo.chunks(cmds, pauses, self.rig.arm.p, 250)
                self.assertAlmostEqual(min(b["poses"][:, 2].min() for b in blocks), depth)
                self.assertFalse(self.rig.arm.queued or self.rig.arm.servo_log)

    def test_line_seven_distinguishes_program_and_offset(self):
        for source, offset, z in ((AIR, -11., 10.), (AIR.replace("G0 Z10.000", "G0 Z-1"), 0., -1.)):
            with self.subTest(offset=offset):
                self.load(source, offset)
                with self.assertRaisesRegex(RuntimeError, "Строка 7: спуск G0") as caught:
                    self.m.command("check")
                detail = str(caught.exception)
                self.assertIn(f"Z программы {z:+.3f}", detail)
                self.assertIn(f"смещение нуля {offset:+.3f}", detail)
                self.assertIn("→ Z -1.000", detail)
                self.assertIn("G1 с подачей F", detail)
                self.assertFalse(self.m.check or self.m.job or self.rig.arm.queued or self.rig.arm.servo_log)
                with self.assertRaisesRegex(RuntimeError, "Строка 7: спуск G0"):
                    stream.build(gcode.parse(source), self.m.ucs, self.m.zero, self.rig.arm.p[3:], [0]*3,
                                 self.rig.arm.p[:3])

    def test_explicit_z_zero_does_not_hide_unsafe_rapid_on_next_line(self):
        for offset, line in ((0., 8), (-.1, 7)):
            with self.subTest(offset=offset):
                self.load(ON_SURFACE, offset)
                for action in (lambda: self.m.command("check"),
                               lambda: stream.build(gcode.parse(ON_SURFACE), self.m.ucs, self.m.zero,
                                                    self.rig.arm.p[3:], [0]*3, self.rig.arm.p[:3])):
                    with self.assertRaisesRegex(RuntimeError, f"Строка {line}.*G0.*G1.*F") as caught:
                        action()
                    self.assertIn(f"смещение нуля {offset:+.3f}", str(caught.exception))
                    if not offset:
                        self.assertIn("по XY", str(caught.exception))
                self.assertFalse(self.m.check or self.m.job or self.rig.arm.queued or self.rig.arm.servo_log)
        fixed = ON_SURFACE.replace("G0 Z0.00", "G0 Z10.00").replace(
            "G0 X25.500 Y3.500", "G0 X25.500 Y3.500\nG1 Z0 F30")
        self.load(fixed)
        self.m.command("check")
        self.assertTrue(self.rig.ticks(lambda: self.m.check is not None, 2), self.rig.last())
        self.assertEqual(self.m.check["worst"], "ok")
        self.assertEqual(self.m.check["min_z"], 0.)

    def test_clearance_excludes_only_implicit_origin(self):
        zero = (0, 0, -2.)
        p = gcode.parse(AIR)
        self.assertEqual(check.minimum_z(p, zero), 8.)
        cmds, _ = stream.build(p, self.m.ucs, zero, self.rig.arm.p[3:], [0]*3, self.rig.arm.p[:3], lift_mm=1)
        self.assertAlmostEqual(min(c["to"][2] for c in cmds), 9.)
        self.assertEqual(check.minimum_z(gcode.parse("G1 Z10 F30"), zero), -2.)
        self.assertEqual(check.minimum_z(gcode.parse("G0 Z10\nG1 Z0 F30"), zero), -2.)
        self.assertEqual(check.minimum_z(gcode.parse("G0 X0 Y0\nG0 Z10\nG1 Z7 F30"), zero), 5.)
        p = gcode.parse("G0 Z5\nG1 Z-3 F30\nG1 X3\nG0 Z5")
        for line in (0, 2, 3, 4):
            with self.subTest(line=line), self.assertRaisesRegex(RuntimeError, "Прогон в воздухе"):
                stream.build(p, self.m.ucs, [0]*3, self.rig.arm.p[3:], [0]*3, self.rig.arm.p[:3],
                             lift_mm=3, from_line=line)

    def test_comparison_does_not_imply_a_failed_route_check(self):
        self.assertTrue(gcode.parse(AIR).ok)
        with self.assertRaisesRegex(ValueError, "Строка 5.*Сравнение.*G40.*Фрезеровка → Проверить"):
            optimize.optimize(AIR)


class SquareCycle(unittest.TestCase):
    @contextmanager
    def setup_fixture(self):
        import test_milling_setup as setup

        t = setup.SetupTest()
        try:
            t.setUp()
            yield t
        finally:
            t.doCleanups()

    def test_rotated_table_with_grid_and_elfin_kinematics(self):
        from experiments.milling.servo_cycle_sim import Clock, M, sim
        from rawshan.hw.arm import elfin_kinematics as kin

        path = Path(__file__).resolve().parents[1] / "examples/milling/Square_20x20_D3_Z0_SIM.nc"
        for mode in ("servo", "queue"):
            with self.subTest(mode=mode), self.setup_fixture() as t:
                m, arm = t.m, t.arm
                m.open_program(programs.save(path.name, path.read_text(encoding="ascii")))
                arm.p[:] = [700, 80, 330, 180, 0, 0]
                arm.use_kinematics(kin)
                messages = []
                m.msg = lambda text, level="info": messages.append(text)

                def move(pose, **kwargs):
                    # The contact fixture moves instantly. Keep simulated joints in sync too.
                    q = arm.inverse_kin(pose, arm.q)
                    self.assertIsNotNone(q)
                    t.move(pose, **kwargs)
                    arm.q = list(q)

                arm.move_to_pose = move
                m.tick()
                t.cmd("setup", kind="table", size=3, clearance=20, turn=180)
                t.start()
                for _ in range(8):  # P1 is already recorded, then P2, P4, P3 and five more
                    t.touch()
                t.cmd("apply")
                self.assertIsNotNone(m.survey.grid)
                self.assertEqual(m.zero, [0., 0., 0.])
                np.testing.assert_allclose(m.points[1], [670.5, 80, 330], atol=.001)
                m.tick()
                m.command("mode", mode=mode)
                m.command("check")
                deadline = time.monotonic() + 5
                while m.check is None and time.monotonic() < deadline:
                    m.tick()
                    time.sleep(.01)
                self.assertIsNotNone(m.check, messages[-3:])
                self.assertEqual(m.check["worst"], "ok")
                self.assertAlmostEqual(m.check["min_z"], 0.)
                clock = Clock()
                clock.now = time.monotonic()
                with patch.object(M, "time", clock), patch.object(sim, "time", clock):
                    m.command("run", lift=0)
                    for _ in range(6000):
                        clock.sleep(.05)
                        m.tick()
                        if m.job is None:
                            break
                self.assertIsNone(m.job, messages[-3:])
                self.assertIn("Программа выполнена", messages[-1])
                self.assertFalse(any("фильтр углов выключен" in msg for msg in messages))
                self.assertEqual(bool(arm.servo_log), mode == "servo")
                self.assertEqual(bool(arm.queued), mode == "queue")
                np.testing.assert_allclose(arm.p[:3], [674.5, 76.5, 345.], atol=.01)
