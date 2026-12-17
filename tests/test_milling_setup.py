"""Automatic UCS and grid sequence. Fake controller, no hardware or calibration writes."""
import json
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_machine as fixture
from rawshan.processes.milling import guided, programs, ucs


class SetupTest(unittest.TestCase):
    def setUp(self):
        t = fixture.MachineTest()
        t.setUp()
        self.addCleanup(t.tearDown)
        self.m, self.arm = t.m, t.arm
        self.m.open_program("sq.nc")
        self.m._store["tool_axis_src"] = "touches"
        self.arm.p[:] = (500, 0, 100, 0, 90, 0)
        self.m.tick()
        self.arm.move_to_pose = self.move
        settled = patch.object(guided, "SETTLE", 0)
        settled.start()
        self.addCleanup(settled.stop)

    def move(self, pose, speed_mm_s, acc_mm_s2, radius_mm):
        self.assertEqual(radius_mm, 0)
        self.assertLessEqual(speed_mm_s, 40)
        self.arm.moves.append(tuple(pose))
        self.arm.p[:] = pose

    def cmd(self, name, **args):
        self.m.command("surface_"+name, rev=self.m.surface_rev, **args)
        json.dumps(self.m.snapshot(), allow_nan=False)

    def pump(self):
        for _ in range(500):
            g = self.m.guide
            if not g or g.phase == "wait":
                return
            g.heartbeat(7)
            self.m.tick()
        self.fail(self.m.snapshot()["surface"])

    def plan(self, kind="wall", size=3, clearance=20):
        self.cmd("setup", kind=kind, size=size, clearance=clearance)
        self.assertFalse(self.arm.moves)

    def start(self):
        g = self.m.guide
        self.cmd("setup_start", owner=7, kind=g.axes["kind"], size=g.size, clearance=g.clearance, turn=g.axes["turn"])
        self.m.tick()  # no movement before first heartbeat
        self.assertFalse(self.arm.moves)
        self.pump()

    def touch(self, steps=6):
        for _ in range(steps):
            self.cmd("step", owner=7, step=-2)
            self.pump()
        before = len(self.arm.moves)
        frame = self.m.guide.frame.copy()
        tip = ucs.to_ucs(frame, self.arm.p[:3])
        self.cmd("next", owner=7)
        self.pump()
        # First movement after every confirmation must be a separate normal retract.
        np.testing.assert_allclose(ucs.to_ucs(frame, self.arm.moves[before][:3]), [*tip[:2], 20], atol=.001)

    @patch("rawshan.processes.milling.wrist.J6_START_BLOCK", True)   # запрет выключен по умолчанию (2026-12-15)
    def test_j6_before_setup_and_before_accepting_plan(self):
        self.m.points[0] = [1, 2, 3]
        q = self.arm.read_joint_pose()
        self.arm.read_joint_pose = lambda: (*q[:5], -357.)
        with self.assertRaisesRegex(RuntimeError, "запас 3.00°"):
            self.plan()
        self.arm.read_joint_pose = lambda: q
        self.plan()
        self.arm.read_joint_pose = lambda: (*q[:5], 353.)
        with self.assertRaisesRegex(RuntimeError, "от 10°"):
            self.start()
        self.assertEqual(self.m.points[0], [1, 2, 3])
        self.assertFalse(self.arm.moves or self.arm.queued or self.arm.servo_log)

    def test_wall_grid_reuses_corners_and_waits_for_apply(self):
        self.plan()
        self.assertEqual(len(self.m.guide.stops), 8)
        self.start()
        np.testing.assert_allclose(np.array(self.arm.moves)[:, :3],
                                   [[480, 0, 100], [480, -53, 100], [488, -53, 100]], atol=.001)
        with self.assertRaises(RuntimeError):
            self.cmd("next", owner=7)
        for i in range(8):
            self.assertIsNotNone(self.m.guide, self.m.surface_notice)
            if i < 3:
                self.assertIsNone(self.m.ucs)
            if i == 3:
                self.assertEqual(self.m.survey.missing, 5)
                self.assertEqual(self.m.survey.target(), [26.5, 33.])
            self.touch(5 if i == 1 else 6)
        self.assertIsNone(self.m.guide)
        self.assertEqual(self.m.zero, [0., 0., 0.])
        self.assertAlmostEqual(self.m.twist.z4, 2.)
        self.assertAlmostEqual(self.m.survey.raw[-1, -1], 2.)
        self.assertIsNone(self.m.survey.grid)
        with self.assertRaises(RuntimeError):
            self.m.start_check()
        self.cmd("apply")
        self.assertIsNotNone(self.m.survey.grid)
        self.assertIsNone(self.m.job)

    def test_floor_no_grid_or_dense(self):
        for size in (0, 5):
            self.arm.moves.clear()
            self.arm.p[:] = (300, 10, 100, 180, 0, 0)
            self.plan("table", size)
            self.start()
            np.testing.assert_allclose(self.arm.moves[0][:3], [300, 10, 120])
            for _ in range(size**2 - 1 if size else 3):
                self.touch()
            self.assertIsNone(self.m.guide)
            self.assertIsNotNone(self.m.ucs)
            self.assertEqual(self.m.touch_seq % 4, 0)
            self.assertAlmostEqual(self.arm.p[2], 120)
            if size:
                self.assertEqual(len(self.m.survey.controls), 21)
                self.assertIsNotNone(self.m.survey.candidate)
            else:
                self.assertIsNone(self.m.survey)
                self.assertEqual(self.m.surface_method, "fast")

    def test_table_turn_controls_route_and_preserves_outward_retract(self):
        for turn, vx, vy in ((180, -1, 0), (90, 0, 1), (270, 0, -1), (0, 1, 0)):
            with self.subTest(turn=turn):
                self.arm.moves.clear()
                self.arm.p[:] = (300, 10, 100, 180, 0, 0)
                self.cmd("setup", kind="table", size=3, clearance=20, turn=turn)
                a = self.m.guide.snapshot()["setup"]
                self.assertEqual(a["turn"], turn)
                x, y, z = [vx, vy, 0], [-vy, vx, 0], [0, 0, 1]
                np.testing.assert_allclose(a["axes"], np.column_stack([x, y, z]), atol=1e-6)
                with self.assertRaisesRegex(RuntimeError, "Пересчитайте"):
                    self.cmd("setup_start", owner=7, kind="table", size=3, clearance=20, turn=(turn+90)%360)
                self.assertFalse(self.arm.moves or self.m.guiding)
                self.start()
                np.testing.assert_allclose(np.array(self.arm.moves)[:, :3],
                                           [[300, 10, 120], [300+53*vx, 10+53*vy, 120],
                                            [300+53*vx, 10+53*vy, 112]], atol=.001)
                for _ in range(8):
                    self.touch()
                np.testing.assert_allclose(ucs.rot(*self.m.ucs[3:]), a["axes"], atol=1e-6)
                self.assertIsNotNone(self.m.survey.candidate)
                self.assertIsNone(self.m.job)

    def test_inconsistent_touch_waits_for_operator_and_can_be_rechecked(self):
        self.plan()
        self.start()
        for _ in range(5):  # +2 mm over a 53 mm baseline is already >2 degrees
            self.cmd("step", owner=7, step=-2)
            self.pump()
        before = len(self.arm.moves)
        self.assertIn("ΔZ +2.00", self.m.guide.snapshot()["setup"]["contact_issue"])
        with self.assertRaisesRegex(RuntimeError, "наклон"):
            self.cmd("next", owner=7)
        self.assertEqual(self.m.guide.phase, "wait")
        self.assertIsNone(self.m.points[1])
        self.assertEqual(len(self.arm.moves), before)
        self.cmd("step", owner=7, step=.1)
        self.pump()
        self.cmd("step", owner=7, step=-.1)
        self.pump()
        self.touch(1)
        self.touch()
        for _ in range(4):
            self.cmd("step", owner=7, step=-2)
            self.pump()
        with self.assertRaisesRegex(RuntimeError, "1–2–3"):
            self.cmd("next", owner=7)
        self.assertIsNone(self.m.points[2])
        self.assertIsNone(self.m.ucs)
        self.touch(2)
        self.assertIsNotNone(self.m.ucs)

    def test_invalid_turn_and_axis_diagnostic(self):
        for turn in (True, 1, -90, 180., "0", None):
            with self.assertRaisesRegex(RuntimeError, "направление"):
                self.cmd("setup", kind="wall", size=0, clearance=20, turn=turn)
        self.arm.p[4] = 82
        with self.assertRaisesRegex(RuntimeError, "8.00°"):
            self.plan()
        self.assertFalse(self.arm.moves)

    def test_wrong_kind_axis_clearance_direction(self):
        for args in (("table",), ("wall", 4), ("wall", 3, 10), ("other",)):
            with self.assertRaises(RuntimeError):
                self.plan(*args)
        self.arm.p[4] = -90
        with self.assertRaises(RuntimeError):
            self.plan()
        self.arm.p[4] = 90
        self.m._store.pop("tool_axis_src")
        with self.assertRaises(RuntimeError):
            self.plan()
        self.assertFalse(self.arm.moves)

    def test_stale_preview_and_disconnect(self):
        self.plan()
        self.arm.p[0] += .4
        with self.assertRaises(RuntimeError):
            self.start()
        self.assertIsNone(self.m.points[0])
        self.plan()
        self.start()
        with self.assertRaises(RuntimeError):
            self.cmd("step", owner=9, step=-2)
        with self.assertRaises(RuntimeError):
            self.m.command("ucs_tool")
        self.m.guide.last_seen -= 5
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertIsNone(self.m.ucs)
        self.assertEqual(len(self.arm.moves), 3)

    def test_wrong_button_or_modified_choice_cannot_start(self):
        self.plan()
        with self.assertRaises(RuntimeError):
            self.cmd("start", owner=7)
        with self.assertRaises(RuntimeError):
            self.cmd("setup_start", kind="wall", size=5, clearance=20, owner=7)
        self.assertIsNone(self.m.points[0])
        self.assertFalse(self.m.guiding)

    def test_noncoincident_corner_blocks_unplanned_grid_motion(self):
        self.plan()
        self.start()
        self.touch()
        self.touch()
        # A small positioning error passes the approach tolerance but must not silently
        # reuse a measurement >0.05 mm away, or add an unconfirmed stop to the grid.
        self.arm.p[2] += .12
        self.touch()
        self.assertIsNone(self.m.guide)
        self.assertIsNone(self.m.survey)
        with self.assertRaises(RuntimeError):
            self.m.start_check()
        self.assertAlmostEqual(self.arm.p[0], 480)

    def test_changed_orientation_and_unreachable_route(self):
        self.plan()
        self.arm.p[4] += .5
        with self.assertRaises(RuntimeError):
            self.start()
        self.arm.p[4] -= .5
        self.arm.inverse_kin = lambda *a, **k: None
        self.start()
        self.assertIsNone(self.m.guide)
        self.assertFalse(self.arm.moves)

    def test_file_change_cancels(self):
        self.plan()
        self.start()
        programs.save("sq.nc", fixture.ARCS)
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertIsNone(self.m.ucs)
        self.assertEqual(len(self.arm.moves), 3)

    def test_stop_after_first_contact_and_stale_confirm(self):
        self.plan()
        self.start()
        self.touch()
        self.m.stop()
        with self.assertRaises(RuntimeError):
            self.cmd("next", owner=7)
        self.assertIsNone(self.m.ucs)
        self.assertIsNone(self.m.survey)
        self.assertIsNone(self.m.guide)
