"""Tool pick-up / return at a taught spot (rawshan/hw/tool/tool_station.py): teaching, checks, steps."""
import os
import sys
import tempfile
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from rawshan.hw.tool import tool_station as TS  # noqa: E402

DOCK = (500.0, -200.0, 150.0, 180.0, 0.0, 90.0)
APPROACH = (500.0, -200.0, 230.0, 180.0, 0.0, 90.0)     # 8 cm straight above


def taught():
    slots = TS.load(os.path.join(tempfile.mkdtemp(), "none.json"))
    TS.teach(slots, 1, "approach", APPROACH)
    TS.teach(slots, 1, "dock", DOCK)
    return slots


class Teach(unittest.TestCase):
    def test_empty_file_gives_untaught_slots(self):
        slots = TS.load(os.path.join(tempfile.mkdtemp(), "none.json"))
        self.assertEqual(sorted(slots), [1, 2, 3])
        self.assertIn("не обучено", TS.check_slot(slots[1]))

    def test_teach_save_load(self):
        slots = taught()
        path = os.path.join(tempfile.mkdtemp(), "slots.json")
        TS.save(slots, path)
        back = TS.load(path)
        self.assertEqual(back[1]["dock"], list(DOCK))
        self.assertIsNone(TS.check_slot(back[1]))

    def test_approach_too_close_or_too_far(self):
        slots = taught()
        TS.teach(slots, 1, "approach", (500.0, -200.0, 160.0, 180.0, 0.0, 90.0))
        self.assertIn("отведите", TS.check_slot(slots[1]))
        TS.teach(slots, 1, "approach", (500.0, -200.0, 450.0, 180.0, 0.0, 90.0))
        self.assertIn("подведите ближе", TS.check_slot(slots[1]))

    def test_turned_between_the_points_is_refused(self):
        slots = taught()
        TS.teach(slots, 1, "approach", (500.0, -200.0, 230.0, 180.0, 0.0, 95.0))
        self.assertIn("прямым", TS.check_slot(slots[1]))

    def test_approach_must_be_above_the_dock(self):
        slots = taught()
        TS.teach(slots, 1, "approach", (500.0, -200.0, 70.0, 180.0, 0.0, 90.0))      # 8 cm BELOW
        self.assertIn("не выше стыковки", TS.check_slot(slots[1]))
        TS.teach(slots, 1, "approach", (580.0, -200.0, 155.0, 180.0, 0.0, 90.0))     # 8 cm to the side
        self.assertIn("не выше стыковки", TS.check_slot(slots[1]))
        with self.assertRaises(TS.TeachError):
            TS.steps(slots[1], "pick")                                          # and pick refuses it
        TS.teach(slots, 1, "approach", (530.0, -200.0, 230.0, 180.0, 0.0, 90.0))     # above, a bit aslant: fine
        self.assertIsNone(TS.check_slot(slots[1]))

    def test_rotation_diff(self):
        self.assertAlmostEqual(TS.rotation_diff_deg(DOCK, DOCK), 0.0, places=6)
        self.assertAlmostEqual(TS.rotation_diff_deg(DOCK, (0, 0, 0, 180.0, 0.0, 100.0)), 10.0, places=6)

    def test_bad_slot_or_point(self):
        with self.assertRaises(TS.TeachError):
            TS.teach(taught(), 7, "dock", DOCK)
        with self.assertRaises(TS.TeachError):
            TS.teach(taught(), 1, "middle", DOCK)


class StartCheck(unittest.TestCase):
    """Pick / place go to the approach point by a straight line: only from near it and not from below."""

    def test_near_and_above_is_fine(self):
        self.assertIsNone(TS.start_check(taught()[1], (560.0, -150.0, 300.0, 180.0, 0.0, 90.0)))

    def test_far_is_refused(self):
        why = TS.start_check(taught()[1], (500.0, 200.0, 230.0, 180.0, 0.0, 90.0))      # 40 cm aside
        self.assertIn("40 см от точки подхода", why)

    def test_below_is_refused(self):
        why = TS.start_check(taught()[1], (560.0, -200.0, 160.0, 180.0, 0.0, 90.0))     # 7 cm lower, beside
        self.assertIn("ниже точки подхода", why)

    def test_untaught_slot_has_no_start_problem(self):
        self.assertIsNone(TS.start_check(taught()[2], (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)))


class Steps(unittest.TestCase):
    def test_pick(self):
        st = TS.steps(taught()[1], "pick")
        self.assertEqual([k for k, _, _ in st], ["move", "pause", "move", "lock", "expect", "move"])
        self.assertEqual(st[2][1], (DOCK, TS.DOCK_SPEED_MM_S))       # slow into the plate, only after «Продолжить»
        self.assertEqual(st[4][1], True)
        self.assertEqual(st[5][1], (APPROACH, TS.DOCK_SPEED_MM_S))   # slow out with the tool

    def test_place(self):
        st = TS.steps(taught()[1], "place")
        self.assertEqual([k for k, _, _ in st], ["move", "pause", "move", "unlock", "expect", "move"])
        self.assertEqual(st[4][1], False)

    def test_untaught_slot_refused(self):
        with self.assertRaises(TS.TeachError):
            TS.steps(taught()[2], "pick")

    def test_recovery(self):
        self.assertEqual([k for k, _, _ in TS.recovery(taught()[1], "pick")], ["unlock", "move"])
        self.assertEqual([k for k, _, _ in TS.recovery(taught()[1], "place")], ["move"])


if __name__ == "__main__":
    unittest.main()
