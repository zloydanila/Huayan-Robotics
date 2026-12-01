"""Moving a computer's data from the old layout (modules/...) to data/ and calib/ -- on a fake repo (~0.1 s)."""
import os
import tempfile
import unittest

from rawshan.core.migrate import migrate_old_layout


def _touch(path, text="x"):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


class TestMigrate(unittest.TestCase):
    def setUp(self):
        self.repo = tempfile.mkdtemp(prefix="rawshan_migrate_")
        self.log = []
        m = lambda *p: os.path.join(self.repo, "modules", *p)      # noqa: E731
        _touch(m("wall_scan_test", "tests", "debug_runs", "20261126_101500", "result.json"))
        _touch(m("wall_scan_test", "tests", "walls", "w1", "wall.json"))
        _touch(m("wall_scan_test", "tests", "saved_calibration.json"))
        _touch(m("hand_eye", "runs", "20261125_120000", "poses.json"))
        _touch(m("hand_eye", "point_checks.json"))
        _touch(m("hand_eye", "hand_eye_20261126_055941.json"))
        _touch(m("hand_eye", "calib_view_01.png"))
        _touch(m("hand_eye", "calib_view_02.png"))
        _touch(m("elfin", "tool_slots.json"))
        _touch(m("elfin", "__pycache__", "x.pyc"))
        _touch(os.path.join(self.repo, "robot", "__pycache__", "service.cpython-312.pyc"))

    def _p(self, *p):
        return os.path.join(self.repo, *p)

    def test_moves_everything_and_cleans_up(self):
        n = migrate_old_layout(log=self.log.append, repo=self.repo)
        self.assertEqual(n, 9)
        for p in (("data", "runs", "20261126_101500", "result.json"), ("data", "walls", "w1", "wall.json"),
                  ("calib", "saved_calibration.json"), ("data", "handeye_runs", "20261125_120000", "poses.json"),
                  ("calib", "point_checks.json"), ("calib", "hand_eye_20261126_055941.json"),
                  ("data", "color_calib_views", "calib_view_02.png"), ("calib", "tool_slots.json")):
            self.assertTrue(os.path.isfile(self._p(*p)), p)
        self.assertFalse(os.path.exists(self._p("modules")))       # only __pycache__ was left -> removed
        self.assertFalse(os.path.exists(self._p("robot")))
        self.assertEqual(migrate_old_layout(log=self.log.append, repo=self.repo), 0)   # second run: nothing

    def test_never_overwrites(self):
        _touch(self._p("calib", "saved_calibration.json"), "NEW")
        migrate_old_layout(log=self.log.append, repo=self.repo)
        with open(self._p("calib", "saved_calibration.json")) as f:
            self.assertEqual(f.read(), "NEW")
        self.assertTrue(os.path.isfile(self._p("modules", "wall_scan_test", "tests", "saved_calibration.json")))
        self.assertTrue(any("не перенесено" in m for m in self.log))


if __name__ == "__main__":
    unittest.main()
