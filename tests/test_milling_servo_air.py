"""Offline checks for the short ServoEsJ air test shipped with S18.5."""
import json
from pathlib import Path
import tempfile
import unittest
import zipfile

from experiments.milling.servo_cycle_sim import replay
from rawshan.processes.milling import check, gcode


ROOT = Path(__file__).resolve().parents[1]
PROGRAM = ROOT / "examples/milling/ServoEsJ_10ms_60x40_AIR.nc"
TABLE = ROOT / "experiments/milling/servo_60x40_sim.json"


class ServoAirExample(unittest.TestCase):
    def test_geometry_and_clearance(self):
        text = PROGRAM.read_text(encoding="ascii")
        program = gcode.parse(text)
        self.assertFalse(program.errors or program.warnings)
        self.assertEqual([e.kind for e in program.events], ["end"])
        self.assertEqual(check.minimum_z(program, [0., 0., 0.]), .25)
        self.assertEqual(program.bounds("cut"), ((3., 3., .25), (57., 37., 1.)))
        self.assertEqual(program.moves[-1].pts[-1], (57., 37., 10.))
        arcs = [text.splitlines()[m.line-1].split()[0] for m in program.moves if m.arc]
        self.assertEqual(arcs, ["G3", "G2", "G2", "G3"])
        for move in program.moves:
            a, b = move.pts[0], move.pts[-1]
            if move.kind == "rapid" and a[:2] != b[:2]:
                self.assertEqual((a[2], b[2]), (10., 10.))

    def test_both_modes_send_the_same_trajectory_and_keep_plunge_feed(self):
        table = json.loads(TABLE.read_text(encoding="utf-8"))
        streams = []
        for fast in (False, True):
            with self.subTest(fast=fast), tempfile.TemporaryDirectory() as tmp:
                result = replay(PROGRAM, table, period_ms=10, servo_fast=fast, stress="slow_ik",
                                lift=10, trace_dir=Path(tmp), log=lambda _: None)
                self.assertFalse(result["blocked"])
                self.assertEqual(result["worst"], "ok")
                self.assertGreater(result["min_buffer_points"], 0)
                self.assertEqual(result["final"], [57., 37., 20.])
                with zipfile.ZipFile(result["trace"]) as z:
                    summary = json.loads(z.read("summary.json"))
                    self.assertEqual(summary["period_s"], .01)
                    self.assertIs(summary["servo_fast"], fast)
                    commands = json.loads(z.read("commands.json"))
                    self.assertEqual(sum(c["kind"] == "C" for c in commands), 4)
                    # Above +1 mm the planner can convert a G1 descent to rapid.
                    plunges = [c for c in commands if c.get("frm") and c["frm"][:2] == c["prog"][:2]
                               and c["prog"][2] < c["frm"][2] and not c.get("rapid")]
                    self.assertEqual([(c["frm"][2], c["prog"][2], c["speed"]) for c in plunges],
                                     [(1., .25, 1.5)] * 3)
                    rows = map(json.loads, z.read("events.jsonl").splitlines())
                    poses = [q for row in rows if row["event"] == "push" for q in row["joints"]]
                    self.assertEqual(len(poses), result["samples"])
                    streams.append(poses)
        self.assertEqual(len(streams), 2)
        self.assertEqual(streams[0], streams[1])
