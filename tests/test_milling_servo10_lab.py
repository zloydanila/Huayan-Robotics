"""Small deterministic offline regressions. No workshop files or arm connection."""
import hashlib
import json
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np

from experiments.milling import servo10_lab as lab


class Servo10Lab(unittest.TestCase):
    def test_interpolate_only_residual_and_charge_for_short_tail(self):
        local = np.arange(60, dtype=float).reshape(10, 6)**2 * .0001
        full = local + .7 + .001*np.arange(10)[:, None]
        sparse = np.full_like(full, np.nan)
        sparse[[0, 4, 8, 9]] = full[[0, 4, 8, 9]]
        actual = lab.interpolate(local, sparse, 4)
        np.testing.assert_allclose(actual, full, atol=1e-12)
        self.assertEqual([k for k in range(10) if lab.needs_query(k, 4)], [0, 1, 5, 9])
        self.assertEqual(sum(lab.needs_query(k, 4) for k in range(9)), 3)
        sparse[4, 1] += .3
        with self.assertRaises(ValueError):
            lab.interpolate(local, sparse, 4)

    def test_vector_fk_matches_model(self):
        q = np.random.default_rng(42).uniform(-120, 120, (32, 6))
        for tcp in (None, lab.OFFSET):
            np.testing.assert_allclose(lab.xyz(q, tcp), [lab.kin.fk(r, tcp)[:3] for r in q], atol=1e-9)

    def test_reject_unmatched_program(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "trace.zip")
            with zipfile.ZipFile(path, "w") as z:
                z.writestr("mill_state.json", json.dumps({"check": {"digest": hashlib.sha256(b"a").hexdigest()}}))
                z.writestr("program.nc", b"b")
                z.writestr("summary.json", "{}")
                z.writestr("events.jsonl", "")
                z.writestr("commands.json", "[]")
            with self.assertRaisesRegex(ValueError, "Хеш"):
                lab.load_job(path)

    def test_real_filter_and_wire_with_in_memory_transport(self):
        start = (600., 0, 300., 180., 0., 0.)
        points = [(680., 0, 300.), (680., 0, 220.), (1010., 0, 220.)]
        cmds = [dict(kind="L", to=(*p, *start[3:]), speed=v, line=i, radius=0.)
                for i, (p, v) in enumerate(zip(points, (200., 200., 7.)))]
        cmds[0]["approach"] = "переход"
        job = dict(start=start, state=dict(lin_vmax=2000., fixed_rpy=start[3:],
                   tool_axis=[0., 0.], ucs=[680., 0, 215., 0, 0, 0]), cmds=cmds,
                   pauses={2: "M3"}, seed=[0., 0., 120., 0., 60., 0.])
        hashes = []
        for dt, latency, stride in ((10, 4, 1), (40, 14.9, 1), (10, 14.9, 4), (10, 14.9, 1)):
            chunks = lab.SV.chunks(cmds, job["pauses"], start, 2500., playback_dt=dt/1000)
            if not hashes:
                tables = lab.solutions(chunks, job["seed"])
            result, _ = lab.replay(job, chunks, tables, period_ms=dt, ik_ms=latency, stride=stride)
            if stride == 1 and latency > dt:
                self.assertEqual(result["points"], 0)
                self.assertIn("слишком медленный", result["result"])
                continue
            self.assertEqual(result["result"], "ok", result)
            self.assertEqual(len(result["start_rates"]), 3)
            self.assertEqual(result["points"], sum(len(c["poses"]) for c in chunks))
            self.assertEqual(result["queries"], sum(1 + (len(c["poses"])-2+stride)//stride for c in chunks))
            self.assertGreater(result["lead_ms"], 0)
            hashes.append(result["wire_sha256"])
        self.assertEqual(hashes[0], hashes[1])
        self.assertNotEqual(hashes[0], hashes[2])

        # Good prefill alone does not guarantee that the following packets will be on time.
        late, _ = lab.replay(job, chunks, tables, ik_ms=5.1)
        self.assertGreater(late["start_rates"][-1], 100)
        self.assertNotEqual(late["result"], "ok")
        self.assertLess(late["points"], sum(len(c["poses"]) for c in chunks))
        faster, _ = lab.replay(job, chunks, tables, ik_ms=5.1, idle_ms=0, jitter=True)
        self.assertEqual(faster["result"], "ok", faster)
        self.assertEqual(faster["wire_sha256"], hashes[0])
