"""Tests of analyse_formation.py on a log written like main.py does (robots + formation entry).
Run from Aetherius/system:  python -m unittest tests.test_analyse_formation"""
import io
import json
import math
import os
import tempfile
import unittest
from contextlib import redirect_stdout

import analyse_formation as af
from core.formation import FormationParams
from core.formation_runner import FormationRunner

POOL = (0, 0, 640, 340)
WALLS = [(313.33, 0, 326.67, 130), (313.33, 230, 326.67, 360)]


def write_log(path, stop_at=None):
    """Two runs: one that ends DONE, then one stopped by hand. Robots go 30 %/s toward their target."""
    targets = {}

    def send(r, param, payload):
        if param == "desired_pos":
            x, y = payload.split(",")
            targets[r] = (float(x), float(y))

    runner = FormationRunner(send, POOL, WALLS, margin=30.0, params=FormationParams(v_max=10, assemble_hold_s=1))
    pos = {1: (60.0, 80.0), 2: (250.0, 90.0), 3: (80.0, 280.0), 4: (220.0, 260.0), 5: (150.0, 170.0)}
    dt, t = 0.2, 0.0
    rows = []

    def log_row():
        row = {"robots": {str(r): {"x": round(p[0], 1), "y": round(p[1], 1)} for r, p in pos.items()},
               "t": round(t, 2)}
        entry = runner.log_entry()
        if entry is not None:
            row["formation"] = entry
        rows.append(row)

    for _ in range(5):
        log_row()
        t += dt
    for end, limit in (((250.0, 170.0), None), ((120.0, 170.0), 40)):
        assert runner.start("triangle", 50.0, end, pos) == []
        steps = 0
        while runner.running and steps < 2000 and (limit is None or steps < limit):
            runner.tick(pos, t)
            for r, (tx, ty) in targets.items():
                x, y = pos[r]
                pos[r] = (x + 0.3 * dt * (tx - x) * 5, y + 0.3 * dt * (ty - y) * 5)
            log_row()
            t += dt
            steps += 1
            if limit is None and runner.status.phase.value == "done" and steps % 10 == 0:
                break
        runner.stop("stopped by the user")
        for _ in range(3):
            log_row()
            t += dt
    with open(path, "w") as f:
        for row in rows:
            f.write(json.dumps(row) + "\n")


class AnalyseTest(unittest.TestCase):
    def setUp(self):
        fd, self.path = tempfile.mkstemp(suffix=".jsonl")
        os.close(fd)
        write_log(self.path)

    def tearDown(self):
        os.remove(self.path)

    def test_finds_both_runs(self):
        runs = af.load_runs(self.path)
        self.assertEqual(len(runs), 2)
        first, second = (af.summarize(r) for r in runs)
        self.assertEqual(first["shape"], "triangle")
        self.assertEqual(first["robots"], [1, 2, 3, 4, 5])
        self.assertEqual(first["ended"], "stopped by the user")
        self.assertIsNotNone(first["assemble_s"])
        self.assertIsNotNone(first["move_s"])
        self.assertIn("move_error", first)
        self.assertEqual(len(first["pairs"]), 10)
        # once arrived, the measured distances follow the template
        self.assertLess(max(abs(p["diff"]) for p in first["pairs"]), 5.0)
        self.assertEqual(second["ended"], "stopped by the user")

    def test_main_prints_and_plots(self):
        out_png = self.path + ".png"
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertEqual(af.main([self.path, "--plot", out_png]), 0)
        self.assertIn("=== Run 1: triangle of 5", buf.getvalue())
        self.assertTrue(os.path.getsize(out_png) > 1000)
        os.remove(out_png)

    def test_log_without_formation(self):
        with open(self.path, "w") as f:
            f.write(json.dumps({"robots": {}, "t": 0.0}) + "\n")
        with redirect_stdout(io.StringIO()):
            self.assertEqual(af.main([self.path]), 1)


if __name__ == "__main__":
    unittest.main()
