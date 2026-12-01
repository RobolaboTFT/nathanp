"""PID telemetry (Nemo{i}/telemetry) and the step-response analysis of step_test.py.
Run from Aetherius/system:  python -m unittest tests.test_step_test"""
import math
import os
import unittest
from types import SimpleNamespace

import numpy as np

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import simulation as sim  # noqa: E402
import step_test as st  # noqa: E402


def row(t_ms, setpoint, measured, state=1, m=90.0):
    err = math.nan if math.isnan(setpoint) else float(st.wrap180(setpoint - measured))
    return {"t_ms": t_ms, "state": state, "setpoint": setpoint, "measured": measured % 360, "error": err,
            "p": 0.0, "i": 0.0, "d": 0.0, "M1": m, "M2": m, "M3": m, "level": 0.4}


def first_order(start, amplitude, tau=0.5, before=1.0, after=6.0, period_ms=20):
    """Hold start, then step of amplitude with a first-order response (no overshoot)."""
    rows, t = [], 0
    while t < before * 1000:
        rows.append(row(t, start % 360, start))
        t += period_ms
    t0 = t
    while t < (before + after) * 1000:
        x = (t - t0) / 1000.0
        rows.append(row(t, (start + amplitude) % 360, start + amplitude * (1 - math.exp(-x / tau))))
        t += period_ms
    return rows


class ParseLineTest(unittest.TestCase):
    def test_line_of_the_firmware(self):
        r = st.parse_line("1,123456,1,90.00,45.50,44.50,1.3350,0.0100,-0.0200,150.0,150.0,150.0,0.40")
        self.assertEqual(r["t_ms"], 123456)
        self.assertEqual(r["state"], 1)
        self.assertAlmostEqual(r["error"], 44.5)
        self.assertAlmostEqual(r["level"], 0.4)

    def test_nan_when_no_pid(self):
        r = st.parse_line("1,10,3,nan,20.00,nan,nan,nan,nan,90.0,90.0,90.0,0.00")
        self.assertTrue(math.isnan(r["setpoint"]))

    def test_other_versions_and_garbage_are_refused(self):
        self.assertIsNone(st.parse_line("2,10,3,nan,20.00,nan,nan,nan,nan,90.0,90.0,90.0,0.00"))
        self.assertIsNone(st.parse_line("87.3"))
        self.assertIsNone(st.parse_line("1,a,b"))


class MetricsTest(unittest.TestCase):
    def test_first_order(self):
        m = st.step_metrics(first_order(10, 90, tau=0.5))
        self.assertEqual(m["amplitude_deg"], 90)
        self.assertAlmostEqual(m["rise_time_s"], 0.5 * math.log(9), delta=0.03)   # 2.2 tau
        self.assertEqual(m["overshoot_pct"], 0)
        self.assertAlmostEqual(m["settling_time_s"], -0.5 * math.log(0.05), delta=0.03)  # 3 tau
        self.assertAlmostEqual(m["steady_state_error_deg"], 0, delta=0.1)
        self.assertEqual(m["gaps"], 0)

    def test_step_across_north(self):
        # 340 -> 70 deg, the short way (+90): the compass jumps from 359 to 0 on the way
        m = st.step_metrics(first_order(340, 90, tau=0.5))
        self.assertEqual(m["amplitude_deg"], 90)
        self.assertEqual(m["overshoot_pct"], 0)
        self.assertAlmostEqual(m["steady_state_error_deg"], 0, delta=0.1)

    def test_negative_step_and_overshoot(self):
        rows, t = [row(t, 100, 100) for t in range(0, 1000, 20)], 1000
        while t < 7000:
            x = (t - 1000) / 1000.0
            # underdamped: overshoot of exp(-pi * zeta / sqrt(1 - zeta^2)) = 16.3 % for zeta = 0.5
            zeta, wn = 0.5, 4.0
            wd = wn * math.sqrt(1 - zeta ** 2)
            y = 1 - math.exp(-zeta * wn * x) * (math.cos(wd * x) + zeta / math.sqrt(1 - zeta ** 2) * math.sin(wd * x))
            rows.append(row(t, 40, 100 - 60 * y))
            t += 20
        m = st.step_metrics(rows)
        self.assertEqual(m["amplitude_deg"], -60)
        self.assertAlmostEqual(m["overshoot_pct"], 16.3, delta=0.5)

    def test_setpoint_change_before_the_step(self):
        # The robot was in state 1 aiming at 0: the test first sets the current heading (30), then steps to 120
        rows = [row(t, 0, 30) for t in range(0, 200, 20)] + first_order(30, 90)
        for r in rows[10:]:
            r["t_ms"] += 200
        self.assertEqual(st.step_metrics(rows, target=120)["amplitude_deg"], 90)
        self.assertEqual(st.step_metrics(rows)["amplitude_deg"], 90)   # last jump without the target

    def test_saturation_and_gaps(self):
        rows = first_order(0, 90)
        for r in rows[60:80]:
            r["M1"] = 160.0                       # 90 + 70 = max_cmd
        del rows[100:110]                         # 10 lost messages
        m = st.step_metrics(rows)
        self.assertGreater(m["saturation_pct"], 0)
        self.assertEqual(m["gaps"], 1)

    def test_no_step(self):
        self.assertIn("error", st.step_metrics([row(t, 50, 50) for t in range(0, 2000, 20)]))
        self.assertIn("error", st.step_metrics([row(t, math.nan, 50, state=3) for t in range(0, 2000, 20)]))


class FilesTest(unittest.TestCase):
    def test_csv_round_trip(self):
        import tempfile
        rows = first_order(0, 45)
        rows[0]["setpoint"] = math.nan
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "data.csv")
            st.save_csv(path, rows)
            back = st.load_csv(path)
        self.assertEqual(len(back), len(rows))
        self.assertTrue(math.isnan(back[0]["setpoint"]))
        self.assertEqual(back[-1]["t_ms"], rows[-1]["t_ms"])


def send(r_id, param, payload):
    sim.on_message(None, None, SimpleNamespace(topic=f"Nemo{r_id}/{param}", payload=payload.encode()))


class SimulatorTelemetryTest(unittest.TestCase):
    def setUp(self):
        self.r_id = next(iter(sim.robots))
        self.robot = sim.robots[self.r_id]

    def tearDown(self):
        send(self.r_id, "telemetry_on", "0")
        send(self.r_id, "state", "3")

    def test_switch_on_for_n_seconds_and_off(self):
        send(self.r_id, "telemetry_on", "30")
        self.assertAlmostEqual(self.robot.telemetry_until - sim.CLOCK(), 30, delta=1)
        send(self.r_id, "telemetry_on", "100000")                     # capped like the firmware
        self.assertAlmostEqual(self.robot.telemetry_until - sim.CLOCK(), sim.TELEMETRY_MAX_S, delta=1)
        send(self.r_id, "telemetry_on", "0")
        self.assertLessEqual(self.robot.telemetry_until, sim.CLOCK())

    def test_line_matches_the_pid(self):
        for name, value in (("Kp1", "0.03"), ("Ki1", "0"), ("Kd1", "0"), ("level", "40"),
                            ("desired_rotation", str((self.robot.angle + 10) % 360)), ("state", "1")):
            send(self.r_id, name, value)
        for _ in range(10):                       # the slew rate needs a few steps to reach the command
            self.robot.update_PID(0.02)
        r = st.parse_line(self.robot.telemetry_line())
        self.assertIsNotNone(r)
        self.assertEqual(r["state"], 1)
        self.assertAlmostEqual(r["error"], 10, delta=0.01)
        self.assertAlmostEqual(r["p"], 0.03 * 10, places=3)
        self.assertAlmostEqual(r["p"] + r["i"] + r["d"], (self.robot.M1 - 90) / (90 * math.sqrt(3) / 2) / 0.4,
                               delta=1e-3)

    def test_no_pid_in_stop(self):
        send(self.r_id, "state", "3")
        self.robot.update_PID(0.02)
        r = st.parse_line(self.robot.telemetry_line())
        self.assertEqual(r["state"], 3)
        self.assertTrue(np.isnan(r["setpoint"]) and np.isnan(r["p"]))


if __name__ == "__main__":
    unittest.main()
