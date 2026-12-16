"""Tests of core/formation_runner.py and of its glue in main.py.
Run from Aetherius/system:  python -m unittest tests.test_formation_runner"""
import json
import math
import time
import unittest
from types import SimpleNamespace

from core.formation import FormationParams, Phase, make_template, shape_targets
from core.formation_runner import LOST_STOP_S, FormationRunner
from core.robot import ControlState, RobotState

POOL = (0, 0, 640, 340)
WALLS = [(313.33, 0, 326.67, 130), (313.33, 230, 326.67, 360)]
STOP, POSITION = float(ControlState.STOP.value), float(ControlState.POSITION.value)


class Recorder:
    def __init__(self):
        self.sent = []

    def __call__(self, r, param, payload):
        self.sent.append((r, param, payload))

    def last(self, param):
        out = {}
        for r, p, v in self.sent:
            if p == param:
                out[r] = v
        return out


def scattered():
    return {1: (60.0, 80.0), 2: (250.0, 90.0), 3: (80.0, 280.0), 4: (220.0, 260.0), 5: (150.0, 170.0)}


class RunnerTest(unittest.TestCase):
    def setUp(self):
        self.send = Recorder()
        self.runner = FormationRunner(self.send, POOL, WALLS, margin=30.0,
                                      params=FormationParams(assemble_hold_s=1.0))

    def test_refuses_a_path_through_the_wall(self):
        problems = self.runner.start("triangle", 40.0, (540.0, 180.0), scattered(), start=(100.0, 180.0))
        self.assertTrue(problems)
        self.assertFalse(self.runner.running)
        self.assertEqual(self.send.sent, [])

    def test_refuses_unknown_shape_and_no_robot(self):
        self.assertTrue(self.runner.start("hexagon", 40.0, (200.0, 170.0), scattered()))
        self.assertTrue(self.runner.start("triangle", 40.0, (200.0, 170.0), {}))

    def test_start_puts_the_robots_in_position_mode(self):
        self.assertEqual(self.runner.start("triangle", 40.0, (230.0, 170.0), scattered()), [])
        self.assertEqual(self.send.last("state"), {r: POSITION for r in range(1, 6)})
        # start = centroid of the robots, shape facing the travel direction (to the right here)
        self.assertAlmostEqual(self.runner.ctrl.start[0], 152.0)
        self.assertAlmostEqual(self.runner.ctrl.orientation_deg, math.degrees(math.atan2(-(170 - 176), 230 - 152)))

    def test_lenient_box_applies_to_the_next_run_and_the_one_in_progress(self):
        self.assertFalse(self.runner.lenient)
        self.runner.start("triangle", 40.0, (230.0, 170.0), scattered())
        self.assertFalse(self.runner.ctrl.lenient)
        self.runner.set_lenient(True)
        self.assertTrue(self.runner.ctrl.lenient)
        self.runner.tick(scattered(), 0.0)
        self.assertTrue(self.runner.view()["lenient"])
        self.assertTrue(self.runner.log_entry()["lenient"])
        self.runner.stop()
        self.runner.start("triangle", 40.0, (230.0, 170.0), scattered())
        self.assertTrue(self.runner.ctrl.lenient)
        self.runner.set_lenient(False)
        self.assertFalse(self.runner.ctrl.lenient)

    def test_ticks_send_desired_pos_and_reach_the_end(self):
        positions = scattered()
        self.runner.start("triangle", 40.0, (230.0, 170.0), positions, start=(110.0, 170.0), orientation_deg=0.0)
        t, dt = 0.0, 0.2
        while t < 300 and not (self.runner.status and self.runner.status.phase == Phase.DONE
                               and self.runner.status.error < 2):
            st = self.runner.tick(dict(positions), t)
            for r, payload in self.send.last("desired_pos").items():   # robots drive to their target
                tx, ty = (float(v) for v in payload.split(","))
                x, y = positions[r]
                d = math.hypot(tx - x, ty - y)
                k = min(1.0, 7.0 * dt / d) if d > 1e-9 else 0.0
                positions[r] = (x + k * (tx - x), y + k * (ty - y))
            t += dt
        self.assertEqual(st.phase, Phase.DONE)
        self.assertEqual(st.center, (230.0, 170.0))
        self.assertEqual(set(self.send.last("desired_pos")), set(range(1, 6)))

    def test_a_robot_lost_too_long_stops_everybody(self):
        positions = scattered()
        self.runner.start("triangle", 40.0, (230.0, 170.0), positions)
        self.runner.tick(positions, 0.0)
        lost = {**positions, 3: None}
        self.runner.tick(lost, 1.0)
        self.assertTrue(self.runner.running)            # short loss: the center only freezes
        self.runner.tick(lost, 1.0 + LOST_STOP_S)
        self.assertFalse(self.runner.running)
        self.assertIn("Nemo3", self.runner.stop_reason)
        self.assertEqual(self.send.last("state"), {r: STOP for r in range(1, 6)})

    def test_stop_keeps_the_robots_put_in_another_mode(self):
        self.runner.start("triangle", 40.0, (230.0, 170.0), scattered())
        n = len(self.send.sent)
        self.runner.stop("mode changed", keep=[2])
        stopped = {r for r, p, v in self.send.sent[n:] if p == "state"}
        self.assertEqual(stopped, {1, 3, 4, 5})

    def test_log_entry_is_json(self):
        self.runner.start("v", 40.0, (230.0, 170.0), scattered())
        self.runner.tick(scattered(), 0.0)
        entry = self.runner.log_entry()
        json.dumps(entry)
        self.assertEqual(entry["phase"], "assemble")
        self.runner.stop("done")
        self.assertEqual(self.runner.log_entry(), {"ended": "done"})


class MainGlueTest(unittest.TestCase):
    """The formation methods of main.SwarmOrchestrator, on a stand-in object (no Tk, camera or broker)."""

    def setUp(self):
        import main
        self.Orch = main.SwarmOrchestrator
        published = self.published = []
        states = {r: RobotState(robot_id=r) for r in range(1, 6)}
        now = time.time()
        for r, (x, y) in scattered().items():
            states[r].x_pos, states[r].y_pos, states[r].last_detection = x, y, now
        self.app = SimpleNamespace(swarm_states=states,
                                   mqtt=SimpleNamespace(publish=lambda t, p: published.append((t, p))),
                                   root=SimpleNamespace(after=lambda ms, fn: None),
                                   FORMATION_PERIOD_MS=200)
        for name in ("_detected_positions", "start_formation", "stop_formation", "_formation_send",
                     "_formation_loop", "place_shape"):
            setattr(self.app, name, getattr(self.Orch, name).__get__(self.app))
        self.app.formation = FormationRunner(self.app._formation_send, POOL, WALLS)

    def test_stale_robot_is_not_detected(self):
        self.app.swarm_states[4].last_detection = time.time() - 5
        pos = self.app._detected_positions()
        self.assertIsNone(pos[4])
        self.assertEqual(pos[1], (60.0, 80.0))

    def test_start_tick_and_mode_change(self):
        self.assertEqual(self.app.start_formation("triangle", 40.0, (230.0, 170.0)), [])
        self.assertEqual(self.app.swarm_states[1].state, ControlState.POSITION)
        self.app._formation_loop()
        topics = {t for t, _ in self.published}
        self.assertIn("Nemo1/desired_pos", topics)
        x, y = (float(v) for v in dict(self.published)["Nemo1/desired_pos"].split(","))
        self.assertEqual((self.app.swarm_states[1].desired_x_pos, self.app.swarm_states[1].desired_y_pos), (x, y))
        # the user puts Nemo2 in direction mode: the run ends, Nemo2 is not sent STOP
        self.app.swarm_states[2].state = ControlState.DIRECTION
        n = len(self.published)
        self.app._formation_loop()
        self.assertFalse(self.app.formation.running)
        stops = {t for t, p in self.published[n:] if t.endswith("/state")}
        self.assertEqual(stops, {f"Nemo{r}/state" for r in (1, 3, 4, 5)})

    def test_fixed_shape_sends_the_places_around_the_click(self):
        problems, targets = self.app.place_shape("triangle", 60.0, (160.0, 170.0), 0.0)
        self.assertEqual(problems, [])
        self.assertEqual(sorted(targets), [1, 2, 3, 4, 5])
        # centered on the click, the template distances, one place per robot
        self.assertAlmostEqual(sum(p[0] for p in targets.values()) / 5, 160.0, places=6)
        self.assertAlmostEqual(sum(p[1] for p in targets.values()) / 5, 170.0, places=6)
        want = sorted(math.dist(a, b) for i, a in enumerate(make_template("triangle", 5, 60.0))
                      for b in make_template("triangle", 5, 60.0)[i + 1:])
        got = sorted(math.dist(targets[a], targets[b]) for a in targets for b in targets if a < b)
        for w, g in zip(want, got):
            self.assertAlmostEqual(w, g, places=6)
        # Hungarian: the same as the moving formation's assignment
        self.assertEqual(targets, shape_targets("triangle", 60.0, (160.0, 170.0), 0.0, scattered()))
        sent = dict(self.published)
        for r, (x, y) in targets.items():
            self.assertEqual(sent[f"Nemo{r}/state"], POSITION)
            self.assertAlmostEqual(sent[f"Nemo{r}/desired_x_pos"], x, places=1)
            self.assertEqual(self.app.swarm_states[r].state, ControlState.POSITION)
            self.assertAlmostEqual(self.app.swarm_states[r].desired_y_pos, y, places=1)

    def test_fixed_shape_only_with_the_detected_robots(self):
        self.app.swarm_states[4].last_detection = time.time() - 5
        problems, targets = self.app.place_shape("line", 60.0, (160.0, 170.0), 0.0)
        self.assertEqual(problems, [])
        self.assertEqual(sorted(targets), [1, 2, 3, 5])
        self.assertNotIn("Nemo4/state", dict(self.published))

    def test_fixed_shape_refused_on_the_wall_or_the_edge(self):
        for center in ((320.0, 60.0), (15.0, 170.0)):
            problems, targets = self.app.place_shape("triangle", 60.0, center, 0.0)
            self.assertTrue(problems)
            self.assertEqual(targets, {})
        self.assertEqual(self.published, [])

    def test_fixed_shape_ends_a_moving_formation_without_stopping_the_robots(self):
        self.app.start_formation("triangle", 40.0, (230.0, 170.0))
        n = len(self.published)
        problems, _ = self.app.place_shape("triangle", 60.0, (160.0, 170.0), 0.0)
        self.assertEqual(problems, [])
        self.assertFalse(self.app.formation.running)
        self.assertNotIn(STOP, [p for t, p in self.published[n:] if t.endswith("/state")])


if __name__ == "__main__":
    unittest.main()
