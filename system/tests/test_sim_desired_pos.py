"""Nemo{i}/desired_pos in the simulator: same behaviour as the firmware.
Run from Aetherius/system:  python -m unittest tests.test_sim_desired_pos"""
import os
import unittest
from types import SimpleNamespace

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import simulation as sim  # noqa: E402


def send(r_id, param, payload):
    sim.on_message(None, None, SimpleNamespace(topic=f"Nemo{r_id}/{param}", payload=payload.encode()))


class DesiredPosTest(unittest.TestCase):
    def setUp(self):
        self.r_id = next(iter(sim.robots))
        self.robot = sim.robots[self.r_id]
        send(self.r_id, "desired_x_pos", "100")
        send(self.r_id, "desired_y_pos", "100")
        self.robot.integral2 = 0.7          # as if the direction loop had been running

    def test_small_moves_keep_the_controllers(self):
        send(self.r_id, "desired_pos", "103,101")
        self.assertEqual(self.robot.integral2, 0.7)
        self.assertAlmostEqual(self.robot.desired_x_pos, 103 * sim.WIDTH / sim.FRAME_W)
        self.assertAlmostEqual(self.robot.desired_y_pos, 101 * sim.HEIGHT / sim.FRAME_H)

    def test_a_jump_is_a_new_goal(self):
        send(self.r_id, "desired_pos", "200,100")
        self.assertEqual(self.robot.integral2, 0.0)

    def test_jump_threshold_is_tunable_in_camera_px(self):
        send(self.r_id, "target_jump", "150")
        send(self.r_id, "desired_pos", "200,100")      # 100 camera px
        self.assertEqual(self.robot.integral2, 0.7)
        send(self.r_id, "target_jump", "30")           # back to the default for the other tests

    def test_old_topics_still_reset(self):
        send(self.r_id, "desired_x_pos", "101")
        self.assertEqual(self.robot.integral2, 0.0)


if __name__ == "__main__":
    unittest.main()
