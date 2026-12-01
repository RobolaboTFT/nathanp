"""The simulator's control loop copies the firmware: heading PID (anti-windup, filtered derivative,
no derivative kick), ESC protection and the position loop of state 2.
Run from Aetherius/system:  python -m unittest tests.test_sim_firmware_pid"""
import math
import os
import unittest
from types import SimpleNamespace

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import simulation as sim  # noqa: E402

DT = 0.02


def send(r_id, param, payload):
    sim.on_message(None, None, SimpleNamespace(topic=f"Nemo{r_id}/{param}", payload=payload.encode()))


def fresh_robot():
    return sim.RobotPhysique(1, 300.0, 300.0, (0, 0, 0))


def rotate(robot, kp, ki, kd, error, level=0.4):
    robot.Kp1, robot.Ki1, robot.Kd1, robot.level = kp, ki, kd, level
    robot.desired_rotation = (robot.angle + error) % 360
    robot.state = 1
    robot.reset_val()


class HeadingPidTest(unittest.TestCase):
    def test_anti_windup(self):
        r = fresh_robot()
        rotate(r, 0.0, 0.1, 0.0, 90)
        for _ in range(500):                      # 10 s at 90 deg of error without moving
            r.update_PID(DT)
        self.assertAlmostEqual(abs(r.Ki1 * r.integral), r.i_term_max, places=6)
        self.assertAlmostEqual(r.tel[3], r.i_term_max, places=6)

    def test_no_derivative_kick_then_filtered(self):
        r = fresh_robot()
        rotate(r, 0.0, 0.0, 1.0, 30)
        r.update_PID(DT)
        self.assertEqual(r.tel[4], 0.0)           # first step after the reset: no derivative
        r.angle += 1.0                            # the error drops by 1 deg in one step: -50 deg/s
        r.update_PID(DT)
        self.assertAlmostEqual(r.tel[4], r.d_filter * -50.0, places=3)

    def test_derivative_across_north(self):
        r = fresh_robot()
        r.angle = 359.5
        rotate(r, 0.0, 0.0, 1.0, 180.0)           # error +180 -> wraps to -180 after a small turn
        r.update_PID(DT)
        r.angle = 0.5
        r.update_PID(DT)
        self.assertLess(abs(r.tel[4]), r.d_filter * 60)   # 1 deg / 20 ms, not a 360 deg jump

    def test_firmware_defaults(self):
        r = fresh_robot()
        self.assertEqual((r.Kp1, r.Ki1, r.Kd1), (0.03, 0.01, 0.01))
        self.assertEqual((r.max_cmd, r.slew_rate, r.deadband), (70.0, 200.0, 3.0))


class EscProtectionTest(unittest.TestCase):
    def test_slew_rate_and_amplitude_limit(self):
        r = fresh_robot()
        rotate(r, 1.0, 0.0, 0.0, 90, level=1.0)  # asks for far more than max_cmd
        r.update_PID(DT)
        self.assertAlmostEqual(r.M1 - 90, r.slew_rate * DT)
        for _ in range(100):
            r.update_PID(DT)
        self.assertAlmostEqual(r.M1 - 90, r.max_cmd)

    def test_deadband(self):
        r = fresh_robot()
        rotate(r, 0.001, 0.0, 0.0, 10)            # |command - 90| far below 3
        for _ in range(20):
            r.update_PID(DT)
        self.assertEqual((r.M1, r.M2, r.M3), (90.0, 90.0, 90.0))

    def test_reversal_ramps_down_and_waits(self):
        r = fresh_robot()
        rotate(r, 1.0, 0.0, 0.0, 90, level=1.0)
        for _ in range(50):
            r.update_PID(DT)
        rotate(r, 1.0, 0.0, 0.0, -90, level=1.0)  # the other way at once
        outputs = []
        for _ in range(60):
            r.update_PID(DT)
            outputs.append(r.M1 - 90)
        self.assertTrue(all(b <= a + 1e-9 for a, b in zip(outputs, outputs[1:]) if a > 0))  # ramp down
        first_zero = next(i for i, v in enumerate(outputs) if v == 0)
        first_neg = next(i for i, v in enumerate(outputs) if v < 0)
        self.assertGreaterEqual((first_neg - first_zero) * DT * 1000, r.reverse_pause_ms - DT * 1000)
        self.assertAlmostEqual(outputs[-1], -r.max_cmd)

    def test_stop_is_ramped(self):
        r = fresh_robot()
        rotate(r, 1.0, 0.0, 0.0, 90, level=1.0)
        for _ in range(50):
            r.update_PID(DT)
        r.state = 3
        r.update_PID(DT)
        self.assertAlmostEqual(r.M1 - 90, r.max_cmd - r.slew_rate * DT)

    def test_settings_over_mqtt_are_bounded(self):
        r_id = next(iter(sim.robots))
        robot = sim.robots[r_id]
        send(r_id, "max_cmd", "500")
        self.assertEqual(robot.max_cmd, 90.0)
        send(r_id, "d_filter", "0")
        self.assertEqual(robot.d_filter, 0.01)
        send(r_id, "max_cmd", "70")
        send(r_id, "d_filter", "0.2")


class PositionLoopTest(unittest.TestCase):
    def run_to(self, r, seconds):
        for _ in range(int(seconds / DT)):
            r.update_PID(DT)
            r.update_physics(DT)

    def test_reaches_the_target(self):
        r = fresh_robot()
        r.angle = 0.0                             # dir_theta is in the robot frame: heading 0 = camera frame
        r.Kp1, r.Ki1, r.Kd1 = 0.03, 0.0, 0.01
        r.Kp3, r.level = 0.05, 0.5
        r.desired_orientation = r.angle
        r.desired_x_pos, r.desired_y_pos = 500.0, 400.0
        r.state = 2
        r.reset_val()
        start = math.hypot(r.desired_x_pos - r.x, r.desired_y_pos - r.y)
        self.run_to(r, 15)
        self.assertLess(math.hypot(r.desired_x_pos - r.x, r.desired_y_pos - r.y), start / 4)

    def test_outer_loop_at_camera_rate_and_speed_in_0_level(self):
        r = fresh_robot()
        r.Kp3, r.Kd3, r.level = 1.0, 100.0, 0.5   # big Kd3: a negative speed if it were not clamped
        r.desired_x_pos, r.desired_y_pos = 500.0, 300.0
        r.state = 2
        r.reset_val()
        calls = []
        real = r.update_position_loop
        r.update_position_loop = lambda: (calls.append(r.sim_time), real())
        for _ in range(100):                      # 2 s
            if r.state == 2 and not calls:
                self.assertEqual(r.speedadjust, 0.0)   # no position yet
            r.update_PID(DT)
            r.update_physics(DT)
            self.assertTrue(0.0 <= r.speedadjust <= r.level)
        self.assertAlmostEqual(len(calls), 2 / sim.CAMERA_PERIOD, delta=3)


if __name__ == "__main__":
    unittest.main()
