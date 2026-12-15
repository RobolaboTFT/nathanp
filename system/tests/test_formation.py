"""Tests of core/formation.py.  Run from Aetherius/system:  python -m unittest tests.test_formation"""
import itertools
import math
import unittest

from core.formation import (FormationController, FormationParams, Phase, TEMPLATE_NAMES, assign,
                            check_path, make_template, place_template, template_radius)


def pairwise(pts):
    return [math.dist(a, b) for a, b in itertools.combinations(pts, 2)]


class TemplateTest(unittest.TestCase):
    def test_every_template_is_centered_with_spacing_respected(self):
        for name in TEMPLATE_NAMES:
            for n in range(1, 8):
                with self.subTest(name=name, n=n):
                    pts = make_template(name, n, 50.0)
                    self.assertEqual(len(pts), n)
                    self.assertAlmostEqual(sum(p[0] for p in pts), 0.0, places=6)
                    self.assertAlmostEqual(sum(p[1] for p in pts), 0.0, places=6)
                    if n > 1:
                        # nobody closer than the spacing, and everybody has a neighbour at the spacing
                        self.assertGreaterEqual(min(pairwise(pts)), 50.0 - 1e-6)
                        for p in pts:
                            nearest = min(math.dist(p, q) for q in pts if q is not p)
                            if name in ("line", "column", "v", "circle"):
                                self.assertAlmostEqual(nearest, 50.0, places=6)
                            else:
                                # triangle with sides holding different numbers of robots, grid with an
                                # incomplete last row: some steps are longer, never shorter
                                self.assertLessEqual(nearest, 2 * 50.0)

    def test_triangle_of_5_is_corners_plus_two_middles(self):
        pts = make_template("triangle", 5, 50.0)
        d = sorted(pairwise(pts))
        self.assertAlmostEqual(d[-1], 100.0, places=6)   # side = 2 x spacing
        # the 3 corners are 100 apart from each other
        corners = [p for p in pts if sum(abs(math.dist(p, q) - 100.0) < 1e-6 for q in pts) >= 2]
        self.assertEqual(len(corners), 3)

    def test_triangle_points_forward(self):
        pts = make_template("triangle", 3, 50.0)
        apex = max(pts, key=lambda p: p[0])
        self.assertAlmostEqual(apex[1], 0.0, places=6)

    def test_place_template_orientation_on_the_video(self):
        tpl = [(10.0, 0.0), (0.0, 10.0)]          # one ahead, one to the left
        right = place_template(tpl, (100.0, 100.0), 0.0)
        self.assertEqual([tuple(round(c, 6) for c in p) for p in right], [(110.0, 100.0), (100.0, 90.0)])
        up = place_template(tpl, (100.0, 100.0), 90.0)   # travelling up the video (y down)
        self.assertEqual([tuple(round(c, 6) for c in p) for p in up], [(100.0, 90.0), (90.0, 100.0)])

    def test_unknown_template(self):
        with self.assertRaises(ValueError):
            make_template("hexagon", 5, 50.0)


class AssignTest(unittest.TestCase):
    def test_closest_assignment(self):
        targets = [(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)]
        positions = {7: (210.0, 5.0), 3: (-5.0, 0.0), 9: (95.0, 0.0)}
        self.assertEqual(assign(positions, targets), {7: 2, 3: 0, 9: 1})

    def test_count_mismatch(self):
        with self.assertRaises(ValueError):
            assign({1: (0.0, 0.0)}, [(0.0, 0.0), (1.0, 1.0)])


class CheckPathTest(unittest.TestCase):
    POOL = (0, 0, 640, 340)
    WALLS = [(313.33, 0, 326.67, 130), (313.33, 230, 326.67, 360)]   # config.json virtual_lidar

    def test_fine_path_in_one_half(self):
        tpl = make_template("triangle", 5, 40.0)
        self.assertEqual(check_path(tpl, (90, 170), (230, 170), 0.0, self.POOL, self.WALLS), [])

    def test_too_close_to_the_edge(self):
        tpl = make_template("triangle", 5, 40.0)
        problems = check_path(tpl, (40, 170), (230, 170), 0.0, self.POOL, self.WALLS)
        self.assertTrue(any("edge" in p for p in problems))

    def test_triangle_does_not_fit_through_the_door(self):
        tpl = make_template("triangle", 5, 40.0)
        problems = check_path(tpl, (100, 180), (540, 180), 0.0, self.POOL, self.WALLS)
        self.assertTrue(any("wall" in p for p in problems))

    def test_column_through_the_door(self):
        tpl = make_template("column", 5, 40.0)
        # column along x: places from -80 to +80 around the center, center from 130 to 510
        self.assertEqual(check_path(tpl, (130, 180), (510, 180), 0.0, self.POOL, self.WALLS), [])


def simulate(ctrl, positions, speeds, dt=0.15, t_max=600.0, lost=None):
    """Robots that drive straight toward their target at their own top speed. Returns the history."""
    history, t = [], 0.0
    while t < t_max:
        seen = {r: (None if lost and lost(r, t) else p) for r, p in positions.items()}
        st = ctrl.step(seen, dt)
        history.append((t, st, dict(positions)))
        if st.phase == Phase.DONE and st.error < 2.0:
            break
        for r, (tx, ty) in st.targets.items():
            x, y = positions[r]
            d = math.hypot(tx - x, ty - y)
            stepd = min(d, speeds[r] * dt)
            if d > 1e-9:
                positions[r] = (x + (tx - x) / d * stepd, y + (ty - y) / d * stepd)
        t += dt
    return history


class ControllerTest(unittest.TestCase):
    def setUp(self):
        self.tpl = make_template("triangle", 5, 40.0)
        self.start, self.end = (100.0, 170.0), (230.0, 170.0)
        # scattered robots
        self.positions = {1: (60.0, 60.0), 2: (250.0, 80.0), 3: (70.0, 300.0), 4: (200.0, 280.0), 5: (150.0, 150.0)}

    def test_assembles_then_moves_then_arrives_with_the_shape(self):
        params = FormationParams()
        ctrl = FormationController(self.tpl, self.start, self.end, 0.0, self.positions, params)
        # Nemo3 is half as fast as the others: the center must wait for it
        speeds = {1: 8.0, 2: 8.0, 3: 4.0, 4: 8.0, 5: 8.0}
        hist = simulate(ctrl, dict(self.positions), speeds)
        phases = [st.phase for _, st, _ in hist]
        self.assertEqual(phases[0], Phase.ASSEMBLE)
        self.assertIn(Phase.MOVE, phases)
        self.assertEqual(phases[-1], Phase.DONE)
        self.assertEqual(hist[-1][1].center, self.end)
        # during the move the shape error never goes beyond where the center stops
        move_errors = [st.error for _, st, _ in hist if st.phase == Phase.MOVE]
        self.assertLess(max(move_errors), params.error_stop)
        # at the end, inter-robot distances are those of the template
        final = hist[-1][2]
        want = sorted(pairwise(self.tpl))
        got = sorted(pairwise([final[r] for r in sorted(final)]))
        for w, g in zip(want, got):
            self.assertAlmostEqual(w, g, delta=4.0)

    def test_assignment_is_kept_for_the_whole_run(self):
        ctrl = FormationController(self.tpl, self.start, self.end, 0.0, self.positions)
        first = dict(ctrl.assignment)
        simulate(ctrl, dict(self.positions), {r: 8.0 for r in self.positions})
        self.assertEqual(ctrl.assignment, first)

    def test_center_freezes_while_a_robot_is_lost(self):
        params = FormationParams(assemble_hold_s=0.0)
        start_places = place_template(self.tpl, self.start, 0.0)
        on_place = dict(zip(range(1, 6), start_places))
        ctrl = FormationController(self.tpl, self.start, self.end, 0.0, on_place, params)
        hist = simulate(ctrl, on_place, {r: 8.0 for r in on_place}, t_max=30.0,
                        lost=lambda r, t: r == 2 and 5.0 <= t < 15.0)
        lost_steps = [st for t, st, _ in hist if 6.0 <= t < 15.0]
        self.assertTrue(all(st.missing == [2] for st in lost_steps))
        self.assertTrue(all(st.speed == 0.0 for st in lost_steps))
        self.assertGreater(hist[-1][1].progress, lost_steps[-1].progress)   # moves again afterwards

    def test_speed_and_acceleration_limits(self):
        params = FormationParams(assemble_hold_s=0.0)
        on_place = dict(zip(range(1, 6), place_template(self.tpl, self.start, 0.0)))
        ctrl = FormationController(self.tpl, self.start, self.end, 0.0, on_place, params)
        hist = simulate(ctrl, on_place, {r: 50.0 for r in on_place}, dt=0.1)
        speeds = [st.speed for _, st, _ in hist]
        self.assertLessEqual(max(speeds), params.v_max + 1e-9)
        for a, b in zip(speeds, speeds[1:]):
            self.assertLessEqual(b - a, params.accel * 0.1 + 1e-9)

    def test_lead_puts_targets_ahead_while_moving(self):
        params = FormationParams(assemble_hold_s=0.0, lead_s=2.0)
        on_place = dict(zip(range(1, 6), place_template(self.tpl, self.start, 0.0)))
        ctrl = FormationController(self.tpl, self.start, self.end, 0.0, on_place, params)
        for _ in range(30):
            st = ctrl.step(on_place, 0.1)
        self.assertEqual(st.phase, Phase.MOVE)
        r, (ox, _) = next(iter(ctrl.offsets.items()))
        self.assertAlmostEqual(st.targets[r][0], st.center[0] + ox + st.speed * 2.0, places=6)

    def _assembly_end(self, offset_of_robot_1, lenient, t_max=120.0, dt=0.1, switch_at=None):
        """Robots 2..5 on their places, robot 1 at its place + offset_of_robot_1(t); end of assembly (s),
        None if still assembling at t_max. switch_at: the lenient box is ticked at this time."""
        places = dict(zip(range(1, 6), place_template(self.tpl, self.start, 0.0)))
        ctrl = FormationController(self.tpl, self.start, self.end, 0.0, places, FormationParams(lenient=lenient))
        t = 0.0
        while t < t_max:
            if switch_at is not None and t >= switch_at:
                ctrl.lenient = True
            ox, oy = offset_of_robot_1(t)
            pos = {r: (self.start[0] + o[0], self.start[1] + o[1]) for r, o in ctrl.offsets.items()}
            pos[1] = (pos[1][0] + ox, pos[1][1] + oy)
            if ctrl.step(pos, dt).phase != Phase.ASSEMBLE:
                return t
            t += dt
        return None

    @staticmethod
    def _circling(t):
        # 5..19 px from its place, back and forth every 4 s (real pool run 2026-12-15): the raw error
        # is above 15 px often, never 3 s in a row below it
        r = 12.0 + 7.0 * math.sin(2 * math.pi * t / 4.0)
        return r * math.cos(t), r * math.sin(t)

    def test_strict_by_default(self):
        self.assertFalse(FormationParams().lenient)

    def test_strict_a_robot_circling_or_a_bit_off_blocks_the_assembly(self):
        self.assertIsNone(self._assembly_end(self._circling, lenient=False))
        self.assertIsNone(self._assembly_end(lambda t: (18.0, 0.0), lenient=False))

    def test_lenient_robot_circling_around_its_place_ends_the_assembly(self):
        end = self._assembly_end(self._circling, lenient=True)
        self.assertIsNotNone(end)
        self.assertLess(end, FormationParams().assemble_timeout_s)

    def test_lenient_robot_stuck_a_bit_off_its_place_does_not_block_the_run(self):
        p = FormationParams()
        end = self._assembly_end(lambda t: (18.0, 0.0), lenient=True)
        self.assertIsNotNone(end)
        self.assertGreaterEqual(end, p.assemble_timeout_s)
        self.assertLess(end, p.assemble_timeout_s + p.assemble_hold_s + 1.0)

    def test_lenient_robot_far_from_its_place_still_blocks_the_run(self):
        self.assertIsNone(self._assembly_end(lambda t: (35.0, 0.0), lenient=True))

    def test_ticking_lenient_during_a_blocked_assembly_unblocks_it(self):
        # stuck for 60 s in strict mode, then the box is ticked: the timeout is already past
        end = self._assembly_end(lambda t: (18.0, 0.0), lenient=False, switch_at=60.0)
        self.assertIsNotNone(end)
        self.assertLess(end, 60.0 + FormationParams().assemble_hold_s + 1.0)

    def test_radius(self):
        self.assertAlmostEqual(template_radius(make_template("line", 3, 50.0)), 50.0)


if __name__ == "__main__":
    unittest.main()
