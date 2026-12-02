"""Exercise the desktop model through the real module without a display."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'app' / 'gui'))
from simulation import Config, Simulation


def config(**changes):
    values = dict(start_east=-70, start_north=0, goal_east=70, goal_north=0,
                  speed=8, max_speed=12, reach_radius=3, wind_east=0,
                  wind_north=2, gps_noise=0, response_seconds=0.5, seed=42)
    values.update(changes)
    return Config(**values)


def run(c, event=None):
    simulation = Simulation(c)
    try:
        path = []
        for i in range(2000):
            if event and i == 60:
                event(simulation)
            state = simulation.step()
            path.append((state.east, state.north, state.target_east, state.target_north, state.status))
            if state.status == 3:
                return state, path
        raise AssertionError('simulation did not reach target')
    finally:
        simulation.close()


class SimulationTests(unittest.TestCase):
    def test_closed_loop_reaches_goal_in_wind(self):
        state, path = run(config())
        self.assertEqual(state.status, 3)
        self.assertLessEqual(state.distance_to_goal, 3.1)
        self.assertLess(state.max_cross_track, 5)
        self.assertGreater(state.outputs, 100)
        self.assertTrue(any(row[-1] == 2 for row in path))
        self.assertAlmostEqual(state.time_s, state.steps * 0.05)

    def test_gust_and_changed_wind_change_trajectory(self):
        baseline, base_path = run(config())
        def event(sim):
            sim.set_wind(0, -2)
            sim.gust(0, 4)
        disturbed, path = run(config(), event)
        self.assertNotEqual(base_path[100], path[100])
        self.assertEqual(disturbed.status, 3)
        self.assertLess(disturbed.distance_to_goal, 3.1)
        self.assertNotEqual(baseline.max_cross_track, disturbed.max_cross_track)

    def test_seeded_noise_is_repeatable(self):
        _, first = run(config(gps_noise=0.3, seed=42))
        _, second = run(config(gps_noise=0.3, seed=42))
        _, third = run(config(gps_noise=0.3, seed=43))
        self.assertEqual(first, second)
        self.assertNotEqual(first, third)

    def test_arbitrary_route_and_invalid_parameters(self):
        state, _ = run(config(start_east=-40, start_north=-30,
                              goal_east=30, goal_north=60, wind_north=0))
        self.assertEqual(state.status, 3)
        self.assertLess(state.distance_to_goal, 3.1)
        for bad in (config(goal_east=-70), config(speed=0), config(gps_noise=4),
                    config(wind_north=16), config(max_speed=4), config(start_east=501),
                    config(response_seconds=0), config(speed=math.nan)):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    Simulation(bad)

    def test_pause_terminal_and_validation(self):
        simulation = Simulation(config())
        try:
            self.assertEqual(simulation.state().time_s, 0)
            before = simulation.step()
            self.assertEqual(simulation.state().steps, before.steps)  # no implicit ticking
            with self.assertRaises(ValueError):
                simulation.set_wind(20, 0)
            with self.assertRaises(ValueError):
                simulation.gust(math.nan, 0)
            for _ in range(2000):
                state = simulation.step()
                if state.status == 3:
                    break
            self.assertEqual(state.status, 3)
            after = simulation.step()
            self.assertEqual((after.steps, after.east, after.north),
                             (state.steps, state.east, state.north))
        finally:
            simulation.close()
        simulation.close()  # idempotent cleanup


if __name__ == '__main__':
    unittest.main()
