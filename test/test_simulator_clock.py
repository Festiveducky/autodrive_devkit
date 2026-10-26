"""Simulation time survives lap seams/reset and ignores host frame-rate variation."""

import unittest

from autodrive_roboracer.simulator_clock import SimulatorClock


class SimulatorClockTests(unittest.TestCase):
    def test_clock_uses_simulation_elapsed_not_receipt_spacing(self):
        clock = SimulatorClock()
        self.assertEqual(clock.update(0, 3., 0.), (4_000_000_000, True))
        self.assertEqual(clock.update(0, 3.02, 0.), (4_020_000_000, True))
        self.assertEqual(clock.update(0, 3.02, 0.), (4_020_000_000, False))

    def test_lap_rollover_preserves_physical_elapsed_interval(self):
        clock = SimulatorClock()
        clock.update(2, 9.98, 0.)
        stamp, _ = clock.update(3, .02, 10.)
        self.assertEqual(stamp, 11_020_000_000)

    def test_reset_is_a_new_monotonic_epoch(self):
        clock = SimulatorClock()
        before, _ = clock.update(3, 4., 10.)
        after, _ = clock.update(0, .01, 0.)
        self.assertEqual(after-before, 1_000_000)
        self.assertEqual(clock.epoch, 1)
        self.assertEqual(clock.update(0, .03, 0.)[0]-after, 20_000_000)

    def test_missing_or_inconsistent_time_is_not_replaced_by_wall_time(self):
        clock = SimulatorClock()
        clock.update(0, 5., 0.)
        for args in [(0, float('nan'), 0.), (2, .1, 5.), (1, .1, 1.)]:
            with self.assertRaises(ValueError):
                clock.update(*args)

    def test_float_rounding_does_not_reverse_headers(self):
        clock = SimulatorClock()
        previous, _ = clock.update(0, 10., 0.)
        self.assertEqual(clock.update(0, 9.9999, 0.), (previous, False))
