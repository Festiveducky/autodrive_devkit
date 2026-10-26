"""Pace experiments never arm, jump stages, or advance through unhealthy tracking."""

import unittest
from autodrive_roboracer.pace_schedule import PaceSchedule


class PaceTests(unittest.TestCase):
    def status(self, progress, pace=1., **extra):
        return dict(enabled=True, healthy=True, fault=None, progress_m=progress,
                    pace_m_s=pace, tracking_error_m=.02, **extra)

    def test_launch_then_two_rolling_laps(self):
        schedule = PaceSchedule(32.)
        self.assertIsNone(schedule.observe(self.status(0.), 0, 0.))
        self.assertEqual(schedule.observe(self.status(4.), 0, 2.), 1.5)
        schedule.accepted(1.5, 4., 0)
        self.assertIsNone(schedule.observe(self.status(35., 1.5), 1, 3.))
        self.assertIsNone(schedule.observe(self.status(36., 1.5), 1, 5.))
        self.assertEqual(schedule.observe(self.status(62., 1.5), 2, 6.), 2.)

    def test_unhealthy_and_disabled_never_advance(self):
        schedule = PaceSchedule(32.)
        s = self.status(0.)
        schedule.observe(s, 0, 0.)
        s.update(progress_m=20., healthy=False)
        self.assertIsNone(schedule.observe(s, 4, 2.))
        s.update(healthy=True, enabled=False)
        self.assertIsNone(schedule.observe(s, 4, 4.))
        s.update(enabled=True, fault='collision')
        self.assertIsNone(schedule.observe(s, 4, 6.))

    def test_complete_requires_final_stage_evidence(self):
        schedule = PaceSchedule(32., maximum=1.5)
        schedule.observe(self.status(0.), 0, 0.)
        schedule.accepted(1.5, 4., 0)
        schedule.observe(self.status(5., 1.5), 0, 1.)
        self.assertIsNone(schedule.observe(self.status(40., 1.5), 1, 3.))
        self.assertEqual(schedule.observe(self.status(65., 1.5), 2, 4.), 'complete')

    def test_rejects_unbounded_step(self):
        schedule = PaceSchedule(32.)
        with self.assertRaises(ValueError):
            schedule.accepted(2., 0., 0)

    def test_initial_pace_at_ceiling_still_requires_full_laps(self):
        schedule = PaceSchedule(32., initial=1.5, maximum=1.5)
        schedule.observe(self.status(0., 1.5), 0, 0.)
        self.assertIsNone(schedule.observe(self.status(5., 1.5), 0, 2.))
        self.assertIsNone(schedule.observe(self.status(35., 1.5), 1, 3.))
        self.assertEqual(schedule.observe(self.status(65., 1.5), 2, 4.), 'complete')
