"""Race-test lap gates use the selected track's unwrapped path progress."""

import importlib.util
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'observer requires ROS imports')
class RecordedProgressTests(unittest.TestCase):
    def test_disabled_previous_run_cannot_seed_the_new_distance(self):
        from scripts.validate_mapping import controller_distance
        d, origin = controller_distance(dict(progress_m=800., enabled=False), None)
        self.assertEqual((d, origin), (0., None))
        d, origin = controller_distance(
            dict(progress_m=12., enabled=True, reason='tracking'), origin)
        self.assertEqual((d, origin), (0., 12.))
        d, _ = controller_distance(dict(progress_m=20., enabled=True, reason='tracking'), origin)
        self.assertEqual(d, 8.)

    def test_short_and_long_tracks_do_not_depend_on_mapping_distance(self):
        from scripts.validate_mapping import controller_distance
        for length in (8., 80.):
            c = dict(progress_m=10., enabled=True, reason='tracking')
            _, origin = controller_distance(c, None)
            c['progress_m'] += length
            d, _ = controller_distance(c, origin)
            self.assertGreater(d, .5*length)
            c['progress_m'] += 2.1
            overlap, _ = controller_distance(c, origin)
            self.assertGreater(overlap-d, 2.)
