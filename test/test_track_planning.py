"""Closed-track topology, coordinate frames, full footprint, and nonlinear QP gates."""

import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import osqp
from PIL import Image

from autodrive_roboracer.minimum_curvature import (
    SeedFeasibilityError, linearization, optimize_line, path_from_offsets,
)
from autodrive_roboracer.track_geometry import (
    PlanningConfig, PeriodicPath, TrackMap, extract_corridor, self_intersects, validate_path,
    load_validated_path,
)
from autodrive_roboracer.track_planning import generate


def ring(inner=2., outer=4., resolution=.05, origin=(0., 0., 0.)):
    y, x = np.mgrid[:200, :200]
    radius = np.hypot((x+.5)*resolution-5, (y+.5)*resolution-5)
    return TrackMap((radius > inner) & (radius < outer), resolution, origin)


def circle(radius=3., count=64):
    theta = np.linspace(0, -2*math.pi, count, endpoint=False)
    return PeriodicPath(np.column_stack((5+radius*np.cos(theta), 5+radius*np.sin(theta))))


class MapTests(unittest.TestCase):
    def test_rejected_steps_get_three_fresh_bounded_qp_retries(self):
        grid = ring()
        reference = circle()
        corridor = SimpleNamespace(reference=reference,
            normals=(reference.points-[5., 5.])/3., left_width=np.ones(64), right_width=np.ones(64))
        bad = SimpleNamespace(info=SimpleNamespace(status_val=1, status='solved'), x=np.full(64, 1000.))
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            solver.return_value.solve.return_value = bad
            path, _, report = optimize_line(grid, corridor, PlanningConfig())
        self.assertEqual(solver.return_value.solve.call_count, 4)
        retries = [item for item in report['iterations'] if item['status'] == 'retry after rejected steps']
        self.assertEqual([r['retry'] for r in retries], [1, 2, 3])
        self.assertEqual([r['trust_region_m'] for r in retries], [.04, .02, .01])
        self.assertIn('after 3 QP retries', report['termination'])
        self.assertTrue(validate_path(grid, path, PlanningConfig())['valid'])

    def test_expired_seed_budget_returns_only_a_valid_reference(self):
        grid = ring()
        reference = circle()
        corridor = SimpleNamespace(reference=reference,
            normals=(reference.points-[5., 5.])/3., left_width=np.ones(64), right_width=np.ones(64))
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            path, _, report = optimize_line(grid, corridor, PlanningConfig(), max_seconds=1e-9)
        solver.assert_not_called()
        self.assertTrue(report['validation']['valid'])
        self.assertTrue(report['fallback_used'])
        np.testing.assert_array_equal(path.points, reference.points)

    def test_failure_artifact_keeps_seed_solver_diagnostics_and_no_route(self):
        grid = ring()
        corridor = SimpleNamespace(reference=circle())
        error = SeedFeasibilityError('unsafe reference cannot be a fallback',
                                      dict(termination='QP failed', iterations=[dict(status='infeasible')]))
        with tempfile.TemporaryDirectory() as tmp, \
                patch('autodrive_roboracer.track_planning.TrackMap.load', return_value=grid), \
                patch('autodrive_roboracer.track_planning.extract_corridor', return_value=corridor), \
                patch('autodrive_roboracer.track_planning.optimize_line', side_effect=error):
            output = Path(tmp)/'failed'
            with self.assertRaises(SeedFeasibilityError):
                generate('ignored.yaml', output, PlanningConfig())
            report = json.loads((output/'failure.json').read_text())
            self.assertEqual(report['diagnostics']['iterations'][0]['status'], 'infeasible')
            self.assertFalse((output/'path.npz').exists())

    def test_iteration_limited_qp_can_restore_steering_only_after_dense_validation(self):
        grid = ring(inner=.05, outer=1.5)
        reference = circle(radius=.5, count=32)
        corridor = SimpleNamespace(
            reference=reference, normals=(reference.points-[5., 5.])/.5,
            left_width=np.full(32, 1.), right_width=np.full(32, .45))
        real_solver = osqp.OSQP

        class LimitedSolver:
            def setup(self, **kwargs):
                self.solver = real_solver()
                self.solver.setup(**kwargs)
            def solve(self, **kwargs):
                result = self.solver.solve(**kwargs)
                result.info.status_val = 7
                result.info.status = 'maximum iterations reached'
                return result

        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP', LimitedSolver):
            path, _, report = optimize_line(grid, corridor, PlanningConfig())
        self.assertTrue(report['validation']['valid'])
        self.assertTrue(validate_path(grid, path, PlanningConfig())['valid'])
        self.assertTrue(report['feasibility_restored'])
        self.assertTrue(any(item.get('qp_status') == 'maximum iterations reached'
                            for item in report['iterations']))

    def test_iteration_limited_bad_proposal_cannot_escape_export_gates(self):
        grid = ring(inner=.05, outer=1.5)
        reference = circle(radius=.5, count=32)
        corridor = SimpleNamespace(
            reference=reference, normals=(reference.points-[5., 5.])/.5,
            left_width=np.full(32, 1.), right_width=np.full(32, .45))
        bad = SimpleNamespace(info=SimpleNamespace(status_val=7, status='maximum iterations reached'),
                              x=np.full(32, 1000.))
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            solver.return_value.solve.return_value = bad
            with self.assertRaisesRegex(ValueError, 'unsafe reference cannot be a fallback') as failure:
                optimize_line(grid, corridor, PlanningConfig())
        self.assertIn('last_private_validation', failure.exception.diagnostics)

    def test_footprint_restoration_can_increase_curvature_to_become_feasible(self):
        grid = ring()
        reference = circle(radius=3.6)
        corridor = SimpleNamespace(
            reference=reference, normals=(reference.points-[5., 5.])/3.6,
            left_width=np.full(64, .36), right_width=np.full(64, 1.55))
        config = PlanningConfig()
        self.assertFalse(validate_path(grid, reference, config)['valid'])
        path, _, report = optimize_line(grid, corridor, config)
        self.assertTrue(validate_path(grid, path, config)['valid'])
        self.assertTrue(report['feasibility_restored'])
        self.assertFalse(report['fallback_used'])
        self.assertTrue(any(x.get('phase') == 'footprint_restoration'
                            for x in report['iterations']))

    def test_failed_restoration_cannot_return_an_unsafe_reference(self):
        grid = ring()
        reference = circle(radius=3.6)
        corridor = SimpleNamespace(
            reference=reference, normals=(reference.points-[5., 5.])/3.6,
            left_width=np.full(64, .36), right_width=np.full(64, 1.55))
        bad = SimpleNamespace(info=SimpleNamespace(status_val=3, status='infeasible'))
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            solver.return_value.solve.return_value = bad
            with self.assertRaisesRegex(ValueError, 'unsafe reference cannot be a fallback'):
                optimize_line(grid, corridor, PlanningConfig())

    def test_private_curvature_restoration_keeps_full_footprint_gate(self):
        grid = ring(inner=.05, outer=1.5)
        reference = circle(radius=.5, count=32)
        corridor = SimpleNamespace(
            reference=reference, normals=(reference.points-[5., 5.])/.5,
            left_width=np.full(32, 1.), right_width=np.full(32, .45))
        config = PlanningConfig()
        self.assertTrue(validate_path(grid, reference, config, require_steering=False)['valid'])
        self.assertFalse(validate_path(grid, reference, config)['steering_valid'])
        path, _, report = optimize_line(grid, corridor, config)
        self.assertTrue(validate_path(grid, path, config)['valid'])
        self.assertTrue(any(x.get('phase') == 'curvature_restoration'
                            for x in report['iterations']))

    def test_unknown_palette_is_blocked_even_with_bad_yaml_threshold(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            Image.fromarray(np.array([[0, 205, 254]]*3, dtype=np.uint8)).save(root/'map.pgm')
            (root/'map.yaml').write_text(
                'image: map.pgm\nresolution: 0.1\n'
                'origin: [1,2,0.7]\nnegate: 0\n'
                'free_thresh: 0.25\noccupied_thresh: 0.65\n')
            grid = TrackMap.load(root/'map.yaml')
            self.assertFalse(grid.free[:, :2].any())
            self.assertTrue(grid.free[:, 2].all())
            cells = np.array([[0, 2], [1, 1], [2, 0]])
            np.testing.assert_allclose(grid.cells(grid.world(cells)), cells[:, ::-1], atol=1e-10)
            self.assertFalse(grid.is_free(np.array([[100., 100.]]))[0])

    def test_nonbinary_mask_is_not_silently_free(self):
        with self.assertRaises(ValueError):
            TrackMap(np.full((10, 10), np.nan), .05)
        with self.assertRaises(ValueError):
            TrackMap(np.ones((10, 10)), .05, origin=[0, 0])

    def test_loop_order_and_rotated_origin(self):
        config = PlanningConfig(sample_spacing=.3)
        base = extract_corridor(ring(), config)
        angle = .7
        moved = extract_corridor(ring(origin=(2., -1., angle)), config)
        rotate = np.array([[math.cos(angle), -math.sin(angle)],
                           [math.sin(angle), math.cos(angle)]])
        np.testing.assert_allclose(moved.reference.points,
                                   base.reference.points@rotate.T+[2, -1], atol=1e-6)
        p = base.reference.points
        area = np.sum(p[:, 0]*np.roll(p[:, 1], -1)-p[:, 1]*np.roll(p[:, 0], -1))
        self.assertLess(area, 0)
        self.assertGreater(np.min(base.left_width+base.right_width), 1.8)

    def test_open_track_is_rejected(self):
        grid = ring()
        grid.free[100:, 98:103] = False
        with self.assertRaisesRegex(ValueError, 'infield|disconnected'):
            extract_corridor(TrackMap(grid.free, .05), PlanningConfig())

    def test_two_infields_are_rejected(self):
        free = np.ones((200, 200), dtype=bool)
        free[:4, :] = free[-4:, :] = False
        free[:, :4] = free[:, -4:] = False
        free[30:70, 30:70] = False
        free[110:160, 110:160] = False
        with self.assertRaisesRegex(ValueError, 'infield'):
            extract_corridor(TrackMap(free, .05), PlanningConfig())

    def test_known_start_selects_its_closed_track_without_connecting_exterior_islands(self):
        free = ring().free.copy()
        free[5:35, 5:35] = True  # Disconnected observed exterior; more than 2% of free cells.
        grid = TrackMap(free, .05)
        with self.assertRaisesRegex(ValueError, 'disconnected'):
            extract_corridor(grid, PlanningConfig())
        corridor = extract_corridor(grid, PlanningConfig(), start=[8., 5.])
        self.assertEqual(corridor.topology['component_selection'], 'start_pose')
        self.assertGreater(corridor.topology['discarded_free_area_m2'], 1.)
        self.assertTrue(validate_path(grid, corridor.reference, PlanningConfig())['valid'])
        self.assertEqual(int(grid.free.sum()), int(free.sum()))
        with self.assertRaisesRegex(ValueError, 'infield'):
            extract_corridor(grid, PlanningConfig(), start=[.5, .5])

    def test_known_start_cannot_hide_a_broken_loop_or_start_in_unknown_space(self):
        free = ring().free.copy()
        free[100:, 98:103] = False
        with self.assertRaisesRegex(ValueError, 'infield'):
            extract_corridor(TrackMap(free, .05), PlanningConfig(), start=[8., 5.])
        with self.assertRaisesRegex(ValueError, 'observed free'):
            extract_corridor(ring(), PlanningConfig(), start=[5., 5.])

    def test_unknown_patch_under_body_is_not_hidden_by_free_center(self):
        grid = ring()
        cells = np.rint(grid.cells(np.array([[8.14, 4.6]]))).astype(int)[0]
        grid.free[cells[1]-1:cells[1]+2, cells[0]-1:cells[0]+2] = False
        grid = TrackMap(grid.free, .05)
        path = circle()
        self.assertTrue(grid.is_free(path.points).all())
        self.assertFalse(validate_path(grid, path, PlanningConfig())['valid'])


class OptimizationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = PlanningConfig(sample_spacing=.3, validation_spacing=.04,
                                    footprint_spacing=.04, max_iterations=10)
        cls.grid = ring()
        cls.corridor = extract_corridor(cls.grid, cls.config)

    def test_curvature_jacobian_matches_finite_difference(self):
        corridor = self.corridor
        alpha = np.sin(np.arange(len(corridor.reference.points)))*.01
        t = np.linspace(0, corridor.reference.period, 37, endpoint=False)
        _, jacobian, *_ = linearization(corridor, alpha, t)
        for index in (0, 9, len(alpha)-1):
            offset = np.zeros_like(alpha)
            offset[index] = 1e-6
            plus = path_from_offsets(corridor, alpha+offset).evaluate(t)[2]
            minus = path_from_offsets(corridor, alpha-offset).evaluate(t)[2]
            np.testing.assert_allclose(jacobian[:, index], (plus-minus)/2e-6,
                                       rtol=1e-4, atol=1e-5)

    def test_optimization_improves_and_wraps_without_colliding(self):
        path, _, report = optimize_line(self.grid, self.corridor, self.config)
        self.assertTrue(report['optimized'], report)
        self.assertGreater(report['improvement_fraction'], .05)
        self.assertTrue(report['validation']['valid'])
        self.assertEqual(report['validation']['seam_error'], 0)
        for order in (0, 1, 2):
            np.testing.assert_allclose(path.spline(0, order), path.spline(path.period, order),
                                       atol=1e-10)

    def test_failed_solver_returns_only_validated_fallback(self):
        bad = SimpleNamespace(info=SimpleNamespace(status_val=3, status='infeasible'))
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            solver.return_value.solve.return_value = bad
            path, _, report = optimize_line(self.grid, self.corridor, self.config)
        self.assertFalse(report['optimized'])
        self.assertTrue(report['fallback_used'])
        self.assertTrue(report['validation']['valid'])
        np.testing.assert_allclose(path.points, self.corridor.reference.points)

    def test_approximate_qp_still_requires_dense_geometric_validation(self):
        real_solver = osqp.OSQP

        class ApproximateSolver:
            def setup(self, **kwargs):
                self.solver = real_solver()
                self.solver.setup(**kwargs)

            def solve(self, **kwargs):
                result = self.solver.solve(**kwargs)
                result.info.status_val = 2
                result.info.status = 'solved inaccurate'
                return result

        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP', ApproximateSolver):
            path, _, report = optimize_line(self.grid, self.corridor, self.config)
        self.assertTrue(report['optimized'])
        self.assertTrue(validate_path(self.grid, path, self.config)['valid'])

    def test_nonfinite_approximate_qp_cannot_replace_validated_fallback(self):
        bad = SimpleNamespace(info=SimpleNamespace(status_val=2, status='solved inaccurate'),
                              x=np.full(len(self.corridor.reference.points), np.nan))
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            solver.return_value.solve.return_value = bad
            path, _, report = optimize_line(self.grid, self.corridor, self.config)
        self.assertTrue(report['fallback_used'])
        np.testing.assert_allclose(path.points, self.corridor.reference.points)

    def test_solver_exception_preserves_conservative_route(self):
        with patch('autodrive_roboracer.minimum_curvature.osqp.OSQP') as solver:
            solver.return_value.setup.side_effect = RuntimeError('synthetic solver failure')
            _, _, report = optimize_line(self.grid, self.corridor, self.config)
        self.assertTrue(report['fallback_used'])
        self.assertTrue(report['validation']['valid'])

    def test_too_narrow_map_cannot_advertise_valid_path(self):
        grid = ring(inner=2.8, outer=3.2)
        corridor = extract_corridor(grid, self.config)
        with self.assertRaisesRegex(ValueError, 'unsafe|narrow'):
            optimize_line(grid, corridor, self.config)

    def test_self_crossing_segments_detected(self):
        self.assertTrue(self_intersects(np.array([[0., 0.], [1., 1.], [0., 1.], [1., 0.]])))
        self.assertFalse(self_intersects(circle().points))

    def test_failure_leaves_no_stale_validated_artifact(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileNotFoundError):
                generate(Path(tmp)/'missing.yaml', Path(tmp)/'out', self.config)
            self.assertTrue((Path(tmp)/'out/failure.json').is_file())
            self.assertFalse((Path(tmp)/'out/path.npz').exists())
            report = json.loads((Path(tmp)/'out/failure.json').read_text())
            self.assertFalse(report['valid'])
            with self.assertRaisesRegex(ValueError, 'new or empty'):
                generate(Path(tmp)/'missing.yaml', Path(tmp)/'out', self.config)

    def test_loaded_path_rechecks_geometry_and_map_fingerprint(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, filename = circle(), Path(tmp)/'path.npz'
            np.savez(filename, schema_version=1, frame='map', validated=True,
                     map_sha256='synthetic', control_points=path.points, spline_knots=path.knots)
            loaded = load_validated_path(filename, self.grid, self.config)
            np.testing.assert_allclose(loaded.points, path.points)
            other = TrackMap(self.grid.free, .05, source_hash='different map')
            with self.assertRaisesRegex(ValueError, 'fingerprint'):
                load_validated_path(filename, other, self.config)


if __name__ == '__main__':
    unittest.main()
