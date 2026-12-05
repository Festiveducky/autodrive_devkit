"""Map search and full hairpin traversal, without simulator ground truth inputs."""

import math
from types import SimpleNamespace
from pathlib import Path

import numpy as np
from scipy import ndimage

from autodrive_roboracer.gap_controller import ControllerConfig
from autodrive_roboracer.mapping_exploration import MapExplorer
from autodrive_roboracer.lidar_observations import bounded_ranges
from autodrive_roboracer.mapping_controller import conservative_scan, SpeedController


def hairpin_grid():
    free = np.zeros((100, 120), dtype=bool)
    free[50:70, 10:100] = True
    free[10:30, 10:100] = True
    free[10:70, 80:100] = True
    walls = ndimage.binary_dilation(free, iterations=2) & ~free
    grid = np.full(free.shape, -1)
    grid[free], grid[walls] = 0, 100
    # Only the return lane continues into unexplored space. The tip is closed.
    grid[10:30, :10] = -1
    return grid


def scan_at(grid, pose):
    angles = np.linspace(-3*math.pi/4, 3*math.pi/4, 361)
    distance = np.arange(.06, 10., .04)
    origin = np.asarray(pose[:2])+.2733*np.array([math.cos(pose[2]), math.sin(pose[2])])
    points = origin+distance[:, None, None]*np.column_stack(
        (np.cos(angles+pose[2]), np.sin(angles+pose[2])))
    cells = np.floor(points/.1).astype(int)
    outside = ((cells[..., 0] < 0) | (cells[..., 0] >= grid.shape[1])
               | (cells[..., 1] < 0) | (cells[..., 1] >= grid.shape[0]))
    values = grid[np.clip(cells[..., 1], 0, grid.shape[0]-1),
                  np.clip(cells[..., 0], 0, grid.shape[1]-1)]
    blocked = outside | (values != 0)
    ranges = distance[np.argmax(blocked, axis=0)]
    ranges[~np.any(blocked, axis=0)] = 10.
    return SimpleNamespace(ranges=ranges.tolist(), angle_min=float(angles[0]),
                           angle_increment=float(angles[1]-angles[0]), range_min=.06, range_max=10.)


def test_search_routes_around_closed_tip_to_unvisited_return_lane():
    explorer = MapExplorer()
    explorer.update_grid(hairpin_grid(), .1, [0., 0.])
    history = np.column_stack((np.arange(1.5, 5.1, .15), np.full(24, 6.)))
    explorer.plan([5., 6., 0.], history)
    assert len(explorer.path) > 20, explorer.reason
    assert explorer.goal[1] < 3.
    assert explorer.path[:, 0].max() > 8.
    assert explorer.path[5, 0] > 5.
    cells = explorer.cells(explorer.path)
    assert np.all(explorer.safe[cells[:, 1], cells[:, 0]])


def test_known_dead_end_stops_instead_of_returning_along_traveled_corridor():
    grid = hairpin_grid()
    # Seal the connector; only the already-driven incoming corridor remains.
    grid[30:50, 80:100] = 100
    grid[50:70, :10] = -1  # a tempting frontier behind the traveled corridor
    explorer = MapExplorer()
    explorer.update_grid(grid, .1, [0., 0.])
    history = np.column_stack((np.linspace(1.5, 7., 40), np.full(40, 6.)))
    explorer.plan([7., 6., 0.], history)
    assert not len(explorer.path)
    assert 'no unvisited reachable' in explorer.reason


def test_hairpin_route_completes_turn_without_circling_or_backtracking():
    grid = hairpin_grid()
    explorer = MapExplorer()
    explorer.update_grid(grid, .1, [0., 0.])
    config = ControllerConfig(clearance=.25, min_lookahead=.45, max_lookahead=1.)
    pose = np.array([5., 6., 0.])
    history = [np.array([x, 6.]) for x in np.arange(1.5, 5., .15)]
    previous = 0.
    for step in range(350):
        if np.linalg.norm(pose[:2]-history[-1]) >= .15:
            history.append(pose[:2].copy())
        if step % 10 == 0:
            explorer.plan(pose, history)
        command = explorer.command(scan_at(grid, pose), config, pose, previous)
        assert command.reason == 'driving', (step, pose, command.reason, explorer.reason)
        previous = command.steering
        curvature = math.tan(command.steering*config.max_steering_angle)/config.wheelbase
        travel = .04
        heading = pose[2]+.5*curvature*travel
        pose += [travel*math.cos(heading), travel*math.sin(heading), curvature*travel]
        assert abs(pose[2]) < 1.5*math.pi  # a circle cannot satisfy the test
        if pose[0] < 3. and pose[1] < 3. and math.cos(pose[2]) < -.8:
            break
    else:
        raise AssertionError(('did not traverse return lane', pose))


def test_rotated_grid_uses_world_coordinates_and_unknown_stays_blocked():
    explorer = MapExplorer()
    explorer.update_grid(hairpin_grid(), .1, [4., -2.], math.pi/2)
    local_history = np.column_stack((np.linspace(1.5, 5., 24), np.full(24, 6.)))
    history = local_history @ explorer.rotation.T+explorer.origin
    pose = np.r_[np.array([5., 6.]) @ explorer.rotation.T+explorer.origin, math.pi/2]
    explorer.plan(pose, history)
    assert len(explorer.path)
    local_goal = (explorer.goal-explorer.origin) @ explorer.rotation
    assert local_goal[1] < 3.


def test_closed_map_can_cross_start_to_finish_a_new_circuit():
    grid = hairpin_grid()
    # Complete the left connector, with no remaining unknown road openings.
    free = grid == 0
    free[10:70, 10:30] = True
    grid[:] = -1
    grid[ndimage.binary_dilation(free, iterations=2) & ~free] = 100
    grid[free] = 0
    waypoints = np.array([[2., 2.], [9., 2.], [9., 6.], [2., 6.], [2., 1.8]])
    history = []
    for a, b in zip(waypoints, waypoints[1:]):
        history.extend(np.linspace(a, b, math.ceil(np.linalg.norm(b-a)/.15), endpoint=False))
    explorer = MapExplorer()
    explorer.update_grid(grid, .1, [0., 0.])
    explorer.plan([2., 1.8, 0.], history)
    assert explorer.mode == 'close circuit'
    assert len(explorer.path), explorer.reason
    assert explorer.goal[0] > 2.7  # cross the start, not stop short of it


def test_startup_blind_patch_can_seed_observed_space_without_clearing_unknown():
    grid = hairpin_grid()
    grid[59:61, 48:52] = -1
    explorer = MapExplorer()
    explorer.update_grid(grid, .1, [0., 0.])
    explorer.plan([5., 6., 0.])
    assert len(explorer.path), explorer.reason
    assert explorer.path[0, 0] > 5.2
    assert not explorer.grid[60, 50]
    grid[60, 50] = 100
    explorer.update_grid(grid, .1, [0., 0.])
    explorer.plan([5., 6., 0.])
    assert not len(explorer.path)


def test_no_return_keeps_range_bound_flag_and_invalid_measurements_blocked():
    observed = bounded_ranges([math.inf, 11., 10., 2., math.nan, -math.inf, .01], .06, 10.)
    assert observed.distance_m.tolist() == [10., 10., 10., 2., 0., 0., 0.]
    assert observed.beyond_range.tolist() == [True, True, False, False, False, False, False]
    assert observed.valid.tolist() == [True]*4+[False]*3


def test_no_return_clears_only_measured_range_without_inventing_endpoint_or_crossing_wall():
    grid = np.full((60, 150), -1)
    scan = SimpleNamespace(ranges=[math.inf], angle_min=0., angle_increment=.01,
                           range_min=.06, range_max=10.)
    result = MapExplorer.observed_free_space(grid, .1, [-1., -3.], 0., scan, [0., 0., 0.])
    assert result[30, 110] == 0
    assert result[30, 120] == -1
    assert not np.any(result == 100)
    grid[30, 30] = 100
    result = MapExplorer.observed_free_space(grid, .1, [-1., -3.], 0., scan, [0., 0., 0.])
    assert result[30, 30] == 100
    assert result[30, 40] == -1


def test_recorded_open_start_produces_route_and_positive_startup_throttle():
    # Frozen map + scan from the user's 2026-10-31 startup freeze. No simulator
    # is run: replay both planning and command generation, not just goal choice.
    with np.load(Path(__file__).parent/'fixtures/mapping_open_start.npz') as recorded:
        scan = SimpleNamespace(ranges=recorded['ranges'].tolist(),
            angle_min=float(recorded['angle_min']), angle_increment=float(recorded['angle_increment']),
            range_min=float(recorded['range_min']), range_max=float(recorded['range_max']))
        explorer = MapExplorer()
        explorer.update_grid(recorded['grid'], float(recorded['resolution']), recorded['origin'],
                             float(recorded['yaw']), scan=scan, pose=recorded['pose'])
        explorer.plan(recorded['pose'], recorded['history'])
        command = explorer.command(conservative_scan(scan), ControllerConfig(
            clearance=.25, min_lookahead=.45, max_lookahead=1.), recorded['pose'])
        assert command.reason == 'driving', (command.reason, explorer.reason)
        throttle, reference = SpeedController().step(0., command.steering,
                                                     command.path_clearance, .05)
        assert throttle > 0 and reference > 0
        assert explorer.goal[0] > recorded['pose'][0]+1.


def test_short_observed_frontier_is_not_rejected_by_fixed_lookahead():
    with np.load(Path(__file__).parent/'fixtures/mapping_open_start.npz') as recorded:
        explorer = MapExplorer()
        explorer.update_grid(recorded['grid'], float(recorded['resolution']), recorded['origin'],
                             float(recorded['yaw']))
        explorer.plan(recorded['pose'], recorded['history'])
        assert len(explorer.path), explorer.reason
        assert .55 < np.linalg.norm(explorer.goal-recorded['pose'][:2]) < 1.2
