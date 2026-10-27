"""Saved maps preserve orientation, unknown space and planner occupancy semantics."""

import numpy as np
import pytest

from autodrive_roboracer.map_io import save_occupancy
from autodrive_roboracer.track_geometry import TrackMap


def test_occupancy_round_trip_with_rotated_origin(tmp_path):
    values = np.array([[-1, 0, 100], [100, 0, -1], [0, 50, 100]])
    prefix = tmp_path/'track'
    save_occupancy(prefix, values, .025, [1., -3., .3])
    result = TrackMap.load(str(prefix)+'.yaml')
    np.testing.assert_array_equal(result.free, values == 0)
    np.testing.assert_array_equal(result.occupied, values == 100)
    np.testing.assert_allclose(result.origin, [1., -3., .3])
    assert result.resolution == .025
    with pytest.raises(ValueError, match='overwrite'):
        save_occupancy(prefix, values, .025, [1., -3., .3])


def test_malformed_grid_never_produces_a_map(tmp_path):
    with pytest.raises(ValueError, match='invalid occupancy'):
        save_occupancy(tmp_path/'bad', [[0, 101]], .025, [0., 0., 0.])
    assert list(tmp_path.iterdir()) == []
