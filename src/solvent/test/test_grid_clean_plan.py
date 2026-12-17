"""Rectangular grid sweep regression tests (no ROS or Isaac required)."""
from types import SimpleNamespace

import numpy as np

from solvent.arm.grid_clean_plan import grid_path


def make_grid(wet):
    wet = np.asarray(wet, dtype=int)
    h, w = wet.shape
    return SimpleNamespace(width=w, height=h, data=wet.ravel(),
                           x_edges_m=np.arange(w+1)*0.02 + 0.60,
                           y_edges_m=np.arange(h+1)*0.02 - 0.20,
                           header=SimpleNamespace(frame_id='map'))


def test_small_spill_is_continuous_not_dwell():
    grid = make_grid([[1]])
    points, count = grid_path(grid, [(0.5, -0.3, 1.2, 0.3)], np.eye(4))
    assert count == 1
    assert len(points) == 2
    assert points[0][0] == points[1][0]
    assert points[1][1] > points[0][1]


def test_rectangular_sweep_covers_wet_corners_and_adapts_length():
    wet = np.zeros((20, 20), int)
    wet[:20, :8] = 1
    wet[6:14, 8:] = 1
    grid = make_grid(wet)
    points, count = grid_path(grid, [(0.5, -0.3, 1.2, 0.3)], np.eye(4))
    assert count == wet.sum()
    lanes = np.asarray(points).reshape(-1, 2, 2)
    assert len(lanes) >= 2
    np.testing.assert_allclose(lanes[:, 0, 0], lanes[:, 1, 0])
    assert np.max(np.diff(lanes[:, 0, 0])) <= 0.12 + 1e-9
    assert np.ptp(np.abs(lanes[:, 1, 1] - lanes[:, 0, 1])) > 0.05
    for row, col in zip(*np.nonzero(wet)):
        for x in grid.x_edges_m[col:col+2]:
            for y in grid.y_edges_m[row:row+2]:
                assert any(abs(x-a[0]) <= 0.12 + 1e-9
                           and min(a[1], b[1])-0.035-1e-9 <= y
                           <= max(a[1], b[1])+0.035+1e-9 for a, b in lanes)
