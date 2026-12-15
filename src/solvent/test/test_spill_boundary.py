"""Pure geometry regression for boundary-relative navigation (no ROS needed)."""
import math

import pytest

from solvent.nav.spill_boundary import (
    boundary_candidates, boundary_rotation, boundary_translation, bounds_from_regions, edge_reference,
)
from solvent.nav.spill_geometry import candidates, longitudinal_adjustment, rotation_adjustment


@pytest.mark.parametrize('bounds', [(-0.15, -0.15, 0.15, 0.15), (-0.2, -0.05, 0.2, 0.05)])
@pytest.mark.parametrize('angle', [0.0, 0.31, math.pi / 4, math.pi / 2, 2.7])
def test_boundary_stops_and_motion_equal_main(bounds, angle):
    robot = (1.05 * math.cos(angle), 1.05 * math.sin(angle), angle + math.pi + 0.01)
    ref = edge_reference(bounds, robot, 0.8)
    assert math.dist(ref.stop(), (0.0, 0.0)) == pytest.approx(0.8)
    assert ref.actual_m - ref.target_m == pytest.approx(0.25)
    assert boundary_rotation(robot, bounds, 0.8, 0.785398, 0.5) == pytest.approx(
        rotation_adjustment(robot, (0.0, 0.0), 0.8, 0.785398, 0.5))
    assert boundary_translation(robot, bounds, 0.8, 0.05, 0.5) == pytest.approx(
        longitudinal_adjustment(robot, (0.0, 0.0), 0.8, 0.05, 0.5))
    _, _, error, lateral = ref.offsets(robot)
    assert error == pytest.approx(1.05 * math.cos(0.01) - 0.8)
    assert abs(lateral) == pytest.approx(1.05 * math.sin(0.01))


def test_candidate_positions_and_order_unchanged():
    bounds, centre, robot = (-0.2, -0.1, 0.2, 0.1), (0.0, 0.0), (1.5, 0.3)
    old = candidates(centre, robot, 1.08, 72)
    new = boundary_candidates(bounds, centre, robot, 1.08, 72)
    assert len(new) == 72
    for a, b in zip(old, new):
        assert a == pytest.approx(b)


def test_different_residue_extent_changes_edge_goal_not_stop():
    big = edge_reference((-0.15, -0.15, 0.15, 0.15), (0.0, -1.0), 0.8)
    small = edge_reference((-0.05, -0.05, 0.05, 0.05), (0.0, -1.0), 0.8)
    assert big.target_m == pytest.approx(0.65)
    assert small.target_m == pytest.approx(0.75)
    assert big.stop() == pytest.approx(small.stop())


@pytest.mark.parametrize('bounds', [(), ((0, 0, 0, 1),), ((0, 0, math.nan, 1),)])
def test_invalid_regions(bounds):
    with pytest.raises(ValueError):
        bounds_from_regions(bounds)


def test_inside_envelope_rejected():
    with pytest.raises(ValueError):
        edge_reference((-0.2, -0.2, 0.2, 0.2), (0.1, 0.0), 0.8)
    with pytest.raises(ValueError):
        edge_reference((-1.0, -1.0, 1.0, 1.0), (2.0, 0.0), 0.8)


def test_lateral_and_motion_limits_not_relaxed():
    with pytest.raises(ValueError):
        boundary_translation((1.0, 0.0, math.pi + 0.1),
                             (-0.15, -0.15, 0.15, 0.15), 0.8, 0.05, 0.5)
    with pytest.raises(ValueError):
        boundary_rotation((1.4, 0.0, math.pi),
                          (-0.15, -0.15, 0.15, 0.15), 0.8, 0.785398, 0.5)
