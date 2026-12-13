"""Offline tests for phase-1 spill geometry."""
import math
from types import SimpleNamespace as NS

import pytest
from solvent.nav.spill_geometry import (Disk, candidates, clear_spills, clear_segment,
                                        rotation_adjustment, longitudinal_adjustment, parse_disks)


def test_nearest():
    """Nearest candidate lies exactly on circle toward robot."""
    points = candidates((2., 0.), (0., 0.), .85, 72)
    assert len(points) == 72
    assert points[0] == pytest.approx((1.15, 0.))
    assert all(math.dist(p, (2., 0.)) == pytest.approx(.85) for p in points)


@pytest.mark.parametrize('radius', [0., -1., math.nan, math.inf])
def test_invalid_disk(radius):
    """Unknown or invalid hazard size must not be treated as safe."""
    with pytest.raises(ValueError):
        Disk(0., 0., radius)


def test_clearance():
    """Whole swept segment must respect hazard margin."""
    disks = (Disk(0., 0., .1),)
    assert not clear_spills((-2., 0.), (2., 0.), .68, disks, .1)
    assert clear_spills((-2., 1.), (2., 1.), .68, disks, .1)
    assert not clear_spills((.85, 0.), (.85, 0.), .68, disks, .1)


@pytest.mark.parametrize('target, expected', [((1., .1), 1), ((.7, -.1), -1)])
def test_refine(target, expected):
    """Rotate then choose signed forward/back correction."""
    a, d = rotation_adjustment((0., 0., 0.), target, .85, .785, .35)
    assert math.copysign(1, d) == expected
    assert longitudinal_adjustment((0., 0., a), target, .85, .05, .35) == pytest.approx(d)


@pytest.mark.parametrize('target', [(0., 1.), (3., 0.), (0., 0.), (math.nan, 0.)])
def test_refine_limits(target):
    """Reject excessive or degenerate geometry."""
    with pytest.raises(ValueError):
        rotation_adjustment((0., 0., 0.), target, .85, .785, .35)


def test_grid():
    """Reject unknown, occupied and out-of-map swept footprint."""
    grid = NS(metadata=NS(resolution=.1, size_x=40, size_y=40,
                         origin=NS(position=NS(x=-2., y=-2.),
                                   orientation=NS(x=0., y=0., z=0., w=1.))),
              data=[0]*1600)
    assert clear_segment(grid, (0., 0.), (0., .2), .68)
    grid.data[20*40+20] = 255
    assert not clear_segment(grid, (0., 0.), (0., .2), .68)
    assert not clear_segment(grid, (1.8, 0.), (1.8, 0.), .68)


def test_hazards():
    """Explicit empty set or valid hazard triples only."""
    assert parse_disks([0., 0., 0.]) == ()
    assert parse_disks([1., 2., .1, 3., 4., .2]) == (Disk(1., 2., .1), Disk(3., 4., .2))
    with pytest.raises(ValueError):
        parse_disks([1., 2.])
    with pytest.raises(ValueError):
        parse_disks([1., 2., 0.])


def test_edge_target():
    """A separate outer cleaning target permits larger known hazard bounds."""
    hazard = (Disk(2., 0., .4),)
    assert not clear_spills((1.15, 0.), (1.15, 0.), .68, hazard, .1)
    assert clear_spills((.75, 0.), (.75, 0.), .68, hazard, .1)
