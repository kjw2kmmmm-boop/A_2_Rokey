"""반복 시험 도구의 Isaac 없는 시험."""

from math import radians

from isaac_sim.scripts.forklift_trial import (
    pallet_box_excess, sample_trials, wrap_deg, yaw_from_rotation,
)
import pytest


def test_two_baseline_then_eight_reproducible_random_trials():
    trials = sample_trials()
    assert [trial.name for trial in trials[:3]] == ['base_01', 'base_02', 'rand_01']
    assert len(trials) == 10
    assert all(t.dx_m == t.dy_m == t.dyaw_deg == 0 and t.seed is None for t in trials[:2])
    assert all(abs(t.dx_m) <= .1 and abs(t.dy_m) <= .1 and abs(t.dyaw_deg) <= 3
               for t in trials[2:])
    assert trials == sample_trials()
    assert len({(t.dx_m, t.dy_m, t.dyaw_deg) for t in trials[2:]}) == 8


def test_sample_rejects_large_shake():
    with pytest.raises(ValueError):
        sample_trials(max_xy_m=1.0)


def test_centered_pallet_fits_load_box():
    assert pallet_box_excess((10.4, 6.0), 0., (10.4, 6.0)) == 0.


def test_first_drive_result_is_outside_load_box():
    # 2026-12-13 첫 실주행: 서쪽 10 cm, 8.6° 회전
    excess = pallet_box_excess((10.30, 5.99), radians(8.6), (10.4, 6.0))
    assert excess > .1


def test_small_offset_within_margin():
    assert pallet_box_excess((10.415, 6.01), 0., (10.4, 6.0)) == 0.
    assert pallet_box_excess((10.43, 6.0), 0., (10.4, 6.0)) == pytest.approx(.007, abs=1e-6)


def test_yaw_and_wrap():
    rotation = ((0., 1., 0.), (-1., 0., 0.), (0., 0., 1.))
    assert yaw_from_rotation(rotation) == pytest.approx(radians(90))
    assert wrap_deg(270.) == -90. and wrap_deg(-190.) == 170.
