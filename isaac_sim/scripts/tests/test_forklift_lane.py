"""Offline checks for forklift lane docking (kinematic model, no Isaac)."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'robot/forklift'))
import forklift_lane as lane  # noqa: E402, I100

TARGET = (10.4, 5.26)
NORTH = (0.0, 1.0)


def simulate(start_xy, yaw_deg, stop_remaining, *, reverse=False, steer_lag_s=0.25,
             speed=0.24, dt=0.05, steps=2000):
    """Drive the front-axle model with a first-order lagging steering joint."""
    x, y = start_xy
    yaw = math.radians(yaw_deg)
    steer = 0.0
    for _ in range(steps):
        error = lane.lane_error((x, y), yaw, TARGET, NORTH)
        to_go = (stop_remaining - error.remaining_m if reverse
                 else error.remaining_m - stop_remaining)
        if to_go <= 0.005:
            break
        command = lane.lane_steer(error, reverse=reverse)
        steer += (command - steer) * min(1.0, dt / steer_lag_s)
        v = -speed if reverse else speed
        v *= lane.lane_speed(to_go, min_speed=0.02, max_speed=0.08) / 0.08
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v * math.tan(steer) / lane.WHEELBASE_M * dt
    return lane.lane_error((x, y), yaw, TARGET, NORTH)


def test_error_signs_follow_rep103():
    left = lane.lane_error((10.3, 4.0), math.radians(95), TARGET, NORTH)
    assert left.lateral_m == pytest.approx(0.1)
    assert math.degrees(left.heading_rad) == pytest.approx(5.0)
    assert left.remaining_m == pytest.approx(1.26)


def test_steer_turns_back_toward_lane_both_directions():
    right_of_lane = lane.LaneError(lateral_m=-0.05, heading_rad=0.0, remaining_m=1.0)
    assert lane.lane_steer(right_of_lane) > 0  # forward: turn left toward the line
    # Backing up, the heading must swing clockwise; with v < 0 that is also + steer.
    assert lane.lane_steer(right_of_lane, reverse=True) > 0
    nose_left = lane.LaneError(lateral_m=0.0, heading_rad=math.radians(3), remaining_m=1.0)
    assert lane.lane_steer(nose_left) < 0
    assert lane.lane_steer(nose_left, reverse=True) > 0


@pytest.mark.parametrize('steer_lag_s', [0.1, 0.25, 0.5])
@pytest.mark.parametrize('start_x, yaw_deg', [(10.47, 90 - 3.3), (10.33, 93.0)])
def test_forward_dock_from_observed_drive_a_error_meets_final_tolerance(
        start_x, yaw_deg, steer_lag_s):
    # Observed at the end of drive:A: axle ~7 cm east, heading -3.3 deg, axle y 3.75.
    final = simulate((start_x, 3.75), yaw_deg, 0.0, steer_lag_s=steer_lag_s)
    assert abs(final.remaining_m) < 0.01
    assert abs(final.lateral_m) < 0.01
    assert abs(math.degrees(final.heading_rad)) < 1.0


def test_reverse_backoff_reduces_offset_from_pickup_start():
    # rand_02 at N_1-like geometry: axle 9 cm off, 3 deg, 0.93 m before the target.
    start = (TARGET[0] + 0.09, TARGET[1] - 0.93)
    backed = simulate(start, 90 - 3.0, 1.53, reverse=True)
    assert abs(backed.lateral_m) < 0.05
    again = simulate((TARGET[0] + backed.lateral_m * -1, TARGET[1] - backed.remaining_m),
                     90 + math.degrees(backed.heading_rad), 0.0)
    assert abs(again.lateral_m) < 0.02
    assert abs(math.degrees(again.heading_rad)) < 1.5


def test_backoff_limit_keeps_axle_off_aisle():
    assert lane.max_backoff_remaining(TARGET, NORTH, 3.5, 0.1) == pytest.approx(1.66)
    south = lane.max_backoff_remaining((10.4, 1.74), (0.0, -1.0), 3.5, 0.1)
    assert south == pytest.approx(1.66)
    with pytest.raises(ValueError):
        lane.max_backoff_remaining(TARGET, (1.0, 0.0), 3.5, 0.1)


def test_speed_and_within_limits():
    assert lane.lane_speed(1.0, min_speed=0.02, max_speed=0.08) == 0.08
    assert lane.lane_speed(0.0, min_speed=0.02, max_speed=0.08) == 0.02
    with pytest.raises(ValueError):
        lane.lane_speed(1.0, min_speed=0.0, max_speed=0.08)
    ok = lane.LaneError(0.01, math.radians(0.5), 0.0)
    assert lane.within(ok, 0.02, math.radians(1.0))
    assert not lane.within(ok, 0.005, math.radians(1.0))


def simulate_aisle(lateral_m, yaw_deg, steer_lag_s, *, length_m=7.3, speed=0.42, dt=0.05):
    """Main-aisle run east to A's branch: returns final error and peak heading/steer (deg)."""
    target, east = (10.4, 3.5), (1.0, 0.0)
    x, y, yaw, steer = target[0] - length_m, target[1] + lateral_m, math.radians(yaw_deg), 0.0
    peak_heading = peak_steer = 0.0
    joined_at = None
    approach = math.radians(8.0)
    for _ in range(5000):
        error = lane.lane_error((x, y), yaw, target, east)
        if error.remaining_m <= 0.005:
            break
        if joined_at is None and abs(error.lateral_m) < 0.03:
            joined_at = length_m - error.remaining_m
        command = lane.lane_steer(error, max_approach_rad=approach)
        steer += (command - steer) * min(1.0, dt / steer_lag_s)
        v = speed * lane.lane_speed(error.remaining_m, min_speed=0.02, max_speed=0.14) / 0.14
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v * math.tan(steer) / lane.WHEELBASE_M * dt
        peak_heading = max(peak_heading, abs(math.degrees(error.heading_rad)))
        peak_steer = max(peak_steer, abs(math.degrees(steer)))
    return error, peak_heading, peak_steer, joined_at


def test_approach_cap_limits_reference_heading():
    far = lane.LaneError(lateral_m=-0.39, heading_rad=math.radians(8.0), remaining_m=7.0)
    # Already rejoining at the capped 8 deg: no further steering needed.
    assert lane.lane_steer(far, max_approach_rad=math.radians(8.0)) == pytest.approx(0.0)
    assert lane.lane_steer(far) > 0.0  # uncapped it would turn in much harder


@pytest.mark.parametrize('steer_lag_s', [0.1, 0.25, 0.5])
@pytest.mark.parametrize('lateral_m, yaw_deg', [(-0.39, 1.0), (0.2, -1.0)])
def test_aisle_run_rejoins_centre_line_within_abort_limits(lateral_m, yaw_deg, steer_lag_s):
    # Observed: after the pivot the axle travelled ~0.39 m south of the y=3.5 centre line.
    error, peak_heading, peak_steer, joined_at = simulate_aisle(lateral_m, yaw_deg, steer_lag_s)
    assert abs(error.lateral_m) < 0.01
    assert abs(math.degrees(error.heading_rad)) < 1.0
    assert peak_heading < 15.0                       # AISLE_ABORT_HEADING_DEG
    assert peak_steer < math.degrees(lane.MAX_STEER_RAD)
    assert joined_at is not None and joined_at < 3.0
