"""Offline regressions for the Navigation V4 personal-test integration."""
import ast
import math
from pathlib import Path

import pytest
import yaml

from solvent.nav.spill_geometry import (
    Disk, clear_spills, longitudinal_adjustment, rotation_adjustment,
)
from solvent.nav.timing_policy import (
    ClockMonitor, timestamp_valid, yaw_progress_ok,
)

ROOT = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((ROOT / 'config/spill_navigation.yaml').read_text())[
    '/**/spill_navigation_node']['ros__parameters']
NAV = yaml.safe_load((ROOT / 'config/ridgeback_nav2_spill_test.yaml').read_text())
R = CFG['footprint_radius_m']
M = CFG['spill_margin_m']
B = CFG['fine_clearance_buffer_m']
A = CFG['approach_radius_m']
W = CFG['radius_m']
D = 0.05  # Synthetic regression hazard only; not a production default.


@pytest.mark.parametrize('age, expected', [
    (-0.033333, True), (-0.1, True), (-0.101, False),
    (0, True), (1, True), (1.001, False),
])
def test_sensor_stamp(age: float, expected: bool) -> None:
    """Accept the measured clock skew and reject invalid age."""
    now = 1236000000000
    assert timestamp_valid(now - round(age * 1e9), now, 1., .1) is expected


@pytest.mark.parametrize('stamp, now', [
    (0, 1), (-1, 1), (1, 0), (math.nan, 1), (1, math.inf),
])
def test_invalid_timestamp(stamp: int, now: int) -> None:
    """Reject missing and nonfinite timestamps."""
    assert not timestamp_valid(stamp, now, 1., .1)


def test_clock_stall_and_recovery() -> None:
    """Reject absent/stalled simulation time, then accept forward progress."""
    clock = ClockMonitor()
    assert clock.observe(0, 0., 1.) is not None
    assert clock.observe(1, 1., 1.) is None
    assert clock.observe(1, 2.1, 1.) is not None
    assert clock.observe(2, 2.2, 1.) is None


def test_clock_reset_latched() -> None:
    """A sampled backward jump remains latched."""
    clock = ClockMonitor()
    assert clock.observe(100, 0., 1.) is None
    assert clock.observe(99, .1, 1.) is not None
    assert clock.observe(101, .2, 1.) is not None
    assert clock.reset_detected


@pytest.mark.parametrize('previous, current, expected', [
    (.2, .1, True), (.2, -.1, True), (.2, .2, False),
    (.2, -.3, False), (.2, .199, False),
])
def test_yaw_progress(previous: float, current: float, expected: bool) -> None:
    """Do not repeat a rotation without meaningful error reduction."""
    assert yaw_progress_ok(previous, current, .005) is expected


def test_distance_budgets() -> None:
    """Separate approach and fine reach limits without reducing hard clearance."""
    assert A - CFG['xy_tolerance_m'] > R + M + D
    assert W - CFG['fine_tolerance_m'] > R + M + D
    assert W > R + M + D + B
    assert A + CFG['xy_tolerance_m'] <= CFG['approach_max_distance_m']
    assert W + CFG['fine_tolerance_m'] <= CFG['max_reach_m'] + 1e-9


def test_reported_approach_overshoot() -> None:
    """Reproduce the previously measured 24.93 mm position error."""
    goal = (2.736128010009826, 2.810626149664711)
    stop = (2.739444582267038, 2.7859174083342464)
    error = math.dist(goal, stop)
    hazard = (Disk(0., 0., D),)
    assert not clear_spills((.85-error, 0.), (.85-error, 0.), R, hazard, M)
    assert clear_spills((A-error, 0.), (A-error, 0.), R, hazard, M)


@pytest.mark.parametrize('target', [
    (3.0952329635620117, 2.6725423336029053),
    (2.9639456272125244, 2.576150894165039),
])
def test_refined_hazard_contract(target: tuple) -> None:
    """Caller may update the same spill, but independent hazards stay blocking."""
    first = (2.9975602626800537, 2.6735970973968506)
    pose = (2.5082938789124345, 3.5001227846626213, -.9817639943245939)
    heading, delta = rotation_adjustment(
        pose, target, W, CFG['max_rotation_rad'], CFG['max_adjustment_m'])
    end = (pose[0] + delta * math.cos(heading),
           pose[1] + delta * math.sin(heading))
    refined = (Disk(*target, D),)
    assert clear_spills(pose, end, R, refined, M+B)
    assert not clear_spills(pose, end, R, (*refined, Disk(*first, D)), M)


def test_unsafe_initial_pose() -> None:
    """Preserve the hard clearance rejection for the reported 780 mm case."""
    pose = (2.5082938789124345, 3.5001227846626213)
    target = (2.9671144485473633, 2.8695449829101562)
    assert not clear_spills(pose, pose, R, (Disk(*target, D),), M)


def test_fine_translation_buffer() -> None:
    """Keep the 25 mm preflight buffer and nominal 70 mm correction."""
    assert clear_spills((.84, 0.), (.84, 0.), R, (Disk(0., 0., D),), M)
    assert not clear_spills((.84, 0.), (.84, 0.), R, (Disk(0., 0., D),), M+B)
    target = (A, 0.)
    delta = longitudinal_adjustment(
        (0., 0., 0.), target, W, CFG['lateral_tolerance_m'], CFG['max_adjustment_m'])
    assert delta == pytest.approx(.07)
    assert clear_spills((0., 0.), (delta, 0.), R, (Disk(*target, D),), M+B)
    assert CFG['fine_speed_mps'] == .08   # 2026-12-17 0.03 은 너무 느렸다


def test_nav2_config() -> None:
    """Retain the tested precision and existing portable map and scan settings."""
    ctl = NAV['controller_server']['ros__parameters']
    goal = ctl['general_goal_checker']
    grid = NAV['global_costmap']['global_costmap']['ros__parameters']
    behavior = NAV['behavior_server']['ros__parameters']
    assert goal['xy_goal_tolerance'] == .025 < CFG['xy_tolerance_m']
    assert goal['yaw_goal_tolerance'] == .07 < CFG['yaw_tolerance_rad']
    assert ctl['FollowPath']['xy_goal_tolerance'] == goal['xy_goal_tolerance']
    assert ctl['FollowPath']['max_vel_theta'] == .3
    assert ctl['progress_checker']['required_movement_radius'] == .05
    assert grid['always_send_full_costmap'] is True
    assert grid['update_frequency'] == grid['publish_frequency'] == 2.
    assert behavior['cycle_frequency'] == 20.
    assert behavior['min_rotational_vel'] == .025
    assert behavior['max_rotational_vel'] == .2
    assert behavior['rotational_acc_lim'] == .5
    assert behavior['enable_stamped_cmd_vel'] is False
    assert NAV['map_server']['ros__parameters']['yaml_filename'] == ''
    assert NAV['amcl']['ros__parameters']['scan_topic'] == '/scan_corrected'
    assert NAV['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is False
    assert CFG['execute'] is False
    assert CFG['use_sim_time'] is True


def test_source_contract() -> None:
    """Preserve the local call contract and avoid private test dependencies."""
    path = ROOT / 'solvent/nav/spill_navigation_node.py'
    source = path.read_text()
    tree = ast.parse(source)
    method = next(n for n in ast.walk(tree)
                  if isinstance(n, ast.FunctionDef) and n.name == 'run_operation')
    assert [arg.arg for arg in method.args.args] == ['self', 'operation', 'target', 'hazards']
    assert not any(isinstance(n, ast.Attribute) and n.attr == 'clients'
                   and isinstance(n.ctx, ast.Store) for n in ast.walk(tree))
    assert 'self.disks = tuple(hazards)' in source
    assert 'nav_test' not in source and '/clicked_point' not in source
    assert 'rosgraph_msgs' not in source
