"""Flow checks for Cycle._dock / _follow_lane against a kinematic forklift (no Isaac).

forklift_cycle imports Isaac modules at import time, so the fixture loads it with small
stand-ins in sys.modules and removes them again after each test.
"""
import asyncio
import importlib
import math
from pathlib import Path
import sys
import types

import numpy as np
import pytest

FORKLIFT_DIR = Path(__file__).resolve().parents[2] / 'robot/forklift'
STEER_LAG_S = 0.25
DT = 0.05


def _stub_modules():
    omni = types.ModuleType('omni')
    omni.timeline = types.ModuleType('omni.timeline')
    omni.usd = types.ModuleType('omni.usd')
    omni.timeline.get_timeline_interface = lambda: None
    omni.usd.get_context = lambda: None
    pxr = types.ModuleType('pxr')
    pxr.Gf = types.SimpleNamespace()
    pxr.UsdGeom = types.SimpleNamespace()
    isaac_types = types.ModuleType('isaacsim.core.utils.types')
    isaac_types.ArticulationAction = object
    forklift_isaac = types.ModuleType('forklift_isaac')

    class IsaacForklift:
        def _step(self, dt):
            pass

        def _apply(self, speed, steer):
            pass

    forklift_isaac.IsaacForklift = IsaacForklift
    forklift_isaac.Waypoint = object
    return {
        'omni': omni, 'omni.timeline': omni.timeline, 'omni.usd': omni.usd, 'pxr': pxr,
        'isaacsim': types.ModuleType('isaacsim'),
        'isaacsim.core': types.ModuleType('isaacsim.core'),
        'isaacsim.core.utils': types.ModuleType('isaacsim.core.utils'),
        'isaacsim.core.utils.types': isaac_types,
        'forklift_isaac': forklift_isaac,
    }


class KinematicForklift:
    """Front-axle model: rear steer with lag, speed arg scaled x3 like CycleForklift."""

    def __init__(self, axle_xy, heading_deg, *, steer_stuck=False):
        self.x, self.y = axle_xy
        self.yaw = math.radians(heading_deg)
        self.steer = 0.0
        self.command = (0.0, 0.0)
        self.steer_stuck = steer_stuck
        self.commands = []

    def apply(self, speed, steer):
        self.command = (float(speed), float(steer))
        self.commands.append(self.command)

    def advance(self, dt):
        speed, steer_command = self.command
        if not self.steer_stuck:
            self.steer += (steer_command - self.steer) * min(1.0, dt / STEER_LAG_S)
        v = 3.0 * speed
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += v * math.tan(self.steer) / 1.19 * dt


@pytest.fixture
def cycle_module(monkeypatch):
    for name, module in _stub_modules().items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.syspath_prepend(str(FORKLIFT_DIR))
    for name in ('forklift_cycle', 'forklift_lane'):
        monkeypatch.delitem(sys.modules, name, raising=False)
    module = importlib.import_module('forklift_cycle')
    yield module
    for name in ('forklift_cycle', 'forklift_lane'):
        sys.modules.pop(name, None)


def make_cycle(module, monkeypatch, vehicle, pallet_xy):
    """Build a Cycle whose Isaac access is replaced by the kinematic vehicle."""
    cycle = object.__new__(module.Cycle)
    cycle.events = []
    pallet = np.array([pallet_xy[0], pallet_xy[1], 0.0])
    cycle.pallet = pallet
    cycle.stage = object()
    cycle.driver = types.SimpleNamespace(
        direct_control=False, hold_angle=None, swivel=[0],
        _apply=vehicle.apply)
    cycle.art = types.SimpleNamespace(get_joint_positions=lambda: np.array([vehicle.steer]))
    cycle.timeline = types.SimpleNamespace(is_playing=lambda: True)
    monkeypatch.setattr(module.omni.usd, 'get_context',
                        lambda: types.SimpleNamespace(get_stage=lambda: cycle.stage))

    def snapshot():
        forward = np.array([math.cos(vehicle.yaw), math.sin(vehicle.yaw)])
        return np.array([vehicle.x, vehicle.y]), forward, cycle.pallet

    async def still(_reason):
        return None

    cycle._snapshot = snapshot
    cycle._measurements = dict
    cycle._log = lambda event, **details: cycle.events.append((event, details))
    cycle._wait_until_still = still

    async def step_sleep(_seconds):
        vehicle.advance(DT)

    monkeypatch.setattr(module.asyncio, 'sleep', step_sleep)
    return cycle


async def _no_settle(_steer):
    return None


def run(coroutine):
    return asyncio.new_event_loop().run_until_complete(coroutine)


def events(cycle, name):
    return [details for event, details in cycle.events if event == name]


def test_dropoff_from_observed_drive_a_error_completes_square(cycle_module, monkeypatch):
    vehicle = KinematicForklift((10.47, 3.75), 90 - 3.3)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(10.4, 4.5))  # carried
    run(cycle._dock(np.array([10.4, 6.0]), np.array([0.0, 1.0])))
    done = events(cycle, 'dock_complete')
    assert done and done[0]['attempt'] == 1
    assert abs(vehicle.x - 10.4) < 0.02
    assert abs(math.degrees(vehicle.yaw) - 90) < 1.0
    assert abs(vehicle.y - (6.0 - cycle_module.DOCK_AXLE_TO_PALLET_M)) < 0.01
    assert vehicle.commands[-1] == (0.0, 0.0)  # finally stops the drive


def test_misaligned_pickup_backs_off_instead_of_pushing(cycle_module, monkeypatch):
    # rand_02: axle ~9 cm east and 3 deg off, already inside the fork contact distance.
    vehicle = KinematicForklift((3.19, 4.33), 90 - 3.0)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(3.1, 6.0))
    target_y = 6.0 - cycle_module.DOCK_AXLE_TO_PALLET_M
    pushed = []
    original = vehicle.advance

    def advance(dt):
        before = vehicle.y
        original(dt)
        remaining = target_y - vehicle.y
        misaligned = (abs(vehicle.x - 3.1) > cycle_module.DOCK_GATE_LATERAL_M + 0.005
                      or abs(math.degrees(vehicle.yaw) - 90)
                      > cycle_module.DOCK_GATE_HEADING_DEG + 0.2)
        if vehicle.y > before and remaining < cycle_module.DOCK_FORK_CONTACT_REMAINING_M \
                and misaligned:
            pushed.append((vehicle.x, vehicle.y))

    vehicle.advance = advance
    run(cycle._dock(np.array([3.1, 6.0]), np.array([0.0, 1.0])))
    retries = events(cycle, 'dock_retry')
    assert retries and retries[0]['reason'] == 'gate_blocked'
    assert events(cycle, 'dock_complete')
    assert not pushed, f'moved toward the IBC while misaligned: {pushed[:3]}'
    backoff = [d for e, d in cycle.events if e == 'lane_start' and d['reverse']]
    assert backoff and min(d['stop_remaining_m'] for d in backoff) <= 1.66 + 1e-6


def test_pickup_follows_measured_ibc_not_slot_centre(cycle_module, monkeypatch):
    vehicle = KinematicForklift((3.05, 3.9), 90.0)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(3.05, 6.0))
    run(cycle._dock(np.array([3.1, 6.0]), np.array([0.0, 1.0])))
    assert abs(vehicle.x - 3.05) < 0.02  # IBC was 5 cm west of the slot centre


def test_docking_gives_up_after_max_attempts_and_stops(cycle_module, monkeypatch):
    # Steering stuck straight while the nose is 2 deg off: no pass can end square.
    vehicle = KinematicForklift((10.4, 3.75), 92.0, steer_stuck=True)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(10.4, 4.5))
    cycle._settle_steer = _no_settle
    with pytest.raises(RuntimeError, match='도킹 정렬 실패'):
        run(cycle._dock(np.array([10.4, 6.0]), np.array([0.0, 1.0])))
    assert len(events(cycle, 'dock_retry')) == cycle_module.DOCK_MAX_ATTEMPTS
    assert vehicle.commands[-1] == (0.0, 0.0)
    assert cycle.driver.direct_control is False


def test_lane_departure_aborts_without_correcting(cycle_module, monkeypatch):
    vehicle = KinematicForklift((10.6, 3.75), 90.0)  # 20 cm off: beyond the 15 cm abort
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(10.4, 4.5))
    with pytest.raises(RuntimeError, match='이탈'):
        run(cycle._dock(np.array([10.4, 6.0]), np.array([0.0, 1.0])))
    assert vehicle.commands[-1] == (0.0, 0.0)


def test_aisle_run_rejoins_centre_line(cycle_module, monkeypatch):
    # After the pivot the axle sat ~0.39 m south of the y=3.5 centre line.
    vehicle = KinematicForklift((3.1, 3.11), 0.5)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(3.1, 3.6))
    result = run(cycle._follow_lane(
        np.array([10.4, cycle_module.DOCK_AISLE_CENTER_Y_M]), np.array([1.0, 0.0]), 0.0,
        max_speed=cycle_module.AISLE_MAX_SPEED, approach_deg=cycle_module.AISLE_APPROACH_DEG,
        abort_lateral_m=cycle_module.AISLE_ABORT_LATERAL_M,
        abort_heading_deg=cycle_module.AISLE_ABORT_HEADING_DEG))
    assert result == 'arrived'
    assert abs(vehicle.y - 3.5) < 0.01
    assert abs(vehicle.x - 10.4) < 0.01
    assert abs(math.degrees(vehicle.yaw)) < 1.0


def test_south_dropoff_at_b_completes_square(cycle_module, monkeypatch):
    # Mirror of the observed drive:A error, approaching B (10.4, 1.0) heading south.
    vehicle = KinematicForklift((10.33, 3.25), -90 + 3.3)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(10.4, 2.5))  # carried
    run(cycle._dock(np.array([10.4, 1.0]), np.array([0.0, -1.0])))
    assert events(cycle, 'dock_complete')[0]['attempt'] == 1
    assert abs(vehicle.x - 10.4) < 0.02
    assert abs(math.degrees(vehicle.yaw) + 90) < 1.0
    assert abs(vehicle.y - (1.0 + cycle_module.DOCK_AXLE_TO_PALLET_M)) < 0.01


def test_misaligned_south_pickup_backs_off_toward_the_aisle(cycle_module, monkeypatch):
    # S_1 (3.1, 1.0): axle 9 cm west and 3 deg off, inside the fork contact distance.
    vehicle = KinematicForklift((3.01, 2.67), -90 - 3.0)
    cycle = make_cycle(cycle_module, monkeypatch, vehicle, pallet_xy=(3.1, 1.0))
    run(cycle._dock(np.array([3.1, 1.0]), np.array([0.0, -1.0])))
    retries = events(cycle, 'dock_retry')
    assert retries and retries[0]['reason'] == 'gate_blocked'
    backoff = [d for e, d in cycle.events if e == 'lane_start' and d['reverse']]
    # Backing up a south lane moves north, and never past 0.1 m from the aisle centre.
    assert backoff and max(d['stop_remaining_m'] for d in backoff) <= 1.66 + 1e-6
    assert abs(vehicle.x - 3.1) < 0.02
