"""Consecutive transfers through the real _TeamDrive with a fake forklift cycle (no Isaac).

The fake cycle keeps only the geometry the driver relies on: the front axle stops on the
aisle or at the docking point, and a lifted IBC rides 0.74 m ahead of the axle.
Run from the repository root with PYTHONPATH set to it and src/solvent.
"""
import asyncio
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from isaac_sim.scripts.team_n1_transfer import _TeamDrive  # noqa: I100
from solvent.task_manager.forklift_adapter import load_facility_slots

REPO = Path(__file__).resolve().parents[2]
SLOTS = load_facility_slots(REPO / 'src/solvent/config/facility_slots_team_trial.yaml')
AXLE_TO_PALLET_M = 0.74
STORAGE = ('N_1', 'N_2', 'N_3', 'S_1', 'S_2', 'S_3')


class FakeCycle:
    """Record atomic calls and move the axle / IBC the way the real cycle ends up."""

    def __init__(self):
        self.driver = SimpleNamespace(
            stop=lambda: None,
            articulation=SimpleNamespace(get_dof_index=lambda _name: 0))
        self.axle = np.array([3.1, 4.15])          # start pose: 0.65 m north of the aisle
        self.forward = np.array([0.0, 1.0])
        self.tanks = {key: np.array([SLOTS[key].x_m, SLOTS[key].y_m, 0.0]) for key in STORAGE}
        self.tank = 'N_1'
        self.carried = None
        self.calls = []

    def _snapshot(self):
        if self.carried is not None:
            self.tanks[self.carried][:2] = self.axle + AXLE_TO_PALLET_M * self.forward
        return self.axle.copy(), self.forward.copy(), self.tanks[self.tank].copy()

    def _slot_position(self, name):
        return np.array([SLOTS[name].x_m, SLOTS[name].y_m, 0.0])

    async def _retreat(self, axle, heading):
        distance = (axle[1] - 3.5) / heading[1]
        if distance < 0.8:
            raise RuntimeError('통로까지 직선 후진할 공간을 확보하지 못했습니다.')
        self.calls.append(('retreat',))
        self.axle = np.array([axle[0], 3.5])
        self._snapshot()

    async def _go_to_slot(self, xy, forward):
        self.calls.append(('go_to_slot', float(xy[0]), float(forward[1])))
        self.forward = np.array(forward, dtype=float)
        self.axle = np.array([float(xy[0]), 3.5 + 0.25 * forward[1]])  # pivot shifts the axle
        self._snapshot()

    async def _dock(self, xy, forward):
        self.calls.append(('dock', float(xy[0]), float(xy[1]), float(forward[1])))
        self.axle = np.asarray(xy, dtype=float) - AXLE_TO_PALLET_M * np.asarray(forward)
        self._snapshot()

    async def _lift_to(self, height, label, pickup_floor_z=None):
        self.calls.append(('lift_to', label))
        if label == 'ROS 인양':
            self.carried = self.tank
            self.tanks[self.tank][2] = 0.1
        elif label == 'ROS 하역' and self.carried is not None:
            self._snapshot()
            self.tanks[self.carried][2] = 0.0
            self.carried = None

    async def _wait_until_still(self, reason):
        return None


def make_drive():
    cycle = FakeCycle()

    def select(tank_id):
        cycle.tank = tank_id

    return cycle, _TeamDrive(cycle, SLOTS, lambda: True, select)


def command(action, site, tank_id):
    slot = SLOTS[site]
    return {'action': action, 'target': site, 'x_m': slot.x_m, 'y_m': slot.y_m,
            'frame_id': slot.frame_id, 'command': {'task_id': tank_id}}


async def run_steps(drive, steps, tank_id, loads=None):
    for action, site in steps:
        results = []
        drive.execute(command(action, site, tank_id), lambda ok, msg: results.append((ok, msg)))
        await drive._task
        await asyncio.sleep(0)
        assert results and results[0][0], (action, site, results)
        if loads is not None:
            loads.append(drive._load())


def transfer(source, target):
    from isaac_sim.scripts.forklift_transfer_plan import transfer_steps
    return transfer_steps(source, target)


def run(coroutine):
    return asyncio.new_event_loop().run_until_complete(coroutine)


def test_storage_to_station_and_return_trip():
    cycle, drive = make_drive()
    loads = []

    async def scenario():
        await run_steps(drive, transfer('N_1', 'A'), 'N_1', loads)
        await run_steps(drive, transfer('A', 'N_1'), 'N_1')

    run(scenario())
    # Carried only between lift and lower of the first transfer.
    assert loads == [None, None, None, 'N_1', 'N_1', 'N_1', None, None]
    assert np.allclose(cycle.tanks['N_1'], [3.1, 6.0, 0.0])      # back home
    assert drive.step_label() == 'idle:done' and drive._index == 16
    retreats = [i for i, call in enumerate(cycle.calls) if call == ('retreat',)]
    assert len(retreats) == 4   # after each lift and each withdraw, never at the start pose


def test_north_and_south_lanes_dock_from_the_correct_side():
    cycle, drive = make_drive()

    async def scenario():
        await run_steps(drive, transfer('N_3', 'B'), 'N_3')
        await run_steps(drive, transfer('S_2', 'A'), 'S_2')

    run(scenario())
    docks = [call for call in cycle.calls if call[0] == 'dock']
    assert docks == [
        ('dock', 6.5, 6.0, 1.0),    # N_3 is a north slot (was misjudged as south before)
        ('dock', 10.4, 1.0, -1.0),  # B from the north, heading south
        ('dock', 4.8, 1.0, -1.0),   # S_2 heading south
        ('dock', 10.4, 6.0, 1.0),   # A heading north
    ]
    assert np.allclose(cycle.tanks['N_3'][:2], [10.4, 1.0])
    assert np.allclose(cycle.tanks['S_2'][:2], [10.4, 6.0])


def test_out_of_order_step_is_rejected_before_any_motion():
    cycle, drive = make_drive()

    async def scenario():
        await run_steps(drive, transfer('N_1', 'A')[:4], 'N_1')
        before = list(cycle.calls)
        with pytest.raises(ValueError):
            drive.execute(command('drive', 'B', 'N_2'), lambda *_: None)   # other IBC
        assert cycle.calls == before and drive._task is None

    run(scenario())


def test_unknown_slot_is_rejected():
    _, drive = make_drive()
    bad = command('drive', 'N_1', 'N_1')
    bad['target'] = 'Z_9'
    with pytest.raises(ValueError):
        drive.execute(bad, lambda *_: None)


def test_failed_step_halts_further_commands():
    cycle, drive = make_drive()

    async def failing_dock(xy, forward):
        raise RuntimeError('도킹 정렬 실패')

    cycle._dock = failing_dock

    async def scenario():
        results = []
        for action, site in transfer('N_1', 'A')[:3]:
            drive.execute(command(action, site, 'N_1'), lambda ok, msg: results.append(ok))
            try:
                await drive._task
            except RuntimeError:
                pass
            await asyncio.sleep(0)
        assert results == [True, True, False]
        with pytest.raises(ValueError):
            drive.execute(command('lift', 'N_1', 'N_1'), lambda *_: None)

    run(scenario())


# ---- 병행 허용·관측 원천 (5-2 리뷰) ----------------------------------------
def _sequence_at(source, target=None):
    """출발~인양(도착지 확정)까지 진행한 TransferSequence를 만든다."""
    from isaac_sim.scripts.forklift_transfer_plan import TransferSequence
    steps = transfer(source, target or '?')
    sequence = TransferSequence()
    for step in steps[:4]:
        sequence.check(*step, 'N_1')
        sequence.advance()
    if target:
        sequence.check(*steps[4], 'N_1')
    return sequence


def test_active_station_holds_without_explicit_separation_observation():
    """다른 작업장 활성 시 명시적 분리 관측 없으면 HOLD, 모의 판정으로만 허용."""
    from isaac_sim.scripts.team_n1_transfer import work_area_reason

    class RealLikeScene:
        def folded(self, site):
            return site != 'B'      # B 활성

        def area_separated(self, source, destination):
            return None             # 실제 씬: 명시적 분리 관측 없음(기본)

    reason = work_area_reason(RealLikeScene(), SLOTS,
                              _sequence_at('N_1', 'A'), lambda: True)
    assert '명시적인 최신 경로 분리 관측이 없어 HOLD' in reason

    class MockScene(RealLikeScene):
        def area_separated(self, source, destination):
            from isaac_sim.scripts.forklift_transfer_plan import lane_separated
            return lane_separated(SLOTS, source, destination, ['B'])[0]

    assert work_area_reason(MockScene(), SLOTS,
                            _sequence_at('N_1', 'A'), lambda: True) == ''


def test_lane_separation_uses_segment_minimum_distance():
    """코너는 멀어도 확정된 통로 구간 중간이 반경 안이면 분리로 보지 않는다."""
    from isaac_sim.scripts.forklift_transfer_plan import lane_separated

    near_aisle = dict(SLOTS)
    near_aisle['X'] = SimpleNamespace(x_m=4.8, y_m=4.3)   # 통로(y=3.5)에서 0.8 m
    allowed, reason = lane_separated(near_aisle, 'N_1', 'S_3', ['X'])
    assert not allowed and '최소 거리' in reason
    assert lane_separated(SLOTS, 'N_1', 'S_3', ['B'])[0]      # 실제 B는 분리


def test_unmeasured_values_are_none_and_serialize_without_nan():
    """측정 없는 값은 원천 None(송신 allow_nan=False 안전), ROS에서 NaN 변환 대상."""
    import json

    from isaac_sim.scripts.team_n1_transfer import _TeamScene

    scene = _TeamScene(None, SLOTS)
    assert scene.supply_observation('A').volume_l is None
    assert scene.area_separated('N_1', 'A') is None
    row = {'tank_id': 'N_1', 'location': 'N_1', 'phase': 1,
           'volume_l': None, 'mass_kg': None}
    assert json.dumps({'kind': 'state', 'tanks': [row]}, allow_nan=False)
    with pytest.raises(ValueError):
        json.dumps({'volume_l': float('nan')}, allow_nan=False)
