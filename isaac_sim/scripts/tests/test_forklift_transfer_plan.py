"""Offline checks for consecutive forklift transfer step order."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import forklift_transfer_plan as plan  # noqa: E402, I100

SLOT_Y = {'N_1': 6.0, 'N_2': 6.0, 'N_3': 6.0, 'S_1': 1.0, 'S_2': 1.0, 'S_3': 1.0,
          'A': 6.0, 'B': 1.0}


def run_transfer(sequence, tank_id, source, target):
    for action, site in plan.transfer_steps(source, target):
        sequence.check(action, site, tank_id)
        sequence.advance()


def test_transfer_steps_split_pickup_and_dropoff():
    steps = plan.transfer_steps('A', 'N_1')
    assert steps[:4] == tuple((a, 'A') for a in plan.PICKUP_ACTIONS)
    assert steps[4:] == tuple((a, 'N_1') for a in plan.DROPOFF_ACTIONS)
    with pytest.raises(ValueError):
        plan.transfer_steps('A', 'A')


@pytest.mark.parametrize('site, expected', [(name, 1.0 if y > 3.5 else -1.0)
                                            for name, y in SLOT_Y.items()])
def test_lane_direction_from_slot_y(site, expected):
    assert plan.lane_direction_y(SLOT_Y[site]) == expected


def test_lane_direction_rejects_slot_on_the_aisle():
    with pytest.raises(ValueError):
        plan.lane_direction_y(3.6)


@pytest.mark.parametrize('axle_y, expected', [
    (4.15, False),   # start pose: 0.65 m off the centre line, too short for _retreat
    (3.5, False),    # after withdraw_forks
    (5.26, True),    # docked at a north slot after lift
    (1.74, True),    # docked at a south slot
])
def test_needs_retreat(axle_y, expected):
    assert plan.needs_retreat(axle_y) is expected


def test_consecutive_transfers_and_return_trip():
    sequence = plan.TransferSequence()
    run_transfer(sequence, 'N_1', 'N_1', 'A')
    run_transfer(sequence, 'N_2', 'N_2', 'B')
    run_transfer(sequence, 'N_1', 'A', 'N_1')
    assert sequence.completed == 3 and not sequence.active
    assert sequence.label(running=False) == 'idle:done'


def test_target_is_fixed_by_the_drive_after_lift():
    sequence = plan.TransferSequence()
    for action in plan.PICKUP_ACTIONS:
        sequence.check(action, 'S_2', 'S_2')
        sequence.advance()
    assert sequence.expected() is None
    sequence.check('drive', 'B', 'S_2')
    assert sequence.target == 'B' and sequence.carrying()
    sequence.advance()
    assert sequence.expected() == ('align_dropoff', 'B') and sequence.carrying()


@pytest.mark.parametrize('commands, message', [
    ([('align_pickup', 'N_1', 'N_1')], 'drive'),                       # must start with drive
    ([('drive', 'N_1', 'N_1'), ('insert_forks', 'N_1', 'N_1')], '순서'),  # skipped align
    ([('drive', 'N_1', 'N_1'), ('align_pickup', 'N_2', 'N_1')], '순서'),  # wrong site
    ([('drive', 'N_1', 'N_1'), ('align_pickup', 'N_1', 'N_2')], '이송 중'),  # other IBC
])
def test_out_of_order_commands_are_rejected(commands, message):
    sequence = plan.TransferSequence()
    with pytest.raises(ValueError, match=message):
        for action, site, tank_id in commands:
            sequence.check(action, site, tank_id)
            sequence.advance()


def test_drive_after_lift_must_leave_the_source():
    sequence = plan.TransferSequence()
    for action in plan.PICKUP_ACTIONS:
        sequence.check(action, 'N_1', 'N_1')
        sequence.advance()
    with pytest.raises(ValueError, match='다른 칸'):
        sequence.check('drive', 'N_1', 'N_1')


def test_advance_without_transfer_is_an_error():
    with pytest.raises(RuntimeError):
        plan.TransferSequence().advance()
