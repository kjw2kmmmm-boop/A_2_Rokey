"""demo_sequence_node 변환 함수 시험 (ROS 없이). 상수→문자열, Command→요청 필드만 본다."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from solvent.task_manager.demo_sequence import CmdKind, Command  # noqa: E402
from solvent.task_manager.demo_sequence_node import (  # noqa: E402
    command_request_fields, flow_str, inventory_from_tank_states, motion_str, nav_outcome,
    operation_code, pipe_str, safety_mode_str,
)

SLOTS = {'A': ('map', 10.4, 6.0, 0.0), 'N_1': ('map', 3.1, 6.0, 0.0)}
HOME = (1.0, 6.0, 0.0)


def _cmd(kind, args):
    return Command('demo/S1/a1', 'S1', kind, args)


@pytest.mark.parametrize('value, expected', [
    (1, 'STOPPED'), (2, 'FLOWING'), (0, 'UNKNOWN'), (99, 'UNKNOWN'),
])
def test_flow_str(value, expected):
    assert flow_str(value) == expected


@pytest.mark.parametrize('value, expected', [
    (2, 'CONNECTED'), (1, 'DISCONNECTED'), (0, 'UNKNOWN'),
])
def test_pipe_str(value, expected):
    assert pipe_str(value) == expected


@pytest.mark.parametrize('value, expected', [
    (1, 'STOPPED'), (2, 'MOVING'), (0, 'UNKNOWN'),
])
def test_motion_str(value, expected):
    assert motion_str(value) == expected


@pytest.mark.parametrize('value, expected', [
    (0, 'CLEAR'), (1, 'LEAK_RESPONSE'), (2, 'RECOVERING'), (3, 'HOLD'), (4, 'ESTOP'), (9,
                                                                                       'UNKNOWN'),
])
def test_safety_mode_str(value, expected):
    assert safety_mode_str(value) == expected


@pytest.mark.parametrize('name, code', [('CONNECT', 0), ('DISCONNECT', 1), ('ROLLBACK', 2),
                                        ('FILL', 3)])
def test_operation_code(name, code):
    assert operation_code(name) == code


def test_operation_code_unknown_raises():
    with pytest.raises(ValueError):
        operation_code('EXPLODE')


def test_lift_step_fields():
    f = command_request_fields(_cmd(CmdKind.LIFT_STEP, {'action': 'drive', 'target': 'A'}),
                               'demo', HOME, SLOTS)
    assert f['target'] == '/lift/step' and f['type'] == 'ForkliftStep'
    assert f['step_run_id'] == 'demo' and f['step_task_id'] == 'A'
    assert f['step_command_id'] == 'demo/S1/a1' and f['action'] == 'drive'
    assert (f['pose_x_m'], f['pose_y_m']) == (10.4, 6.0)


def test_lift_step_unknown_target_pose_zero():
    f = command_request_fields(_cmd(CmdKind.LIFT_STEP, {'action': 'drive', 'target': '어딘가'}),
                               'demo', HOME, SLOTS)
    assert (f['pose_frame'], f['pose_x_m'], f['pose_y_m']) == ('map', 0.0, 0.0)


def test_facility_op_fields():
    f = command_request_fields(
        _cmd(CmdKind.FACILITY_OP, {'operation': 'FILL', 'station_id': 'A', 'tank_id': 'N_1',
                                   'target_l': 900.0}), 'demo', HOME, SLOTS)
    assert f['target'] == '/facility/operation_isaac' and f['type'] == 'FacilityOperation'
    assert f['operation'] == 3 and f['operation_name'] == 'FILL' and f['target_l'] == 900.0
    assert f['command_task_id'] == 'N_1'


def test_facility_op_connect_target_zero():
    f = command_request_fields(
        _cmd(CmdKind.FACILITY_OP, {'operation': 'CONNECT', 'station_id': 'B', 'tank_id': 'N_2'}),
        'demo', HOME, SLOTS)
    assert f['operation'] == 0 and f['target_l'] == 0.0


def test_cutoff_fields():
    f = command_request_fields(_cmd(CmdKind.CUTOFF, {'station_id': 'A', 'reason': '목표 도달'}),
                               'demo', HOME, SLOTS)
    assert f['target'] == '/facility/cutoff_supply' and f['type'] == 'CutoffSupply'
    assert f['station_id'] == 'A' and f['reason'] == '목표 도달'


def test_valve_open_close_fields():
    opened = command_request_fields(_cmd(CmdKind.OPEN_VALVE, {'valve_id': 'IBC_North_1_Top',
                                                              'navigate': True}), 'demo', HOME,
                                    SLOTS)
    closed = command_request_fields(_cmd(CmdKind.CLOSE_VALVE, {'valve_id': 'IBC_North_1_Top'}),
                                    'demo', HOME, SLOTS)
    assert opened['target'] == '/amr_control/open_valve' and opened['navigate'] is True
    assert closed['target'] == '/amr_control/close_valve' and closed['navigate'] is True  # 기본값


def test_master_home_fields():
    f = command_request_fields(_cmd(CmdKind.MASTER_HOME, {}), 'demo', HOME, SLOTS)
    assert f['target'] == 'navigate_to_pose' and f['type'] == 'NavigateToPose'
    assert (f['pose_x_m'], f['pose_y_m'], f['pose_yaw_rad']) == HOME


def test_stop_manager_fields():
    f = command_request_fields(_cmd(CmdKind.STOP_MANAGER, {}), 'demo', HOME, SLOTS)
    assert f['target'] == '/task_manager/stop' and f['type'] == 'Trigger'


def test_nav_outcome_codes():
    assert nav_outcome(4) == (True, '', 'navigate_to_pose 성공')
    assert nav_outcome(6)[1] == 'NAV2_ABORTED'      # 조율기(PORT)가 NAV_WAIT으로 재시도하는 코드
    assert nav_outcome(5)[1] == 'NAV_CANCELLED'
    assert nav_outcome(0)[1] == 'NAV_FAILED'


def test_inventory_from_tank_states_skips_unknown_volume():
    tanks = {'N_1': ('N_1', 0.0), 'N_2': ('B', float('nan')), 'N_3': ('carrier', 12.5)}
    result = inventory_from_tank_states(tanks)
    assert result == {'N_1': {'slot': 'N_1', 'volume_l': 0.0},
                      'N_3': {'slot': 'carrier', 'volume_l': 12.5}}
