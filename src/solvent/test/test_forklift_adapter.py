"""중앙 지게차 배정의 단위 동작 변환을 검증한다."""

import copy
import math
from pathlib import Path

import pytest

from solvent.task_manager.command_contract import CommandKey, CommandPhase
from solvent.task_manager.forklift_adapter import (
    FACILITY_SLOTS_FILE,
    ForkliftSequence,
    load_facility_slots,
    parse_facility_slots,
    PreLiftCheck,
    SequenceState,
    slot_location,
    steps_for_assignment,
)
from solvent.task_manager.normal_scheduler import (
    STATIONS, TANK_ORDER, WorkKind, WorkProposal,
)
import yaml


# 설치 경로 대신 소스의 실제 설정 파일을 읽어, 배포되는 yaml 자체를 함께 검증한다.
CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / FACILITY_SLOTS_FILE
SLOTS = load_facility_slots(CONFIG_PATH)


def test_delivery_steps_keep_original_slot_and_central_command_id() -> None:
    """빈 IBC 반입이 저장 칸에서 A로 이동하는 명령 순서를 만든다."""
    key = CommandKey('run-1', 'task-1', 'command-1')
    steps = steps_for_assignment(
        key, WorkProposal(WorkKind.DELIVER, 'N_1', 'A'), slots=SLOTS,
    )
    assert [(step.action, step.target) for step in steps] == [
        ('drive', 'N_1'),
        ('align_pickup', 'N_1'),
        ('insert_forks', 'N_1'),
        ('lift', 'N_1'),
        ('drive', 'A'),
        ('align_dropoff', 'A'),
        ('lower', 'A'),
        ('withdraw_forks', 'A'),
    ]
    assert all(step.command == key for step in steps)


def test_return_steps_move_from_station_to_original_slot() -> None:
    """완료 IBC 회수 목적지가 해당 IBC의 원래 보관 칸인지 확인한다."""
    key = CommandKey('run-1', 'task-1', 'command-2')
    steps = steps_for_assignment(
        key, WorkProposal(WorkKind.RETURN, 'S_2', 'B'), slots=SLOTS,
    )
    assert steps[0].target == 'B'
    assert steps[-1].target == 'S_2'


def test_forklift_does_not_accept_master_fill_work() -> None:
    """주입 배정을 지게차 이동 명령으로 잘못 변환하지 않는다."""
    key = CommandKey('run-1', 'task-1', 'command-3')
    with pytest.raises(ValueError):
        steps_for_assignment(
            key, WorkProposal(WorkKind.FILL, 'N_1', 'A'), slots=SLOTS)


def _run_until_pre_lift(sequence: ForkliftSequence) -> None:
    for now_sec in (1.0, 2.0, 3.0):
        step = sequence.active_step
        assert sequence.report(step.step_key, CommandPhase.SUCCEEDED, now_sec)


def _delivery_sequence() -> ForkliftSequence:
    key = CommandKey('run-1', 'task-1', 'command-1')
    return ForkliftSequence(
        key, WorkProposal(WorkKind.DELIVER, 'N_1', 'A'), 0.0, slots=SLOTS)


def test_each_step_has_unique_id_derived_from_central_command() -> None:
    """단계 키는 중앙 실행·작업 ID를 유지하고 시도별로 서로 다르다."""
    key = CommandKey('run-1', 'task-1', 'command-1')
    work = WorkProposal(WorkKind.DELIVER, 'N_1', 'A')
    first = steps_for_assignment(key, work, slots=SLOTS)
    retry = steps_for_assignment(key, work, attempt=2, slots=SLOTS)
    step_keys = [step.step_key for step in first + retry]
    assert len(set(step_keys)) == len(step_keys)
    assert all(
        (step_key.run_id, step_key.task_id) == ('run-1', 'task-1')
        and step_key.command_id.startswith('command-1/')
        for step_key in step_keys
    )


def test_slot_locations_follow_facility_asset() -> None:
    """저장 칸과 작업장 이름이 창고 USD의 배치 좌표로 연결된다."""
    assert set(SLOTS) == {*TANK_ORDER, *STATIONS}
    north = slot_location(SLOTS, 'N_2')
    assert (north.usd_prim_path, north.x_m, north.y_m, north.yaw_rad) == (
        '/World/IBC/Storage/North_2', 4.8, 6.0, 0.0)
    station_b = slot_location(SLOTS, 'B')
    assert station_b.usd_prim_path == '/World/IBC/Filling/South_4'
    assert (station_b.x_m, station_b.y_m) == (10.9, 1.0)
    assert station_b.yaw_rad == pytest.approx(math.pi)
    assert {slot.frame_id for slot in SLOTS.values()} == {'isaac_usd_world'}
    steps = steps_for_assignment(
        CommandKey('run-1', 'task-1', 'command-1'),
        WorkProposal(WorkKind.RETURN, 'S_2', 'B'), slots=SLOTS,
    )
    assert steps[0].location == station_b
    assert steps[-1].location == slot_location(SLOTS, 'S_2')


def test_unknown_slot_is_rejected_before_any_step() -> None:
    """시설 에셋에 없는 위치는 단계를 만들지 않는다."""
    key = CommandKey('run-1', 'task-1', 'command-1')
    with pytest.raises(ValueError):
        steps_for_assignment(
            key, WorkProposal(WorkKind.DELIVER, 'X_9', 'A'), slots=SLOTS)


def test_stale_completion_does_not_advance_sequence() -> None:
    """이전 단계나 이전 시도의 완료 응답은 현재 단계를 진행시키지 않는다."""
    sequence = _delivery_sequence()
    first = sequence.active_step
    assert sequence.report(first.step_key, CommandPhase.SUCCEEDED, 1.0)
    assert not sequence.report(first.step_key, CommandPhase.SUCCEEDED, 2.0)
    old_attempt = steps_for_assignment(
        sequence.command, sequence.work, attempt=2, slots=SLOTS)[1].step_key
    assert not sequence.report(old_attempt, CommandPhase.SUCCEEDED, 2.0)
    assert not sequence.report(sequence.command, CommandPhase.SUCCEEDED, 2.0)
    assert sequence.active_step.action == 'align_pickup'


def test_lift_and_transport_wait_for_piping_disconnection() -> None:
    """배관 해제가 확인되지 않으면 인양과 이동을 내보내지 않는다."""
    sequence = _delivery_sequence()
    _run_until_pre_lift(sequence)
    lift_key = sequence.steps[3].step_key
    assert sequence.state == SequenceState.AWAITING_PRE_LIFT
    assert sequence.active_step is None
    assert not sequence.report(lift_key, CommandPhase.SUCCEEDED, 4.0)
    assert not sequence.confirm_pre_lift(
        lift_key, PreLiftCheck('N_1', 'N_1', False), 4.0)
    assert sequence.state == SequenceState.AWAITING_PRE_LIFT
    assert sequence.active_step is None
    assert sequence.confirm_pre_lift(
        lift_key, PreLiftCheck('N_1', 'N_1', True), 5.0)
    assert sequence.active_step.action == 'lift'


def test_pre_lift_confirmation_requires_lift_step_key() -> None:
    """다른 단계 키로 온 인양 전 확인은 허가로 쓰지 않는다."""
    sequence = _delivery_sequence()
    _run_until_pre_lift(sequence)
    assert not sequence.confirm_pre_lift(
        sequence.steps[2].step_key, PreLiftCheck('N_1', 'N_1', True), 4.0)
    assert sequence.active_step is None


@pytest.mark.parametrize('check', [
    PreLiftCheck('N_2', 'N_1', True),
    PreLiftCheck('N_1', 'A', True),
])
def test_pre_lift_target_mismatch_faults(check: PreLiftCheck) -> None:
    """인양 직전 IBC ID나 위치가 배정과 다르면 오류로 끝난다."""
    sequence = _delivery_sequence()
    _run_until_pre_lift(sequence)
    assert not sequence.confirm_pre_lift(sequence.steps[3].step_key, check, 4.0)
    assert sequence.state == SequenceState.FAULT
    assert sequence.active_step is None


def test_failed_step_faults_and_full_sequence_completes() -> None:
    """실패는 오류로 끝나고, 모든 단계 성공 시에만 완료된다."""
    failed = _delivery_sequence()
    assert failed.report(failed.active_step.step_key, CommandPhase.FAILED, 1.0)
    assert failed.state == SequenceState.FAULT

    sequence = _delivery_sequence()
    _run_until_pre_lift(sequence)
    assert sequence.confirm_pre_lift(
        sequence.steps[3].step_key, PreLiftCheck('N_1', 'N_1', True), 4.0)
    for now_sec in range(5, 10):
        assert sequence.state == SequenceState.RUNNING
        assert sequence.report(
            sequence.active_step.step_key, CommandPhase.SUCCEEDED, float(now_sec))
    assert sequence.state == SequenceState.COMPLETED
    assert sequence.active_step is None


def _config_data() -> dict:
    with open(CONFIG_PATH, encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def test_slot_yaw_is_converted_from_degrees() -> None:
    """yaml의 yaw_deg는 rad로 바뀌어 남측 칸은 pi가 된다."""
    assert slot_location(SLOTS, 'S_1').yaw_rad == pytest.approx(math.pi)
    assert slot_location(SLOTS, 'N_1').yaw_rad == 0.0


@pytest.mark.parametrize('mutate', [
    lambda data: data['slots'].pop(),
    lambda data: data['slots'].append(copy.deepcopy(data['slots'][0])),
    lambda data: data['slots'][0].pop('x_m'),
    lambda data: data['slots'][0].update(y_m='6.0'),
    lambda data: data['slots'][0].update(yaw_deg=float('nan')),
    lambda data: data['slots'][0].update(x_m=True),
    lambda data: data.update(frame_id=''),
    lambda data: data.update(slots=[]),
], ids=[
    'missing_station', 'duplicate_name', 'missing_field', 'text_number',
    'nan_yaw', 'bool_number', 'empty_frame', 'empty_slots',
])
def test_invalid_slot_config_is_rejected(mutate) -> None:
    """잘못된 좌표 설정은 지게차 단계를 만들기 전에 거부한다."""
    data = _config_data()
    mutate(data)
    with pytest.raises(ValueError):
        parse_facility_slots(data)


def test_broken_yaml_file_is_rejected(tmp_path: Path) -> None:
    """YAML 문법 오류도 ValueError로 알린다."""
    broken = tmp_path / FACILITY_SLOTS_FILE
    broken.write_text('frame_id: [unclosed\n', encoding='utf-8')
    with pytest.raises(ValueError):
        load_facility_slots(broken)
