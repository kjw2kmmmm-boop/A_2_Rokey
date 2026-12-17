"""fill_valve_job: 주입 앞뒤 위 밸브 순서와 실패 처리."""
import pytest
from solvent.facility.fill_valve_job import (
    CODE_CLOSE_FAILED, CODE_NOT_CLEAR, CODE_OPEN_FAILED, CODE_ROBOT_CANCELLED, Do, FillValveJob, Stage,
    top_valve_id,
)


def _dos(actions):
    return [action.do for action in actions]


def _finish(actions):
    return next(action for action in actions if action.do == Do.FINISH)


def test_top_valve_id():
    assert top_valve_id('N_1') == 'IBC_North_1_Top'
    assert top_valve_id('S_3') == 'IBC_South_3_Top'
    with pytest.raises(ValueError):
        top_valve_id('X_1')


def test_normal_order_open_fill_close_home():
    opened = set()
    job = FillValveJob('N_1', 'A', opened)
    assert _dos(job.start(True)) == [Do.OPEN_VALVE]
    assert _dos(job.on_open(True, '')) == [Do.FILL]
    assert opened == {'N_1'}
    assert _dos(job.on_fill(True, '', '', True)) == [Do.CLOSE_VALVE]
    assert _dos(job.on_close(True, '')) == [Do.GO_HOME]
    assert opened == set()
    result = _finish(job.on_home(True, ''))
    assert result.success and job.stage == Stage.DONE


def test_not_clear_does_nothing():
    result = _finish(FillValveJob('N_1', 'A').start(False))
    assert not result.success and result.code == CODE_NOT_CLEAR


def test_open_failure_never_fills_and_stops_manager():
    job = FillValveJob('N_1', 'A')
    job.start(True)
    actions = job.on_open(False, '손잡이 못 찾음')
    assert Do.FILL not in _dos(actions) and Do.STOP_MANAGER in _dos(actions)
    assert _finish(actions).code == CODE_OPEN_FAILED


def test_close_failure_cuts_supply_and_shows_notice():
    job = FillValveJob('N_1', 'A')
    job.start(True)
    job.on_open(True, '')
    job.on_fill(True, '', '', True)
    actions = job.on_close(False, '74도에서 멈춤')
    assert _dos(actions)[:2] == [Do.CUTOFF_ALL, Do.STOP_MANAGER]
    notice = next(a for a in actions if a.do == Do.NOTICE)
    assert '위 밸브 열림, 현장 확인' in notice.text
    assert _finish(actions).code == CODE_CLOSE_FAILED and job.open_valves == {'N_1'}


def test_fill_failure_while_normal_still_closes_valve():
    job = FillValveJob('N_1', 'A')
    job.start(True)
    job.on_open(True, '')
    assert _dos(job.on_fill(False, 'ISAAC_FAILED', '', True)) == [Do.CLOSE_VALVE]
    job.on_close(True, '')
    assert not _finish(job.on_home(True, '')).success


def test_leak_during_fill_keeps_valve_open_then_resumes_without_opening():
    opened = set()
    job = FillValveJob('N_1', 'A', opened)
    job.start(True)
    job.on_open(True, '')
    result = _finish(job.on_fill(False, 'ISAAC_FAILED', '차단', False))
    assert not result.success and opened == {'N_1'}
    again = FillValveJob('N_1', 'A', opened)
    assert Do.FILL in _dos(again.start(True)) and Do.OPEN_VALVE not in _dos(again.start(True))


def test_leak_during_valve_motion_cancels_robot():
    job = FillValveJob('N_1', 'A')
    job.start(True)
    assert _dos(job.on_safety_lost()) == [Do.CANCEL_ROBOT]
    assert _finish(job.on_open_cancelled()).code == CODE_ROBOT_CANCELLED
    closing = FillValveJob('N_2', 'B')
    closing.start(True)
    closing.on_open(True, '')
    closing.on_fill(True, '', '', True)
    actions = closing.on_close(False, '취소됨', cancelled=True)
    assert Do.CUTOFF_ALL not in _dos(actions) and _finish(actions).code == CODE_ROBOT_CANCELLED
    assert closing.open_valves == {'N_2'}


def test_home_failure_returns_fill_result_with_notice():
    job = FillValveJob('N_1', 'A')
    job.start(True)
    job.on_open(True, '')
    job.on_fill(True, '', '', True)
    job.on_close(True, '')
    actions = job.on_home(False, 'Nav2 실패')
    assert Do.NOTICE in _dos(actions) and _finish(actions).success
