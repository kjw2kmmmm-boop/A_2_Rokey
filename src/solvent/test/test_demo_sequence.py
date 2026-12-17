"""시연 순서 조율(demo_sequence) 재생 시험. 가짜 세계이며 Isaac 물리 결과가 아니다."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from demo_replay_world import load_log_steps, run  # noqa: E402
import pytest  # noqa: E402
from solvent.task_manager.demo_sequence import (  # noqa: E402
    CmdKind, config_from_params, DemoConfig, DemoSequence, Mode,
)


def _order(summary: dict, *events: str) -> list:
    return [summary['first_times_sec'][e] for e in events]


def test_main_sequence_order_and_interlock() -> None:
    s = run('main')
    assert s['final_mode'] == 'COMPLETED'
    assert s['interlock_violations'] == []
    t = _order(s, 'initial_state_confirmed', 'A_dropoff_withdrawn', 'A_pipe_connected',
               'lift_stopped_before_lift_N2',
               'A_top_valve_open_reported', 'master_home_stopped', 'B_dropoff_withdrawn',
               'B_pipe_connected',
               'lift_stopped_at_initial', 'B_top_valve_open_reported', 'B_actual_supply_start',
               'leak_detected',
               'isolation_observed', 'leak_response_done', 'recovery_approved',
               'B_top_valve_close_reported',
               'master_home_stopped_end', 'demo_completed')
    assert t == sorted(t)
    # A 목표량 → 실제 정지 기록, 그리고 A 잠금 요청은 A 정지·B 공급 둘 다 관측된 뒤
    assert s['first_times_sec']['A_target_reached'] <= s['first_times_sec']['A_actual_stop']
    assert 'A_actual_stop' in s['milestones'] and 'B_actual_supply_start' in s['milestones']
    assert s['step_states']['R01_close_A'] == 'DONE'
    assert 'physical' in s and '미확인' in s['physical']


def test_close_a_requested_once_and_interrupted_by_leak(tmp_path: Path) -> None:
    run('main', tmp_path)
    records = (tmp_path / 'coordinator_records.jsonl').read_text(encoding='utf-8')
    assert records.count('"step": "M04_close_A", "command_id"') == 1
    assert '"interrupted": ["M04_close_A"]' in records


def test_no_leak_finishes_with_close_a_and_home() -> None:
    s = run('no_leak')
    assert s['final_mode'] == 'COMPLETED'
    assert s['step_states']['M04_close_A'] == 'DONE' and s['step_states']['M05_home_end'] == 'DONE'


def test_preset_from_lift_n2_completes_b_side() -> None:
    s = run('from_lift_N2')
    assert s['final_mode'] == 'COMPLETED' and s['interlock_violations'] == []
    t = _order(s, 'B_dropoff_withdrawn', 'B_pipe_connected', 'B_top_valve_open_reported',
               'B_actual_supply_start',
               'leak_detected', 'recovery_approved', 'demo_completed')
    assert t == sorted(t)
    assert 'initial_state_confirmed' in s['milestones']   # preset 으로 끝난 단계도 기록은 남는다


def test_preset_from_close_a_runs_leak_response() -> None:
    s = run('from_close_A')
    assert s['final_mode'] == 'COMPLETED' and s['interlock_violations'] == []
    # 누출 뒤에는 누출 순서로 바뀌므로 정상 단계(M04)는 기록으로 본다
    assert s['step_states']['R01_close_A'] == 'DONE' and s['step_states']['R02_close_B'] == 'DONE'
    t = _order(s, 'leak_detected', 'isolation_observed', 'leak_response_done', 'recovery_approved',
               'A_top_valve_close_reported', 'B_top_valve_close_reported', 'demo_completed')
    assert t == sorted(t)


def test_leak_after_a_closed_skips_second_a_close(tmp_path: Path) -> None:
    # ROS mock 4회차에서 발견: 마스터가 A 잠금을 끝낸 직후 유출 → 복구 뒤 A 를 또 잠그러 갔다
    seq = DemoSequence(DemoConfig(run_id='t'))
    seq.start(0.0)
    for step_id in [s for s in seq.step_states() if s not in ('M05_home_end',)]:
        seq._done(seq._tracks[step_id], 'preset')
    seq.on_leak_event(1.0, 'detected', {'tank_id': 'S_3'})
    assert seq.mode == Mode.LEAK
    assert seq.step_states()['R01_close_A'] == 'DONE'
    assert seq.step_states()['R02_close_B'] == 'PENDING'


def test_recovery_close_b_waits_for_b_supply_stop() -> None:
    seq = DemoSequence(DemoConfig(run_id='t'))
    seq.start(0.0)
    for step_id in list(seq.step_states()):
        seq._done(seq._tracks[step_id], 'preset')
    seq.on_leak_event(1.0, 'detected', {'tank_id': 'S_3'})
    for step_id in ('X01_isolation_observed', 'X02_leak_response_done', 'X03_recovery_approved',
                    'R01_close_A'):
        seq._done(seq._tracks[step_id], 'preset')
    seq.on_safety(2.0, 'CLEAR', '', True, True)
    seq.on_robot(2.0, 'lift', 'STOPPED', (2.0, 3.5))
    seq.on_robot(2.0, 'master', 'STOPPED', (1.0, 6.0))
    seq.on_station(2.0, 'A', 'STOPPED', 'CONNECTED', 900.0)
    cmds = seq.on_station(2.0, 'B', 'FLOWING', 'CONNECTED', 300.0)
    assert not any(c.step_id == 'R02_close_B' for c in cmds)
    cmds = seq.on_station(2.5, 'B', 'STOPPED', 'CONNECTED', 300.0)
    assert any(c.step_id == 'R02_close_B' for c in cmds)


def test_preset_needs_start_condition() -> None:
    seq = DemoSequence(DemoConfig(run_id='t'))
    with pytest.raises(ValueError):
        seq.start(0.0, ('L01_drive_N1',))
    with pytest.raises(ValueError):
        DemoSequence(DemoConfig(run_id='t')).start(0.0, ('NO_SUCH',), 'x')


def test_nav_failure_waits_then_retries() -> None:
    s = run('nav_fail_once_home')
    assert s['final_mode'] == 'COMPLETED'
    assert 'nav_wait' in s['first_times_sec']
    assert s['interlock_violations'] == []


@pytest.mark.parametrize('scenario, reason', [
    ('stale_station_A', '관측 끊김: station_A'),
    ('lift_never_stops', 'L13_hold_before_lift_N2'),
    ('lift_status_missing', 'L13_hold_before_lift_N2'),
    ('nav_fail_always_home', 'M02_home_after_A 실패 NO_SAFE_PATH'),
    ('valve_open_A_fail', 'M01_open_A 실패'),
    ('safety_stale', '관측 끊김: safety'),
    ('isolation_not_observed', 'X01_isolation_observed'),
    ('inventory_mismatch', 'S00_initial_state'),
])
def test_faults_hold(scenario: str, reason: str) -> None:
    s = run(scenario)
    assert s['final_mode'] == 'HOLD'
    assert reason in s['hold_reason']
    assert 'demo_completed' not in s['first_times_sec']


def test_master_not_sent_while_lift_not_observed_stopped() -> None:
    s = run('lift_never_stops')
    assert s['step_states']['M01_open_A'] == 'PENDING'


def test_hold_sends_stop_and_cutoff_once() -> None:
    seq = DemoSequence(DemoConfig(run_id='t'))
    seq.start(0.0)
    cmds = seq.tick(10.0)              # 관측이 하나도 없다
    kinds = sorted(c.kind.name for c in cmds)
    assert seq.mode == Mode.HOLD
    assert kinds == ['CUTOFF', 'CUTOFF', 'STOP_MANAGER']
    assert seq.tick(11.0) == []


def _feed_initial(seq: DemoSequence, t: float, n2_slot: str = 'N_2') -> list:
    seq.on_safety(t, 'CLEAR', '', True, True)
    for sid in ('A', 'B'):
        seq.on_station(t, sid, 'STOPPED', 'DISCONNECTED', 0.0)
    seq.on_robot(t, 'lift', 'STOPPED', (2.0, 3.5))
    seq.on_robot(t, 'master', 'STOPPED', (1.0, 6.0))
    return seq.on_inventory(t, {'N_1': {'slot': 'N_1', 'volume_l': 0.0}, 'N_2': {'slot': n2_slot,
                                                                                 'volume_l': 0.0}})


def test_first_command_waits_for_initial_state() -> None:
    seq = DemoSequence(DemoConfig(run_id='t'))
    assert seq.start(0.0) == []                       # 관측 전에는 아무 명령도 없다
    first = _feed_initial(seq, 0.1)
    assert first and first[0].kind == CmdKind.LIFT_STEP
    assert 'initial_state_confirmed' in seq.milestones()


def test_initial_state_rejects_tank_already_at_station() -> None:
    seq = DemoSequence(DemoConfig(run_id='t'))
    seq.start(0.0)
    assert _feed_initial(seq, 0.1, n2_slot='B') == []
    assert seq.step_states()['L01_drive_N1'] == 'PENDING'


def test_stale_result_is_ignored() -> None:
    seq = DemoSequence(DemoConfig(run_id='t'))
    seq.start(0.0)
    first = _feed_initial(seq, 0.05)
    assert first and first[0].kind == CmdKind.LIFT_STEP
    seq.on_result(0.2, 't/L01_drive_N1/a9', True)
    assert seq.step_states()['L01_drive_N1'] == 'ISSUED'


def test_log_extract_has_source_and_n1_steps() -> None:
    steps = load_log_steps()
    assert ('withdraw_forks', 'A') in steps and ('align_pickup', 'N_2') in steps
    assert all(src.startswith('log:') for _, _, src in steps.values())


def test_config_rejects_bad_values() -> None:
    with pytest.raises(ValueError):
        config_from_params({'gate_timeout_sec': -1.0})
    with pytest.raises(ValueError):
        config_from_params({'tank_a': 'X_1'})
