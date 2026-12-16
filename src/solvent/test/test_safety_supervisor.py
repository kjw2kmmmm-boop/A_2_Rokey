"""PKG-03 안전 감독기와 안전 정책 함수를 모의 관측으로 검증한다."""

import pytest

from solvent.task_manager.safety_policy import (
    fill_end_conflict,
    MAX_CLEANING_ATTEMPTS,
    resume_plan,
    RetryBudget,
    station_priority,
    StationUrgency,
)
from solvent.task_manager.safety_supervisor import (
    ActionKind,
    CleanResult,
    LeakCause,
    LeakPhase,
    RobotObservation,
    SafetyMode,
    SafetySupervisor,
    StationObservation,
)

RUN = 'run-1'
MAX_AGE = 2.0
CUTOFF_TIMEOUT = 1.0
STEP_TIMEOUT = 5.0


def make_supervisor(cutoff_attempts: int = 2, **kwargs) -> SafetySupervisor:
    return SafetySupervisor(
        RUN, ('A', 'B'), ('master', 'forklift'), 'forklift', 0.0,
        observation_max_age_sec=MAX_AGE, cutoff_timeout_sec=CUTOFF_TIMEOUT,
        cutoff_max_attempts=cutoff_attempts, step_timeout_sec=STEP_TIMEOUT, **kwargs,
    )


def observe_all(
    supervisor: SafetySupervisor, now: float, *, flowing=(True, False),
    pipes=(True, False), volumes=(300.0, None), remaining=(60.0, None),
    distances=(None, None), stopped=(False, False), forks_raised=False,
) -> None:
    for index, station_id in enumerate(('A', 'B')):
        assert supervisor.observe_station(RUN, now, StationObservation(
            station_id, flowing[index], pipes[index], volumes[index],
            remaining[index], distances[index]))
    assert supervisor.observe_robot(RUN, now, RobotObservation('master', stopped[0]))
    assert supervisor.observe_robot(
        RUN, now, RobotObservation('forklift', stopped[1], forks_raised))


def kinds(actions) -> list:
    return [(action.kind, action.target) for action in actions]


def isolate(supervisor: SafetySupervisor, now: float = 1.0) -> float:
    """누출 감지부터 격리 완료까지 진행하고 마지막 시각을 반환한다.

    유출 대응의 자동 해체는 사라졌다. 격리는 양쪽 차단·양 로봇 정지·포크
    하강 관측으로 끝나고 배관 연결은 유지된다.
    """
    observe_all(supervisor, now - 0.5)
    supervisor.detect_leak(now, 'leak-1', LeakCause.SUPPLY_LINE)
    now += 0.5
    observe_all(supervisor, now, flowing=(False, False), volumes=(305.0, None),
                stopped=(True, True))
    assert supervisor.tick(now) == ()
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    return now


# ---- 비상정지·일반 정지 ------------------------------------------------------

def test_estop_has_priority_and_cuts_all_supply() -> None:
    """비상정지는 누출 대응 중에도 즉시 전체 정지와 A/B 차단을 요청한다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    actions = supervisor.emergency_stop(1.2, 'button')
    assert supervisor.mode == SafetyMode.ESTOP
    assert not supervisor.dispatch_allowed(1.2)
    assert kinds(actions) == [
        (ActionKind.EMERGENCY_STOP_ROBOT, 'master'),
        (ActionKind.EMERGENCY_STOP_ROBOT, 'forklift'),
        (ActionKind.CUTOFF_SUPPLY, 'A'),
        (ActionKind.CUTOFF_SUPPLY, 'B'),
        (ActionKind.REQUEST_OPERATOR, 'operator'),
    ]
    assert supervisor.emergency_stop(1.3, 'again') == ()
    # 비상정지 중에는 포크 하강 같은 자동 동작을 내보내지 않는다.
    observe_all(supervisor, 1.4, flowing=(False, False), stopped=(True, True),
                forks_raised=True)
    assert supervisor.tick(1.4) == ()


def test_estop_release_never_resumes_automatically() -> None:
    """해제는 실제 정지가 확인될 때만 HOLD로 가고, CLEAR로는 가지 않는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.emergency_stop(1.0, 'button')
    assert not supervisor.release_estop(1.1, estop_released=True)
    observe_all(supervisor, 1.2, flowing=(False, False), stopped=(True, True))
    assert not supervisor.release_estop(1.2, estop_released=False)
    assert supervisor.release_estop(1.3, estop_released=True)
    assert supervisor.mode == SafetyMode.HOLD
    assert not supervisor.dispatch_allowed(1.3)
    # 정지 상태 중 감지는 버리지 않고 관리자에게 한 번 알린다.
    alarm = supervisor.detect_leak(1.4, 'leak-9', LeakCause.SUPPLY_LINE)
    assert kinds(alarm) == [(ActionKind.REQUEST_OPERATOR, 'incident:leak-9')]
    assert supervisor.detect_leak(1.5, 'leak-9', LeakCause.SUPPLY_LINE) == ()
    assert supervisor.mode == SafetyMode.HOLD


def test_normal_stop_holds_after_safe_stop_and_cutoff() -> None:
    """일반 정지는 안전 정지, 전체 차단, 관리자 확인을 요청하고 HOLD로 간다."""
    supervisor = make_supervisor()
    actions = supervisor.request_stop(0.5, 'operator')
    assert supervisor.mode == SafetyMode.HOLD
    assert kinds(actions) == [
        (ActionKind.SAFE_STOP_ROBOT, 'master'),
        (ActionKind.SAFE_STOP_ROBOT, 'forklift'),
        (ActionKind.CUTOFF_SUPPLY, 'A'),
        (ActionKind.CUTOFF_SUPPLY, 'B'),
        (ActionKind.REQUEST_OPERATOR, 'operator'),
    ]
    assert not supervisor.safety_confirmed(0.5)


# ---- 누출 격리 ---------------------------------------------------------------

def test_leak_freezes_dispatch_and_cuts_both_stations() -> None:
    """누출 시 신규 배정을 멈추고, 흐르지 않는 B까지 A/B 모두 차단을 요청한다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    assert supervisor.dispatch_allowed(0.5)
    actions = supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    assert supervisor.mode == SafetyMode.LEAK_RESPONSE
    assert not supervisor.dispatch_allowed(1.0)
    assert {(ActionKind.CUTOFF_SUPPLY, 'A'), (ActionKind.CUTOFF_SUPPLY, 'B')} <= set(
        kinds(actions))
    assert all(action.action_id.startswith('run-1/leak-1/') for action in actions)


def test_cutoff_response_alone_does_not_confirm_isolation() -> None:
    """요청 전 관측이나 흐름 지속 관측으로는 차단 완료로 보지 않고 롤백도 하지 않는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.9, flowing=(False, False), stopped=(True, True))
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    # 감지 전(0.9) 관측은 요청 이후 관측이 아니므로 차단 확인으로 쓰지 않는다.
    assert supervisor.tick(1.1) == ()
    observe_all(supervisor, 1.2, flowing=(True, False), stopped=(True, True))
    assert supervisor.tick(1.2) == ()
    assert supervisor.leak_phase == LeakPhase.ISOLATING


def test_cutoff_retry_then_hold_when_exhausted() -> None:
    """차단 미확인 시 한도 안에서 재요청하고, 소진되면 HOLD로 간다."""
    supervisor = make_supervisor(cutoff_attempts=2)
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 2.0, flowing=(True, False), stopped=(True, True))
    retry = supervisor.tick(2.0)
    assert (ActionKind.CUTOFF_SUPPLY, 'A') in kinds(retry)
    assert any(a.action_id.endswith('/a2') for a in retry)
    observe_all(supervisor, 3.1, flowing=(True, False), stopped=(True, True))
    actions = supervisor.tick(3.1)
    assert supervisor.mode == SafetyMode.HOLD
    assert '재시도 소진' in supervisor.reason
    assert (ActionKind.REQUEST_OPERATOR, 'operator') in kinds(actions)


def test_forks_lower_only_after_forklift_stop_confirmed() -> None:
    """운반 중 누출은 지게차 정지가 관측된 뒤에만 포크 하강을 요청한다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5, forks_raised=True)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.TRANSPORT)
    observe_all(supervisor, 1.2, flowing=(False, False), stopped=(True, False),
                forks_raised=True)
    assert ActionKind.LOWER_FORKS not in [a.kind for a in supervisor.tick(1.2)]
    observe_all(supervisor, 1.4, flowing=(False, False), stopped=(True, True),
                forks_raised=True)
    assert (ActionKind.LOWER_FORKS, 'forklift') in kinds(supervisor.tick(1.4))
    observe_all(supervisor, 1.6, flowing=(False, False), pipes=(False, False),
                stopped=(True, True), forks_raised=True)
    supervisor.tick(1.6)
    assert supervisor.leak_phase == LeakPhase.ISOLATING
    observe_all(supervisor, 1.8, flowing=(False, False), pipes=(False, False),
                stopped=(True, True), forks_raised=False)
    supervisor.tick(1.8)
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE


def test_unknown_fork_state_requests_lowering_and_waits() -> None:
    """포크 상태를 모르면 하강을 요청하고, 하강 관측 없이는 진행하지 않는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5, forks_raised=None)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 1.2, flowing=(False, False), pipes=(False, False),
                stopped=(True, True), forks_raised=None)
    assert (ActionKind.LOWER_FORKS, 'forklift') in kinds(supervisor.tick(1.2))
    observe_all(supervisor, 6.3, flowing=(False, False), pipes=(False, False),
                stopped=(True, True), forks_raised=None)
    supervisor.tick(6.3)
    assert supervisor.mode == SafetyMode.HOLD


def test_pipe_connection_is_maintained_during_leak_response() -> None:
    """유출 대응 중 배관 연결이 유지되고 자동 해체 요청은 나오지 않는다.

    (구 rollback 우선순위·기한 시험의 동등한 안전 검증: 해체 대기로 인한
    HOLD가 사라지고, 해체는 정상 작업 흐름에서만 일어난다.)
    """
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5, pipes=(True, True), remaining=(40.0, 10.0),
                flowing=(True, True))
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 1.2, flowing=(False, False), pipes=(True, True),
                remaining=(40.0, 10.0), stopped=(True, True))
    actions = supervisor.tick(1.2)
    assert actions == ()
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    assert not supervisor.tie_unresolved
    # 이후에도 해체 요청 없이 연결이 유지된다.
    observe_all(supervisor, 1.4, flowing=(False, False), pipes=(True, True),
                remaining=(40.0, 10.0), stopped=(True, True))
    assert supervisor.tick(1.4) == ()


# ---- 누출원·청소·복구 ----------------------------------------------------------

def test_full_leak_response_recovers_with_remaining_fill_only() -> None:
    """청결 확인과 승인 후 연결이 유지된 작업장은 최신 실제량을 사용한다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    assert supervisor.leak_phase == LeakPhase.AWAIT_TOOL
    first = supervisor.report_tool_ready(now, 'leak-1')
    assert kinds(first) == [(ActionKind.START_CLEANING, 'spill')]
    supervisor.report_clean_result(now, 'leak-1', 1, CleanResult.CLEAN)
    assert supervisor.mode == SafetyMode.RECOVERING
    assert not supervisor.dispatch_allowed(now)
    assert supervisor.approve_recovery(now, approved=False) is None
    now += 0.1
    observe_all(supervisor, now, flowing=(False, False), volumes=(280.0, None),
                stopped=(True, True))
    plans = supervisor.approve_recovery(now, approved=True)
    assert supervisor.mode == SafetyMode.CLEAR
    assert supervisor.incident_id is None and supervisor.last_incident_id == 'leak-1'
    assert len(plans) == 1
    assert plans[0].station_id == 'A'
    assert plans[0].remaining_l == 620.0
    assert plans[0].remaining_sec == pytest.approx(62.0)


def test_persistent_leak_holds_even_during_cleaning() -> None:
    """누출이 지속되면 청소를 멈추고 HOLD로 간다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.report_tool_ready(now, 'leak-1')
    actions = supervisor.report_source(now, 'leak-1', False)
    assert supervisor.mode == SafetyMode.HOLD
    assert (ActionKind.REQUEST_OPERATOR, 'operator') in kinds(actions)


def test_unknown_source_waits_then_holds_on_timeout() -> None:
    """누출원 판정 불가(None)는 해결로 보지 않고, 기한이 지나면 HOLD다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', None)
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    later = now + STEP_TIMEOUT
    observe_all(supervisor, later, flowing=(False, False), pipes=(False, False),
                stopped=(True, True))
    supervisor.tick(later)
    assert supervisor.mode == SafetyMode.HOLD
    # HOLD 뒤 늦게 온 해결 보고로 다시 진행하지 않는다.
    supervisor.report_source(later + 0.1, 'leak-1', True)
    assert supervisor.mode == SafetyMode.HOLD


def test_cleaning_is_limited_to_three_attempts_and_unknown_is_not_clean() -> None:
    """DIRTY·UNKNOWN은 재청소, 3회 실패면 HOLD. 이전 시도의 늦은 결과는 무시한다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.report_tool_ready(now, 'leak-1')
    second = supervisor.report_clean_result(now, 'leak-1', 1, CleanResult.UNKNOWN)
    assert second[0].action_id.endswith('/a2')
    assert supervisor.report_clean_result(now, 'leak-1', 1, CleanResult.CLEAN) == ()
    assert supervisor.mode == SafetyMode.LEAK_RESPONSE
    supervisor.report_clean_result(now, 'leak-1', 2, CleanResult.DIRTY)
    supervisor.report_clean_result(now, 'leak-1', 3, CleanResult.DIRTY)
    assert supervisor.mode == SafetyMode.HOLD
    assert f'{MAX_CLEANING_ATTEMPTS}회 실패' in supervisor.reason


@pytest.mark.parametrize('verdict', [CleanResult.DIRTY, CleanResult.UNKNOWN])
def test_integrated_cleaning_retries_only_remain_once(verdict: CleanResult) -> None:
    """통합 모드는 잔여 오염만 재시도하고 판정 불가에는 정지한다."""
    supervisor = make_supervisor(cleaning_max_attempts=2, retry_unknown_cleaning=False)
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.report_tool_ready(now, 'leak-1')
    actions = supervisor.report_clean_result(now, 'leak-1', 1, verdict)
    if verdict is CleanResult.DIRTY:
        assert actions[0].action_id.endswith('/a2')
        later = now + STEP_TIMEOUT + 0.1
        observe_all(supervisor, later, flowing=(False, False), stopped=(True, True))
        assert supervisor.tick(later) == ()
        assert supervisor.mode is SafetyMode.LEAK_RESPONSE
        actions = supervisor.report_clean_result(later, 'leak-1', 2, CleanResult.DIRTY)
        assert supervisor.mode is SafetyMode.HOLD
        assert ActionKind.REQUEST_OPERATOR in [action.kind for action in actions]
        return
    assert supervisor.mode is SafetyMode.HOLD
    assert ActionKind.REQUEST_OPERATOR in [action.kind for action in actions]


def test_recovery_refused_when_cutoff_volume_unknown() -> None:
    """흐르던 작업장의 차단 시점 실제량을 모르면 잔량 계산이 불가능해 복구하지 않는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 1.5, flowing=(False, False), pipes=(False, False),
                volumes=(None, None), stopped=(True, True))
    supervisor.tick(1.5)
    supervisor.report_source(1.5, 'leak-1', True)
    supervisor.report_tool_ready(1.5, 'leak-1')
    supervisor.report_clean_result(1.5, 'leak-1', 1, CleanResult.CLEAN)
    assert supervisor.approve_recovery(1.5, approved=True) is None
    assert supervisor.mode == SafetyMode.RECOVERING


def test_ibc_valve_cause_requests_valve_close_after_isolation() -> None:
    """IBC 하부 밸브 원인은 격리 후 연결을 유지한 채 밸브 폐쇄를 요청한다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.IBC_VALVE)
    observe_all(supervisor, 1.5, flowing=(False, False), pipes=(True, True),
                volumes=(305.0, None), stopped=(True, True))
    assert (ActionKind.CLOSE_IBC_VALVE, 'ibc') in kinds(supervisor.tick(1.5))
    supervisor.report_source(1.6, 'leak-1', False)
    assert supervisor.mode == SafetyMode.HOLD


def test_ibc_body_damage_holds_immediately() -> None:
    """IBC 본체 파손은 전체 정지·차단 후 즉시 HOLD와 관리자 확인이다."""
    supervisor = make_supervisor()
    actions = supervisor.detect_leak(0.5, 'leak-1', LeakCause.IBC_BODY)
    assert supervisor.mode == SafetyMode.HOLD
    assert (ActionKind.CUTOFF_SUPPLY, 'B') in kinds(actions)
    assert (ActionKind.REQUEST_OPERATOR, 'operator') in kinds(actions)


def test_duplicate_detection_ignored_and_second_leak_holds() -> None:
    """같은 사건 재감지는 무시하고, 대응 중 다른 사건은 HOLD로 처리한다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    assert supervisor.detect_leak(1.1, 'leak-1', LeakCause.SUPPLY_LINE) == ()
    assert supervisor.mode == SafetyMode.LEAK_RESPONSE
    supervisor.detect_leak(1.2, 'leak-2', LeakCause.SUPPLY_LINE)
    assert supervisor.mode == SafetyMode.HOLD


def test_second_incident_after_recovery_starts_fresh() -> None:
    """복구 뒤 새 사건은 이전 사건의 요청·청소 횟수를 이어받지 않는다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.report_tool_ready(now, 'leak-1')
    supervisor.report_clean_result(now, 'leak-1', 1, CleanResult.DIRTY)
    supervisor.report_clean_result(now, 'leak-1', 2, CleanResult.CLEAN)
    assert supervisor.approve_recovery(now, approved=True) is not None
    observe_all(supervisor, now + 0.1)
    actions = supervisor.detect_leak(now + 0.2, 'leak-2', LeakCause.SUPPLY_LINE)
    assert all('/leak-2/' in action.action_id and action.action_id.endswith('/a1')
               for action in actions)
    # 이전 사건의 차단 확인 관측이 새 사건의 차단 확인으로 쓰이지 않는다.
    assert supervisor.tick(now + 0.3) == ()
    assert supervisor.leak_phase == LeakPhase.ISOLATING


# ---- 통신·늦은 메시지 ----------------------------------------------------------

def test_communication_loss_holds_after_grace() -> None:
    """관측이 유효기간을 넘게 끊기면 HOLD. 시작 직후 유예 동안은 판단을 미룬다."""
    supervisor = make_supervisor()
    assert supervisor.tick(1.0) == ()
    assert supervisor.mode == SafetyMode.CLEAR
    observe_all(supervisor, 1.5)
    assert supervisor.tick(3.0) == ()
    actions = supervisor.tick(3.6)
    assert supervisor.mode == SafetyMode.HOLD
    assert '관측 단절' in supervisor.reason
    assert (ActionKind.CUTOFF_SUPPLY, 'A') in kinds(actions)


def test_other_run_and_older_observations_are_rejected() -> None:
    """다른 실행이나 더 오래된 관측은 반영하지 않는다."""
    supervisor = make_supervisor()
    observation = StationObservation('A', False, False)
    assert not supervisor.observe_station('run-0', 1.0, observation)
    assert supervisor.observe_station(RUN, 1.0, observation)
    assert not supervisor.observe_station(RUN, 0.9, StationObservation('A', True, True))
    assert not supervisor.observe_station(RUN, 1.1, StationObservation('C', False, False))


def test_invalid_configuration_is_rejected() -> None:
    """기한이나 대상 목록이 잘못되면 생성하지 않는다."""
    with pytest.raises(ValueError):
        SafetySupervisor(RUN, ('A', 'B'), ('master',), 'forklift', 0.0, 1.0, 1.0, 1, 1.0)
    with pytest.raises(ValueError):
        SafetySupervisor(RUN, ('A', 'B'), ('forklift',), 'forklift', 0.0, 0.0, 1.0, 1, 1.0)
    with pytest.raises(ValueError):
        SafetySupervisor(RUN, ('A', 'B'), ('forklift',), 'forklift', 0.0, 1.0, 1.0, 0, 1.0)


# ---- 순수 정책 함수 ------------------------------------------------------------

def test_resume_plan_keeps_filled_volume() -> None:
    """차단 시점 실제량을 보존하고 잔량만 계산한다."""
    plan = resume_plan('A', 300.0)
    assert (plan.remaining_l, plan.remaining_sec) == (600.0, 60.0)
    assert resume_plan('A', 900.0).remaining_l == 0.0
    for bad in (-1.0, 901.0, float('nan')):
        with pytest.raises(ValueError):
            resume_plan('A', bad)


def test_station_priority_window_distance_and_tie() -> None:
    """15초 이내 우선, 그 외 거리순, 양쪽 15초 이내는 동률 미해결로 알린다."""
    order = station_priority((
        StationUrgency('A', 40.0, 1.0), StationUrgency('B', 12.0, 9.0)))
    assert order.order == ('B', 'A') and not order.tie_unresolved
    by_distance = station_priority((
        StationUrgency('A', 40.0, 5.0), StationUrgency('B', None, 2.0)))
    assert by_distance.order == ('B', 'A')
    unknown_last = station_priority((
        StationUrgency('A', None, None), StationUrgency('B', 30.0, 8.0)))
    assert unknown_last.order == ('B', 'A')
    tie = station_priority((
        StationUrgency('A', 10.0, 1.0), StationUrgency('B', 5.0, 9.0)))
    assert tie.order == ('B', 'A') and tie.tie_unresolved
    with pytest.raises(ValueError):
        station_priority((StationUrgency('A', 1.0, 1.0), StationUrgency('A', 2.0, 2.0)))


def test_fill_end_conflict_detects_overlapping_windows() -> None:
    """예정 종료 시각 차이가 기준 이내면 충돌이다."""
    assert fill_end_conflict({'A': 100.0, 'B': 110.0})
    assert not fill_end_conflict({'A': 100.0, 'B': 116.0})
    assert not fill_end_conflict({'A': 100.0})


def test_retry_budget_stops_at_limit() -> None:
    """한도까지만 시도 번호를 준다."""
    budget = RetryBudget(2)
    assert [budget.try_next(), budget.try_next(), budget.try_next()] == [1, 2, None]
    assert budget.exhausted
    for bad in (0, True, 1.5):
        with pytest.raises(ValueError):
            RetryBudget(bad)


# ---- EPKG-03 감사 회귀 (C1~C2, M1~M9, m1~m6) -------------------------------------

def recover(supervisor: SafetySupervisor) -> float:
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.report_tool_ready(now, 'leak-1')
    supervisor.report_clean_result(now, 'leak-1', 1, CleanResult.CLEAN)
    assert supervisor.approve_recovery(now, True) is not None
    return now


def to_recovering(supervisor: SafetySupervisor) -> float:
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.report_tool_ready(now, 'leak-1')
    supervisor.report_clean_result(now, 'leak-1', 1, CleanResult.CLEAN)
    assert supervisor.mode == SafetyMode.RECOVERING
    return now


def test_c1_same_incident_id_after_recovery_starts_new_response() -> None:
    """복구 뒤 같은 ID로 다시 감지돼도 새 누출로 대응한다."""
    supervisor = make_supervisor()
    now = recover(supervisor)
    observe_all(supervisor, now + 0.1)
    actions = supervisor.detect_leak(now + 0.2, 'leak-1', LeakCause.SUPPLY_LINE)
    assert supervisor.mode == SafetyMode.LEAK_RESPONSE
    assert (ActionKind.CUTOFF_SUPPLY, 'A') in kinds(actions)


@pytest.mark.parametrize('event', ['source_false', 'redetect'])
def test_c2_leak_signal_while_recovering_holds(event: str) -> None:
    """복구 대기 중 누출 지속이나 재감지는 HOLD이며 승인되지 않는다."""
    supervisor = make_supervisor()
    now = to_recovering(supervisor)
    if event == 'source_false':
        supervisor.report_source(now, 'leak-1', False)
    else:
        supervisor.detect_leak(now, 'leak-1', LeakCause.SUPPLY_LINE)
    assert supervisor.mode == SafetyMode.HOLD
    assert supervisor.approve_recovery(now, True) is None


def test_m1_supply_reopening_after_isolation_holds() -> None:
    """격리 이후 공급이나 배관이 다시 열리면 청소 전에 HOLD로 간다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    observe_all(supervisor, now + 0.2, flowing=(True, False), pipes=(False, False),
                stopped=(True, True))
    supervisor.tick(now + 0.2)
    assert supervisor.mode == SafetyMode.HOLD
    assert supervisor.report_tool_ready(now + 0.3, 'leak-1') == ()


def test_m2_late_results_after_deadline_are_rejected_without_tick() -> None:
    """기한이 지난 뒤 온 결과는 tick 없이도 받아들이지 않고 HOLD로 간다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    late = now + STEP_TIMEOUT + 1.0
    observe_all(supervisor, late, flowing=(False, False), pipes=(False, False),
                stopped=(True, True))
    supervisor.report_source(late, 'leak-1', True)
    assert supervisor.mode == SafetyMode.HOLD
    assert supervisor.leak_phase is None


def test_m3_action_ids_are_unique_across_hold_and_estop() -> None:
    """HOLD·ESTOP 재요청은 처음 요청과 다른 action_id를 쓴다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    first = {a.action_id for a in supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)}
    second = {a.action_id for a in supervisor.request_stop(1.1, 'op')}
    third = {a.action_id for a in supervisor.emergency_stop(1.2, 'button')}
    assert not first & second and not second & third and not first & third
    after = make_supervisor()
    now = recover(after)
    assert all('/system/' in a.action_id for a in after.request_stop(now + 0.1, 'op'))


def test_m4_hold_keeps_retrying_cutoff_then_alarms_once() -> None:
    """HOLD에서도 차단 미확인을 재요청하고, 소진되면 경보를 한 번만 낸다."""
    supervisor = make_supervisor(cutoff_attempts=2)
    supervisor.request_stop(0.5, 'op')
    observe_all(supervisor, 1.6, flowing=(True, False), stopped=(True, True))
    retry = supervisor.tick(1.6)
    assert kinds(retry) == [(ActionKind.CUTOFF_SUPPLY, 'A')]
    observe_all(supervisor, 2.7, flowing=(True, False), stopped=(True, True))
    alarm = supervisor.tick(2.7)
    assert kinds(alarm) == [(ActionKind.REQUEST_OPERATOR, 'cutoff_unconfirmed')]
    observe_all(supervisor, 3.8, flowing=(True, False), stopped=(True, True))
    assert supervisor.tick(3.8) == ()
    assert not supervisor.safety_confirmed(3.8)


def test_m5_no_dispatch_before_all_targets_observed() -> None:
    """시작 유예 구간이라도 모든 대상이 관측되기 전에는 배정하지 않는다."""
    supervisor = make_supervisor()
    assert supervisor.tick(1.9) == ()
    assert not supervisor.dispatch_allowed(1.9)
    observe_all(supervisor, 1.9)
    assert supervisor.dispatch_allowed(1.9)


def test_m6_robot_that_does_not_stop_is_escalated_to_estop() -> None:
    """정지 기한 안에 멈추지 않은 로봇은 비상정지로 격상하고 HOLD로 간다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 6.0, flowing=(False, False), stopped=(False, True))
    actions = supervisor.tick(6.0)
    assert supervisor.mode == SafetyMode.HOLD
    assert (ActionKind.EMERGENCY_STOP_ROBOT, 'master') in kinds(actions)
    assert (ActionKind.SAFE_STOP_ROBOT, 'forklift') in kinds(actions)


def test_m7_partial_fill_found_at_cutoff_gets_resume_plan() -> None:
    """감지 시점 관측이 오래됐어도 차단 시점에 일부 채워진 작업장은 잔량 계획을 받는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 1.5, flowing=(True, False), pipes=(True, True))
    supervisor.detect_leak(2.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 2.5, flowing=(False, False), pipes=(True, True),
                volumes=(305.0, 15.0), stopped=(True, True))
    supervisor.tick(2.5)
    observe_all(supervisor, 2.7, flowing=(False, False), pipes=(False, True),
                volumes=(305.0, 15.0), stopped=(True, True))
    supervisor.tick(2.7)
    observe_all(supervisor, 2.9, flowing=(False, False), pipes=(False, False),
                volumes=(305.0, 15.0), stopped=(True, True))
    supervisor.tick(2.9)
    supervisor.report_source(2.9, 'leak-1', True)
    supervisor.report_tool_ready(2.9, 'leak-1')
    supervisor.report_clean_result(2.9, 'leak-1', 1, CleanResult.CLEAN)
    plans = supervisor.approve_recovery(2.9, True)
    assert {(plan.station_id, plan.remaining_l) for plan in plans} == {
        ('A', 595.0), ('B', 885.0)}


def test_m8_recovery_requires_actual_robot_and_fork_state() -> None:
    """복구 승인 전에 로봇 정지와 포크 하강을 실제 관측으로 확인한다."""
    supervisor = make_supervisor()
    now = to_recovering(supervisor)
    observe_all(supervisor, now + 0.1, flowing=(False, False), pipes=(False, False),
                stopped=(True, False))
    assert supervisor.approve_recovery(now + 0.1, True) is None
    assert 'forklift' in supervisor.recovery_blocker(now + 0.1)
    observe_all(supervisor, now + 0.2, flowing=(False, False), pipes=(False, False),
                stopped=(True, True), forks_raised=None)
    assert supervisor.recovery_blocker(now + 0.2) == '포크 하강 미확인'


def test_m8_ibc_valve_close_needs_observation_not_just_source_report() -> None:
    """IBC 밸브 원인은 누출원 해결 보고만으로 진행하지 않고 실제 폐쇄 관측이 필요하다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.IBC_VALVE)
    observe_all(supervisor, 1.5, flowing=(False, False), pipes=(False, False),
                volumes=(305.0, None), stopped=(True, True))
    supervisor.tick(1.5)
    supervisor.report_source(1.6, 'leak-1', True)
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    supervisor.observe_ibc_valve(1.7, 'leak-1', None)
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    supervisor.observe_ibc_valve(1.8, 'leak-1', True)
    assert supervisor.leak_phase == LeakPhase.AWAIT_TOOL


def test_m9_bad_inputs_are_rejected_without_crashing() -> None:
    """None 관측, 잘못된 시각, 중복 ID, NaN 시각을 안전하게 거부한다."""
    supervisor = make_supervisor()
    assert not supervisor.observe_station(RUN, 1.0, None)
    assert not supervisor.observe_station(RUN, None, StationObservation('A', False, False))
    assert not supervisor.observe_robot(RUN, float('nan'), RobotObservation('master', True))
    with pytest.raises(ValueError):
        SafetySupervisor(RUN, ('A', 'A'), ('m', 'f'), 'f', 0.0, 2.0, 1.0, 2, 5.0)
    with pytest.raises(ValueError):
        supervisor.detect_leak(float('nan'), 'leak-1', LeakCause.SUPPLY_LINE)
    assert supervisor.mode == SafetyMode.CLEAR
    with pytest.raises(ValueError):
        supervisor.tick(float('nan'))


def test_m9_volume_overshoot_counts_as_full() -> None:
    """센서 노이즈로 900 L를 넘은 차단량은 예외 없이 잔량 0으로 계산한다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.5)
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    observe_all(supervisor, 1.5, flowing=(False, False), pipes=(False, False),
                volumes=(900.4, None), stopped=(True, True))
    supervisor.tick(1.5)
    supervisor.report_source(1.5, 'leak-1', True)
    supervisor.report_tool_ready(1.5, 'leak-1')
    supervisor.report_clean_result(1.5, 'leak-1', 1, CleanResult.CLEAN)
    plans = supervisor.approve_recovery(1.5, True)
    assert [(plan.station_id, plan.remaining_l) for plan in plans] == [('A', 0.0)]


def test_m1_same_timestamp_observation_does_not_confirm_cutoff() -> None:
    """요청과 같은 시각의 관측은 명령 전 스냅샷일 수 있어 완료로 보지 않는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 1.0, flowing=(False, False), pipes=(False, False),
                stopped=(True, True))
    supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    supervisor.tick(1.0)
    assert supervisor.leak_phase == LeakPhase.ISOLATING


def test_m2_estop_release_needs_observations_after_estop() -> None:
    """비상정지 이전 관측으로는 해제하지 않는다."""
    supervisor = make_supervisor()
    observe_all(supervisor, 0.9, flowing=(False, False), stopped=(True, True))
    supervisor.emergency_stop(1.0, 'button')
    assert not supervisor.release_estop(1.0, True)
    observe_all(supervisor, 1.1, flowing=(False, False), stopped=(True, True))
    assert supervisor.release_estop(1.1, True)


@pytest.mark.parametrize('phase', ['isolating', 'inspect', 'cleaning', 'recovering'])
def test_estop_wins_in_every_leak_phase(phase: str) -> None:
    """누출 대응의 어느 단계에서도 비상정지가 우선하고 이후 진행 입력은 무시된다."""
    supervisor = make_supervisor()
    if phase == 'isolating':
        observe_all(supervisor, 0.5)
        supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
        now = 1.0
    elif phase == 'recovering':
        now = to_recovering(supervisor)
    else:
        now = isolate(supervisor)
        if phase == 'cleaning':
            supervisor.report_source(now, 'leak-1', True)
            supervisor.report_tool_ready(now, 'leak-1')
    actions = supervisor.emergency_stop(now + 0.1, 'button')
    assert supervisor.mode == SafetyMode.ESTOP
    assert (ActionKind.CUTOFF_SUPPLY, 'A') in kinds(actions)
    supervisor.report_clean_result(now + 0.2, 'leak-1', 1, CleanResult.CLEAN)
    assert supervisor.approve_recovery(now + 0.2, True) is None
    assert supervisor.mode == SafetyMode.ESTOP


def test_communication_loss_after_isolation_holds() -> None:
    """격리 이후 단계에서도 관측이 끊기면 HOLD다."""
    supervisor = make_supervisor()
    now = isolate(supervisor)
    supervisor.report_source(now, 'leak-1', True)
    supervisor.tick(now + MAX_AGE + 0.1)
    assert supervisor.mode == SafetyMode.HOLD
    assert '관측 단절' in supervisor.reason
