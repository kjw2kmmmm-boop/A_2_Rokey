"""
4단계 모의 유출 대응·복구 시험.

작업자1(OpenCode 1)의 격리 모델 `solvent.task_manager.mock_leak_recovery`을
검증한다. 구성은 둘이다: `LeakSourceMock`(오염 생성기 — 감지·잠금·CV 판정)과
`LeakRecoveryMock`(복구 상태 머신 — 감지 반영·격리·잠금·청소·복구 판정).
생성기의 정답 좌표(origin)는 복구 모델에 넘기지 않는다. 복구 모델이 받는 것은
기존 `Detection`뿐이다(CV-only 사건 경계).

## 검증 조건 (Rokey_Codex_Orca_Integration.md §4 기준)

1. 격리 개시: 감지 수용 뒤 양쪽 작업장 공급 차단과 지게차·마스터 취소를
   요청하고 정상 명령을 막는다. 취소 수락(ack)과 실제 정지 관측은 구분되며,
   실제 정지·포크 하강 관측 전엔 잠금 요청도 진행하지 않는다.
2. 잠금 확인 뒤 청소(연결 유지): 잠금 결과는 사건 ID와 요청 대상이 같아야
   받고, 결과와 최신 밸브 상태가 함께 확인돼야 청소가 시작된다. 유출 대응의
   자동 해체는 사라졌다 — 롤백 요청은 나오지 않고 배관 연결이 유지되며,
   해체는 정상 작업 흐름에서만 일어난다. 잠금 실패 보고는 HOLD다.
3. 잠금 뒤 오염 경계: 생성기에서 잠금을 보고하면 신규 감지가 즉시 멈추고
   누적 웅덩이(puddle_count)는 유지된다. 닫힌 사건의 같은 event_id 재보고는
   사건을 다시 열지 않고 거부된다.
4. 청소: 잠금 확인 뒤 흡입(suction) → 닦기(wipe) → CV 재확인 순서로만
   진행한다. 단계 확인은 사건·시도가 같고 시각이 새것이어야 하고, 두 단계가
   끝나기 전엔 CV 판정을 받지 않는다. 단계 실패·판정 불가(UNKNOWN)·재시도
   소진(총 2회)은 HOLD와 작업자 알림으로 끝난다.
5. 복구 거부: CV 청결 확인 뒤에도 최신 알려진 배관 상태(연결 유지), 살아있는
   현재 실제량, 연결 IBC의 원래 작업장 위치 관측이 유효하지 않으면 복구
   승인이 거부되고, 유효해지면 현재 실제량 기반 잔량 재주입 계획
   (resume_plans)과 함께 승인된다. 미확인(모름·오래된) 관측은 거부된다.

## 중복 배제와 한계

- 기존 감독기(safety_supervisor)의 격리·잠금·청소 원시 동작은
  test_safety_supervisor.py가 검증한다. 이 시험은 격리 모델만 본다. 기존
  감독기와 달리 이 모의는 자동 해체 없이 연결을 유지한다(4단계 순서).
- 이 모형의 통과를 실제 ROS·Isaac·실물 연동의 성공 판정으로 쓰지 않는다.
- 시험 실행은 작업자1 패키지를 PYTHONPATH로 두고 원본을 수정하지 않는다.
  최종 실행은 통합 폴더에서 Codex가 함께 실행한다.
"""

from solvent.task_manager.mock_leak_recovery import (
    CLEAN_STEP_SUCTION,
    CLEAN_STEP_WIPE,
    LeakRecoveryMock,
    LeakSourceMock,
)
from solvent.task_manager.normal_scheduler import MASTER
from solvent.task_manager.safety_supervisor import (
    ActionKind,
    LeakPhase,
    SafetyMode,
)
from solvent.vision.spill_tracker import AreaVerdict, Box

ROBOT_IDS = ('lift', MASTER)
STATION_IDS = ('A', 'B')
ORIGIN_XY_M = (10.4, 5.5)
TARGET_L = 900.0
PARTIAL_VOLUME_L = 300.0
OTHER_VOLUME_L = 100.0
OTHER_TANK_ID = 'S_1'


def make_pair(run_id: str = 'mock-leak-run'
              ) -> tuple[LeakSourceMock, LeakRecoveryMock]:
    """생성기와 복구 모델 한 쌍을 만든다."""
    return LeakSourceMock(), LeakRecoveryMock(run_id=run_id)


def _accepted(result) -> bool:
    """보고 결과의 수용 여부. bool 또는 (accepted, reason) 형태를 모두 본다."""
    if isinstance(result, tuple):
        return bool(result[0])
    return bool(result)


def _reason(result) -> str:
    """보고 결과의 사유. (accepted, reason) 형태가 아니면 빈 문자열."""
    if isinstance(result, tuple) and len(result) > 1:
        return str(result[1])
    return ''


def _targets(actions, kind) -> list[str]:
    """안전 동작 목록에서 지정 종류의 대상을 모은다."""
    return [action.target for action in actions if action.kind == kind]


def _cleaning_attempt(actions) -> list[int]:
    """청소 동작의 시도 번호를 action_id에서 모은다."""
    return [int(action.action_id.rsplit('/a', 1)[1]) for action in actions
            if action.kind == ActionKind.START_CLEANING]


def _shrunk(region):
    """잔여 오염 영역을 원 영역보다 조금 작게 만든다(청소로 줄었음을 표현)."""
    return Box(region.x_min_m + 0.05, region.y_min_m,
               region.x_max_m - 0.05, region.y_max_m)


def observe_filling(recovery: LeakRecoveryMock, stamp_sec: float = 0.9) -> None:
    """사건 개설 전 주입 중 상태(연결 IBC·차단 시점 실제량의 근거)를 관측한다."""
    recovery.observe_station('A', stamp_sec, True, True,
                             PARTIAL_VOLUME_L, 'N_1')
    recovery.observe_station('B', stamp_sec, True, True,
                             OTHER_VOLUME_L, OTHER_TANK_ID)


def begin_detected_leak(source: LeakSourceMock,
                        recovery: LeakRecoveryMock) -> tuple:
    """유출을 시작하고 첫 감지를 보고해 격리 요청(양쪽 차단·양 로봇 취소)까지 간다."""
    assert source.begin_leak('A', 'N_1', ORIGIN_XY_M, 0.0)
    observe_filling(recovery)
    detections = source.emit_detections(1.0)
    assert detections, '생성기가 첫 감지를 만들지 않았습니다'
    assert _accepted(recovery.report_detection(detections[0], 1.0))
    actions = recovery.tick(1.0)
    assert sorted(_targets(actions, ActionKind.CUTOFF_SUPPLY)) == \
        sorted(STATION_IDS)
    assert sorted(_targets(actions, ActionKind.SAFE_STOP_ROBOT)) == \
        sorted(ROBOT_IDS)
    assert not recovery.normal_command_allowed(1.0)
    return detections


def run_isolation(recovery: LeakRecoveryMock,
                  lower_forks_first: bool = False) -> None:
    """취소 수락 뒤 실제 정지·차단·포크 관측으로 격리를 확인한다(잠금 요청 전)."""
    # 취소 수락(접수)만으로는 실제 정지가 아니다: 잠금도 진행하지 않는다.
    recovery.ack_robot_stop('lift', 1.05)
    recovery.ack_robot_stop(MASTER, 1.05)
    assert any('수락(접수)' in event for event in recovery.events)
    recovery.observe_station('A', 1.1, False, True, PARTIAL_VOLUME_L, 'N_1')
    recovery.observe_station('B', 1.1, False, True, OTHER_VOLUME_L,
                             OTHER_TANK_ID)
    recovery.observe_robot('lift', 1.1, True,
                           None if lower_forks_first else False)
    recovery.observe_robot(MASTER, 1.1, True, None)
    if lower_forks_first:
        # 포크 상태를 모르면 정지 확인 뒤 안전 하강을 요청한다.
        assert _targets(recovery.tick(1.1), ActionKind.LOWER_FORKS) == ['lift']
        recovery.observe_robot('lift', 1.2, True, False)
        recovery.tick(1.2)
    else:
        recovery.tick(1.1)


def request_lock(recovery: LeakRecoveryMock, now_sec: float = 1.2) -> None:
    """격리 확인 뒤 누출 근처 연결 IBC(N_1)의 하부 잠금을 요청한다."""
    assert _targets(recovery.tick(now_sec),
                    ActionKind.CLOSE_IBC_VALVE) == ['N_1']


def confirm_lock(recovery: LeakRecoveryMock, incident_id: str,
                 result_sec: float = 1.3) -> None:
    """잠금 결과와 최신 밸브 상태를 함께 확인한다."""
    assert _accepted(recovery.report_valve_result(
        incident_id, 'N_1', True, result_sec))
    recovery.observe_valve('N_1', result_sec, True)


def run_lock_to_cleaning(recovery: LeakRecoveryMock) -> None:
    """잠금 확인 뒤 연결을 유지한 채 청소 1회차를 시작한다.

    유출 대응의 자동 해체는 사라졌다: 롤백 요청은 나오지 않고 관측상 배관
    연결이 유지된다(동등한 안전 검증). 해체는 정상 작업 흐름에서만 일어난다.
    """
    actions = recovery.tick(1.4)
    assert [action.kind for action in actions] == [ActionKind.START_CLEANING]
    assert _cleaning_attempt(actions) == [1]
    assert recovery.cleaning_allowed(1.4)


def run_cleaning(recovery: LeakRecoveryMock, incident_id: str,
                 attempt: int, verdict: AreaVerdict, region,
                 suction_sec: float, wipe_sec: float, verdict_sec: float,
                 remaining: bool = True) -> None:
    """한 패스의 흡입→닦기→CV 재확인을 순서대로 보고한다."""
    assert _accepted(recovery.report_clean_step(
        incident_id, attempt, CLEAN_STEP_SUCTION, True,
        suction_sec, suction_sec))
    assert _accepted(recovery.report_clean_step(
        incident_id, attempt, CLEAN_STEP_WIPE, True, wipe_sec, wipe_sec))
    assert _accepted(recovery.report_clean_verdict(
        incident_id, attempt, verdict, verdict_sec, verdict_sec,
        remaining=(_shrunk(region),) if remaining else ()))


def run_to_recovery(recovery: LeakRecoveryMock, source: LeakSourceMock,
                    detections: tuple) -> None:
    """잠금 → 청소 2회(연결 유지) → 물리 관측 → 복구 승인까지 진행한다."""
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    run_lock_to_cleaning(recovery)
    run_cleaning(recovery, recovery.incident_id, 1, AreaVerdict.REMAIN,
                 detections[0].regions[0], 1.7, 1.8, 1.9)
    assert _cleaning_attempt(recovery.tick(1.9)) == [2]
    run_cleaning(recovery, recovery.incident_id, 2, AreaVerdict.CLEAN,
                 detections[0].regions[0], 2.0, 2.1, 2.2, remaining=False)
    assert recovery.leak_phase == LeakPhase.DONE
    # 복구 거부: 위치 관측이 없으면 물리 상태 유효성이 확인되지 않는다.
    assert recovery.recovery_blocker(2.3)
    assert not recovery.resume_plans
    recovery.observe_tank('N_1', 2.3, 'A')
    recovery.observe_tank(OTHER_TANK_ID, 2.3, 'B')
    current_volume_l = PARTIAL_VOLUME_L - 25.0
    # 연결 유지: 최신 알려진 배관 상태(연결)가 신선하면 복구에 문제가 없다.
    recovery.observe_station('A', 2.4, False, True, current_volume_l, 'N_1')
    recovery.observe_station('B', 2.4, False, True, OTHER_VOLUME_L,
                             OTHER_TANK_ID)
    # 미확인 관측(배관 상태 모름)은 거부된다.
    recovery.observe_station('A', 2.5, False, None, current_volume_l, 'N_1')
    assert recovery.recovery_blocker(2.5)
    recovery.observe_station('A', 2.6, False, True, None, 'N_1')
    assert '현재 실제량' in recovery.recovery_blocker(2.6)
    recovery.observe_station('A', 2.7, False, True, current_volume_l, 'N_1')
    recovery.observe_tank('N_1', 2.7, 'N_1')
    assert '원래 작업장 위치' in recovery.recovery_blocker(2.7)
    recovery.observe_tank('N_1', 2.8, 'A')
    assert recovery.recovery_blocker(2.8) is None
    assert not _accepted(recovery.approve_recovery(2.8, False))
    assert _accepted(recovery.approve_recovery(2.8, True))
    # 유출로 달라진 현재 실제량을 기준으로 잔량을 계산한다.
    assert recovery.resume_plans
    assert recovery.resume_plans[0].remaining_l == TARGET_L - current_volume_l
    assert recovery.normal_command_allowed(2.8)


def test_supply_restart_blocks_cleaning_and_requests_operator() -> None:
    """청소 시작 뒤 공급이 재개되면 단계 확인을 거부하고 HOLD로 전환한다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    run_isolation(recovery)
    request_lock(recovery)
    confirm_lock(recovery, recovery.incident_id)
    run_lock_to_cleaning(recovery)
    recovery.observe_station('A', 1.7, True, False, PARTIAL_VOLUME_L, 'N_1')
    assert not recovery.cleaning_allowed(1.7)
    assert not _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_SUCTION, True, 1.7, 1.7))
    actions = recovery.tick(1.7)
    assert recovery.mode == SafetyMode.HOLD
    assert _targets(actions, ActionKind.REQUEST_OPERATOR)
    assert not _targets(actions, ActionKind.START_CLEANING)


def test_isolation_requests_both_cutoffs_and_both_robot_stops() -> None:
    """양쪽 차단·양 로봇 취소를 요청하고 수락과 실제 정지를 구분한다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    run_isolation(recovery, lower_forks_first=True)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    # 잠금 확인 뒤 청소가 시작되고, 그 과정에 해체 요청이 없다(연결 유지).
    run_lock_to_cleaning(recovery)


def test_lock_result_gates_cleaning_until_state_agrees() -> None:
    """사건·대상 불일치 보고는 거부되고, 상태 불일치는 관측 일치까지 막는다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    run_isolation(recovery)
    # 잠금 요청 전 보고는 거부된다.
    assert not _accepted(recovery.report_valve_result(
        recovery.incident_id, 'N_1', True, 1.15))
    request_lock(recovery, 1.2)
    # 다른 사건과 다른 타깃의 보고도 거부된다.
    assert not _accepted(recovery.report_valve_result(
        recovery.incident_id + '-other', 'N_1', True, 1.3))
    assert not _accepted(recovery.report_valve_result(
        recovery.incident_id, 'N_2', True, 1.3))
    assert _accepted(recovery.report_valve_result(
        recovery.incident_id, 'N_1', True, 1.3))
    # 결과는 잠김이라 했지만 실제 관측은 열려 있다: 불일치로 청소를 못 시작한다.
    recovery.observe_valve('N_1', 1.3, False)
    assert not recovery.cleaning_allowed(1.4)
    assert not _cleaning_attempt(recovery.tick(1.4))
    # 신선한 관측이 잠김으로 일치하면 연결을 유지한 채 청소가 시작된다.
    recovery.observe_valve('N_1', 1.5, True)
    actions = recovery.tick(1.6)
    assert [action.kind for action in actions] == [ActionKind.START_CLEANING]
    assert _cleaning_attempt(actions) == [1]


def test_lock_failure_report_holds_with_operator_alarm() -> None:
    """잠금 실패 보고는 정지(HOLD)와 작업자 알림으로 이어진다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    events_before = len(recovery.events)
    assert _accepted(recovery.report_valve_result(
        recovery.incident_id, 'N_1', False, 1.3))
    recovery.tick(1.4)
    assert recovery.mode == SafetyMode.HOLD
    assert len(recovery.events) > events_before


def test_lock_stops_new_particles_and_replayed_events_stay_closed() -> None:
    """잠금 뒤 신규 감지가 멈추고 웅덩이는 유지되며, 닫힌 사건 재보고는 거부."""
    source, recovery = make_pair()
    detections = begin_detected_leak(source, recovery)
    first = detections[0]
    # 잠금 전에는 감지가 계속 발생한다(기존 웅덩이 확장).
    assert source.emit_detections(2.0)
    puddles_before = source.puddle_count
    assert puddles_before > 0
    # 하부 밸브가 실제로 잠기면 신규 파티클이 즉시 멈춘다.
    assert source.report_valve_locked('N_1', 3.0)
    assert source.valve_locked
    assert not source.emit_detections(4.0)
    assert source.puddle_count == puddles_before
    run_to_recovery(recovery, source, detections)
    # 닫힌 사건의 같은 event_id 재보고는 거부되고 사건이 다시 열리지 않는다.
    result = recovery.report_detection(first, 2.5)
    assert not _accepted(result)
    assert '종료된 사건의 중복 event_id' in _reason(result)
    assert recovery.incident_id is None
    assert recovery.mode == SafetyMode.CLEAR


def test_cleaning_follows_suction_wipe_order_before_cv_verdict() -> None:
    """청소는 흡입→닦기 확인 뒤에만 CV 판정을 받고, 순서 어긋남은 거부된다."""
    source, recovery = make_pair()
    detections = begin_detected_leak(source, recovery)
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    run_lock_to_cleaning(recovery)
    # 닦기가 흡입보다 먼저면 거부된다.
    assert not _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_WIPE, True, 1.7, 1.7))
    # 흡입 → 닦기 순서로 확인한다.
    assert _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_SUCTION, True, 1.7, 1.7))
    # 같은 시각의 닦기 확인은 새것이 아니므로 거부된다.
    assert not _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_WIPE, True, 1.7, 1.7))
    assert _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_WIPE, True, 1.8, 1.8))
    # 단계 확인이 끝나기 전의 CV 판정(닦기와 같은 시각)도 거부된다.
    assert not _accepted(recovery.report_clean_verdict(
        recovery.incident_id, 1, AreaVerdict.REMAIN, 1.8, 1.8))
    assert recovery.leak_phase == LeakPhase.CLEANING
    # 단계 확인 뒤 판정이 반영되고 재청소(2회차)가 나온다.
    assert _accepted(recovery.report_clean_verdict(
        recovery.incident_id, 1, AreaVerdict.REMAIN, 1.9, 1.9,
        remaining=(_shrunk(detections[0].regions[0]),)))
    assert _cleaning_attempt(recovery.tick(1.9)) == [2]


def test_cleaning_holds_when_observations_go_stale_mid_cleaning() -> None:
    """관측을 갱신하지 않은 채 2초를 넘기면 청소 중 격리 확인 실패로 정지다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    run_lock_to_cleaning(recovery)
    # 관측을 갱신하지 않은 채 2초를 넘기면 청소 중 격리 확인 실패로 정지된다.
    recovery.tick(5.7)
    assert recovery.mode == SafetyMode.HOLD
    assert any('청소 중 격리 확인 실패' in event for event in recovery.events)
    assert not recovery.cleaning_allowed(5.8)


def test_cleaning_accepts_steps_across_a_gap_with_refreshed_observations() -> None:
    """확인 사이 2초를 넘는 간격은 관측을 갱신하면 단계·판정이 계속 받아진다."""
    source, recovery = make_pair()
    detections = begin_detected_leak(source, recovery)
    region = detections[0].regions[0]
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    run_lock_to_cleaning(recovery)
    # 2초를 넘는 간격이 생기면 현재 정지·밸브 관측을 갱신한 뒤 단계를 확인한다.
    recovery.observe_station('A', 3.7, False, False, PARTIAL_VOLUME_L, 'N_1')
    recovery.observe_station('B', 3.7, False, False, OTHER_VOLUME_L,
                             OTHER_TANK_ID)
    recovery.observe_robot('lift', 3.7, True, False)
    recovery.observe_robot(MASTER, 3.7, True, None)
    recovery.observe_valve('N_1', 3.7, True)
    recovery.tick(3.8)
    assert recovery.mode == SafetyMode.LEAK_RESPONSE
    assert recovery.cleaning_allowed(3.8)
    assert _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_SUCTION, True, 3.9, 3.9))
    # 다시 2초 이상 간격: 갱신 뒤 닦기 확인과 CV 판정이 이어진다.
    recovery.observe_station('A', 6.0, False, False, PARTIAL_VOLUME_L, 'N_1')
    recovery.observe_station('B', 6.0, False, False, OTHER_VOLUME_L,
                             OTHER_TANK_ID)
    recovery.observe_robot('lift', 6.0, True, False)
    recovery.observe_robot(MASTER, 6.0, True, None)
    recovery.observe_valve('N_1', 6.0, True)
    recovery.tick(6.1)
    assert recovery.mode == SafetyMode.LEAK_RESPONSE
    assert _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_WIPE, True, 6.2, 6.2))
    assert _accepted(recovery.report_clean_verdict(
        recovery.incident_id, 1, AreaVerdict.REMAIN, 6.3, 6.3,
        remaining=(_shrunk(region),)))
    assert _cleaning_attempt(recovery.tick(6.4)) == [2]


def test_cleaning_passes_are_limited_to_two_and_recovery_needs_physical_state() -> None:
    """잔여 오염은 재청소 1회(총 2회)로 마무리하고, 복구는 물리 관측 뒤에만."""
    source, recovery = make_pair()
    detections = begin_detected_leak(source, recovery)
    # 잠금·해체 확인 전엔 청소가 허용되지 않는다.
    assert not recovery.cleaning_allowed(1.2)
    run_to_recovery(recovery, source, detections)


def test_unknown_verdict_and_final_failure_hold_with_operator_alarm() -> None:
    """판정 불가(UNKNOWN)와 최종 실패는 정지(HOLD)와 작업자 알림으로 끝난다."""
    for final_verdict in (AreaVerdict.UNKNOWN, AreaVerdict.REMAIN):
        source, recovery = make_pair()
        detections = begin_detected_leak(source, recovery)
        region = detections[0].regions[0]
        run_isolation(recovery)
        request_lock(recovery, 1.2)
        confirm_lock(recovery, recovery.incident_id, 1.3)
        run_lock_to_cleaning(recovery)
        events_before = len(recovery.events)
        remaining = final_verdict != AreaVerdict.UNKNOWN
        run_cleaning(recovery, recovery.incident_id, 1, final_verdict,
                     region, 1.7, 1.8, 1.9, remaining=remaining)
        if final_verdict == AreaVerdict.UNKNOWN:
            # 판정 불가는 재시도 없이 즉시 정지다.
            assert recovery.mode == SafetyMode.HOLD
        else:
            # 잔여 오염의 재청소(총 2회)에서도 잔여면 최종 실패로 정지다.
            assert _cleaning_attempt(recovery.tick(1.9)) == [2]
            run_cleaning(recovery, recovery.incident_id, 2,
                         AreaVerdict.REMAIN, region, 2.0, 2.1, 2.2)
            assert recovery.mode == SafetyMode.HOLD
        assert len(recovery.events) > events_before
        assert not recovery.cleaning_allowed(2.3)


def test_failed_clean_step_holds_the_response() -> None:
    """흡입·닦기 단계 확인 실패는 즉시 정지(HOLD)와 작업자 알림이다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    run_lock_to_cleaning(recovery)
    events_before = len(recovery.events)
    assert _accepted(recovery.report_clean_step(
        recovery.incident_id, 1, CLEAN_STEP_SUCTION, False, 1.7, 1.7))
    assert recovery.mode == SafetyMode.HOLD
    assert len(recovery.events) > events_before
    assert not recovery.cleaning_allowed(1.8)


def test_cleaning_result_for_another_incident_or_attempt_is_ignored() -> None:
    """다른 사건 ID와 지나간 시도의 보고는 반영되지 않는다."""
    source, recovery = make_pair()
    detections = begin_detected_leak(source, recovery)
    region = detections[0].regions[0]
    run_isolation(recovery)
    request_lock(recovery, 1.2)
    confirm_lock(recovery, recovery.incident_id, 1.3)
    run_lock_to_cleaning(recovery)
    # 다른 사건 ID의 단계 확인과 판정은 무시된다.
    assert not _accepted(recovery.report_clean_step(
        recovery.incident_id + '-other', 1, CLEAN_STEP_SUCTION, True,
        1.7, 1.7))
    recovery.report_clean_verdict(
        recovery.incident_id + '-other', 1, AreaVerdict.CLEAN, 1.7, 1.7)
    # 지나간 시도(2)의 보고도 무시된다.
    assert not _accepted(recovery.report_clean_step(
        recovery.incident_id, 2, CLEAN_STEP_SUCTION, True, 1.7, 1.7))
    # 시도 1의 흡입→닦기→판정이 그대로 유효하다.
    run_cleaning(recovery, recovery.incident_id, 1, AreaVerdict.REMAIN,
                 region, 1.7, 1.8, 1.9)
    assert _cleaning_attempt(recovery.tick(1.9)) == [2]
    run_cleaning(recovery, recovery.incident_id, 2, AreaVerdict.CLEAN,
                 region, 2.0, 2.1, 2.2, remaining=False)
    assert recovery.leak_phase == LeakPhase.DONE


def test_stale_observations_are_rejected_and_do_not_confirm_isolation() -> None:
    """오래된 관측은 거부되고 격리 확인에 쓰이지 않는다."""
    source, recovery = make_pair()
    begin_detected_leak(source, recovery)
    assert not recovery.observe_station('A', -5.0, False, True,
                                        PARTIAL_VOLUME_L, 'N_1')
    assert not recovery.observe_robot('lift', -5.0, True, False)
    assert not recovery.observe_valve('N_1', -5.0, True)
    run_isolation(recovery)
    request_lock(recovery, 1.2)
