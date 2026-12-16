"""
3단계 모의 주입 인터록 시험.

작업자1(OpenCode 1)의 모의 모델 `solvent.facility.mock_fill_interlock.
FillInterlock`을 기존 MockFacility 위에서 검증한다. 이 시험은 인터록 순서와
반환 정책만 보고, 기존 시험의 원시 동작은 다시 검증하지 않는다. 기대치는
검토 확정 기준(2026-12-15 리뷰)을 따른다.

## 검증 조건 (리뷰 확정 기준)

1. 개시 순서 인터록: 신선한(fresh) 지게차 확정 이탈 확인 → 배관 연결 → 상부
   개방 → (개방보다 뒤인) 신선한 마스터 이탈 확인 → 주입. 연결은 이탈을
   점검하고, 연결 뒤 단계는 각자의 확인(상부 개방, 마스터 이탈)을 점검한다.
   확인 신호는 작업장별 사건 순서(단조 시각)로만 받으므로 관측 사이에
   신선도 안에서 양의 시각 간격을 둔다.
2. 목표량 자체 정지: 시설이 900 L에 도달하면 스스로 정지(FILL_COMPLETE)한다.
   시간을 완료 조건으로 쓰지 않고 상태로 판정한다.
3. 반환 정책(리뷰 기준): 마스터 반환은 FILL_ACTIVE에서만 가능하다. 배관이
   연결돼 있으면 반환 거부 여부와 무관하게 held에는 항상 시설·IBC가 있고,
   해체가 확인되면 비운다. 반환은 상태 판정일 뿐 런타임 예약 논리를
   바꾸지 않는다.
4. 실행 전환: 배관이 연결돼 있는 동안 start_run으로 다른 실행으로 전환하는
   것은 거부된다.
5. 해체·반출 차단: 오래된(stale) 확인, 다른 실행·다른 대상의 신호, 정지 요청
   실패, 정지 확인 전(STOPPING), 상부 밸브 닫힘(CLOSED) 미관측, 앞
   작업/IBC 확인의 재사용으로는 배관 해체와 IBC 반출을 진행하지 않는다.
   stale 시험은 과거 상부 개방·과거 마스터 이탈이 begin_supply에서 거부되는
   것으로 확인한다.

## 중복 배제 (기존 커버리지 경계)

- MockFacility 원시 동작(연결·해체 검증, 주입 중 해체 거부, 목표량 도달,
  밸브는 주입 중에만 OPEN, 차단 접수와 정지 확인 구분, A·B 독립):
  test_facility_mock.py가 검증한다.
- ReservationBook 원시 동작: test_task_reservations.py가 검증한다.
- 8기 순환·병행 배정·단건 시험·이력 저장: test_ibc8_system_integration.py가
  검증한다.

## 경계와 한계

- 이 모형은 검증 시험 전용이고 실제 밸브·로봇을 움직이지 않는다. 현재 ROS
  상부 밸브·이탈 확인 인터페이스(/valve_states 등)는 확정 전이므로 이 시험의
  통과를 실제 연동(ROS·Isaac·실물) 성공 판정으로 쓰지 않는다.
- 리뷰 기준(반환은 FILL_ACTIVE에서만, 연결 중 held 항상 유지, 연결 중
  start_run 거부)은 구현자 모듈에 반영됐고 이 시험 7건이 그 모형과 통과한다.
- 시험 실행은 작업자1 패키지를 PYTHONPATH로 두고 원본을 수정하지 않는다.
  최종 실행은 통합 폴더에서 Codex가 양쪽 파일을 함께 실행한다.
"""

from solvent.facility.mock_facility import (
    FILL_ACTIVE,
    FILL_COMPLETE,
    FILL_STOPPING,
    MockFacility,
    VALVE_CLOSED,
)
from solvent.facility.mock_fill_interlock import FillInterlock
from solvent.task_manager.normal_scheduler import MASTER
from solvent.task_manager.reservations import Resource, ResourceKind

# 관측 신선도 기준은 구현자 기본값(확인 2.0s, 미래 허용 0.5s)을 그대로 쓴다.
# 확인 신호는 작업장별 단조 시각으로만 받으므로 연속 관측 사이에 신선도 안에서
# 양의 시각 간격을 둔다.
STALE_OFFSET_SEC = -2.1
FUTURE_OFFSET_SEC = 0.6
TICK_SEC = 0.1
TARGET_L = 900.0
# 연결돼 있는 동안 항상 유지돼야 할 자원(리뷰 기준).
HELD_WHILE_CONNECTED = (Resource(ResourceKind.STATION, 'A'),
                        Resource(ResourceKind.IBC, 'N_1'))


def make_interlock(run_id: str = 'r1'
                   ) -> tuple[FillInterlock, MockFacility]:
    """빈 시설에 N_1을 A에 놓은 뒤 인터록과 시설을 만든다."""
    facility = MockFacility()
    assert facility.register_tank('N_1').success
    assert facility.move_tank('N_1', 'A').success
    return FillInterlock(facility=facility, run_id=run_id), facility


def start_supply(interlock: FillInterlock, facility: MockFacility,
                 tank_id: str = 'N_1', station_id: str = 'A',
                 run_id: str = 'r1') -> None:
    """개시 순서 전체(이탈→연결→개방→이탈)를 통과해 주입을 시작한다."""
    assert interlock.confirm_lift_departed(station_id,
                                           facility.now_sec, run_id).success
    assert interlock.connect(station_id, tank_id, run_id).success
    interlock.advance(TICK_SEC)
    assert interlock.open_upper_valve(station_id, tank_id,
                                      facility.now_sec, run_id).success
    interlock.advance(TICK_SEC)
    assert interlock.confirm_master_departed(station_id,
                                             facility.now_sec, run_id).success
    interlock.advance(TICK_SEC)
    assert interlock.begin_supply(station_id, tank_id, TARGET_L, run_id).success
    assert facility.query_station(station_id).fill_state == FILL_ACTIVE


def run_to_target(interlock: FillInterlock,
                  facility: MockFacility) -> None:
    """주입을 목표량까지 진행해 시설 자체 정지(FILL_COMPLETE)를 확인한다."""
    for _ in range(9):
        interlock.advance(10.0)
        if facility.query_station('A').fill_state == FILL_COMPLETE:
            break
    status = facility.query_station('A')
    assert status.fill_state == FILL_COMPLETE
    assert status.volume_l == TARGET_L
    assert status.valve_state == VALVE_CLOSED


def test_each_gate_refuses_until_its_fresh_preceding_signal() -> None:
    """선행 신호가 없으면 연결·개방·주입이 순서대로 거부된다."""
    interlock, facility = make_interlock()
    now = facility.now_sec
    # 이탈 확인 전: 연결과 상부 개방 모두 거부.
    assert not interlock.connect('A', 'N_1', 'r1').success
    assert not interlock.open_upper_valve('A', 'N_1', now, 'r1').success
    assert not interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success
    # 신선한 지게차 이탈 확인 → 연결 확인.
    assert interlock.confirm_lift_departed('A', now, 'r1').success
    assert interlock.connect('A', 'N_1', 'r1').success
    # 연결돼 있으면 반환 거부여도 held에는 시설·IBC가 항상 있다(리뷰 기준).
    policy = interlock.master_release('A')
    assert policy.releasable is None
    assert policy.held == HELD_WHILE_CONNECTED
    # 연결 뒤 다음 단계는 자신의 확인(상부 개방)을 점검한다.
    interlock.advance(TICK_SEC)
    assert interlock.open_upper_valve('A', 'N_1',
                                      facility.now_sec, 'r1').success
    assert not interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.confirm_master_departed('A', facility.now_sec, 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success
    assert facility.query_station('A').fill_state == FILL_ACTIVE
    # FILL_ACTIVE에서는 마스터 반환 판정이 나오고 held는 그대로 유지된다.
    policy = interlock.master_release('A')
    assert policy.releasable == Resource(ResourceKind.ROBOT, MASTER)
    assert policy.held == HELD_WHILE_CONNECTED


def test_master_release_only_during_fill_active_and_held_until_disconnect() -> None:
    """반환은 FILL_ACTIVE에서만 가능하고, 연결 중 held는 항상 유지된다."""
    interlock, facility = make_interlock()
    start_supply(interlock, facility)
    # 주입(FILL_ACTIVE) 중: 개방·이탈 확인이 신선하면 반환 판정이 나온다.
    policy = interlock.master_release('A')
    assert policy.releasable == Resource(ResourceKind.ROBOT, MASTER)
    assert policy.held == HELD_WHILE_CONNECTED
    # 목표량 도달로 시설이 스스로 정지한다(상태 판정).
    run_to_target(interlock, facility)
    assert interlock.state('A').supply_finished_at_target
    assert not interlock.state('A').removal_allowed
    # FILL_ACTIVE가 아니면 반환 판정이 나오지 않는다. 확인을 새로 해도 같다.
    interlock.advance(TICK_SEC)
    assert interlock.open_upper_valve('A', 'N_1',
                                      facility.now_sec, 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.confirm_master_departed('A', facility.now_sec, 'r1').success
    policy = interlock.master_release('A')
    assert policy.releasable is None
    assert policy.held == HELD_WHILE_CONNECTED
    # 닫힘 확인 전 해체 금지, 해체 확인 전 반출 금지. held는 유지된다.
    assert not interlock.disconnect('A', 'r1').success
    assert not interlock.remove_tank('N_1', 'N_1', 'r1').success
    assert interlock.master_release('A').held == HELD_WHILE_CONNECTED
    interlock.advance(TICK_SEC)
    assert interlock.close_upper_valve('A', 'N_1', facility.now_sec, 'r1').success
    assert interlock.disconnect('A', 'r1').success
    assert facility.query_station('A').tank_id is None
    # 해체로 작업이 끝났다: held가 비고, 반출이 가능하다.
    assert interlock.master_release('A').held == ()
    assert interlock.state('A').removal_allowed
    assert interlock.remove_tank('N_1', 'N_1', 'r1').success
    assert facility.query_tank('N_1').location_id == 'N_1'


def test_stale_or_future_signals_do_not_authorize_supply() -> None:
    """오래되거나 미래인 확인은 연결과 주입을 개시하지 못한다."""
    interlock, facility = make_interlock()
    now = facility.now_sec
    assert not interlock.confirm_lift_departed('A', now + STALE_OFFSET_SEC,
                                               'r1').success
    assert not interlock.connect('A', 'N_1', 'r1').success
    assert not interlock.confirm_lift_departed('A', now + FUTURE_OFFSET_SEC,
                                               'r1').success
    assert not interlock.connect('A', 'N_1', 'r1').success
    # 신선한 확인이 오면 연결이 진행된다.
    assert interlock.confirm_lift_departed('A', now, 'r1').success
    assert interlock.connect('A', 'N_1', 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.open_upper_valve('A', 'N_1',
                                      facility.now_sec, 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.confirm_master_departed('A', facility.now_sec, 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success
    assert facility.query_station('A').fill_state == FILL_ACTIVE
    # 과거(유효기간 초과) 확인 뒤에는 주입을 다시 시작할 수 없다: 개방과
    # 이탈 확인이 모두 오래됐다.
    assert interlock.abort_supply('A', '시험 정지', 'r1').success
    assert interlock.advance(TICK_SEC).success
    interlock.advance(3.0)
    assert not interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success
    # 개방 확인을 새로 해도 이탈 확인이 이미 오래됐으면 거부된다.
    assert interlock.open_upper_valve('A', 'N_1',
                                      facility.now_sec, 'r1').success
    assert not interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success
    # 개방보다 뒤인 신선한 이탈 확인이 오면 주입이 시작된다.
    interlock.advance(TICK_SEC)
    assert interlock.confirm_master_departed('A', facility.now_sec, 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.begin_supply('A', 'N_1', TARGET_L, 'r1').success


def test_other_run_and_other_target_signals_are_not_reused() -> None:
    """다른 실행·다른 작업장·다른 IBC의 신호는 이 작업에 쓰이지 않는다."""
    interlock, facility = make_interlock()
    now = facility.now_sec
    # 다른 실행의 이탈 확인은 거부되고 연결도 허용하지 않는다.
    assert not interlock.confirm_lift_departed('A', now, 'other-run').success
    assert not interlock.connect('A', 'N_1', 'other-run').success
    # 다른 작업장(B)의 이탈 확인은 A 연결에 쓰이지 않는다.
    assert interlock.confirm_lift_departed('B', now, 'r1').success
    assert not interlock.connect('A', 'N_1', 'r1').success
    assert interlock.confirm_lift_departed('A', now, 'r1').success
    assert interlock.connect('A', 'N_1', 'r1').success
    interlock.advance(TICK_SEC)
    # 상부 밸브 확인도 대상이 다르면(다른 IBC) 구분해 거부한다.
    assert interlock.open_upper_valve('A', 'N_1',
                                      facility.now_sec, 'r1').success
    assert not interlock.close_upper_valve('A', 'N_2',
                                           facility.now_sec, 'r1').success


def test_run_switch_is_refused_while_a_pipe_is_connected() -> None:
    """배관이 연결된 동안은 다른 실행으로 전환할 수 없다(리뷰 기준)."""
    interlock, facility = make_interlock()
    start_supply(interlock, facility)
    assert not interlock.start_run('r2')
    assert interlock.run_id == 'r1'
    # 작업을 끝낸 뒤에는 전환이 가능하고, 이전 실행의 신호는 더 이상 못 받는다.
    run_to_target(interlock, facility)
    interlock.advance(TICK_SEC)
    assert interlock.close_upper_valve('A', 'N_1', facility.now_sec, 'r1').success
    assert interlock.disconnect('A', 'r1').success
    assert interlock.start_run('r2')
    assert interlock.run_id == 'r2'
    assert not interlock.confirm_lift_departed('A', facility.now_sec,
                                               'r1').success
    assert interlock.confirm_lift_departed('A', facility.now_sec, 'r2').success


def test_stop_request_or_confirmation_failure_keeps_disconnect_blocked() -> None:
    """정지 요청 실패와 정지 확인 실패(지연) 모두 해체를 막는다."""
    interlock, facility = make_interlock()
    start_supply(interlock, facility)
    # 정지 요청 실패: 사유 없는 요청은 거부되고 공급은 그대로, 해체도 막힌다.
    assert not interlock.abort_supply('A', '', 'r1').success
    assert facility.query_station('A').fill_state == FILL_ACTIVE
    assert not interlock.disconnect('A', 'r1').success
    # 정지 요청은 접수되지만 확인되기 전(STOPPING)엔 해체가 막힌다.
    assert interlock.abort_supply('A', '시험 차단', 'r1').success
    assert facility.query_station('A').fill_state == FILL_STOPPING
    assert not interlock.disconnect('A', 'r1').success
    # 정지가 확인되지 않은 상태에서 밸브를 닫아도 해체는 여전히 막힌다.
    assert interlock.close_upper_valve('A', 'N_1', facility.now_sec, 'r1').success
    assert not interlock.disconnect('A', 'r1').success
    # 정지가 관측으로 확인된 뒤에야 해체가 진행된다.
    assert interlock.advance(TICK_SEC).success
    assert facility.query_station('A').fill_state != FILL_ACTIVE
    assert interlock.disconnect('A', 'r1').success
    assert facility.query_station('A').tank_id is None


def test_previous_task_confirmation_is_not_reused_for_the_next_tank() -> None:
    """앞 작업의 이탈·마스터 확인이 다음 IBC에 그대로 적용되지 않는다."""
    interlock, facility = make_interlock()
    start_supply(interlock, facility)
    run_to_target(interlock, facility)
    interlock.advance(TICK_SEC)
    assert interlock.close_upper_valve('A', 'N_1', facility.now_sec, 'r1').success
    assert interlock.disconnect('A', 'r1').success
    assert interlock.remove_tank('N_1', 'N_1', 'r1').success
    interlock.advance(TICK_SEC)
    # 같은 작업장에 다음 IBC가 놓인다.
    assert facility.register_tank('N_3').success
    assert facility.move_tank('N_3', 'A').success
    # 앞 작업에서 확인된 이탈·밸브 관측은 재사용되지 않는다.
    assert not interlock.connect('A', 'N_3', 'r1').success
    assert not interlock.open_upper_valve('A', 'N_3',
                                          facility.now_sec, 'r1').success
    # 새로운 신선한 이탈 확인이 오면 다음 작업이 진행된다.
    assert interlock.confirm_lift_departed('A', facility.now_sec, 'r1').success
    assert interlock.connect('A', 'N_3', 'r1').success
    interlock.advance(TICK_SEC)
    assert interlock.open_upper_valve('A', 'N_3',
                                      facility.now_sec, 'r1').success
