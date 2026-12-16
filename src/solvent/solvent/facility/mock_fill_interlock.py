"""
정상 운영 주입 인터락 검증 모형 (순수 Python, ROS 비의존).

기존 MockFacility를 그대로 재사용해 위임하고, 시설·로봇이 아직 주고받지
않는 확인 신호만 추가로 모형화한다.

- 지게차 '확정 이탈' 피드백: 배관 연결(connect)은 이탈 확인 뒤에만 허용한다.
- IBC 상부(입구) 밸브 개방·폐쇄 확인: 공급 시작은 연결 + 상부 밸브 OPEN +
  마스터 이탈이 모두 확인된 뒤에만 허용한다. 마스터 이탈이 상부 밸브 개방보다
  먼저면 순서 어긋남으로 거부한다.
- 시설 자체 정지: 주입은 목표량에 도달하면 시설이 스스로 멈춘다(FILL_COMPLETE).
  시간이 지났다는 이유만으로 완료로 바꾸는 방법은 이 모형에 없다.
- 해체 질서: 상부 밸브 폐쇄 확인 전에는 해체(disconnect)를, 해체 전에는
  반출(remove_tank)을 거부한다.
- 관측 재사용 차단: 확인 신호는 작업장별 사건 순서(단조 시각)로만 받는다.
  늦은 응답, 해체 전 이전 작업의 관측, 다른 실행(run)의 관측은 거부한다.
  해체가 끝나면 작업장 관측을 모두 지우고, 그 시각보다 오래된 관측은
  늦은 응답이 되므로 새 작업 초기화에 재사용될 수 없다. 확인 순서도
  지킨다: 상부 밸브 개방은 연결 확인 뒤, 마스터 이탈은 상부 밸브 개방 뒤다.
- '마스터 예약만 해제' 정책: master_release()가 상태 판정으로만 표현한다.
  배관이 연결된 작업장·IBC는 게이트 실패와 관계없이 항상 유지 대상이고,
  마스터 예약은 주입이 실제로 진행 중일 때만 해제 가능하다고 본다.
  런타임(NormalController·ReservationBook)의 예약·반납 논리는 바꾸지 않는다.
- 실행 전환 차단: 배관이 연결돼 있거나 공급이 흐르는 작업장이 있으면
  start_run()으로 다른 실행을 시작할 수 없다. 진행 중인 시설 상태를
  다른 실행이 이어받지 못하게 하기 위해서다.
- 실패 숨김 금지: 공급 정지 요청·정지 관측이 실패하면 그대로 실패로
  돌려주고, advance()는 dt를 먼저 검증해 잘못된 값으로 상태를 바꾸지 않는다.

격리: 이 모듈은 기존 노드·코어·launch가 import하지 않는다(검증 시험 전용).
실제 밸브·로봇을 움직이지 않고 ROS 의존이 없다. 이 모형의 통과를 실제
연동(ROS·Isaac·실물)의 성공 판정으로 써서는 안 된다. 시각은 모두
MockFacility의 가상 시계(facility.now_sec) 기준 초, 양은 L다.
"""

from dataclasses import dataclass
from math import isfinite
from typing import Optional

from .mock_facility import (
    CODE_INVALID_INPUT,
    CODE_NOT_CONNECTED,
    CODE_OK,
    CODE_STOP_REQUESTED,
    CODE_TANK_CONNECTED,
    CODE_TANK_MISMATCH,
    CODE_UNKNOWN_STATION,
    CODE_UNKNOWN_TANK,
    FacilityResult,
    FILL_ACTIVE,
    FILL_COMPLETE,
    FLOWING_STATES,
    MockFacility,
    PIPE_DISCONNECTED,
    StationStatus,
    VALVE_CLOSED,
    VALVE_OPEN,
)
from ..task_manager.normal_scheduler import MASTER
from ..task_manager.reservations import Resource, ResourceKind

# 이 모형이 새로 정의하는 거부 코드. 그 외 시설 코드(STATION_BUSY,
# TANK_NOT_AT_STATION, LOCATION_OCCUPIED, TARGET_REACHED, INVALID_INPUT,
# TANK_MISMATCH: 공급 시작 대상 불일치)는 MockFacility의 것을 그대로 돌려준다.
# 상부 밸브 확인의 대상 불일치는 CODE_TARGET_MISMATCH로 구분해 돌려준다.
CODE_STALE_CONFIRM = 'STALE_CONFIRM'
CODE_LIFT_PRESENT = 'LIFT_PRESENT'
CODE_UPPER_CLOSED = 'UPPER_VALVE_CLOSED'
CODE_MASTER_PRESENT = 'MASTER_PRESENT'
CODE_UPPER_OPEN = 'UPPER_VALVE_OPEN'
CODE_RUN_MISMATCH = 'RUN_MISMATCH'
CODE_LATE_CONFIRM = 'LATE_CONFIRM'
CODE_OUT_OF_ORDER = 'OUT_OF_ORDER'
CODE_TARGET_MISMATCH = 'TARGET_MISMATCH'


@dataclass(frozen=True)
class InterlockStationState:
    """한 작업장의 인터락 상태 스냅숏(판정 전용). 시각은 초다."""

    station_id: str
    run_id: str
    stamp_sec: float
    lift_departed: bool
    master_departed: bool
    upper_valve: str          # 'OPEN'/'CLOSED', 미확인이면 ''
    upper_valve_fresh: bool
    connected_tank_id: str
    fill_state: str
    supply_finished_at_target: bool
    removal_allowed: bool


@dataclass(frozen=True)
class ReleasePolicy:
    """
    '마스터 예약만 해제' 정책의 상태 판정 결과.

    releasable은 해제 가능한 마스터 로봇 자원이고, held는 해체 확인 전까지
    유지해야 할 작업장·IBC 자원이다. 런타임 예약 논리는 바꾸지 않는다.
    """

    releasable: Optional[Resource]
    held: tuple[Resource, ...]
    reason: str


@dataclass
class _StationGate:
    """작업장별 확인 신호 기록. 마지막 사건 시각보다 오래된 관측은 받지 않는다."""

    last_event_sec: float = float('-inf')
    connected_sec: Optional[float] = None    # 이번 작업의 배관 연결 시각
    lift_present: Optional[bool] = None      # None=미확인, True=작업장에 있음
    lift_event_sec: Optional[float] = None
    master_present: Optional[bool] = None
    master_event_sec: Optional[float] = None
    upper_valve: Optional[str] = None        # None=미확인, 'OPEN'/'CLOSED'
    upper_valve_sec: Optional[float] = None
    stop_pending: bool = False

    def reset(self, floor_sec: float) -> None:
        """한 작업을 끝내고 관측을 모두 지운다. floor_sec 전 관측은 늦은 응답이 된다."""
        self.last_event_sec = floor_sec
        self.connected_sec = None
        self.lift_present = None
        self.lift_event_sec = None
        self.master_present = None
        self.master_event_sec = None
        self.upper_valve = None
        self.upper_valve_sec = None
        self.stop_pending = False


def _ok(message: str) -> FacilityResult:
    return FacilityResult(True, CODE_OK, message)


def _fail(code: str, message: str) -> FacilityResult:
    return FacilityResult(False, code, message)


class FillInterlock:
    """정상 운영 주입 인터락의 검증용 모형. MockFacility에 위임해 상태를 진행한다."""

    def __init__(
        self, facility: Optional[MockFacility] = None, run_id: str = '',
        confirmation_max_age_sec: float = 2.0,
        future_tolerance_sec: float = 0.5,
    ) -> None:
        """
        모형을 만든다. 시각·신선도 단위는 모두 초다.

        :param facility: 재사용할 시설 모형. None이면 기본 A/B로 새로 만든다.
        :param run_id: 활성 실행 ID. 요청의 run_id와 같아야 반영한다.
        :param confirmation_max_age_sec: 확인 신호 유효 기간.
        :param future_tolerance_sec: 이보다 앞선(미래) 시각은 허용하지 않는다.
        """
        for seconds in (confirmation_max_age_sec, future_tolerance_sec):
            if not isfinite(seconds) or seconds <= 0:
                raise ValueError('신선도 기한은 양의 유한값이어야 합니다.')
        self.facility = MockFacility() if facility is None else facility
        self.run_id = run_id
        self._max_age_sec = float(confirmation_max_age_sec)
        self._future_tol_sec = float(future_tolerance_sec)
        self._gates: dict[str, _StationGate] = {}
        # 이 모형이 확인한 작업장 ID. 실행 전환 허용 여부 판정에 쓴다.
        self._station_ids: set[str] = set()

    # ---- 실행 전환 ------------------------------------------------------------
    def start_run(self, run_id: str) -> bool:
        """
        활성 실행을 바꾼다. 바뀌면 모든 작업장 관측을 지워 재사용을 막는다.

        배관이 연결돼 있거나 공급이 흐르는 작업장이 하나라도 있으면 거부한다.
        진행 중인 시설 상태를 다른 실행이 이어받지 못하게 하기 위해서다.
        같은 실행을 다시 지정하는 것은 항상 받는다.
        """
        if not isinstance(run_id, str) or not run_id.strip():
            return False
        if run_id == self.run_id:
            return True
        for station_id in sorted(self._station_ids):
            status = self.facility.query_station(station_id)
            busy = (status.tank_id is not None
                    or status.fill_state in FLOWING_STATES)
            if busy:
                return False
        self.run_id = run_id
        self._gates.clear()
        return True

    # ---- 확인 신호 입력 --------------------------------------------------------
    def confirm_lift_departed(
        self, station_id: str, stamp_sec: float, run_id: str,
    ) -> FacilityResult:
        """지게차 확정 이탈 확인. 연결 허용의 전제다."""
        gate, refusal = self._gate_for_event(station_id, stamp_sec, run_id)
        if refusal is not None:
            return refusal
        gate.last_event_sec = stamp_sec
        gate.lift_present = False
        gate.lift_event_sec = stamp_sec
        return _ok(f'[{station_id}] 지게차 확정 이탈 확인({stamp_sec:.3f}s)')

    def report_lift_arrived(
        self, station_id: str, stamp_sec: float, run_id: str,
    ) -> FacilityResult:
        """지게차가 작업장에 들어왔다. 이탈 확인을 무효화한다."""
        gate, refusal = self._gate_for_event(station_id, stamp_sec, run_id)
        if refusal is not None:
            return refusal
        gate.last_event_sec = stamp_sec
        gate.lift_present = True
        gate.lift_event_sec = stamp_sec
        return _ok(f'[{station_id}] 지게차 작업장 도착({stamp_sec:.3f}s)')

    def confirm_master_departed(
        self, station_id: str, stamp_sec: float, run_id: str,
    ) -> FacilityResult:
        """마스터 로봇 이탈 확인. 공급 허용의 전제다."""
        gate, refusal = self._gate_for_event(station_id, stamp_sec, run_id)
        if refusal is not None:
            return refusal
        gate.last_event_sec = stamp_sec
        gate.master_present = False
        gate.master_event_sec = stamp_sec
        return _ok(f'[{station_id}] 마스터 이탈 확인({stamp_sec:.3f}s)')

    def report_master_arrived(
        self, station_id: str, stamp_sec: float, run_id: str,
    ) -> FacilityResult:
        """마스터 로봇이 작업장에 들어왔다. 이탈 확인을 무효화한다."""
        gate, refusal = self._gate_for_event(station_id, stamp_sec, run_id)
        if refusal is not None:
            return refusal
        gate.last_event_sec = stamp_sec
        gate.master_present = True
        gate.master_event_sec = stamp_sec
        return _ok(f'[{station_id}] 마스터 작업장 도착({stamp_sec:.3f}s)')

    def open_upper_valve(
        self, station_id: str, tank_id: str, stamp_sec: float, run_id: str,
    ) -> FacilityResult:
        """연결된 IBC의 상부 밸브 개방 확인을 기록한다."""
        status, refusal = self._known_station(station_id, run_id)
        if refusal is not None:
            return refusal
        refusal = self._valve_target_refusal(status, tank_id)
        if refusal is not None:
            return refusal
        gate, refusal = self._gate_for_event(station_id, stamp_sec, run_id)
        if refusal is not None:
            return refusal
        gate.last_event_sec = stamp_sec
        gate.upper_valve = VALVE_OPEN
        gate.upper_valve_sec = stamp_sec
        return _ok(f'[{station_id}][tank={tank_id}] 상부 밸브 개방 확인'
                   f'({stamp_sec:.3f}s)')

    def close_upper_valve(
        self, station_id: str, tank_id: str, stamp_sec: float, run_id: str,
    ) -> FacilityResult:
        """연결된 IBC의 상부 밸브 폐쇄 확인. 주입 중이면 공급 정지를 먼저 요청한다."""
        status, refusal = self._known_station(station_id, run_id)
        if refusal is not None:
            return refusal
        refusal = self._valve_target_refusal(status, tank_id)
        if refusal is not None:
            return refusal
        gate, refusal = self._gate_for_event(station_id, stamp_sec, run_id)
        if refusal is not None:
            return refusal
        if status.fill_state in FLOWING_STATES:
            stopped = self.facility.request_stop(station_id, '상부 밸브 폐쇄(실패 안전)')
            if not stopped.success:
                # 정지 요청 실패를 폐쇄 성공으로 감추지 않는다.
                return stopped
            gate.stop_pending = True
        gate.last_event_sec = stamp_sec
        gate.upper_valve = VALVE_CLOSED
        gate.upper_valve_sec = stamp_sec
        return _ok(f'[{station_id}][tank={tank_id}] 상부 밸브 폐쇄 확인'
                   f'({stamp_sec:.3f}s)')

    # ---- 인터락이 지키는 시설 작업 ----------------------------------------------
    def connect(
        self, station_id: str, tank_id: str, run_id: str,
    ) -> FacilityResult:
        """배관 연결. 지게차 확정 이탈이 신선하게 확인돼야 한다."""
        status, refusal = self._known_station(station_id, run_id)
        if refusal is not None:
            return refusal
        if not self._tank_known(tank_id):
            return _fail(CODE_UNKNOWN_TANK, f'[tank={tank_id}] unknown')
        gate = self._gates.get(station_id)
        if gate is None or gate.lift_present is not False:
            return _fail(
                CODE_LIFT_PRESENT,
                f'[{station_id}] 지게차 확정 이탈이 확인되지 않았습니다.')
        if self._stamp_error(gate.lift_event_sec, self.facility.now_sec):
            return _fail(
                CODE_STALE_CONFIRM,
                f'[{station_id}] 지게차 이탈 확인이 유효 기간을 넘었습니다.')
        result = self.facility.connect_pipe(station_id, tank_id)
        if result.success:
            gate.connected_sec = self.facility.now_sec
        return result

    def begin_supply(
        self, station_id: str, tank_id: str, target_l: float, run_id: str,
    ) -> FacilityResult:
        """공급 시작. 연결·상부 밸브 OPEN·마스터 이탈(밸브 이후)이 확인돼야 한다."""
        status, refusal = self._connected_station(station_id, tank_id, run_id)
        if refusal is not None:
            return refusal
        gate = self._gates.get(station_id)
        if gate is None or gate.upper_valve != VALVE_OPEN:
            return _fail(
                CODE_UPPER_CLOSED,
                f'[{station_id}] IBC 상부 밸브 개방이 확인되지 않았습니다.')
        if self._stamp_error(gate.upper_valve_sec, self.facility.now_sec):
            return _fail(
                CODE_STALE_CONFIRM,
                f'[{station_id}] 상부 밸브 개방 확인이 유효 기간을 넘었습니다.')
        if gate.master_present is not False:
            return _fail(
                CODE_MASTER_PRESENT,
                f'[{station_id}] 마스터 이탈이 확인되지 않았습니다.')
        if self._stamp_error(gate.master_event_sec, self.facility.now_sec):
            return _fail(
                CODE_STALE_CONFIRM,
                f'[{station_id}] 마스터 이탈 확인이 유효 기간을 넘었습니다.')
        if gate.connected_sec is None:
            return _fail(
                CODE_OUT_OF_ORDER,
                f'[{station_id}] 배관 연결이 이 모형을 거치지 않았습니다.')
        if gate.upper_valve_sec <= gate.connected_sec:
            return _fail(
                CODE_OUT_OF_ORDER,
                f'[{station_id}] 상부 밸브 개방({gate.upper_valve_sec:.3f}s)이 '
                f'배관 연결({gate.connected_sec:.3f}s)보다 먼저입니다.')
        if gate.master_event_sec <= gate.upper_valve_sec:
            return _fail(
                CODE_OUT_OF_ORDER,
                f'[{station_id}] 마스터 이탈({gate.master_event_sec:.3f}s)이 '
                f'상부 밸브 개방({gate.upper_valve_sec:.3f}s)보다 먼저입니다.')
        result = self.facility.begin_fill(station_id, tank_id, target_l)
        return result

    def disconnect(self, station_id: str, run_id: str) -> FacilityResult:
        """배관 해체. 상부 밸브 폐쇄가 신선하게 확인돼야 하고 공급이 멈춰야 한다."""
        status, refusal = self._known_station(station_id, run_id)
        if refusal is not None:
            return refusal
        gate = self._gates.get(station_id)
        if gate is None or gate.upper_valve != VALVE_CLOSED:
            return _fail(
                CODE_UPPER_OPEN,
                f'[{station_id}] IBC 상부 밸브 폐쇄가 확인되지 않았습니다.')
        if self._stamp_error(gate.upper_valve_sec, self.facility.now_sec):
            return _fail(
                CODE_STALE_CONFIRM,
                f'[{station_id}] 상부 밸브 폐쇄 확인이 유효 기간을 넘었습니다.')
        result = self.facility.disconnect_pipe(station_id)
        if result.success:
            # 해체로 한 작업을 끝낸다. 관측을 지우고 바닥 시각을 올려,
            # 이전 작업의 이탈·밸브 관측이 새 작업에 재사용되지 않게 한다.
            # 바닥은 이미 쌓인 사건 시각보다 낮아지지 않게 한다.
            gate.reset(max(gate.last_event_sec, self.facility.now_sec))
        return result

    def remove_tank(
        self, tank_id: str, location_id: str, run_id: str,
    ) -> FacilityResult:
        """IBC 반출. 해체(배관 분리) 전에는 거부한다."""
        refusal = self._run_refusal(run_id)
        if refusal is not None:
            return refusal
        movable = self.facility.can_move_tank(tank_id)
        if not movable.success:
            if movable.code == CODE_UNKNOWN_TANK:
                return movable
            return _fail(
                CODE_TANK_CONNECTED,
                f'[tank={tank_id}] 해체 전에는 반출할 수 없습니다: {movable.message}')
        previous = self.facility.query_tank(tank_id).location_id
        result = self.facility.move_tank(tank_id, location_id)
        if result.success and previous and self._station_exists(previous):
            # 작업장에서 나갈 때만 그 작업장의 사건 바닥을 올린다. 저장 칸은
            # 인터락 게이트 대상이 아니다.
            self._raise_floor(previous, self.facility.now_sec)
        return result

    def abort_supply(
        self, station_id: str, reason: str, run_id: str,
    ) -> FacilityResult:
        """공급 중단 요청(실패 처리). 정지 확인은 advance()에서 관측된다."""
        status, refusal = self._known_station(station_id, run_id)
        if refusal is not None:
            return refusal
        result = self.facility.request_stop(station_id, reason)
        if result.code == CODE_STOP_REQUESTED:
            gate = self._gates.setdefault(station_id, _StationGate())
            gate.stop_pending = True
        return result

    def advance(self, dt_sec: float) -> FacilityResult:
        """
        시간을 진행한다. 정지 대기 중인 공급은 실제 정지 관측으로 마무리한다.

        dt를 먼저 검증해 잘못된 값으로 상태를 바꾸지 않는다. 정지 관측이
        실패하면 그 실패를 그대로 돌려주고 정지 대기는 다음 호출에 다시 시도한다.
        """
        valid_dt = (not isinstance(dt_sec, bool) and isfinite(dt_sec)
                    and dt_sec >= 0)
        if not valid_dt:
            return _fail(
                CODE_INVALID_INPUT, f'dt_sec는 유한한 0 이상: {dt_sec!r}')
        for station_id in sorted(self._gates):
            gate = self._gates[station_id]
            if not gate.stop_pending:
                continue
            stopped = self.facility.observe_supply_stopped(station_id)
            if not stopped.success:
                return stopped
            gate.stop_pending = False
        result = self.facility.advance(dt_sec)
        if not result.success:
            return result
        for station_id in sorted(self._gates):
            status = self.facility.query_station(station_id)
            if status.fill_state != FILL_COMPLETE:
                continue
            assert (
                status.target_l is not None
                and status.volume_l >= status.target_l
            ), (f'[{station_id}] 목표량 미달({status.volume_l:.1f}L)인데 완료 상태. '
                '시간 경과만으로 완료가 되어서는 안 됩니다.')
        return result

    # ---- 판정 전용 뷰 ----------------------------------------------------------
    def state(self, station_id: str) -> InterlockStationState:
        """작업장의 인터락 상태 스냅숏. 모르는 작업장은 ValueError."""
        try:
            status = self.facility.query_station(station_id)
        except ValueError as error:
            raise ValueError(str(error)) from None
        self._station_ids.add(station_id)
        self._gates.setdefault(station_id, _StationGate())
        gate = self._gates[station_id]
        now_sec = self.facility.now_sec
        lift_fresh = not self._stamp_error(gate.lift_event_sec, now_sec)
        master_fresh = not self._stamp_error(gate.master_event_sec, now_sec)
        lift_departed = gate.lift_present is False and lift_fresh
        master_departed = gate.master_present is False and master_fresh
        valve_fresh = not self._stamp_error(gate.upper_valve_sec, now_sec)
        target = status.target_l
        finished = (status.fill_state == FILL_COMPLETE and target is not None
                    and status.volume_l >= target)
        return InterlockStationState(
            station_id=station_id,
            run_id=self.run_id,
            stamp_sec=now_sec,
            lift_departed=lift_departed,
            master_departed=master_departed,
            upper_valve=gate.upper_valve or '',
            upper_valve_fresh=valve_fresh if gate.upper_valve else False,
            connected_tank_id=status.tank_id or '',
            fill_state=status.fill_state,
            supply_finished_at_target=finished,
            removal_allowed=status.pipe_state == PIPE_DISCONNECTED,
        )

    def master_release(self, station_id: str) -> ReleasePolicy:
        """
        '마스터 예약만 해제' 정책의 상태 판정.

        배관이 연결된 작업장·IBC는 게이트 실패와 관계없이 항상 유지 대상이다.
        마스터 예약은 주입이 실제로 진행 중(FILLING)이고 상부 밸브 개방·
        마스터 이탈이 확인된 순서일 때만 해제 가능하다고 본다. 확인 신호의
        신선도는 주입 시작(begin_supply)이 이미 검증했으므로 여기서는
        상태·순서만 본다. 런타임 예약 논리(NormalController)는 바꾸지 않는다.
        """
        snapshot = self.state(station_id)
        if not snapshot.connected_tank_id:
            return ReleasePolicy(None, (), '배관이 연결되지 않았습니다.')
        held = (
            Resource(ResourceKind.STATION, station_id),
            Resource(ResourceKind.IBC, snapshot.connected_tank_id),
        )
        if snapshot.fill_state != FILL_ACTIVE:
            return ReleasePolicy(None, held, '주입이 진행 중이 아닙니다.')
        gate = self._gates[station_id]
        if gate.upper_valve != VALVE_OPEN or gate.master_present is not False:
            return ReleasePolicy(
                None, held, '상부 밸브 개방·마스터 이탈 확인 없이 주입이 시작됐습니다.')
        if gate.master_event_sec <= gate.upper_valve_sec:
            return ReleasePolicy(
                None, held, '마스터 이탈이 상부 밸브 개방보다 먼저였습니다.')
        return ReleasePolicy(
            Resource(ResourceKind.ROBOT, MASTER), held,
            '주입 진행 중. 작업장·IBC는 해체 확인 전까지 유지.')

    # ---- 내부 ----------------------------------------------------------------
    def _run_refusal(self, run_id: str) -> Optional[FacilityResult]:
        if not isinstance(run_id, str) or not run_id.strip():
            return _fail(CODE_RUN_MISMATCH, '실행 ID가 비어 있습니다.')
        if run_id != self.run_id:
            return _fail(
                CODE_RUN_MISMATCH,
                f'실행이 다릅니다: 요청 {run_id!r}, 활성 {self.run_id!r}.')
        return None

    def _stamp_error(self, stamp_sec: Optional[float], now_sec: float) -> str:
        """신선도 문제가 있으면 사유를, 없으면 빈 문자열을 반환한다."""
        if stamp_sec is None or not isfinite(stamp_sec):
            return '확인 시각이 없거나 유한하지 않습니다.'
        if stamp_sec > now_sec + self._future_tol_sec:
            return (f'미래 시각의 확인입니다: stamp {stamp_sec:.3f}s > '
                    f'현재 {now_sec:.3f}s.')
        if now_sec - stamp_sec > self._max_age_sec:
            return (f'확인이 오래됐습니다: {now_sec - stamp_sec:.1f}s 전 '
                    f'(유효 {self._max_age_sec:.1f}s).')
        return ''

    def _gate_for_event(
        self, station_id: str, stamp_sec: float, run_id: str,
    ) -> tuple[Optional[_StationGate], Optional[FacilityResult]]:
        """실행·작업장·신선도·사건 순서를 확인한다. 통과하면 기록할 게이트를 준다."""
        refusal = self._run_refusal(run_id)
        if refusal is not None:
            return None, refusal
        try:
            self.facility.query_station(station_id)
        except ValueError:
            return None, _fail(CODE_UNKNOWN_STATION, f'[{station_id}] unknown')
        self._station_ids.add(station_id)
        self._gates.setdefault(station_id, _StationGate())
        gate = self._gates[station_id]
        problem = self._stamp_error(stamp_sec, self.facility.now_sec)
        if problem:
            return None, _fail(CODE_STALE_CONFIRM, f'[{station_id}] {problem}')
        if stamp_sec <= gate.last_event_sec:
            return None, _fail(
                CODE_LATE_CONFIRM,
                f'[{station_id}] 늦은 확인 응답: stamp {stamp_sec:.3f}s <= '
                f'마지막 사건 {gate.last_event_sec:.3f}s. 최신 관측만 반영합니다.')
        return gate, None

    def _known_station(
        self, station_id: str, run_id: str,
    ) -> tuple[Optional[StationStatus], Optional[FacilityResult]]:
        """실행·작업장을 확인하고 작업장 상태를 반환한다."""
        refusal = self._run_refusal(run_id)
        if refusal is not None:
            return None, refusal
        try:
            status = self.facility.query_station(station_id)
        except ValueError:
            return None, _fail(CODE_UNKNOWN_STATION, f'[{station_id}] unknown')
        self._station_ids.add(station_id)
        return status, None

    def _connected_station(
        self, station_id: str, tank_id: str, run_id: str,
    ) -> tuple[Optional[StationStatus], Optional[FacilityResult]]:
        """실행·작업장·IBC·연결을 확인한다. 공급 시작 대상 검증에 쓴다."""
        status, refusal = self._known_station(station_id, run_id)
        if refusal is not None:
            return None, refusal
        if not self._tank_known(tank_id):
            return None, _fail(CODE_UNKNOWN_TANK, f'[tank={tank_id}] unknown')
        if status.tank_id is None:
            return None, _fail(
                CODE_NOT_CONNECTED, f'[{station_id}] 배관이 연결되지 않았습니다.')
        if status.tank_id != tank_id:
            return None, _fail(
                CODE_TANK_MISMATCH,
                f'[{station_id}] 연결된 IBC는 {status.tank_id}, 요청은 {tank_id}.')
        return status, None

    def _valve_target_refusal(
        self, status: StationStatus, tank_id: str,
    ) -> Optional[FacilityResult]:
        """상부 밸브 확인 대상을 검증한다. 미등록·미연결·다른 IBC면 거부한다."""
        if not self._tank_known(tank_id):
            return _fail(CODE_UNKNOWN_TANK, f'[tank={tank_id}] unknown')
        if status.tank_id is None:
            return _fail(
                CODE_NOT_CONNECTED,
                f'[{status.station_id}] 배관이 연결되지 않았습니다.')
        if status.tank_id != tank_id:
            return _fail(
                CODE_TARGET_MISMATCH,
                f'[{status.station_id}] 상부 밸브 대상 불일치: 연결된 IBC는 '
                f'{status.tank_id}, 요청은 {tank_id}.')
        return None

    def _tank_known(self, tank_id: str) -> bool:
        try:
            self.facility.query_tank(tank_id)
        except ValueError:
            return False
        return True

    def _station_exists(self, station_id: str) -> bool:
        """시설에 등록된 작업장 ID인지 확인한다."""
        try:
            self.facility.query_station(station_id)
        except ValueError:
            return False
        return True

    def _raise_floor(self, station_id: str, floor_sec: float) -> None:
        """작업장 사건 바닥 시각을 올린다. 이전 시각의 관측은 늦은 응답이 된다."""
        gate = self._gates.setdefault(station_id, _StationGate())
        gate.last_event_sec = max(gate.last_event_sec, floor_sec)


__all__ = [
    'CODE_LATE_CONFIRM',
    'CODE_LIFT_PRESENT',
    'CODE_MASTER_PRESENT',
    'CODE_OUT_OF_ORDER',
    'CODE_RUN_MISMATCH',
    'CODE_STALE_CONFIRM',
    'CODE_TARGET_MISMATCH',
    'CODE_UPPER_CLOSED',
    'CODE_UPPER_OPEN',
    'FillInterlock',
    'InterlockStationState',
    'ReleasePolicy',
]
