"""검증된 관측 상태로부터 정상 작업 배정 후보를 계산한다."""

from dataclasses import dataclass
from enum import auto, Enum
from math import isfinite

from .reservations import Resource, ResourceKind


# 정상 운영이 반입·주입·회수하는 IBC 8기와 처리 우선순위.
# facility_slots.yaml의 slots 이름과 valves.yaml의 IBC_*_<n>_Outlet 밸브에 대응한다.
TANK_ORDER = ('N_1', 'N_2', 'N_3', 'N_4', 'S_1', 'S_2', 'S_3', 'S_4')
STATIONS = ('A', 'B')
LIFT = 'lift'
MASTER = 'master'


class TankPhase(Enum):
    """정상 운영에서 확인된 IBC 진행 상태."""

    EMPTY = auto()
    IN_TRANSIT = auto()
    PLACED = auto()
    FULL = auto()
    DISCONNECTED = auto()
    RETURNED = auto()


class WorkKind(Enum):
    """배정 후보의 단위 작업."""

    DELIVER = auto()
    FILL = auto()
    RETURN = auto()


@dataclass(frozen=True)
class TankObservation:
    """검증된 IBC의 위치와 작업 진행 상태."""

    tank_id: str
    location: str
    phase: TankPhase


@dataclass(frozen=True)
class WorkProposal:
    """실행 전에 중앙에서 예약하고 가드를 검증할 작업 후보."""

    kind: WorkKind
    tank_id: str
    station: str

    def resources(self) -> tuple[Resource, ...]:
        """원자적 예약에 필요한 IBC, 작업장, 로봇 자원을 반환한다."""
        robot = MASTER if self.kind == WorkKind.FILL else LIFT
        return (
            Resource(ResourceKind.IBC, self.tank_id),
            Resource(ResourceKind.STATION, self.station),
            Resource(ResourceKind.ROBOT, robot),
        )


def finish_slot_available(
    expected_end_sec: float,
    other_ends_sec: tuple[float, ...],
    minimum_gap_sec: float,
) -> bool:
    """
    같은 시계 기준의 예상 종료 시각 사이에 필요한 간격이 있는지 확인한다.

    모든 시각과 간격은 초 단위다. 진행 중 작업의 예상 종료 시각을 알 수
    없으면 호출자가 주입 시작 허가를 보류한다.
    """
    if not isfinite(minimum_gap_sec) or minimum_gap_sec <= 0:
        raise ValueError('최소 종료 간격은 양의 유한값이어야 합니다.')
    if not all(isfinite(end) for end in (expected_end_sec, *other_ends_sec)):
        return False
    return all(
        abs(expected_end_sec - end) >= minimum_gap_sec for end in other_ends_sec
    )


def propose_work(
    observations: tuple[TankObservation, ...],
    available_stations: frozenset[str],
    fill_start_allowed: frozenset[str],
    return_allowed: frozenset[str],
    reserved_resources: frozenset[Resource],
    preferred_station: str,
) -> tuple[WorkProposal, ...]:
    """
    완전한 관측에서 지게차 한 건과 주입 시작 한 건까지 제안한다.

    작업장 가용 여부와 주입·회수 허가는 상위 계층에서 실제 상태, 일정과
    안전 조건을 확인한 결과다. preferred_station은 직전 배정의 반대편이다.
    예약 상태는 자원 장부의 스냅샷에서 얻는다.
    """
    if preferred_station not in STATIONS:
        raise ValueError('선호 작업장은 A 또는 B여야 합니다.')
    tanks = {tank.tank_id: tank for tank in observations}
    if len(observations) != len(TANK_ORDER) or tanks.keys() != set(TANK_ORDER):
        return ()
    locations = {tank.location for tank in observations}
    if len(locations) != len(observations):
        return ()
    for tank in observations:
        if tank.phase in (TankPhase.EMPTY, TankPhase.RETURNED):
            expected = (tank.tank_id,)
        elif tank.phase == TankPhase.IN_TRANSIT:
            expected = (LIFT,)
        else:
            expected = STATIONS
        if tank.location not in expected:
            return ()

    station_order = (preferred_station,) + tuple(
        station for station in STATIONS if station != preferred_station
    )
    empty_tank = next(
        (tank_id for tank_id in TANK_ORDER if tanks[tank_id].phase == TankPhase.EMPTY),
        None,
    )
    placements = {
        tank.location: tank for tank in observations if tank.location in STATIONS
    }
    proposals = []
    if LIFT not in locations and Resource(ResourceKind.ROBOT, LIFT) not in reserved_resources:
        for station in station_order:
            if empty_tank is None or station not in available_stations or station in placements:
                continue
            proposal = WorkProposal(WorkKind.DELIVER, empty_tank, station)
            if reserved_resources.isdisjoint(proposal.resources()):
                proposals.append(proposal)
                break
        else:
            for station in station_order:
                tank = placements.get(station)
                if (
                    station not in return_allowed or not tank
                    or tank.phase != TankPhase.DISCONNECTED
                ):
                    continue
                proposal = WorkProposal(WorkKind.RETURN, tank.tank_id, station)
                if reserved_resources.isdisjoint(proposal.resources()):
                    proposals.append(proposal)
                    break

    if Resource(ResourceKind.ROBOT, MASTER) not in reserved_resources:
        for station in station_order:
            tank = placements.get(station)
            if (
                station not in fill_start_allowed or not tank
                or tank.phase != TankPhase.PLACED
            ):
                continue
            proposal = WorkProposal(WorkKind.FILL, tank.tank_id, station)
            if reserved_resources.isdisjoint(proposal.resources()):
                proposals.append(proposal)
                break
    # 승인된 두 IBC의 운반과 주입만 배정한다.
    return tuple(proposal for proposal in proposals if proposal.tank_id in ('N_1', 'N_2')
                 and proposal.kind in (WorkKind.DELIVER, WorkKind.FILL))
