"""
중앙 이송 배정과 기존 지게차 단위 동작 계약을 연결한다.

ROS 비의존 순수 모듈이다. 실제 구동, 전송 형식과 정지 실행은 포함하지 않는다.

- 모든 단위 동작은 중앙 명령 키(`ForkliftStep.command`)를 그대로 보존한다.
- 단위 동작마다 고유한 `step_key`를 부여해, 이전 단계나 이전 시도의 완료
  응답이 현재 단계를 진행시키지 못하게 한다.
- 인양(lift) 직전에 대상 IBC ID, 위치와 배관 해제 확인을 받아야 한다. 배관
  해제가 확인되지 않으면 인양과 그 뒤의 이동을 내보내지 않는다.
"""

from dataclasses import dataclass, replace
from enum import Enum
from math import isfinite, radians
from pathlib import Path
from typing import Any, Mapping, Optional, Union

import yaml

from .command_contract import CommandKey, CommandPhase
from .normal_scheduler import STATIONS, TANK_ORDER, WorkKind, WorkProposal
from ..common.state_machine import StateMachine


# 저장 칸 좌표는 config/facility_slots.yaml에 둔다(출처와 좌표계 설명 포함).
# 이 모듈은 파일을 직접 찾지 않는다. 호출하는 노드가 경로를 정해 load_facility_slots()로
# 읽고 그 결과를 넘긴다. 순수 모듈로 남겨 ROS 없이 시험하기 위해서다.
FACILITY_SLOTS_FILE = 'facility_slots.yaml'
REQUIRED_SLOT_NAMES = frozenset((*TANK_ORDER, *STATIONS))
_SLOT_FIELDS = ('name', 'usd_prim_path', 'x_m', 'y_m', 'yaw_deg')


@dataclass(frozen=True)
class SlotLocation:
    """
    시설 에셋에 정의된 저장 칸 또는 작업장의 배치 기준.

    x_m, y_m은 `frame_id` 기준 위치(m), yaw_rad는 Z축 회전(rad)이다.
    """

    name: str
    usd_prim_path: str
    frame_id: str
    x_m: float
    y_m: float
    yaw_rad: float


def _finite_number(value: Any, label: str) -> float:
    # bool은 int의 하위 타입이라 숫자로 통과하지 않도록 따로 막는다.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label}은(는) 숫자여야 합니다: {value!r}')
    if not isfinite(value):
        raise ValueError(f'{label}은(는) 유한한 값이어야 합니다: {value!r}')
    return float(value)


def _non_empty_text(value: Any, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{label}은(는) 비어 있지 않은 문자열이어야 합니다: {value!r}')
    return value


def parse_facility_slots(data: Any) -> dict[str, SlotLocation]:
    """
    facility_slots.yaml 구조를 검증해 이름별 배치 기준으로 바꾼다.

    `data`는 `frame_id`(str)와 `slots`(목록) 키를 가진 매핑이다. 각 칸은
    name, usd_prim_path, x_m(m), y_m(m), yaw_deg(deg)를 가진다. 필드 누락,
    숫자가 아닌 값, 이름 중복, 스케줄러 이름(REQUIRED_SLOT_NAMES) 누락은
    ValueError로 거부한다. 잘못된 좌표로 지게차를 보내지 않기 위해서다.
    """
    if not isinstance(data, Mapping):
        raise ValueError('시설 좌표 설정은 매핑이어야 합니다.')
    frame_id = _non_empty_text(data.get('frame_id'), 'frame_id')
    rows = data.get('slots')
    if not isinstance(rows, list) or not rows:
        raise ValueError('slots는 비어 있지 않은 목록이어야 합니다.')
    slots: dict[str, SlotLocation] = {}
    for index, row in enumerate(rows):
        if not isinstance(row, Mapping):
            raise ValueError(f'slots[{index}]는 매핑이어야 합니다.')
        missing = [field for field in _SLOT_FIELDS if field not in row]
        if missing:
            raise ValueError(f'slots[{index}]에 필드가 없습니다: {missing}')
        name = _non_empty_text(row['name'], f'slots[{index}].name')
        if name in slots:
            raise ValueError(f'위치 이름이 중복됩니다: {name}')
        slots[name] = SlotLocation(
            name=name,
            usd_prim_path=_non_empty_text(
                row['usd_prim_path'], f'{name}.usd_prim_path'),
            frame_id=frame_id,
            x_m=_finite_number(row['x_m'], f'{name}.x_m'),
            y_m=_finite_number(row['y_m'], f'{name}.y_m'),
            yaw_rad=radians(_finite_number(row['yaw_deg'], f'{name}.yaw_deg')),
        )
    missing_names = sorted(REQUIRED_SLOT_NAMES - slots.keys())
    if missing_names:
        raise ValueError(f'스케줄러가 쓰는 위치가 설정에 없습니다: {missing_names}')
    return slots


def load_facility_slots(path: Union[str, Path]) -> dict[str, SlotLocation]:
    """
    YAML 파일을 읽어 parse_facility_slots()로 검증한 결과를 반환한다.

    설치 환경에서는 `get_package_share_directory('solvent')/config/`
    아래의 FACILITY_SLOTS_FILE을 넘긴다. 파일이 없으면 OSError, 형식이
    틀리면 ValueError를 낸다.
    """
    with open(path, encoding='utf-8') as stream:
        try:
            data = yaml.safe_load(stream)
        except yaml.YAMLError as error:
            raise ValueError(f'시설 좌표 yaml을 읽을 수 없습니다: {path}: {error}') from error
    return parse_facility_slots(data)


LIFT_ACTION = 'lift'
LOWER_ACTION = 'lower'


def slot_location(slots: Mapping[str, SlotLocation], name: str) -> SlotLocation:
    """저장 칸 또는 작업장 이름의 배치 기준을 반환한다. 모르는 이름은 ValueError."""
    try:
        return slots[name]
    except KeyError:
        raise ValueError(f'시설 에셋에 정의되지 않은 위치입니다: {name}') from None


@dataclass(frozen=True)
class ForkliftStep:
    """지게차 어댑터에 전달할 단위 동작과 대상."""

    command: CommandKey
    action: str
    target: str
    step_key: CommandKey
    location: SlotLocation


@dataclass(frozen=True)
class PreLiftCheck:
    """인양 직전 하위 제어나 인식이 보고한 대상 확인 결과."""

    tank_id: str
    location: str
    piping_disconnected: bool


def step_key_for(root: CommandKey, attempt: int, index: int, action: str) -> CommandKey:
    """중앙 명령 키에서 시도 번호와 단계 순번을 포함한 단계 고유 키를 만든다."""
    return replace(root, command_id=f'{root.command_id}/a{attempt}/s{index}-{action}')


def steps_for_assignment(
    command: CommandKey, work: WorkProposal, attempt: int = 1, *,
    slots: Mapping[str, SlotLocation],
) -> tuple[ForkliftStep, ...]:
    """
    중앙 이송 배정을 정렬·인양·운반·하차 순서로 변환한다.

    `slots`는 load_facility_slots()의 결과이며, 각 단계의 위치를 여기서 찾는다.
    """
    if work.kind not in (WorkKind.DELIVER, WorkKind.RETURN):
        raise ValueError('지게차는 반입 또는 회수 배정만 처리합니다.')
    if attempt < 1:
        raise ValueError('시도 번호는 1 이상이어야 합니다.')
    source = work.tank_id if work.kind == WorkKind.DELIVER else work.station
    destination = work.station if work.kind == WorkKind.DELIVER else work.tank_id
    locations = {name: slot_location(slots, name) for name in (source, destination)}
    return tuple(
        ForkliftStep(
            command, action, target,
            step_key_for(command, attempt, index, action), locations[target],
        )
        for index, (action, target) in enumerate((
            ('drive', source),
            ('align_pickup', source),
            ('insert_forks', source),
            (LIFT_ACTION, source),
            ('drive', destination),
            ('align_dropoff', destination),
            (LOWER_ACTION, destination),
            ('withdraw_forks', destination),
        ))
    )


class SequenceState(Enum):
    """지게차 배정 한 건의 진행 상태."""

    RUNNING = 'RUNNING'
    AWAITING_PRE_LIFT = 'AWAITING_PRE_LIFT'
    COMPLETED = 'COMPLETED'
    FAULT = 'FAULT'


class ForkliftSequence:
    """
    단계를 하나씩 내보내고 현재 단계의 고유 키로 온 결과만 반영한다.

    인양 단계 앞에서는 `confirm_pre_lift()`가 대상 IBC ID·위치 일치와 배관
    해제를 확인하기 전까지 다음 동작을 내보내지 않는다. 실패와 대상 불일치는
    FAULT로 끝나며, 정지 실행과 정지 확인은 상위 명령 추적기가 맡는다.
    """

    def __init__(
        self, command: CommandKey, work: WorkProposal,
        now_sec: float, attempt: int = 1, *,
        slots: Mapping[str, SlotLocation],
    ) -> None:
        """중앙 명령 키, 배정, 시작 시각(초), 시도 번호와 시설 좌표로 단계 목록을 만든다."""
        self.command = command
        self.work = work
        self.steps = steps_for_assignment(command, work, attempt, slots=slots)
        self._index = 0
        self._lift_index = next(
            index for index, step in enumerate(self.steps) if step.action == LIFT_ACTION
        )
        self._machine = StateMachine(SequenceState.RUNNING, {
            SequenceState.RUNNING: {
                SequenceState.RUNNING, SequenceState.AWAITING_PRE_LIFT,
                SequenceState.COMPLETED,
            },
            SequenceState.AWAITING_PRE_LIFT: {SequenceState.RUNNING},
        }, error_state=SequenceState.FAULT, now_sec=now_sec)
        self.hold_reason: Optional[str] = None

    @property
    def state(self) -> SequenceState:
        """현재 진행 상태."""
        return self._machine.state

    @property
    def reason(self) -> str:
        """마지막 상태 전이 사유."""
        return self._machine.last_reason

    @property
    def carrying(self) -> bool:
        """
        IBC를 들어 올린 채인지. 인양이 끝났고 하강이 아직 끝나지 않았으면 True.

        유출 대응 중 지게차가 멈추면 IBC가 포크 위에 남아 있을 수 있다. 이때 복구 승인으로
        같은 단계를 다시 보내면 실제 위치와 단계가 어긋날 수 있어 코어가 막는 데 쓴다.
        """
        lower_index = next(index for index, step in enumerate(self.steps)
                           if step.action == LOWER_ACTION)
        return self._lift_index < self._index <= lower_index

    @property
    def possible_locations(self) -> tuple[SlotLocation, ...]:
        """
        지게차가 지금 있을 수 있는 칸 좌표: 마지막으로 끝낸 단계와 지금 단계의 목표 칸.

        실제 위치가 아니라 어림값이다. 이동 단계 중에는 두 칸 사이 어딘가에 있다.
        """
        last = len(self.steps) - 1
        indexes = {max(min(self._index - 1, last), 0), min(self._index, last)}
        return tuple(self.steps[index].location for index in sorted(indexes))

    @property
    def active_step(self) -> Optional[ForkliftStep]:
        """지금 내보내도 되는 단계. 확인 대기, 완료, 오류 상태에서는 None."""
        if self.state != SequenceState.RUNNING:
            return None
        return self.steps[self._index]

    def report(self, step_key: CommandKey, phase: CommandPhase, now_sec: float) -> bool:
        """
        현재 단계의 성공 또는 실패를 반영하고 반영 여부를 반환한다.

        다른 단계·다른 시도의 키, 확인 대기 중 도착한 결과, SUCCEEDED와
        FAILED 외의 단계 이벤트는 반영하지 않는다.
        """
        step = self.active_step
        if step is None or step_key != step.step_key:
            return False
        if phase == CommandPhase.FAILED:
            self._machine.fail(now_sec, f'{step_key.command_id} 실패')
            return True
        if phase != CommandPhase.SUCCEEDED:
            return False
        self._index += 1
        if self._index == len(self.steps):
            self._machine.transition(
                SequenceState.COMPLETED, now_sec, f'{step_key.command_id} 완료')
        elif self._index == self._lift_index:
            self._machine.transition(
                SequenceState.AWAITING_PRE_LIFT, now_sec,
                f'{step_key.command_id} 완료, 인양 전 확인 대기')
        else:
            self._machine.transition(
                SequenceState.RUNNING, now_sec, f'{step_key.command_id} 완료')
        return True

    def confirm_pre_lift(
        self, step_key: CommandKey, check: PreLiftCheck, now_sec: float,
    ) -> bool:
        """
        인양 단계 키로 온 확인 결과를 검증하고 인양 허가 여부를 반환한다.

        IBC ID나 위치가 배정과 다르면 FAULT로 전이한다. 배관 해제가
        확인되지 않으면 확인 대기를 유지하고 인양과 이동을 내보내지 않는다.
        """
        lift = self.steps[self._lift_index]
        if self.state != SequenceState.AWAITING_PRE_LIFT or step_key != lift.step_key:
            return False
        if check.tank_id != self.work.tank_id or check.location != lift.target:
            self._machine.fail(
                now_sec,
                f'인양 대상 불일치: 기대 {self.work.tank_id}@{lift.target}, '
                f'관측 {check.tank_id}@{check.location}')
            return False
        if check.piping_disconnected is not True:
            self.hold_reason = f'[tank={check.tank_id}] 배관 해제 미확인, 인양 보류'
            return False
        self.hold_reason = None
        self._machine.transition(
            SequenceState.RUNNING, now_sec,
            f'[tank={check.tank_id}] {check.location} 인양 전 확인 완료')
        return True
