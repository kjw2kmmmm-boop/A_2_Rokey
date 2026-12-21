"""
누출 대응 순서 (ROS 없음). Task Manager 의 단계에 맞춰 네비·팔·비전에 시킬 일을 하나씩 정한다.

흐름
  INSPECT_SOURCE  (밸브 잠금 지시가 있으면 먼저) → 팔 접기 → 누출 앞 접근 → 내려다보기 → 비전 확인
                  → 잠시 뒤 다시 확인해 웅덩이가 커지지 않으면 '누출원 해결' 보고, 커지면 '누출 지속' 보고
  AWAIT_TOOL      누출까지 거리를 잰다 → 청소 거리가 아니면 팔 접기 → 거리 조정 → 다시 확인 → '준비 완료' 보고
  CLEANING        닦기 → 비전 재확인 → 결과 보고. 다음 회차 지시를 받으면 잔류 위치로 거리 조정
                  (이미 맞으면 이동 생략) → 다시 관측 → 청소. 모름이면 먼저 기존 구역을 다시 관측한다
  끝              팔 접기 → 완료

한 번에 명령(Command) 하나만 나간다. 노드가 실행하고 on_result() 로 결과를 돌려준다.
기다리던 명령이 아닌 결과(취소한 명령의 늦은 응답)는 command.number 로 걸러 무시한다.
"""
from dataclasses import dataclass, field, replace
from enum import auto, Enum
import math
from typing import Callable, Optional

from solvent.common.geometry import rotate_2d
from solvent.nav.spill_boundary import bounds_from_regions, circle_for_regions, edge_reference
from solvent.common.payloads import (
    LEAK_STAGE_ADJUSTING, LEAK_STAGE_APPROACHING, LEAK_STAGE_CHECKING, LEAK_STAGE_CLEANING,
    LEAK_STAGE_DONE, LEAK_STAGE_FAILED, LEAK_STAGE_RECHECKING, LEAK_STAGE_REWORK,
    LEAK_STAGE_VALVE_CLOSED,
)
from solvent.common.state_machine import RetryCounter, StateMachine
from solvent.vision.spill_tracker import Box

# Task Manager 의 SafetyStatus.leak_phase 값
PHASE_INSPECT = 'INSPECT_SOURCE'
PHASE_TOOL = 'AWAIT_TOOL'
PHASE_CLEANING = 'CLEANING'

BoxTuple = tuple[Box, ...]
STRIP_SLACK = 0.25          # 청소 띠를 나눌 때 봐주는 비율


class State(Enum):
    """대응 상태. 이름이 곧 로그에 나오는 단계다."""

    IDLE = auto()
    WAIT_INSPECT = auto()        # 공급 차단·로봇 정지 확인을 기다림 (Task Manager 가 한다)
    WAIT_VALVE_ORDER = auto()    # 밸브 잠금 지시가 같이 오는지 잠깐 기다림
    CLOSE_VALVE = auto()
    FOLD_APPROACH = auto()
    APPROACH = auto()
    LOOK = auto()
    CHECK = auto()
    WATCH = auto()               # 웅덩이가 커지는지 보려고 기다림
    CHECK_GROWTH = auto()
    REPORT_SOURCE = auto()
    WAIT_TOOL = auto()
    FOLD_ADJUST = auto()
    ADJUST = auto()
    BACK_OFF = auto()            # 누출에 너무 붙어 있어 뒤로 물러남
    LOOK_AGAIN = auto()
    CHECK_DISTANCE = auto()
    REPORT_TOOL = auto()
    WAIT_CLEANING = auto()
    CLEAN = auto()
    RECHECK = auto()
    REPORT_CLEAN = auto()
    FOLD_DONE = auto()
    RETURN_HOME = auto()         # 지게차 통로를 비우려고 시작 자리로 돌아감 (home_return_enabled)
    DONE = auto()
    FAILED = auto()


_STEPS = {
    State.IDLE: {State.WAIT_INSPECT},
    State.WAIT_INSPECT: {State.WAIT_VALVE_ORDER},
    State.WAIT_VALVE_ORDER: {State.CLOSE_VALVE, State.FOLD_APPROACH},
    State.CLOSE_VALVE: {State.FOLD_APPROACH},
    State.FOLD_APPROACH: {State.APPROACH},
    State.APPROACH: {State.LOOK, State.BACK_OFF},
    State.LOOK: {State.CHECK},
    State.CHECK: {State.WATCH},
    State.WATCH: {State.CHECK_GROWTH},
    State.CHECK_GROWTH: {State.REPORT_SOURCE},
    State.REPORT_SOURCE: {State.WAIT_TOOL},
    State.WAIT_TOOL: {State.FOLD_ADJUST, State.REPORT_TOOL, State.LOOK_AGAIN},
    State.FOLD_ADJUST: {State.ADJUST},
    State.ADJUST: {State.LOOK_AGAIN, State.BACK_OFF},
    State.BACK_OFF: {State.APPROACH, State.LOOK_AGAIN},
    State.LOOK_AGAIN: {State.CHECK_DISTANCE},
    State.CHECK_DISTANCE: {State.FOLD_ADJUST, State.REPORT_TOOL, State.CLEAN, State.REPORT_CLEAN},
    State.REPORT_TOOL: {State.WAIT_CLEANING},
    State.WAIT_CLEANING: {State.CLEAN, State.FOLD_ADJUST, State.LOOK_AGAIN},
    State.CLEAN: {State.RECHECK},
    State.RECHECK: {State.REPORT_CLEAN},
    State.REPORT_CLEAN: {State.WAIT_CLEANING, State.FOLD_DONE},
    State.FOLD_DONE: {State.RETURN_HOME, State.DONE},
    State.RETURN_HOME: {State.DONE},
    State.DONE: {State.WAIT_INSPECT},
    State.FAILED: {State.WAIT_INSPECT},
}
# 정지 요청이 오면 어느 상태에서든 IDLE 로 간다
_TRANSITIONS = {state: targets | {State.IDLE} for state, targets in _STEPS.items()}
# 로봇이 움직이지 않는 상태: 정지 지시가 와도 취소할 일이 없다
_RESTING = (State.IDLE, State.WAIT_INSPECT, State.WAIT_VALVE_ORDER, State.DONE, State.FAILED)
_REPORTING = (State.REPORT_SOURCE, State.REPORT_TOOL, State.REPORT_CLEAN)


class Op(Enum):
    """노드가 실행할 일의 종류. 뒤 주석은 쓰는 Command 필드."""

    CLOSE_VALVE = auto()     # tank_id
    FOLD = auto()
    APPROACH = auto()        # regions
    ADJUST = auto()          # regions, distance_m
    BACK_OFF = auto()        # distance_m (지금 자리에서 뒤로)
    LOOK = auto()            # regions
    VERIFY = auto()          # regions, attempt
    CLEAN = auto()           # regions, attempt
    REPORT = auto()          # report, attempt, verdict, regions(남은 영역), stamp
    WAIT = auto()            # duration_sec
    GO_HOME = auto()         # 시작 자리 (FlowConfig.home_*)


class Report(Enum):
    """Task Manager 에 보고할 내용 (LeakReport.kind 와 같은 값)."""

    SOURCE_RESOLVED = 1
    SOURCE_ONGOING = 2
    TOOL_READY = 3
    CLEAN_RESULT = 4


class Verdict(Enum):
    """비전 판정 (VerifyArea.verdict 와 같은 값)."""

    UNKNOWN = 0
    CLEAN = 1
    REMAIN = 2


# 실패해도 로봇이 멈춘 채 끝나서 그대로 다시 해도 되는 동작 (밸브·청소는 중간 상태를 몰라 제외)
_RETRYABLE = (Op.FOLD, Op.APPROACH, Op.ADJUST, Op.LOOK)
# 이동 노드(spill_approach)가 누출에 너무 붙어 출발을 거절할 때 쓰는 말. 같은 자리에서 다시 해도 또 거절된다
_TOO_CLOSE = '차체와 누출 간격'
# 밸브 노드가 다 돌리고 손을 놓고 팔을 접은 뒤 잰 각도가 목표가 아닐 때 쓰는 말 (amr_control_node._verify).
# 이때만 밸브 잠금을 다시 한다: 손잡이를 쥔 채 멈춘 실패(팔 도착 시간 초과 등)는 중간 상태를 몰라 다시 하지 않는다.
# 2026-12-21 Isaac: 손잡이가 돌다가 손에서 빠져 16~53° 에 남았다 (8번 중 6번 실패)
_VALVE_NOT_DONE = '아님: 밸브 각도'


@dataclass(frozen=True)
class Command:
    """노드가 실행할 명령 하나."""

    number: int
    op: Op
    regions: BoxTuple = ()
    attempt: int = 0
    distance_m: float = 0.0
    duration_sec: float = 0.0
    tank_id: str = ''
    report: Optional[Report] = None
    verdict: Verdict = Verdict.UNKNOWN
    stamp: object = None          # 비전이 준 관측 시각. 내용은 보지 않고 보고에 그대로 싣는다
    include_grid: bool = False
    grid: object = None
    target_circles: tuple = ()
    hazard_circles: tuple = ()


@dataclass(frozen=True)
class Observation:
    """비전 확인 결과 + 그때 로봇 위치 (map, x m, y m, yaw rad)."""

    verdict: Verdict
    regions: BoxTuple = ()
    area_m2: float = 0.0
    robot_pose: Optional[tuple] = None
    stamp: object = None
    coverage: float = 0.0         # 확인할 구역 중 실제로 보인 비율 0~1
    circles: tuple = ()
    grid: object = None


@dataclass(frozen=True)
class FlowConfig:
    """판단 기준 (config/leak_response.yaml 과 같은 이름)."""

    grid_clean_enabled: bool = False
    clean_distance_m: float = 0.80          # 로봇 중심 ↔ 누출 중심
    distance_tolerance_m: float = 0.07
    lateral_tolerance_m: float = 0.10       # 누출이 로봇 정면에서 옆으로 벗어난 거리
    max_adjustments: int = 2
    back_off_m: float = 0.30                # 누출에 너무 붙어 이동이 거절되면 뒤로 물러나는 거리
    max_back_offs: int = 2                  # 물러나는 횟수 제한 (청소 회차마다 새로 센다)
    clean_depth_m: float = 0.40             # 한 번에 닦는 깊이 (로봇 앞뒤). 크면 로봇 쪽부터 나눠 닦는다
    clean_width_m: float = 0.90             # 한 번에 닦는 폭 (로봇 좌우)
    min_region_m2: float = 0.006            # 이보다 작은 덩어리는 잡티 (바닥선·그림자에서 2~8 cm 로 나온다)
    min_clean_coverage: float = 0.90        # 잡티만 남았을 때 이 비율 이상 봤으면 깨끗한 것으로 본다
    motion_retries: int = 1                 # 이동·팔 자세가 실패하면 같은 동작을 다시 하는 횟수
    valve_retries: int = 2                  # 밸브가 덜 잠겼으면(_VALVE_NOT_DONE) 지금 각도에서 다시 잡고 돌리는 횟수
    body_front_m: float = 0.52              # 재확인 때 이 안(로봇 중심에서 앞뒤)의 덩어리는 로봇 자신
    body_side_m: float = 0.45               # 같은 뜻, 좌우
    max_checks: int = 5                     # 비전이 '모름'일 때 다시 찍는 횟수 (처음 포함)
    recheck_wait_sec: float = 1.0           # 다시 찍기·다시 보고 전에 쉬는 시간
    verify_margin_m: float = 0.10           # 확인할 때 누출 범위에 더하는 여유
    source_watch_sec: float = 3.0
    growth_area_ratio: float = 0.30         # (1 + 이 값)배 + growth_area_m2 보다 커지면 누출 지속
    growth_area_m2: float = 0.01
    valve_order_wait_sec: float = 1.0
    max_reports: int = 10
    # 1: 첫 띠(로봇 쪽 반)만 닦고 그 띠만 재확인해 끝낸다 (시험용). 2: 재확인 때 누출 전체를 봐서 남은 반을 또 닦는다
    clean_passes: int = 2
    # 대응이 끝나면 이 자리(map)로 돌아간다. 지게차가 다시 달릴 통로에 로봇이 서 있지 않게 한다 (지게차 통합 실행)
    home_return_enabled: bool = False
    home_x_m: float = 1.0
    home_y_m: float = 6.0
    home_yaw_rad: float = 0.0

    def __post_init__(self) -> None:
        """잘못된 값이면 ValueError (노드를 시작하지 않는다)."""
        for name in ('clean_distance_m', 'distance_tolerance_m', 'lateral_tolerance_m',
                     'source_watch_sec', 'valve_order_wait_sec', 'recheck_wait_sec',
                     'clean_depth_m', 'clean_width_m', 'back_off_m'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} 는 0 보다 커야 합니다: {value}')
        if min(self.growth_area_ratio, self.growth_area_m2, self.verify_margin_m) < 0.0:
            raise ValueError('growth_area_*, verify_margin_m 는 0 이상이어야 합니다')
        if not (math.isfinite(self.min_region_m2) and self.min_region_m2 >= 0.0):
            raise ValueError('min_region_m2 는 0 이상이어야 합니다')
        if not 0.0 < self.min_clean_coverage <= 1.0 or self.motion_retries < 0:
            raise ValueError('min_clean_coverage 는 0 초과 1 이하, motion_retries 는 0 이상이어야 합니다')
        if self.valve_retries < 0:
            raise ValueError(f'valve_retries 는 0 이상이어야 합니다: {self.valve_retries}')
        if self.max_back_offs < 0:
            raise ValueError('max_back_offs 는 0 이상이어야 합니다')
        if not all(math.isfinite(v) for v in (self.home_x_m, self.home_y_m, self.home_yaw_rad)):
            raise ValueError('home_x_m, home_y_m, home_yaw_rad 는 유한한 값이어야 합니다')
        if self.clean_passes not in (1, 2):
            raise ValueError(f'clean_passes 는 1 또는 2 여야 합니다: {self.clean_passes}')
        if min(self.max_adjustments, self.max_checks, self.max_reports) < 1:
            raise ValueError('max_adjustments, max_checks, max_reports 는 1 이상이어야 합니다')


def bounding_box(regions: BoxTuple) -> Box:
    """사각형들을 모두 감싸는 사각형 (m). 비었으면 ValueError."""
    if not regions:
        raise ValueError('누출 범위가 비었습니다')
    return Box(min(r.x_min_m for r in regions), min(r.y_min_m for r in regions),
               max(r.x_max_m for r in regions), max(r.y_max_m for r in regions))


def _size(box: Box) -> tuple:
    return box.x_max_m - box.x_min_m, box.y_max_m - box.y_min_m


def drop_specks(seen: Observation, min_region_m2: float, min_coverage: float) -> Observation:
    """잡티를 뺀 확인 결과. 남은 누출이 없으면 충분히 봤을 때만 CLEAN, 아니면 UNKNOWN."""
    if seen.verdict == Verdict.CLEAN or (seen.verdict == Verdict.REMAIN and not seen.regions):
        return seen
    kept = tuple(box for box in seen.regions if math.prod(_size(box)) >= min_region_m2)
    if kept:
        return replace(seen, regions=kept)
    verdict = Verdict.CLEAN if seen.coverage >= min_coverage else Verdict.UNKNOWN
    return replace(seen, verdict=verdict, regions=())


def drop_under_body(seen: Observation, front_m: float, side_m: float,
                    min_coverage: float) -> Observation:
    """
    가운데가 로봇 차체 밑인 덩어리를 뺀다. 카메라는 차체 밑을 볼 수 없으므로 차체 앞단이나 그림자다.

    front_m, side_m: 로봇 중심에서 앞뒤·좌우로 무시할 거리.
    """
    if seen.robot_pose is None or seen.verdict != Verdict.REMAIN or not seen.regions:
        return seen
    offsets = [spill_offset(seen.robot_pose, (box,)) for box in seen.regions]
    kept = tuple(box for box, (forward, left) in zip(seen.regions, offsets)
                 if abs(forward) > front_m or abs(left) > side_m)
    if kept:
        return replace(seen, regions=kept)
    verdict = Verdict.CLEAN if seen.coverage >= min_coverage else Verdict.UNKNOWN
    return replace(seen, verdict=verdict, regions=())


def cleanable(regions: BoxTuple, depth_m: float, width_m: float, robot_pose: tuple) -> BoxTuple:
    """
    한 번에 닦을 범위. 크면 로봇에 가까운 바깥쪽부터 깊이 depth_m 씩 나눈 띠 하나만 남긴다.

    지름 0.8 m 를 depth_m 0.4 로 나누면 두 번이다. 잰 크기가 조금 커도 횟수가 늘지 않게 띠 깊이의 1/4 까지 봐준다.
    """
    whole = bounding_box(regions)
    low, high = [whole.x_min_m, whole.y_min_m], [whole.x_max_m, whole.y_max_m]
    to_spill = [(low[i] + high[i]) / 2.0 - robot_pose[i] for i in (0, 1)]
    front = 0 if abs(to_spill[0]) > abs(to_spill[1]) else 1        # 로봇이 바라보는 쪽 축 (map x 또는 y)
    side = 1 - front
    size = [high[i] - low[i] for i in (0, 1)]
    count = max(1, math.ceil(size[front] / depth_m - STRIP_SLACK))
    if count == 1 and size[side] <= width_m:
        return regions
    if to_spill[front] > 0.0:
        high[front] = low[front] + size[front] / count
    else:
        low[front] = high[front] - size[front] / count
    # 띠에 걸치지 않는 덩어리는 자르기 전에 뺀다 (뒤집힌 사각형은 Box 가 ValueError 를 낸다)
    touching = [r for r in regions if r.x_min_m < high[0] and r.x_max_m > low[0]
                and r.y_min_m < high[1] and r.y_max_m > low[1]]
    strip = bounding_box(tuple(
        Box(max(r.x_min_m, low[0]), max(r.y_min_m, low[1]), min(r.x_max_m, high[0]), min(r.y_max_m, high[1]))
        for r in touching))
    if max(_size(strip)[side] - width_m, 0.0) > 0.0:               # 옆으로 너무 길면 로봇 오른쪽 끝부터
        # 두 도구 청소는 습식 청소기가 오른쪽 끝 줄부터 닦는다. map 의 작은 쪽을 남기면 로봇 방향에 따라
        # 오른쪽 끝이 잘려 습식 청소기가 가운데부터 닦고 오른쪽이 남았다 (2026-12-21). 남은 왼쪽은 재확인 뒤 다음 회차
        keep_max = _right_is_max(front, to_spill[front])
        axis = ('x', 'y')[side]
        if keep_max:
            strip = replace(strip, **{f'{axis}_min_m': getattr(strip, f'{axis}_max_m') - width_m})
        else:
            strip = replace(strip, **{f'{axis}_max_m': getattr(strip, f'{axis}_min_m') + width_m})
    return (strip,)


def _right_is_max(front: int, to_spill_front_m: float) -> bool:
    """
    로봇이 누출을 바라볼 때 로봇 오른쪽이 옆 축(map)의 큰 쪽인지.

    front: 로봇이 바라보는 map 축 (0=x, 1=y). to_spill_front_m: 그 축으로 로봇 → 누출 (m, 부호가 방향).
    +x 를 보면 오른쪽은 -y, -x 면 +y, +y 면 +x, -y 면 -x (REP-103: x 앞, y 왼쪽).
    """
    facing_positive = to_spill_front_m > 0.0
    return facing_positive if front == 1 else not facing_positive


def spill_offset(robot_pose: tuple, regions: BoxTuple) -> tuple:
    """로봇에서 본 누출 중심 (정면 거리 m, 왼쪽으로 벗어난 거리 m)."""
    box = bounding_box(regions)
    x, y, yaw = robot_pose
    return rotate_2d((box.x_min_m + box.x_max_m) / 2.0 - x,
                     (box.y_min_m + box.y_max_m) / 2.0 - y, -yaw)


@dataclass
class _Incident:
    incident_id: str
    regions: BoxTuple
    phase: str = ''
    valve_tank: str = ''
    area_m2: float = 0.0
    robot_pose: Optional[tuple] = None
    adjustments: int = 0
    back_offs: int = 0
    back_off_from: Optional[State] = None   # 물러나기 전에 거절된 이동
    clean_attempt: int = 0           # Task Manager 가 시킨 마지막 회차
    pending_attempt: int = 0        # 다음 지시를 보관 (이전 회차 보고 번호와 분리)
    cleaned_regions: BoxTuple = ()
    inspection_regions: BoxTuple = ()  # 재작업 때 확인할 전체 잔류 범위 (청소 목표는 잘라 쓸 수 있음)
    observation: Optional[Observation] = None
    grid: object = None
    target_circles: tuple = ()
    hazard_circles: tuple = ()
    source_report: Report = Report.SOURCE_RESOLVED
    motion_failures: int = 0         # 지금 단계에서 이어서 실패한 횟수
    valve_failures: int = 0          # 밸브가 덜 잠겨 다시 한 횟수
    checks: RetryCounter = field(default_factory=lambda: RetryCounter(1))
    reports: RetryCounter = field(default_factory=lambda: RetryCounter(1))


class LeakResponseFlow:
    """사건 하나의 대응 순서. 한 스레드에서 차례로 호출한다."""

    def __init__(self, config: FlowConfig, clock: Callable[[], float],
                 on_state: Optional[Callable[[State, State, str], None]] = None) -> None:
        """config: 판단 기준, clock: 현재 시각(s), on_state: 상태가 바뀔 때 (로그용)."""
        self.config = config
        self._clock = clock
        self._machine = StateMachine(State.IDLE, _TRANSITIONS, State.FAILED, on_state, clock())
        self._incident: Optional[_Incident] = None
        self._number = 0
        self._closed_id = ''
        self.command: Optional[Command] = None
        self.ui_stage: Optional[str] = None
        self.detail = ''
        self.failure = ''

    # ── 조회 ─────────────────────────────────────────────
    @property
    def state(self) -> State:
        """지금 상태."""
        return self._machine.state

    @property
    def incident_id(self) -> str:
        """대응 중이거나 방금 끝난 사건 ID (없으면 빈 문자열)."""
        return self._incident.incident_id if self._incident else ''

    @property
    def active(self) -> bool:
        """로봇에 일을 시키는 중인지."""
        return self.state not in _RESTING

    # ── Task Manager 입력 ────────────────────────────────
    def can_start(self, incident_id: str) -> bool:
        """새로 맡을 수 있는 사건인지 (이미 맡았거나 끝낸 사건, 다른 사건 대응 중이면 False)."""
        return (bool(incident_id) and incident_id not in (self._closed_id, self.incident_id)
                and self.state in (State.IDLE, State.DONE, State.FAILED))

    def start(self, incident_id: str, regions: BoxTuple) -> bool:
        """새 사건을 맡는다. can_start 가 False 면 아무것도 하지 않고 False."""
        if not self.can_start(incident_id):
            return False
        bounding_box(regions)
        self._incident = _Incident(incident_id, tuple(regions))
        self.command, self.ui_stage, self.failure, self.detail = None, None, '', ''
        self._go(State.WAIT_INSPECT, '누출 사건 접수')
        return True

    def update_regions(self, regions: BoxTuple) -> None:
        """CCTV 가 새로 잰 범위. 로봇이 출발하기 전에만 쓴다 (출발 뒤에는 손목 카메라가 잰다)."""
        if regions and self.state in (State.CLOSE_VALVE, State.FOLD_APPROACH):
            # 잠그는 동안 누출이 커진다. 처음 크기로 다가가면 너무 붙는다. 로봇이 가려 작게 보일 수 있어 줄이지는 않는다
            self._incident.regions = (bounding_box(self._incident.regions + tuple(regions)),)
        elif regions and self.state in (State.WAIT_INSPECT, State.WAIT_VALVE_ORDER):
            self._incident.regions = tuple(regions)

    def on_phase(self, phase: str) -> None:
        """Task Manager 의 누출 단계 (주기적으로 같은 값이 와도 된다)."""
        if self._incident is None:
            return
        self._incident.phase = phase
        if self.state == State.WAIT_INSPECT and phase == PHASE_INSPECT:
            self._go(State.WAIT_VALVE_ORDER, '누출원 확인 단계 시작')
            self._issue(Op.WAIT, duration_sec=self.config.valve_order_wait_sec)
        elif self.state == State.WAIT_TOOL and phase == PHASE_TOOL:
            self._check_distance()
        elif self.state == State.WAIT_CLEANING:
            self._start_cleaning()

    def on_valve_order(self, tank_id: str) -> None:
        """IBC 밸브 잠금 지시. 로봇이 출발한 뒤에 오면 순서가 어긋난 것이라 실패로 끝낸다."""
        if self._incident is None or self._incident.valve_tank == tank_id:
            return
        if self.state in (State.WAIT_INSPECT, State.WAIT_VALVE_ORDER):
            self._incident.valve_tank = tank_id
        elif self.active:
            self.fail(f'이동을 시작한 뒤 밸브 잠금 지시가 옴 (tank={tank_id})')

    def on_clean_order(self, attempt: int) -> None:
        """청소 지시. 같은 회차가 다시 와도 한 번만 한다."""
        item = self._incident
        if item is None or attempt != item.clean_attempt + 1 or item.pending_attempt:
            return
        # 보고 응답보다 다음 지시가 먼저 와도 진행 중인 보고의 회차는 바꾸지 않는다.
        item.pending_attempt = attempt
        if self.state == State.WAIT_CLEANING:
            self._start_cleaning()

    def abort(self, reason: str) -> None:
        """정지 지시·사건 종료. 하던 일을 버리고 IDLE 로 간다. 같은 사건은 다시 시작하지 않는다."""
        if self._incident is not None:
            self._closed_id = self._incident.incident_id
        self.command = None
        if self.active:
            self._stage(LEAK_STAGE_FAILED, reason)
        if self.state != State.IDLE:
            self._go(State.IDLE, reason)
        self._incident = None

    def fail(self, reason: str) -> None:
        """더 진행할 수 없다. 노드가 Task Manager 에 정지를 요청해 운영자를 부른다."""
        self.command = None
        self.failure = reason
        self._stage(LEAK_STAGE_FAILED, reason)
        self._machine.fail(self._clock(), reason)

    # ── 실행 결과 ────────────────────────────────────────
    def on_result(self, number: int, success: bool, message: str = '',
                  observation: Optional[Observation] = None) -> None:
        """명령이 끝났다. number 가 지금 명령이 아니면 무시한다."""
        command = self.command
        if command is None or command.number != number:
            return
        self.command = None
        if command.op == Op.WAIT:
            self._after_wait()
        elif command.op == Op.VERIFY:
            self._after_verify(success, message, observation)
        elif command.op == Op.REPORT:
            self._after_report(command, success, message)
        elif command.op == Op.GO_HOME:
            # 청소는 이미 끝났다. 못 돌아가도 사건은 끝내고 알린다 (지게차는 로봇이 가까우면 스스로 멈춘다)
            note = '시작 자리로 돌아감' if success else f'시작 자리로 못 돌아감: {message}'
            self._stage(LEAK_STAGE_DONE, f'청소 완료, {note}. 운영자 복구 승인 대기')
            self._go(State.DONE, note)
        elif success:
            self._incident.motion_failures = 0
            self._after_motion()
        elif (command.op in (Op.APPROACH, Op.ADJUST) and _TOO_CLOSE in message
              and self._incident.back_offs < self.config.max_back_offs):
            self._back_off(message)
        elif (command.op == Op.CLOSE_VALVE and _VALVE_NOT_DONE in message
              and self._incident.valve_failures < self.config.valve_retries):
            self._retry_valve(command, message)
        elif (command.op in _RETRYABLE
              and self._incident.motion_failures < self.config.motion_retries):
            self._incident.motion_failures += 1
            self._number += 1
            self.command = replace(command, number=self._number)
        else:
            self.fail(f'{self.state.name} 실패: {message}')

    def _retry_valve(self, command: Command, message: str) -> None:
        """덜 잠긴 밸브를 다시 잠그게 한다. 밸브 노드가 지금 각도를 새로 재서 거기서부터 돌린다."""
        item = self._incident
        item.valve_failures += 1
        self._number += 1
        self.command = replace(command, number=self._number, attempt=item.valve_failures)
        self.detail = (f'{item.valve_tank} 밸브가 덜 잠김, 다시 잡고 돌림 '
                       f'{item.valve_failures}/{self.config.valve_retries}: {message}')

    def _back_off(self, reason: str) -> None:
        """누출에 너무 붙어 이동이 거절됐다: 물러난 뒤 다시 보고 자리를 잡는다 (팔은 이미 접혀 있다)."""
        item = self._incident
        item.back_offs += 1
        item.back_off_from = self.state
        item.motion_failures = 0
        if self.state == State.ADJUST:
            item.adjustments = max(0, item.adjustments - 1)   # 움직이지 못한 조정은 세지 않는다
        self._go(State.BACK_OFF, f'{reason}: {self.config.back_off_m:.2f} m 물러남 '
                 f'{item.back_offs}/{self.config.max_back_offs}')
        self._stage(LEAK_STAGE_ADJUSTING, '누출에 너무 가까워 뒤로 물러나는 중')
        self._issue(Op.BACK_OFF, distance_m=self.config.back_off_m)

    def _after_motion(self) -> None:
        item, state = self._incident, self.state
        if state == State.CLOSE_VALVE:
            self._stage(LEAK_STAGE_VALVE_CLOSED, f'{item.valve_tank} 밸브를 잠갔습니다')
            self._go(State.FOLD_APPROACH, '밸브 잠금 확인')
            self._issue(Op.FOLD)
        elif state == State.FOLD_APPROACH:
            self._go(State.APPROACH, '누출 앞으로 이동')
            self._stage(LEAK_STAGE_APPROACHING, '누출 앞으로 이동 중')
            self._issue(Op.APPROACH, regions=item.regions)
        elif state == State.FOLD_ADJUST:
            self._go(State.ADJUST, '청소 거리로 이동')
            item.grid = None  # 새 위치에서 다시 관측
            self._issue(Op.ADJUST, regions=item.regions, distance_m=self.config.clean_distance_m,
                        target_circles=item.target_circles, hazard_circles=item.hazard_circles)
        elif state == State.BACK_OFF and item.back_off_from == State.APPROACH:
            self._go(State.APPROACH, '물러난 자리에서 다시 이동')
            self._issue(Op.APPROACH, regions=item.regions)
        elif state in (State.APPROACH, State.ADJUST, State.BACK_OFF):
            self._go(State.LOOK if state == State.APPROACH else State.LOOK_AGAIN, '도착')
            self._stage(LEAK_STAGE_CHECKING, '손목 카메라로 확인 중')
            self._issue(Op.LOOK, regions=self._with_margin(item.regions))
        elif state in (State.LOOK, State.LOOK_AGAIN):
            self._begin_check(State.CHECK if state == State.LOOK else State.CHECK_DISTANCE)
        elif state == State.CLEAN:
            self._stage(LEAK_STAGE_RECHECKING, f'{item.clean_attempt}회차 청소 결과 확인 중')
            self._begin_check(State.RECHECK)
        elif state == State.FOLD_DONE and self.config.home_return_enabled:
            self._stage(LEAK_STAGE_DONE, '청소 완료, 시작 자리로 돌아가는 중')
            self._go(State.RETURN_HOME, '대응 끝, 통로 비우기')
            self._issue(Op.GO_HOME)
        elif state == State.FOLD_DONE:
            self._stage(LEAK_STAGE_DONE, '청소 완료, 운영자 복구 승인 대기')
            self._go(State.DONE, '대응 끝')

    def _after_wait(self) -> None:
        item = self._incident
        if self.state == State.WAIT_VALVE_ORDER:
            if item.valve_tank:
                self._go(State.CLOSE_VALVE, f'밸브 잠금 지시 tank={item.valve_tank}')
                self._issue(Op.CLOSE_VALVE, tank_id=item.valve_tank)
            else:
                self._go(State.FOLD_APPROACH, '밸브 잠금 지시 없음')
                self._issue(Op.FOLD)
        elif self.state == State.WATCH:
            self._begin_check(State.CHECK_GROWTH)
        elif self.state in _REPORTING:
            self._send_report()
        else:
            self._verify()

    def _after_verify(self, success: bool, message: str, seen: Optional[Observation]) -> None:
        item, recheck = self._incident, self.state == State.RECHECK
        rework_check = self.state == State.CHECK_DISTANCE and item.clean_attempt > 1
        if success and seen is not None:
            seen = drop_specks(seen, self.config.min_region_m2, self.config.min_clean_coverage)
            if recheck:
                seen = drop_under_body(seen, self.config.body_front_m, self.config.body_side_m,
                                       self.config.min_clean_coverage)
            if rework_check and seen.verdict == Verdict.CLEAN and (
                    seen.coverage < self.config.min_clean_coverage):
                seen = replace(seen, verdict=Verdict.UNKNOWN)
        detail = self.config.grid_clean_enabled and self.state == State.CHECK_DISTANCE
        unusable = (not success or seen is None or seen.verdict == Verdict.UNKNOWN
                    or (detail and seen.verdict == Verdict.REMAIN and seen.grid is None)
                    or (seen.verdict == Verdict.REMAIN and not seen.regions))
        if (recheck and not unusable) or (rework_check and not unusable
                                          and seen.verdict == Verdict.CLEAN):
            self._report_clean(seen)
        elif unusable or seen.verdict == Verdict.CLEAN:
            if item.checks.record_failure():
                self._issue(Op.WAIT, duration_sec=self.config.recheck_wait_sec)
            elif recheck or rework_check:
                # 모름도 결과다. 확인하지 못한 위치에서 이동·청소하지 않는다.
                self._report_clean(Observation(Verdict.UNKNOWN))
            elif unusable:
                self.fail(f'누출을 확인하지 못함 ({self.config.max_checks}번): {message}')
            else:
                self.fail('CCTV 가 알려 준 자리에서 누출이 보이지 않음 (운영자 현장 확인 필요)')
        elif seen.robot_pose is None:
            self.fail('로봇 위치를 몰라 누출까지 거리를 잴 수 없음')
        else:
            self._accept_measurement(seen)

    def _accept_measurement(self, seen: Observation) -> None:
        item, cfg = self._incident, self.config
        before = item.area_m2
        item.regions = cleanable(seen.regions, cfg.clean_depth_m, cfg.clean_width_m, seen.robot_pose)
        if cfg.grid_clean_enabled:
            self._record_geometry(seen)
            item.grid = seen.grid if self.state == State.CHECK_DISTANCE else None
        item.area_m2, item.robot_pose = seen.area_m2, seen.robot_pose
        if item.clean_attempt > 1 or cfg.clean_passes > 1:
            # 아직 관측하지 못한 기존 잔류 영역도 최종 검사 대상에서 빼지 않는다.
            # 첫 측정부터 모아 둔다: 잘라 닦은 띠만 재확인하면 나머지가 남아도 '깨끗'으로 끝난다 (2026-12-17 Isaac)
            item.inspection_regions = (bounding_box(item.inspection_regions + tuple(seen.regions)),)
        if self.state == State.CHECK:
            self._go(State.WATCH, f'누출 확인 {seen.area_m2:.3f} m2, 커지는지 관찰')
            self._issue(Op.WAIT, duration_sec=cfg.source_watch_sec)
        elif self.state == State.CHECK_GROWTH:
            growing = item.area_m2 > before * (1.0 + cfg.growth_area_ratio) + cfg.growth_area_m2
            item.source_report = Report.SOURCE_ONGOING if growing else Report.SOURCE_RESOLVED
            self._begin_report(State.REPORT_SOURCE, f'넓이 {before:.3f} → {item.area_m2:.3f} m2 '
                               f'({"커지는 중" if growing else "멈춤"})')
        else:
            self._check_distance()

    def _next_strip(self, seen: Observation) -> BoxTuple:
        """남은 누출에서 다음에 닦을 범위. 로봇 위치를 모르면 전에 잰 위치를 쓴다."""
        pose = seen.robot_pose or self._incident.robot_pose
        if pose is None:
            return seen.regions
        return cleanable(seen.regions, self.config.clean_depth_m, self.config.clean_width_m, pose)

    def _record_geometry(self, seen: Observation) -> None:
        """Keep the inspection envelope and separate work target from known hazards."""
        item = self._incident
        boxes = tuple((r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in item.regions)
        item.target_circles = (circle_for_regions(boxes, seen.circles),)
        # Summary may be partial: absence outside the observed scope is not cleaning.
        observed = seen.circles or tuple(circle_for_regions(
            ((r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m),)) for r in seen.regions)
        # 닦은 뒤에는 처음 크기의 원을 버린다. 남겨 두면 닦은 자리로 다가가 안쪽을 닦을 수 없다.
        previous = item.hazard_circles if seen.coverage < 1.0 and not item.clean_attempt else ()
        item.hazard_circles = tuple(dict.fromkeys(previous + observed))
        item.inspection_regions = (bounding_box(item.inspection_regions + seen.regions),)

    def _boundary_measurement(self):
        """NAV와 동일한 경계 기준 및 main의 기존 작업 거리 환산."""
        item = self._incident
        bounds = bounds_from_regions((r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m)
                                     for r in item.regions)
        if item.target_circles:
            bounds = item.target_circles[0]
        return edge_reference(bounds, item.robot_pose, self.config.clean_distance_m)

    def _at_clean_distance(self) -> bool:
        """경계에서 계산하되 기존 정면/좌우 허용 오차를 유지한다."""
        item, cfg = self._incident, self.config
        if item.robot_pose is None:
            return False
        try:
            ref = self._boundary_measurement()
        except ValueError:
            return False
        _, _, forward_error, left = ref.offsets(item.robot_pose)
        return (abs(forward_error) <= cfg.distance_tolerance_m
                and abs(left) <= cfg.lateral_tolerance_m)

    def _check_distance(self) -> None:
        """최초 준비 보고 또는 재작업 청소; 필요하면 기존 거리 조정 동작을 재사용한다."""
        item, cfg = self._incident, self.config
        try:
            ref = self._boundary_measurement()
        except ValueError as exc:
            self.fail(f'경계 기준 청소 거리 계산 실패: {exc}')
            return
        _, _, forward_error, left = ref.offsets(item.robot_pose)
        text = (f'누출 경계 {ref.actual_m:.3f} m (목표 {ref.target_m:.3f} m), '
                f'정면 오차 {forward_error:+.3f} m, 옆 {left:+.3f} m')
        if self._at_clean_distance():
            if cfg.grid_clean_enabled and item.grid is None:
                self._go(State.LOOK_AGAIN, '청소 직전 상세 격자 재관측')
                self._stage(LEAK_STAGE_CHECKING, '상세 격자 관측 중')
                self._issue(Op.LOOK, regions=self._with_margin(item.regions))
            elif item.clean_attempt > 1 or (cfg.grid_clean_enabled and item.clean_attempt == 1):
                self._issue_clean()
            else:
                self._begin_report(State.REPORT_TOOL, f'{text}: 청소 거리 맞음')
        elif item.adjustments >= cfg.max_adjustments:
            if item.clean_attempt > 1:
                self.fail(f'{text}: 재작업 거리 조정 한도 초과')
            elif cfg.grid_clean_enabled and item.clean_attempt == 1:
                self._issue_clean()
            else:
                # 최초 청소의 기존 동작은 유지한다. 청소 경로에서 다시 검사한다.
                self._begin_report(State.REPORT_TOOL, f'{text}: {cfg.max_adjustments}번 조정함, '
                                   '지금 자리에서 청소')
        else:
            item.adjustments += 1
            self._go(State.FOLD_ADJUST, f'{text}: 목표 {cfg.clean_distance_m:.2f} m 로 조정 '
                     f'{item.adjustments}/{cfg.max_adjustments}')
            self._stage(LEAK_STAGE_ADJUSTING, f'{text}, 청소 거리로 이동 중')
            self._issue(Op.FOLD)

    def _start_cleaning(self) -> None:
        """다음 회차 지시와 CLEANING 단계가 모두 확인된 뒤 작업을 시작한다."""
        item = self._incident
        if not item.pending_attempt or item.phase != PHASE_CLEANING:
            return
        item.clean_attempt, item.pending_attempt = item.pending_attempt, 0
        if item.clean_attempt == 1:
            if self.config.grid_clean_enabled and item.grid is None:
                self._go(State.LOOK_AGAIN, '청소 직전 상세 격자 재관측')
                self._issue(Op.LOOK, regions=self._with_margin(item.regions))
            else:
                self._issue_clean()
            return
        item.grid = None
        item.adjustments = 0
        item.back_offs = 0
        if item.robot_pose is not None and not self._at_clean_distance():
            self._check_distance()
        else:
            # 이미 청소 거리이거나 위치가 불명확해도 최신 관측 없이 재청소하지 않는다.
            self._go(State.LOOK_AGAIN, '잔류 오염 재관측 (이동 생략)')
            self._stage(LEAK_STAGE_CHECKING, '잔류 오염 다시 확인 중')
            self._issue(Op.LOOK, regions=self._with_margin(item.regions))

    def _issue_clean(self) -> None:
        """최초 준비 또는 재작업 관측이 끝난 뒤 승인된 회차만 청소한다."""
        item = self._incident
        item.cleaned_regions = item.regions
        self._go(State.CLEAN, f'{item.clean_attempt}회차 청소')
        self._stage(LEAK_STAGE_CLEANING, f'{item.clean_attempt}회차 청소 중')
        self._issue(Op.CLEAN, regions=item.regions, attempt=item.clean_attempt,
                    grid=item.grid if self.config.grid_clean_enabled else None)

    def _report_clean(self, seen: Observation) -> None:
        self._incident.observation = seen
        self._begin_report(State.REPORT_CLEAN, f'재확인 {seen.verdict.name}')

    def _begin_report(self, state: State, reason: str) -> None:
        self._incident.reports = RetryCounter(self.config.max_reports)
        self._go(state, reason)
        self._send_report()

    def _send_report(self) -> None:
        item = self._incident
        if self.state == State.REPORT_CLEAN:
            seen = item.observation
            self._issue(Op.REPORT, report=Report.CLEAN_RESULT, attempt=item.clean_attempt,
                        verdict=seen.verdict, stamp=seen.stamp,
                        regions=seen.regions if seen.verdict == Verdict.REMAIN else ())
        else:
            self._issue(Op.REPORT, report=item.source_report
                        if self.state == State.REPORT_SOURCE else Report.TOOL_READY)

    def _after_report(self, command: Command, accepted: bool, message: str) -> None:
        item = self._incident
        if not accepted:
            if item.reports.record_failure():
                self._issue(Op.WAIT, duration_sec=self.config.recheck_wait_sec)
            else:
                self.fail(f'{command.report.name} 보고를 받아 주지 않음: {message}')
        elif command.report == Report.SOURCE_ONGOING:
            self.fail('웅덩이가 계속 커짐: 누출원이 막히지 않음')
        elif command.report == Report.SOURCE_RESOLVED:
            self._go(State.WAIT_TOOL, '누출원 해결 보고됨')
        elif command.report == Report.TOOL_READY:
            self._go(State.WAIT_CLEANING, '청소 준비 보고됨')
            self._start_cleaning()
        elif command.verdict == Verdict.CLEAN:
            self._go(State.FOLD_DONE, '깨끗함 확인')
            self._issue(Op.FOLD)
        else:
            if command.verdict == Verdict.REMAIN:
                if self.config.grid_clean_enabled:
                    item.regions = self._next_strip(item.observation)
                    self._record_geometry(item.observation)
                else:
                    item.inspection_regions = item.observation.regions
                    item.regions = self._next_strip(item.observation)
                item.grid = None
                item.robot_pose = item.observation.robot_pose
            else:
                # 모름에는 이동 목표가 없다. 마지막 확인 범위에서 다시 관측한다.
                item.inspection_regions = item.inspection_regions or item.cleaned_regions
                item.robot_pose = None
            self._stage(LEAK_STAGE_REWORK, f'{command.attempt}회차 결과 {command.verdict.name}, '
                        '다시 청소')
            self._go(State.WAIT_CLEANING, '다음 회차 지시 대기')
            self._start_cleaning()

    # ── 내부 ─────────────────────────────────────────────
    def _with_margin(self, regions: BoxTuple) -> BoxTuple:
        return (bounding_box(regions).inflated(self.config.verify_margin_m),)

    def _begin_check(self, state: State) -> None:
        self._go(state, '비전에 확인 요청')
        self._incident.checks = RetryCounter(self.config.max_checks)
        self._verify()

    def _verify(self) -> None:
        item = self._incident
        regions = item.cleaned_regions if self.state == State.RECHECK else item.regions
        whole = (item.clean_attempt > 1 or self.config.grid_clean_enabled
                 or (self.config.clean_passes > 1 and self.state == State.RECHECK))
        if whole and self.state in (State.CHECK_DISTANCE, State.RECHECK):
            regions = item.inspection_regions + regions
        self._issue(Op.VERIFY, regions=self._with_margin(regions),
                    attempt=item.checks.failures + 1,
                    include_grid=self.config.grid_clean_enabled and self.state == State.CHECK_DISTANCE)

    def _issue(self, op: Op, **values) -> None:
        self._number += 1
        self.command = Command(self._number, op, **values)

    def _stage(self, stage: str, detail: str) -> None:
        self.ui_stage, self.detail = stage, detail

    def _go(self, state: State, reason: str) -> None:
        self._machine.transition(state, self._clock(), reason)
