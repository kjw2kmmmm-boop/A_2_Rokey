"""
안전·인터럽트·복구(PKG-03)에서 쓰는 순수 판단 함수.

ROS 비의존 모듈이다. 근거는 SYSTEM_ARCHITECTURE A06과 IMPLEMENTATION_TASKS T03이다.

- 주입 잔량: 차단 시점의 실제량을 보존하고 max(0, 목표 - 실제량)만 다시 주입한다.
- 작업장 우선순위: 종료까지 기준 시간(잠정 15초) 이내 작업장을 먼저, 그 외에는
  오염과 가까운 작업장을 먼저 처리한다. 양쪽 모두 기준 이내인 동률 정책은 팀에서
  아직 정하지 않았으므로, 결정적인 임시 순서를 쓰고 `tie_unresolved`로 알린다.
- 재시도 한도: 횟수를 넘기면 더 시도하지 않고 호출자가 HOLD로 처리한다.
"""

from dataclasses import dataclass
from math import isfinite
from typing import Mapping, Optional

from ..facility.fill_model import (
    DEFAULT_FILL_RATE_LPS,
    DEFAULT_TARGET_VOLUME_L,
    validate_volume_l,
)

# 지침 T03·A06의 잠정 초기값. 노드가 생기면 config yaml 파라미터로 옮긴다.
DEFAULT_PRIORITY_WINDOW_SEC = 15.0

# A06 "최대 3회 청소(최초+2)". 안전 정책이 정한 한계라 상수로 둔다.
MAX_CLEANING_ATTEMPTS = 3


@dataclass(frozen=True)
class ResumePlan:
    """차단 후 재주입 계획. volume은 L, 시간은 s."""

    station_id: str
    volume_at_cutoff_l: float
    remaining_l: float
    remaining_sec: float


def resume_plan(
    station_id: str, volume_at_cutoff_l: float,
    target_l: float = DEFAULT_TARGET_VOLUME_L,
    rate_lps: float = DEFAULT_FILL_RATE_LPS,
) -> ResumePlan:
    """
    차단 시점 실제량에서 남은 양과 시간을 계산한다.

    이미 주입된 양은 보존하고 잔량만 다시 주입한다. 목표를 넘은 값은 잔량 0이다.
    잘못된 값(음수, 900 L 초과, NaN, 0 이하 유량)은 ValueError.
    """
    volume_l = validate_volume_l(volume_at_cutoff_l)
    target_l = validate_volume_l(target_l)
    if not isfinite(rate_lps) or rate_lps <= 0.0:
        raise ValueError(f'유량은 양의 유한값이어야 합니다: {rate_lps!r}')
    remaining_l = max(0.0, target_l - volume_l)
    return ResumePlan(station_id, volume_l, remaining_l, remaining_l / rate_lps)


@dataclass(frozen=True)
class StationUrgency:
    """작업장별 남은 주입 시간(s, 모르면 None)과 오염까지 거리(m, 모르면 None)."""

    station_id: str
    remaining_fill_sec: Optional[float]
    distance_to_spill_m: Optional[float]


@dataclass(frozen=True)
class StationPriority:
    """처리 순서와 동률 미해결 여부."""

    order: tuple[str, ...]
    tie_unresolved: bool


def _sort_value(value: Optional[float]) -> float:
    # 모르는 값은 가장 뒤로 보낸다. 모르는 값을 가깝다고 가정하지 않는다.
    return value if value is not None and isfinite(value) else float('inf')


def station_priority(
    stations: tuple[StationUrgency, ...],
    priority_window_sec: float = DEFAULT_PRIORITY_WINDOW_SEC,
) -> StationPriority:
    """
    누출 대응 중 작업장 처리 순서를 정한다.

    종료까지 `priority_window_sec` 이내인 작업장이 먼저이고, 그 안에서는 남은
    시간이 짧은 순서다. 나머지는 오염과 가까운 순서다. 기준 이내 작업장이 둘
    이상이면 동률 정책이 미확정이므로 `tie_unresolved=True`를 함께 반환한다.
    """
    if not isfinite(priority_window_sec) or priority_window_sec <= 0:
        raise ValueError('우선 기준 시간은 양의 유한값이어야 합니다.')
    ids = [station.station_id for station in stations]
    if len(set(ids)) != len(ids):
        raise ValueError(f'작업장 ID가 중복됩니다: {ids}')

    def within_window(station: StationUrgency) -> bool:
        remaining = station.remaining_fill_sec
        return remaining is not None and isfinite(remaining) and \
            0.0 <= remaining <= priority_window_sec

    urgent = sorted(
        (station for station in stations if within_window(station)),
        key=lambda station: (station.remaining_fill_sec, station.station_id))
    others = sorted(
        (station for station in stations if not within_window(station)),
        key=lambda station: (
            _sort_value(station.distance_to_spill_m), station.station_id))
    return StationPriority(
        tuple(station.station_id for station in (*urgent, *others)),
        tie_unresolved=len(urgent) > 1,
    )


def fill_end_conflict(
    planned_end_sec: Mapping[str, float],
    priority_window_sec: float = DEFAULT_PRIORITY_WINDOW_SEC,
) -> bool:
    """
    작업장들의 예정 종료 시각이 기준 시간 안에서 겹치는지 반환한다.

    Scheduler가 양쪽 작업장이 동시에 우선 구간에 들어가는 배정을 미리 피하는
    데 쓴다. 시각은 같은 시계의 초 단위다.
    """
    if not isfinite(priority_window_sec) or priority_window_sec <= 0:
        raise ValueError('우선 기준 시간은 양의 유한값이어야 합니다.')
    ends = sorted(planned_end_sec.values())
    if not all(isfinite(end) for end in ends):
        raise ValueError('예정 종료 시각은 유한해야 합니다.')
    return any(later - earlier <= priority_window_sec
               for earlier, later in zip(ends, ends[1:]))


class RetryBudget:
    """횟수 제한이 있는 시도 계수기. 한도를 넘으면 더 시도하지 않는다."""

    def __init__(self, max_attempts: int) -> None:
        """최대 시도 횟수(최초 시도 포함, 1 이상)를 받는다."""
        if isinstance(max_attempts, bool) or not isinstance(max_attempts, int) \
                or max_attempts < 1:
            raise ValueError('최대 시도 횟수는 1 이상의 정수여야 합니다.')
        self.max_attempts = max_attempts
        self.attempts = 0

    @property
    def exhausted(self) -> bool:
        """더 시도할 수 없으면 True."""
        return self.attempts >= self.max_attempts

    def try_next(self) -> Optional[int]:
        """다음 시도 번호(1부터)를 반환하고, 한도를 넘었으면 None."""
        if self.exhausted:
            return None
        self.attempts += 1
        return self.attempts
