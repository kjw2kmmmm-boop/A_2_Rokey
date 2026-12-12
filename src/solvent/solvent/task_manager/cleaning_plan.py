"""
청소 목표점 순서와 CV 판정·복구의 추적기-감독기 연동 (PKG-06 Mock).

ROS 비의존 순수 모듈이다. 근거는 SYSTEM_ARCHITECTURE A06, IMPLEMENTATION_TASKS T06이다.

- 외곽부터 안쪽으로 청소한다(외곽 청소 → CV 확인 → 청결 영역 진입). 영역별로
  묶고, 각 영역 안에서는 경계에 가까운 점부터(링 순서) 청소한다.
- 노즐 목표점만 계산한다. 툴 장착 방식, 실제 노즐 위치 연동, 닦기 세부는 계약 미정이다.
- CV 판정은 추적기와 감독기가 함께 받아들일 때만 양쪽에 적용한다. 한쪽만 반영돼
  영역과 상태가 어긋나지 않게 하기 위해서다.
- 복구는 추적기가 해당 사건의 CLEAN을 확인하고 있을 때만 승인하고, 승인 직후 사건을 닫는다.
"""

from math import ceil, hypot, isfinite
from typing import Optional

from .safety_policy import ResumePlan
from .safety_supervisor import CleanResult, SafetyAction, SafetySupervisor
from ..vision.spill_tracker import AreaVerdict, Box, SpillTracker

# 목표점이 지나치게 많아지는 입력(아주 작은 노즐, 아주 큰 영역)을 막는 상한.
MAX_CLEANING_TARGETS = 2000

# 부동소수 나눗셈 오차(예: 0.3/0.1 = 2.9999…)로 열·행이 하나 더 생기지 않게 반올림하는 자릿수.
_GRID_ROUND_DIGITS = 9

_VERDICT_TO_RESULT = {
    AreaVerdict.CLEAN: CleanResult.CLEAN,
    AreaVerdict.REMAIN: CleanResult.DIRTY,
    AreaVerdict.UNKNOWN: CleanResult.UNKNOWN,
}


def to_clean_result(verdict: AreaVerdict) -> CleanResult:
    """CV 재확인 판정을 안전 감독기의 청소 결과로 바꾼다. 모르는 값은 UNKNOWN."""
    return _VERDICT_TO_RESULT.get(verdict, CleanResult.UNKNOWN)


def _cells(length_m: float, nozzle_radius_m: float) -> int:
    return max(1, ceil(round(length_m / nozzle_radius_m, _GRID_ROUND_DIGITS)))


def _boundary_distance(point: tuple[float, float], region: Box) -> float:
    x, y = point
    return min(x - region.x_min_m, region.x_max_m - x, y - region.y_min_m, region.y_max_m - y)


def cleaning_targets(
    regions: tuple[Box, ...], nozzle_radius_m: float,
) -> tuple[tuple[float, float], ...]:
    """
    오염 영역을 덮는 노즐 목표점(x, y, m)을 외곽에서 안쪽 순서로 반환한다.

    영역은 (x_min, y_min) 순서로 하나씩 끝낸다. 각 영역 안에서는 경계까지 거리가
    짧은 점부터이며, 같으면 (x, y) 순서다. 간격은 노즐 반경 이하라 인접 청소 원이 겹친다.
    앞 영역의 목표점과 반경 절반 안에 있는 점은 중복으로 보고 뺀다.
    목표점이 상한을 넘으면 ValueError.
    """
    if not isfinite(nozzle_radius_m) or nozzle_radius_m <= 0:
        raise ValueError('노즐 반경은 양의 유한값이어야 합니다.')
    ordered: list[tuple[float, float]] = []
    for region in sorted(regions, key=lambda box: (box.x_min_m, box.y_min_m,
                                                   box.x_max_m, box.y_max_m)):
        columns = _cells(region.x_max_m - region.x_min_m, nozzle_radius_m)
        rows = _cells(region.y_max_m - region.y_min_m, nozzle_radius_m)
        if len(ordered) + columns * rows > MAX_CLEANING_TARGETS:
            raise ValueError('청소 목표점이 상한을 넘습니다. 노즐 반경이나 영역을 확인하세요.')
        step_x = (region.x_max_m - region.x_min_m) / columns
        step_y = (region.y_max_m - region.y_min_m) / rows
        points = [
            (round(region.x_min_m + step_x * (column + 0.5), 6),
             round(region.y_min_m + step_y * (row + 0.5), 6))
            for column in range(columns) for row in range(rows)]
        points.sort(key=lambda point: (_boundary_distance(point, region), point))
        for point in points:
            if all(hypot(point[0] - x, point[1] - y) > nozzle_radius_m / 2
                   for x, y in ordered):
                ordered.append(point)
    return tuple(ordered)


def apply_clean_verdict(
    tracker: SpillTracker, supervisor: SafetySupervisor, now_sec: float,
    incident_id: str, attempt: int, frame_id: str, stamp_sec: float,
    verdict: AreaVerdict, remaining: tuple[Box, ...] = (),
) -> Optional[tuple[SafetyAction, ...]]:
    """
    CV 재확인 한 건을 추적기와 감독기에 함께 적용한다.

    감독기가 그 사건·시도의 결과를 받을 수 있고 추적기도 보고를 받아들일 때만 양쪽에
    반영하고 감독기 동작을 반환한다. 어느 한쪽이라도 거부하면 아무것도 바꾸지 않고 None.
    """
    if not supervisor.accepts_clean_result(incident_id, attempt):
        return None
    if not tracker.verify_area(incident_id, frame_id, stamp_sec, verdict, now_sec, remaining):
        return None
    return supervisor.report_clean_result(now_sec, incident_id, attempt,
                                          to_clean_result(verdict))


def approve_recovery_with_tracker(
    tracker: SpillTracker, supervisor: SafetySupervisor, now_sec: float, approved: bool,
) -> Optional[tuple[ResumePlan, ...]]:
    """
    추적기가 해당 사건의 CLEAN을 확인하고 있을 때만 복구를 승인하고 사건을 닫는다.

    감독기 조건이 맞지 않거나 추적기가 CLEAN이 아니면 None이며 양쪽 모두 그대로다.
    """
    incident_id = supervisor.incident_id
    if incident_id is None or not tracker.is_clean(incident_id):
        return None
    plans = supervisor.approve_recovery(now_sec, approved)
    if plans is not None:
        tracker.close_incident(incident_id)
    return plans
