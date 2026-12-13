"""흡입 종료 후 촬영한 RealSense 판정을 현재 Task 청소 시도에 전달한다."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .cleaning_plan import apply_clean_verdict
from .safety_supervisor import SafetyAction, SafetySupervisor
from ..vision.post_clean_check import measure_post_clean, PostCleanMeasurement
from ..vision.spill_tracker import AreaVerdict, Box, SpillTracker


@dataclass(frozen=True)
class PostCleanRequest:
    """Task가 흡입 종료를 받은 후 검사할 사건, 시도와 기존 오염 영역."""

    run_id: str
    incident_id: str
    attempt: int
    frame_id: str
    cleaned_at_sec: float
    regions: tuple[Box, ...]


@dataclass(frozen=True)
class WristRgbdFrame:
    """동일 시각에 정합한 손목 RGB-D와 검사 좌표계 기준 광학 자세."""

    frame_id: str
    stamp_sec: float
    rgb: np.ndarray
    depth_m: np.ndarray
    intrinsics: np.ndarray
    camera_to_frame: np.ndarray


@dataclass(frozen=True)
class PostCleanReport:
    """Task가 받은 검사 식별자, 시각, 관측값과 후속 동작."""

    request: PostCleanRequest
    stamp_sec: float
    measurement: PostCleanMeasurement
    actions: tuple[SafetyAction, ...]


def request_post_clean(
    tracker: SpillTracker, supervisor: SafetySupervisor, incident_id: str,
    attempt: int, cleaned_at_sec: float,
) -> PostCleanRequest | None:
    """흡입 종료가 보고된 현재 시도의 오염 영역을 검사 요청으로 고정한다."""
    regions = tracker.inspection_regions(incident_id)
    if (not regions or tracker.run_id != supervisor.run_id or not isfinite(cleaned_at_sec)
            or cleaned_at_sec < 0 or not supervisor.accepts_clean_result(incident_id, attempt)):
        return None
    return PostCleanRequest(supervisor.run_id, incident_id, attempt, tracker.frame_id,
                            cleaned_at_sec, regions)


def inspect_after_cleaning(
    tracker: SpillTracker, supervisor: SafetySupervisor,
    request: PostCleanRequest, frame: WristRgbdFrame, now_sec: float, *,
    max_residual_m2: float, observation_max_age_sec: float,
) -> PostCleanReport | None:
    """
    현재 시도에 속한 흡입 종료 이후 프레임만 측정해 Task에 전달한다.

    UNKNOWN은 측정 보고만 반환한다. 기존 오염 영역과 현재 청소 시도를 유지해
    다른 카메라 자세에서 다시 검사할 수 있게 한다. 버린 결과는 None이다.
    """
    if not is_current_post_clean_frame(
        tracker, supervisor, request, frame.frame_id, frame.stamp_sec,
        now_sec, observation_max_age_sec,
    ):
        return None
    measurement = measure_post_clean(
        frame.rgb, frame.depth_m, frame.intrinsics, frame.camera_to_frame, request.regions,
        max_residual_m2=max_residual_m2,
    )
    return apply_post_clean_measurement(
        tracker, supervisor, request, frame.frame_id, frame.stamp_sec, now_sec,
        measurement, observation_max_age_sec=observation_max_age_sec,
    )


def is_current_post_clean_frame(
    tracker: SpillTracker, supervisor: SafetySupervisor, request: PostCleanRequest,
    frame_id: str, stamp_sec: float, now_sec: float, observation_max_age_sec: float,
) -> bool:
    """프레임이 현재 실행과 청소 시도에 해당하고 신선한지 검사한다."""
    times = (now_sec, stamp_sec, request.cleaned_at_sec, observation_max_age_sec)
    if (not all(isfinite(value) for value in times) or observation_max_age_sec <= 0
            or not 0 <= request.cleaned_at_sec < stamp_sec <= now_sec
            or now_sec - stamp_sec > observation_max_age_sec
            or request.run_id != supervisor.run_id or request.run_id != tracker.run_id
            or frame_id != request.frame_id or frame_id != tracker.frame_id
            or request.regions != tracker.inspection_regions(request.incident_id)
            or not supervisor.accepts_clean_result(request.incident_id, request.attempt)):
        return False
    return True


def apply_post_clean_measurement(
    tracker: SpillTracker, supervisor: SafetySupervisor, request: PostCleanRequest,
    frame_id: str, stamp_sec: float, now_sec: float, measurement: PostCleanMeasurement, *,
    observation_max_age_sec: float,
) -> PostCleanReport | None:
    """검증된 측정값을 현재 Task에 반영한다. UNKNOWN이면 청소 시도를 유지한다."""
    if not is_current_post_clean_frame(
        tracker, supervisor, request, frame_id, stamp_sec, now_sec, observation_max_age_sec,
    ):
        return None
    safety_actions = supervisor.tick(now_sec)
    if safety_actions:
        return PostCleanReport(request, stamp_sec, measurement, safety_actions)
    if not supervisor.accepts_clean_result(request.incident_id, request.attempt):
        return None
    if measurement.verdict is AreaVerdict.UNKNOWN:
        return PostCleanReport(request, stamp_sec, measurement, ())
    actions = apply_clean_verdict(
        tracker, supervisor, now_sec, request.incident_id, request.attempt,
        frame_id, stamp_sec, measurement.verdict, measurement.remaining,
    )
    if actions is None:
        return None
    return PostCleanReport(request, stamp_sec, measurement, actions)
