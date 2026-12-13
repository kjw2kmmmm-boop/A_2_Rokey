"""노란 직선과 최신 센서 관측으로 저속 직선 이동 허용 여부를 계산한다."""

from dataclasses import dataclass
from math import isfinite
from typing import Literal

import numpy as np

from .floor_leak_check import hsv_255

Direction = Literal['forward', 'reverse']


@dataclass(frozen=True)
class LineCalibration:
    """카메라별 노란선의 정렬 기준. 이미지 좌표값은 영상 크기에 대한 비율이다."""

    near_x: float = .5
    far_x: float = .5
    tolerance_x: float = .035
    max_fit_error_x: float = .018
    require_dashes: bool = False

    def __post_init__(self) -> None:
        if (not 0 < self.near_x < 1 or not 0 < self.far_x < 1
                or not 0 < self.tolerance_x <= .1 or not 0 < self.max_fit_error_x <= .1):
            raise ValueError('카메라 정렬 기준값이 유효하지 않습니다.')


@dataclass(frozen=True)
class LineObservation:
    """검출한 노란 직선의 원·근거리 가로 위치와 정렬 판정."""

    near_x: float
    far_x: float
    aligned: bool


def observe_yellow_line(rgb: np.ndarray,
                        calibration: LineCalibration) -> LineObservation | None:
    """RGB 영상 하단에서 단일 직선 후보를 찾는다. 교차선이나 복수 후보는 거부한다."""
    if (rgb.ndim != 3 or rgb.shape[2] not in (3, 4) or rgb.dtype != np.uint8
            or min(rgb.shape[:2]) < 40):
        raise ValueError('최소 40×40 크기의 uint8 RGB/RGBA 영상이 필요합니다.')
    height, width = rgb.shape[:2]
    start, end = int(height * .48), int(height * .90)
    hue, saturation, value = hsv_255(rgb[start:end])
    mask = (hue >= 15) & (hue <= 38) & (saturation >= 100) & (value >= 100)
    rows, centers = [], []
    for y, row in enumerate(mask, start):
        edges = np.flatnonzero(np.diff(np.r_[False, row, False]))
        spans = [(int(a), int(b)) for a, b in edges.reshape(-1, 2) if b - a >= 3]
        if len(spans) > 1:
            return None
        if spans:
            left, right = spans[0]
            if right - left > .12 * width or left == 0 or right == width:
                return None
            centers.append((left + right - 1) / (2 * (width - 1)))
            rows.append(y / (height - 1))
    # 창고 중심선은 점선이다. 끊김을 허용하되 원·근 구간에 모두 관측이 있어야 한다.
    if len(rows) < 2:
        return None
    gaps = np.diff(rows)
    if calibration.require_dashes and not np.any(gaps >= 3 / (height - 1)):
        return None
    if (len(rows) < .35 * (end - start) or rows[0] > .55 or rows[-1] < .83
            or np.max(gaps) > .15):
        return None
    slope, intercept = np.polyfit(rows, centers, 1)
    residual = np.abs(np.asarray(centers) - (slope * np.asarray(rows) + intercept))
    if np.max(residual) > calibration.max_fit_error_x:
        return None
    far_x, near_x = slope * .55 + intercept, slope * .83 + intercept
    aligned = (abs(near_x - calibration.near_x) <= calibration.tolerance_x
               and abs(far_x - calibration.far_x) <= calibration.tolerance_x)
    return LineObservation(float(near_x), float(far_x), bool(aligned))


@dataclass(frozen=True)
class JogRequest:
    """방향·이동 속도·시간을 명시한 제한된 직선 이동 요청."""

    direction: Direction
    started_sec: float
    duration_sec: float = 1.
    speed_mps: float = .06

    def __post_init__(self) -> None:
        if (self.direction not in ('forward', 'reverse') or not isfinite(self.started_sec)
                or not 0 < self.duration_sec <= 2. or not 0 < self.speed_mps <= .10):
            raise ValueError('직선 이동은 2초 및 0.10 m/s 이하만 지원합니다.')


@dataclass(frozen=True)
class JogDecision:
    """시험용 종방향 속도 제안(m/s)과 이동 또는 정지의 사유."""

    speed_mps: float
    reason: str


def evaluate_jog(request: JogRequest, *, now_sec: float, image_stamp_sec: float,
                 image_direction: Direction, rgb: np.ndarray,
                 calibration: LineCalibration, obstacle_clear: bool | None,
                 obstacle_stamp_sec: float, max_age_sec: float = .25) -> JogDecision:
    """같은 시계의 영상과 장애물 상태가 모두 유효할 때만 속도를 계산한다."""
    if not isfinite(now_sec) or not request.started_sec <= now_sec < (
            request.started_sec + request.duration_sec):
        return JogDecision(0., 'outside_requested_window')
    if (not isfinite(max_age_sec) or not 0 < max_age_sec <= .5
            or image_direction != request.direction
            or not 0 <= now_sec - image_stamp_sec <= max_age_sec):
        return JogDecision(0., 'invalid_directional_frame')
    if obstacle_clear is not True or not 0 <= now_sec - obstacle_stamp_sec <= max_age_sec:
        return JogDecision(0., 'obstacle_not_confirmed_clear')
    try:
        observation = observe_yellow_line(rgb, calibration)
    except (AttributeError, ValueError):
        return JogDecision(0., 'invalid_directional_frame')
    if observation is None:
        return JogDecision(0., 'no_single_yellow_line')
    if not observation.aligned:
        return JogDecision(0., 'not_aligned')
    return JogDecision(request.speed_mps if request.direction == 'forward'
                       else -request.speed_mps, 'aligned')
