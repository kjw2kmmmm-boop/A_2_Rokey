"""독립 센서 관측으로 좌우 90도 회전과 정지 후 노란선 재획득을 확인한다."""

from dataclasses import dataclass
from math import atan2, cos, degrees, isfinite, pi, radians, sin
from typing import Literal

import numpy as np

from .forklift_line_jog import LineCalibration, observe_yellow_line

_EPS = 1e-9


@dataclass(frozen=True)
class TurnFrame:
    """촬영 시각과 카메라별 프레임 번호를 원본 영상과 함께 전달한다."""

    camera_id: str
    sequence: int
    stamp_sec: float
    rgb: np.ndarray


@dataclass(frozen=True)
class TurnObservation:
    """동일 시계에 맞춘 차체, 정지, 회전 영역, 적재, 영상 관측."""

    stamp_sec: float
    yaw_rad: float
    stopped: bool | None
    swept_area_clear: bool | None
    stopped_stamp_sec: float
    area_stamp_sec: float
    load_stamp_sec: float
    load_tank_id: str | None = None
    load_stable: bool | None = None
    frame: TurnFrame | None = None


class _QuarterTurnCheck:
    """회전 센서·프레임 하위 검사. 주행 완료 판정은 LoadedExitCheck가 맡는다."""

    def __init__(self, direction: Literal['left', 'right'], started_sec: float, *,
                 expected_load_tank_id: str | None, camera_id: str,
                 calibration: LineCalibration = LineCalibration(require_dashes=True),
                 timeout_sec: float = 12., max_age_sec: float = .25,
                 max_sample_gap_sec: float = .25, max_yaw_rate_radps: float = radians(30),
                 angle_tolerance_rad: float = radians(3), stop_hold_sec: float = .5,
                 stop_yaw_drift_rad: float = radians(.5)) -> None:
        if (direction not in ('left', 'right') or not isfinite(started_sec) or not camera_id
                or expected_load_tank_id == ''
                or not all(isfinite(v) and v > 0 for v in (
                    timeout_sec, max_age_sec, max_sample_gap_sec, max_yaw_rate_radps,
                    angle_tolerance_rad, stop_hold_sec, stop_yaw_drift_rad))
                or max_age_sec > .5 or max_sample_gap_sec > .5
                or max_yaw_rate_radps * max_sample_gap_sec >= pi
                or not stop_yaw_drift_rad < angle_tolerance_rad < pi / 4):
            raise ValueError('90도 회전 검증 설정이 잘못됐습니다.')
        self.direction = direction
        self.status, self.reason = 'wait_start', 'waiting_for_initial_stop'
        self._start, self._timeout, self._age = started_sec, timeout_sec, max_age_sec
        self._gap, self._max_rate = max_sample_gap_sec, max_yaw_rate_radps
        self._tolerance = angle_tolerance_rad
        self._hold, self._drift = stop_hold_sec, stop_yaw_drift_rad
        self._expected_load, self._camera_id = expected_load_tank_id, camera_id
        self._calibration = calibration
        self._last_now = float('-inf')
        self._signals = {}
        self._hold_since = self._hold_yaw = None
        self._frame_seq, self._frame_stamp = -1, float('-inf')
        self._progress = 0.

    @property
    def progress_deg(self) -> float:
        """요청 방향 기준 누적 회전 각도(deg)."""
        return degrees(self._progress)

    def _fail(self, reason: str) -> str:
        self.status, self.reason = 'failed', reason
        return 'stop'

    @staticmethod
    def _delta(angle: float, prior: float) -> float:
        diff = angle - prior
        return atan2(sin(diff), cos(diff))

    def _check_signal(self, name, stamp, value, now) -> str | None:
        if stamp is None or not isfinite(stamp) or stamp > now or now - stamp > self._age + _EPS:
            return 'stale_' + name
        previous = self._signals.get(name)
        if previous is not None:
            old_stamp, old_value = previous
            if stamp < old_stamp or (stamp == old_stamp and value != old_value):
                return 'inconsistent_' + name
            if stamp - old_stamp > self._gap + _EPS:
                return 'gap_' + name
        return None

    def _new_frame(self, frame, now) -> bool:
        if (frame is None or frame.camera_id != self._camera_id
                or frame.sequence <= self._frame_seq
                or not isfinite(frame.stamp_sec) or frame.stamp_sec <= self._frame_stamp
                or not 0 <= now - frame.stamp_sec <= self._age + _EPS):
            return False
        self._frame_seq, self._frame_stamp = frame.sequence, frame.stamp_sec
        return True

    def _held(self, observation: TurnObservation) -> bool:
        if observation.stopped is not True:
            self._hold_since = self._hold_yaw = None
            return False
        stamp = min(observation.stopped_stamp_sec, observation.stamp_sec)
        if stamp < self._start:
            return False
        if (self._hold_since is None or
                abs(self._delta(observation.yaw_rad, self._hold_yaw)) > self._drift):
            self._hold_since, self._hold_yaw = stamp, observation.yaw_rad
        return stamp - self._hold_since + _EPS >= self._hold

    def step(self, observation: TurnObservation, now_sec: float) -> str:
        """관측 결손은 정지를 래치하고, 요구 조건을 모두 충족했을 때만 완료한다."""
        if self.status in ('failed', 'complete'):
            return 'stop'
        if not self._start <= now_sec < self._start + self._timeout:
            return self._fail('turn_timeout')
        if now_sec < self._last_now or not isfinite(observation.yaw_rad):
            return self._fail('invalid_yaw_observation')
        self._last_now = now_sec
        previous_yaw = self._signals.get('yaw')
        signals = (
            ('yaw', observation.stamp_sec, observation.yaw_rad),
            ('stopped', observation.stopped_stamp_sec, observation.stopped),
            ('area', observation.area_stamp_sec, observation.swept_area_clear),
            ('load', observation.load_stamp_sec,
             (observation.load_tank_id, observation.load_stable)),
        )
        for name, stamp, value in signals:
            problem = self._check_signal(name, stamp, value, now_sec)
            if problem:
                return self._fail(problem)
            self._signals[name] = stamp, value
        if observation.swept_area_clear is not True:
            return self._fail('swept_area_not_clear')
        if observation.stopped is None:
            return self._fail('stop_state_unknown')
        if (observation.load_tank_id != self._expected_load
                or observation.load_stable is not True):
            return self._fail('expected_load_not_stable')

        fresh_frame = self._new_frame(observation.frame, now_sec)
        if previous_yaw is not None and observation.stamp_sec > previous_yaw[0]:
            elapsed = observation.stamp_sec - previous_yaw[0]
            delta = self._delta(observation.yaw_rad, previous_yaw[1])
            if abs(delta) > self._max_rate * elapsed + _EPS:
                return self._fail('yaw_rate_exceeded')
            if self.status != 'wait_start':
                self._progress += delta if self.direction == 'left' else -delta
        if self.status == 'wait_start':
            if not self._held(observation):
                return 'stop'
            self.status, self.reason = 'turning', 'awaiting_90_degrees'
            self._hold_since = self._hold_yaw = None
            return self.direction

        remaining = pi / 2 - self._progress
        if self._progress < -self._tolerance - _EPS or remaining < -self._tolerance - _EPS:
            return self._fail('wrong_direction_or_overshoot')
        if self.status == 'turning' and remaining > self._tolerance + _EPS:
            return self.direction
        if remaining > self._tolerance + _EPS:
            return self._fail('heading_outside_target_after_stop')
        self.status, self.reason = 'settling', 'waiting_for_stop_and_new_line'
        if self._held(observation) and fresh_frame:
            frame = observation.frame
            if frame.stamp_sec + _EPS >= self._hold_since + self._hold:
                try:
                    line = observe_yellow_line(frame.rgb, self._calibration)
                except (AttributeError, ValueError):
                    line = None
                if line is not None and line.aligned:
                    self.status, self.reason = 'complete', 'quarter_turn_and_new_line_confirmed'
        return 'stop'
