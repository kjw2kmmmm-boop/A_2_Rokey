"""손목 CV 결과를 ROS 2 표준 문자열로 Task에 전달한다."""

from collections.abc import Callable
import json
from math import isfinite

from rclpy.node import Node
from std_msgs.msg import String

from .post_clean_inspection import (
    apply_post_clean_measurement,
    PostCleanReport,
    PostCleanRequest,
    WristRgbdFrame,
)
from .safety_supervisor import SafetySupervisor
from ..vision.post_clean_check import measure_post_clean, PostCleanMeasurement
from ..vision.spill_tracker import AreaVerdict, Box, SpillTracker

POST_CLEAN_RESULT_TOPIC = '/vision/post_clean_result'
_QUEUE_DEPTH = 10
_MAX_REGIONS = 2000


class PostCleanRosPublisher:
    """RealSense 프레임을 측정해 시도 식별 정보와 함께 발행한다."""

    def __init__(self, node: Node, max_residual_m2: float) -> None:
        self._max_residual_m2 = _finite_number(max_residual_m2, 'max_residual_m2')
        self._publisher = node.create_publisher(String, POST_CLEAN_RESULT_TOPIC, _QUEUE_DEPTH)

    def publish_frame(self, request: PostCleanRequest, frame: WristRgbdFrame) -> None:
        """흡입 종료 뒤 프레임을 측정하고 영상 대신 측정 결과만 보낸다."""
        stamp_sec = _finite_number(frame.stamp_sec, 'stamp_sec')
        if frame.frame_id != request.frame_id or stamp_sec <= request.cleaned_at_sec:
            raise ValueError('흡입 종료 이후 검사 좌표계에 정합된 프레임이 필요합니다.')
        measurement = measure_post_clean(
            frame.rgb, frame.depth_m, frame.intrinsics, frame.camera_to_frame, request.regions,
            max_residual_m2=self._max_residual_m2,
        )
        self._publisher.publish(String(data=json.dumps({
            'run_id': request.run_id,
            'incident_id': request.incident_id,
            'attempt': request.attempt,
            'frame_id': frame.frame_id,
            'stamp_sec': stamp_sec,
            'residual_area_m2': measurement.residual_area_m2,
            'coverage': measurement.coverage,
            'remaining': [[box.x_min_m, box.y_min_m, box.x_max_m, box.y_max_m]
                          for box in measurement.remaining],
        }, allow_nan=False)))


class PostCleanRosReceiver:
    """Task 노드에 붙어 현재 검사 요청의 결과만 감독기에 전달한다."""

    def __init__(self, node: Node, tracker: SpillTracker, supervisor: SafetySupervisor,
                 on_report: Callable[[PostCleanReport], None], *,
                 max_residual_m2: float, observation_max_age_sec: float) -> None:
        self._node = node
        self._tracker = tracker
        self._supervisor = supervisor
        self._on_report = on_report
        self._max_residual_m2 = _finite_number(max_residual_m2, 'max_residual_m2')
        self._max_age_sec = _finite_number(observation_max_age_sec, 'observation_max_age_sec')
        if self._max_age_sec <= 0:
            raise ValueError('관측 유효 시간은 양수여야 합니다.')
        self._request: PostCleanRequest | None = None
        self._last_stamp_sec = 0.0
        self._subscription = node.create_subscription(
            String, POST_CLEAN_RESULT_TOPIC, self._receive, _QUEUE_DEPTH,
        )

    def expect(self, request: PostCleanRequest) -> None:
        """흡입 종료 처리에서 만든 현재 검사 요청을 수신기에도 등록한다."""
        if request != self._request:
            self._request = request
            self._last_stamp_sec = request.cleaned_at_sec

    def _receive(self, message: String) -> None:
        request = self._request
        if request is None:
            return
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError('검사 결과는 JSON 객체여야 합니다.')
            if (payload['run_id'] != request.run_id
                    or payload['incident_id'] != request.incident_id
                    or type(payload['attempt']) is not int or payload['attempt'] != request.attempt
                    or payload['frame_id'] != request.frame_id):
                return
            stamp_sec = _finite_number(payload['stamp_sec'], 'stamp_sec')
            if stamp_sec <= self._last_stamp_sec:
                return
            measurement = _decode_measurement(payload, self._max_residual_m2)
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            self._node.get_logger().warning(
                f'청소 재검사 결과 거부. {error}', throttle_duration_sec=5.0,
            )
            return
        report = apply_post_clean_measurement(
            self._tracker, self._supervisor, request, request.frame_id, stamp_sec,
            self._node.get_clock().now().nanoseconds / 1_000_000_000, measurement,
            observation_max_age_sec=self._max_age_sec,
        )
        if report is None:
            return
        self._last_stamp_sec = stamp_sec
        if not self._supervisor.accepts_clean_result(request.incident_id, request.attempt):
            self._request = None
        self._on_report(report)


def _finite_number(value: object, field: str) -> float:
    if type(value) not in (int, float) or not isfinite(value) or value < 0:
        raise ValueError(f'{field}는 0 이상의 유한한 숫자여야 합니다.')
    return float(value)


def _decode_measurement(payload: dict, max_residual_m2: float) -> PostCleanMeasurement:
    coverage = _finite_number(payload['coverage'], 'coverage')
    area = _finite_number(payload['residual_area_m2'], 'residual_area_m2')
    raw_regions = payload['remaining']
    if coverage > 1 or not isinstance(raw_regions, list) or len(raw_regions) > _MAX_REGIONS:
        raise ValueError('관측 비율 또는 잔류 영역 개수가 잘못됐습니다.')
    remaining = tuple(Box(*row) for row in raw_regions)
    if coverage < 1.0:
        verdict = AreaVerdict.UNKNOWN
    elif area > max_residual_m2:
        if not remaining:
            raise ValueError('잔류 오염 면적이 기준을 넘으면 영역이 필요합니다.')
        verdict = AreaVerdict.REMAIN
    else:
        verdict = AreaVerdict.CLEAN
    return PostCleanMeasurement(verdict, area, coverage, remaining)
