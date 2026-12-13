"""Isaac 손목 카메라의 정합 프레임을 Task 청소 재검사 입력으로 바꾼다."""

from collections.abc import Callable
from math import isfinite
from time import monotonic

import numpy as np

from solvent.task_manager.post_clean_inspection import PostCleanRequest, WristRgbdFrame
from solvent.task_manager.post_clean_ros import PostCleanRosPublisher
from solvent.vision.floor_leak_check import usd_camera_to_optical


def wrist_frame_from_isaac(
    camera_frame: dict, intrinsics: np.ndarray, usd_camera_to_frame: np.ndarray,
    frame_id: str, stamp_sec: float,
) -> WristRgbdFrame:
    """
    같은 렌더 스텝에 얻은 RGB-D·카메라 자세·시뮬레이션 시각을 묶는다.

    camera_frame에는 RGBA와 distance_to_image_plane 주석이 포함되어야 한다.
    자세는 해당 프레임 시각의 USD 카메라에서 검사 좌표계로의 4x4 변환이다.
    """
    rgb = np.asarray(camera_frame['rgba'])
    depth = np.asarray(camera_frame['distance_to_image_plane'])
    if depth.ndim == 3 and depth.shape[-1] == 1:
        depth = depth[..., 0]
    return WristRgbdFrame(frame_id, stamp_sec, rgb.copy(), depth.copy(),
                          np.array(intrinsics, copy=True),
                          usd_camera_to_optical(usd_camera_to_frame))


class IsaacPostCleanCapture:
    """검사 자세가 확인된 뒤 새 손목 카메라 프레임 하나를 ROS에 발행한다."""

    def __init__(self, camera, publisher: PostCleanRosPublisher, *,
                 move_to_inspection: Callable[[PostCleanRequest], None],
                 inspection_ready: Callable[[], bool],
                 camera_pose: Callable[[], np.ndarray],
                 on_failure: Callable[[PostCleanRequest, str], None],
                 capture_timeout_sec: float) -> None:
        if not isfinite(capture_timeout_sec) or capture_timeout_sec <= 0:
            raise ValueError('손목 검사 대기 시간은 양의 유한값이어야 합니다.')
        self._camera = camera
        self._publisher = publisher
        self._move_to_inspection = move_to_inspection
        self._inspection_ready = inspection_ready
        self._camera_pose = camera_pose
        self._on_failure = on_failure
        self._timeout_sec = capture_timeout_sec
        self._request: PostCleanRequest | None = None
        self._ready_frame: int | None = None
        self._deadline = 0.0
        self._subscription = None

    def attach(self) -> None:
        """초기화된 Isaac 카메라와 Kit 업데이트 루프에 연결한다."""
        import omni.kit.app

        if self._subscription is not None:
            return
        self._camera.add_distance_to_image_plane_to_frame()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._subscription = stream.create_subscription_to_pop(lambda event: self.step())

    def arm(self, request: PostCleanRequest) -> None:
        """Task의 현재 재검사 요청을 등록하고 팔의 검사 자세 이동을 요청한다."""
        if self._request is not None:
            raise ValueError('이전 손목 검사가 진행 중입니다.')
        self._move_to_inspection(request)
        self._request = request
        self._ready_frame = None
        self._deadline = monotonic() + self._timeout_sec

    def step(self) -> bool:
        """Kit 업데이트를 막지 않고 자세와 새 렌더 프레임을 기다린다."""
        request = self._request
        if request is None:
            return False
        if monotonic() >= self._deadline:
            self._request = None
            self._on_failure(request, '손목 카메라의 검사 자세 또는 새 RGB-D 프레임 대기 초과')
            return False
        if not self._inspection_ready():
            self._ready_frame = None
            return False
        data = self._camera.get_current_frame(clone=True)
        number = data.get('rendering_frame')
        if not isinstance(number, (int, np.integer)):
            return False
        if self._ready_frame is None:
            self._ready_frame = number
            return False
        stamp_sec = data.get('rendering_time')
        if (number <= self._ready_frame or not isinstance(stamp_sec, (int, float, np.floating))
                or not isfinite(stamp_sec) or stamp_sec <= request.cleaned_at_sec
                or any(data.get(key) is None for key in ('rgba', 'distance_to_image_plane'))):
            return False
        if not np.size(data['rgba']) or not np.size(data['distance_to_image_plane']):
            return False
        self._request = None
        try:
            frame = wrist_frame_from_isaac(
                data, self._camera.get_intrinsics_matrix(), self._camera_pose(),
                request.frame_id, float(stamp_sec),
            )
            self._publisher.publish_frame(request, frame)
        except (KeyError, RuntimeError, TypeError, ValueError) as error:
            self._on_failure(request, f'손목 카메라 결과 발행 실패. {error}')
            return False
        return True

    def close(self) -> None:
        """카메라 검사 요청과 업데이트 구독을 해제한다."""
        self._request = None
        self._subscription = None


def bind_cleaning_demo(demo_type: type, capture: IsaacPostCleanCapture,
                       on_completed: Callable[[], PostCleanRequest | None]) -> type:
    """팀 흡입 데모의 정상 종료에만 후속 검사를 붙인 실행 클래스를 반환한다."""

    class InspectAfterSuction(demo_type):
        def _on_update(self, dt: float) -> None:
            was_running = not self.failed and self.t < self.plan.duration_sec
            super()._on_update(dt)
            if was_running and not self.failed and self.t >= self.plan.duration_sec:
                request = on_completed()
                if request is not None:
                    capture.arm(request)

    return InspectAfterSuction


def start_cleaning_with_recheck(
    demo_type: type, capture: IsaacPostCleanCapture,
    on_completed: Callable[[], PostCleanRequest | None], *, spill=None,
):
    """기존 흡입 데모 시작을 대신해 정상 완료 시 손목 검사까지 연결한다."""
    demo = bind_cleaning_demo(demo_type, capture, on_completed)(spill)
    capture.attach()
    try:
        return demo.start()
    except Exception:
        capture.close()
        raise
