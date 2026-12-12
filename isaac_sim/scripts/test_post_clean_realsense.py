"""청소 데모 종료와 손목 카메라 재검사 사이의 연결을 검증한다."""

from types import SimpleNamespace

from isaac_sim.scripts import post_clean_realsense
import numpy as np
import pytest
from solvent.task_manager.post_clean_inspection import PostCleanRequest
from solvent.vision.spill_tracker import Box


class Demo:
    """팀 흡입 데모의 경로 진행 및 중단을 대체한다."""

    def __init__(self) -> None:
        self.failed = False
        self.t = 0.0
        self.plan = SimpleNamespace(duration_sec=1.0)

    def _on_update(self, dt: float) -> None:
        self.t += dt


@pytest.mark.parametrize('failed', [False, True])
def test_inspection_waits_for_natural_finish_and_fresh_frame(failed: bool) -> None:
    """실패한 흡입은 제외하고, 새 프레임을 한 번만 발행한다."""
    request = PostCleanRequest('run', 'incident', 1, 'map', 1.6, (Box(0, 0, 1, 1),))
    rgb = np.full((4, 4, 4), 170, dtype=np.uint8)
    data = {'rendering_frame': 10, 'rendering_time': 1.65, 'rgba': rgb,
            'distance_to_image_plane': np.ones((4, 4, 1))}
    camera = SimpleNamespace(get_current_frame=lambda **kwargs: dict(data),
                             get_intrinsics_matrix=lambda: np.eye(3))
    moved, sent, failures = [], [], []
    ready = False
    capture = post_clean_realsense.IsaacPostCleanCapture(
        camera, SimpleNamespace(publish_frame=lambda req, frame: sent.append((req, frame))),
        move_to_inspection=moved.append, inspection_ready=lambda: ready,
        camera_pose=lambda: np.eye(4), on_failure=lambda req, reason: failures.append(reason),
        capture_timeout_sec=5.0,
    )
    demo = post_clean_realsense.bind_cleaning_demo(Demo, capture, lambda: request)()
    demo._on_update(0.5)
    assert moved == [] and not capture.step()
    demo.failed = failed
    demo._on_update(0.5)
    assert not capture.step() and sent == []
    if failed:
        assert moved == []
        return
    assert moved == [request]
    ready = True
    assert not capture.step()  # 검사 자세가 처음 확인됐을 때 이미 있던 프레임.
    assert not capture.step()
    data.update(rendering_frame=11, rendering_time=1.5)
    assert not capture.step()  # 렌더 번호가 바뀌어도 흡입 종료 이전 영상은 제외한다.
    data.update(rendering_frame=12, rendering_time=1.8)
    assert capture.step()
    demo._on_update(0.5)
    assert moved == [request] and not capture.step() and not failures
    assert len(sent) == 1 and sent[0][1].stamp_sec == 1.8
    assert sent[0][1].depth_m.shape == (4, 4)


def test_capture_timeout_reports_failure_without_publishing(monkeypatch) -> None:
    """검사 자세를 확인하지 못하면 기한이 지나 실패를 전달한다."""
    request = PostCleanRequest('run', 'incident', 1, 'map', 1.6, (Box(0, 0, 1, 1),))
    now = 0.0
    monkeypatch.setattr(post_clean_realsense, 'monotonic', lambda: now)
    failures = []
    capture = post_clean_realsense.IsaacPostCleanCapture(
        None, None, move_to_inspection=lambda req: None, inspection_ready=lambda: False,
        camera_pose=lambda: np.eye(4), on_failure=lambda req, reason: failures.append(req),
        capture_timeout_sec=2.0,
    )
    capture.arm(request)
    now = 2.0
    assert not capture.step() and failures == [request]
    assert not capture.step() and failures == [request]
