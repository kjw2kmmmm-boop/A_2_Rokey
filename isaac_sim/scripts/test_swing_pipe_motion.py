"""Task 명령의 배관 펼침·접기 순서를 검토 씬 샘플로 검증한다."""

from pathlib import Path
from types import SimpleNamespace

from isaac_sim.scripts.swing_pipe_motion import SwingPipeMotion
import pytest


def _assert_motion_timing(motion: SwingPipeMotion) -> None:
    assert motion.is_at('A', 'folded') and motion.is_at('B', 'folded')
    motion.request('A', 'deploy', 1.0)
    motion.step(11.0)
    assert not motion.is_at('A', 'deployed')
    motion.step(12.5)
    assert motion.is_at('A', 'deployed') and motion.is_at('B', 'folded')
    motion.request('A', 'rollback', 13.0)
    motion.step(23.0)
    assert not motion.is_at('A', 'folded')
    motion.step(24.5)
    assert motion.is_at('A', 'folded')
    assert motion.rollback_duration_sec == 11.5


def test_pipe_rotation_time_without_usd(monkeypatch) -> None:
    """회전 10초와 상승·하강 1.5초를 섞어 적용하는 순서를 검증한다."""
    samples = SimpleNamespace(GetTimeSamples=lambda: [0, 480], Get=lambda time: time)
    prim = SimpleNamespace(GetAttribute=lambda name: samples)
    stage = SimpleNamespace(GetTimeCodesPerSecond=lambda: 24, GetPrimAtPath=lambda path: prim)
    frames = []
    monkeypatch.setattr(SwingPipeMotion, '_write_pose',
                        lambda self, station, code: frames.append((station, code)))
    _assert_motion_timing(SwingPipeMotion(stage))
    assert frames[:2] == [('A', 72), ('B', 72)]
    assert frames[2:4] == [('A', 132), ('A', 168)]
    assert frames[-1] == ('A', 408)


def test_task_pipe_motion_composes_with_review_scene() -> None:
    """실제 검토 씬 원본에 쓰지 않고 배관 자세를 적용한다."""
    pytest.importorskip('pxr')
    from pxr import Usd

    path = Path(__file__).resolve().parents[1] / 'scenes/solvent_swing_fill_review.usda'
    stage = Usd.Stage.Open(str(path))
    before = stage.GetRootLayer().ExportToString()
    _assert_motion_timing(SwingPipeMotion(stage))
    assert stage.GetRootLayer().ExportToString() == before
