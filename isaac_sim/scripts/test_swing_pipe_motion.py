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


def test_extra_drop_only_changes_vertical_phase(monkeypatch) -> None:
    """A/B의 회전 높이, 278 mm 하강과 회전 전 상승을 검증한다."""
    from collections import namedtuple

    Vec = namedtuple('Vec', 'x y z')
    times = [72, 132, 168, 312, 348, 408]
    stroke_values = {code: Vec(0, .8, -.123 if 168 <= code <= 312 else 0) for code in times}
    stroke = SimpleNamespace(GetTimeSamples=lambda: times, Get=stroke_values.__getitem__)
    rotation = SimpleNamespace(GetTimeSamples=lambda: times, Get=lambda code: float(code))
    prim = SimpleNamespace(GetAttribute=lambda name: stroke if 'stroke' in name else rotation)
    stage = SimpleNamespace(GetTimeCodesPerSecond=lambda: 24, GetPrimAtPath=lambda path: prim)
    frames = {}
    monkeypatch.setattr(SwingPipeMotion, '_write_pose',
                        lambda self, station, code: frames.update({station: code}))
    motion = SwingPipeMotion(stage, extra_drop_m=.155)
    descent_sec = 1.5 * .278 / .123

    for station in ('A', 'B'):
        values = motion._tracks[station][-1][2]
        assert values[1].z == 0
        assert values[2].z == pytest.approx(-.278)
        assert 1.53 + values[2].z - .14 == pytest.approx(1.112)
        assert values[4].z == 0
        assert all(value.y == .8 for value in values)
        motion.request(station, 'deploy', 0.)
    motion.step(10.)
    assert frames == {'A': 132, 'B': 132}
    motion.step(10. + descent_sec + .001)
    assert all(motion.is_at(station, 'deployed') for station in ('A', 'B'))
    motion.request('A', 'rollback', 20.)
    motion.step(20. + descent_sec)
    assert frames['A'] == pytest.approx(348.)
    assert motion.rollback_duration_sec == pytest.approx(10. + descent_sec)


def test_authored_ab_seat_matches_upper_ibc_neck() -> None:
    """원본 IBC·A/B 샘플의 연결 기준과 수직 여유를 함께 확인한다."""
    import re

    from isaac_sim.scripts.ibc_placement_observer import IBC_COUPLING_NECK

    root = Path(__file__).resolve().parents[1]
    facility = root / 'assets/solvent_facility/assets'
    tank = (facility / 'ibc/assets/ibc_tank.usda').read_text()
    pallet = (facility / 'ibc/ibc_pallet_preview.usda').read_text()
    pipe = (facility / 'swing_fill_station.usda').read_text()
    scene = (root / 'scenes/solvent_swing_fill_review.usda').read_text()

    def prim_body(source, name):
        return source.split(f'"{name}"', 1)[1].split('}', 1)[0]

    def number(body, key):
        return float(re.search(re.escape(key) + r' = (-?[0-9.]+)', body)[1])

    def translate_z(body):
        return float(re.search(r'xformOp:translate = \([^,]+, [^,]+, ([^)]+)\)', body)[1])

    group, neck_name = IBC_COUPLING_NECK.split('/')[-2:]
    top_valve = tank.split(f'"{group}"', 1)[1]  # matches both 'def "X"' and 'def Xform "X"'
    neck = prim_body(top_valve, neck_name)
    neck_radius = number(neck, 'double radius')
    neck_height = number(neck, 'double height')
    lip_z = translate_z(prim_body(pallet, 'ibc_tank')) + translate_z(neck) + neck_height / 2
    coupler_z = translate_z(prim_body(pipe, 'Coupler'))
    mating_z = translate_z(prim_body(pipe, 'MatingPoint'))
    assert neck_radius == pytest.approx(.025)
    assert lip_z == pytest.approx(1.267)
    descents = re.findall(r'168: \(0, 0\.8, (-?[0-9.]+)\)', scene)
    assert len(descents) == 2
    for sample in descents:
        drop = float(sample)
        assert -drop == pytest.approx(.123)
        assert coupler_z + mating_z + drop == pytest.approx(lip_z)

    wall = prim_body(pipe, 'Wall_00')
    points_text = re.search(r'point3f\[\] points = \[(.+)\]', wall)[1]
    points = [tuple(map(float, point.split(', ')))
              for point in re.findall(r'\(([^)]+)\)', points_text)]
    lowest_wall_z = coupler_z + float(descents[0]) + min(point[2] for point in points)
    assert lowest_wall_z - (lip_z - neck_height) == pytest.approx(.010)
