"""
demo_pipe_visual 시험 (Isaac 없이).

- 시설 상태 → 진행률 → 자세 계산
- 자세 상수가 solvent_warehouse.usda 의 PipePose 변형(Folded/Connected)과 같은지 (텍스트로 읽는다)
- 실제 FakeFillFacility 로 연결·접기 동안 배관 자세가 시설 상태를 따라가는지
"""
from math import inf
from pathlib import Path
import re

import pytest

import demo_pipe_visual as visual
from fake_fill_facility import FakeFillFacility

REPO = Path(__file__).resolve().parents[3]
WAREHOUSE = REPO / 'isaac_sim/scenes/solvent_warehouse.usda'


@pytest.mark.parametrize('connected, moving_until, now, expected', [
    (False, -inf, 10.0, 0.0),       # 접혀 있음
    (True, -inf, 10.0, 1.0),        # 연결됨
    (True, 13.0, 10.0, 0.0),        # 연결 시작 순간
    (True, 13.0, 11.5, 0.5),        # 연결 중간
    (False, 13.0, 11.5, 0.5),       # 접기 중간
    (False, 13.0, 10.0, 1.0),       # 접기 시작 순간
    (True, 13.0, 14.0, 1.0),        # 시각이 지났는데 아직 advance 전
])
def test_pipe_progress(connected, moving_until, now, expected):
    assert visual.pipe_progress(connected, moving_until, now, 3.0) == pytest.approx(expected)


def test_pipe_progress_rejects_bad_motion_time():
    with pytest.raises(ValueError):
        visual.pipe_progress(True, 1.0, 0.0, 0.0)


@pytest.mark.parametrize('station', ['A', 'B'])
def test_pose_turns_first_then_drops(station):
    folded, connected = visual.pipe_pose(station, 0.0), visual.pipe_pose(station, 1.0)
    assert folded == visual.PipePose(90.0, 90.0, 0.0)
    assert connected.swing_deg == visual.CONNECTED_DEG[station]
    assert connected.stroke_z_m == pytest.approx(visual.CONNECTED_STROKE_Z_M)
    mid_turn = visual.pipe_pose(station, visual.ROTATE_SHARE / 2)
    assert mid_turn.stroke_z_m == 0.0                         # 다 돌기 전에는 내려가지 않는다
    assert mid_turn.swing_deg == pytest.approx((90.0 + visual.CONNECTED_DEG[station]) / 2)


def _variant_values(text, station_prim, variant):
    """작업장 Xform 의 displayName/station:id 뒤에 오는 첫 PipePose 변형에서 Swing 각도·stroke 를 읽는다."""
    start = text.index(f'custom uniform string station:id = "{"A" if station_prim == "North_4" else "B"}"')
    block = text[text.index('variantSet "PipePose"', start):]
    block = block[block.index(f'"{variant}" {{'):]
    swing = float(re.search(r'over "Swing"\s*\{\s*float xformOp:rotateZ = ([-\d.]+)', block).group(1))
    stroke = re.search(r'xformOp:translate:stroke = \(([^)]*)\)', block).group(1)
    return swing, tuple(float(v) for v in stroke.split(','))


@pytest.mark.parametrize('station, prim', [('A', 'North_4'), ('B', 'South_4')])
def test_constants_match_scene_variants(station, prim):
    text = WAREHOUSE.read_text(encoding='utf-8')
    folded_deg, folded_stroke = _variant_values(text, prim, 'Folded')
    connected_deg, connected_stroke = _variant_values(text, prim, 'Connected')
    assert folded_deg == visual.FOLDED_DEG
    assert connected_deg == visual.CONNECTED_DEG[station]
    assert folded_stroke == (visual.STROKE_X_M, visual.STROKE_Y_M, 0.0)
    assert connected_stroke == pytest.approx(
        (visual.STROKE_X_M, visual.STROKE_Y_M, visual.CONNECTED_STROKE_Z_M))


def test_follows_real_fake_facility():
    clock = [100.0]
    facility = FakeFillFacility(lambda: clock[0], ('N_1', 'N_2'), prefilled=())

    def progress(station):
        site = facility._sites[station]
        return visual.pipe_progress(site.connected, site.moving_until, clock[0], facility.pipe_motion_sec)

    assert progress('A') == 0.0
    facility.connect('A', 'N_1')
    clock[0] += facility.pipe_motion_sec / 2
    facility.advance()
    assert 0.0 < progress('A') < 1.0 and not facility.connected_tank('A')
    clock[0] += facility.pipe_motion_sec
    facility.advance()
    assert progress('A') == 1.0 and facility.connected_tank('A') == 'N_1'
    facility.fold('A')
    clock[0] += facility.pipe_motion_sec / 2
    facility.advance()
    assert 0.0 < progress('A') < 1.0
    clock[0] += facility.pipe_motion_sec
    facility.advance()
    assert progress('A') == 0.0 and facility.folded('A')
    assert progress('B') == 0.0


def test_mask_needed_while_moving_connected_and_shortly_after_folding():
    assert not visual.mask_needed(0.0, -inf, 100.0)            # 한 번도 안 움직임: 감지기가 그대로 본다
    assert visual.mask_needed(0.3, inf, 100.0)                 # 움직이는 중
    assert visual.mask_needed(1.0, inf, 100.0)                 # 연결됨
    assert visual.mask_needed(0.0, 99.0, 100.0)                # 접힌 지 1 s (HOLD 2 s 안)
    assert not visual.mask_needed(0.0, 97.0, 100.0)            # 접힌 지 3 s


def test_mask_circle_covers_measured_pipe_range_within_launch_radius():
    # 2026-12-18 108 에서 잰 A 배관 Swing 범위 (접힘·연결)
    x, y, need = visual.mask_circle([(9.55, 6.75, 10.43, 6.85), (10.35, 5.95, 10.45, 6.83)])
    assert abs(x - 10.0) < 1e-9 and abs(y - 6.4) < 1e-9
    assert need <= visual.PIPE_MASK_RADIUS_M


def test_mask_radius_matches_vision_launch():
    launch = (Path(__file__).resolve().parents[3] / 'src/solvent/launch/vision.launch.py').read_text()
    radius = float(re.search(r"radius_m', ([0-9.]+)\)", launch).group(1))
    assert radius == visual.PIPE_MASK_RADIUS_M
    assert all(f"'{robot_id}'" in launch for robot_id in visual.PIPE_MASK_IDS.values())
