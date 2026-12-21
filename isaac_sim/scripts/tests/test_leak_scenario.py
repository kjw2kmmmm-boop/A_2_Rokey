"""leak_scenario 의 Isaac 없는 부분: 헤드 위치, 웅덩이 크기, 팔 설정과 같은 도구 치수."""
from pathlib import Path

import leak_scenario as s
import numpy as np
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[3] / 'src' / 'solvent' / 'config'


class _Model:
    h = np.zeros((50, 50))


def test_head_position_points_down():
    link6 = np.eye(4)
    link6[:3, :3] = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
    link6[:3, 3] = (1.0, 2.0, 0.60)
    head, downward = s.head_position(link6)
    assert head == pytest.approx((1.0, 2.0, 0.01))
    assert downward == pytest.approx(1.0)


def test_wet_size():
    model = _Model()
    model.h = np.zeros((50, 50))
    assert s.wet_size(model, 0.001, 0.01) == (0.0, 0.0)
    model.h[10:20, 5:35] = 0.01
    assert s.wet_size(model, 0.001, 0.01) == pytest.approx((0.30, 0.03))


def test_tool_size_matches_arm_config():
    def load(name):
        return next(iter(yaml.safe_load((CONFIG / name).read_text()).values()))['ros__parameters']
    assert load('amr_control.yaml')['tcp_offset_m'] == s.TCP_OFFSET_M
    clean = load('clean_area.yaml')
    assert clean['tool_length_m'] == s.TOOL_LENGTH_M
    assert (clean['head_width_m'], clean['head_length_m']) == s.HEAD_SIZE_M[:2]
    assert clean['nozzle_gap_m'] < s.CLEAN_HEIGHT_M


def test_physical_head_adapter_passes_rectangle_and_scenario_rate():
    from types import SimpleNamespace

    calls = []
    controller = SimpleNamespace(floor=None, begin_head_cleaning=lambda *args: calls.append(args))
    spill = s.CleanerSpill(SimpleNamespace(controller=controller))
    spill.begin_head_cleaning(1.0, 2.0, .24, .07, .5, .004)
    assert calls == [(1.0, 2.0, .24, .07, .5, s.CLEAN_DEPTH_RATE_MPS, 0.0)]
    spill.begin_head_cleaning(1.0, 2.0, .24, .07, .5, .004, leave_fraction=0.1)
    assert calls[-1][-1] == 0.1


def test_configure_jet_spill_model_ellipse_angle_and_clean():
    import sys
    from pathlib import Path
    from types import SimpleNamespace

    assets = str(Path(__file__).resolve().parents[2] / 'assets' / 'contamination')
    if assets not in sys.path:
        sys.path.insert(0, assets)
    import jet_spill_live

    floor = SimpleNamespace(z=0.0, contains=lambda x, y: True)
    model = SimpleNamespace(
        rate=25, tick=0, lever_angle_deg=-90.0, leaking=True, _amount=0.0,
        emitter=(4.8, 1.52, 0.462), born=[], splashes=[], floor=floor,
        rng=np.random.default_rng(0),
        _fall_time=lambda z0: np.sqrt(2.0 * max(z0, 0.01) / jet_spill_live.GRAVITY),
    )
    ctrl = SimpleNamespace(model=model, floor=floor)
    s.configure_jet_spill_model(ctrl, (4.8, 2.7), 1.0, jet_spill_live)

    # 0 deg (closed) must not emit
    model.lever_angle_deg = 0.0
    for _ in range(10):
        model.step()
    assert len(model.born) == 0

    # -45 deg (inside -33..-90) emits droplets and grows within ellipse
    model.lever_angle_deg = -45.0
    for _ in range(80):
        model.step()
    assert np.any(model.h >= s.SPILL_THRESHOLD_M)
    pts, _idx, _counts = model.mesh()
    assert len(pts) > 0
    assert np.all(pts[:, 2] >= s.SURFACE_Z_OFFSET - 1e-6)
    assert np.all(np.abs(pts[:, 0] - 4.8) <= 0.23)

    # Cleaning reduces wet area
    before = np.count_nonzero(model.h >= s.SPILL_THRESHOLD_M)
    ctrl.begin_head_cleaning(4.8, 2.7, 0.40, 1.00, 0.0, 1.0)
    for _ in range(20):
        model.step()
    ctrl.end_cleaning()
    after = np.count_nonzero(model.h >= s.SPILL_THRESHOLD_M)
    assert after < before


def _stopped_puddle(depth_m=0.0005):
    """밸브가 잠겨 새지 않고 방울도 없는, 다 퍼진 웅덩이."""
    import sys
    from types import SimpleNamespace

    assets = str(Path(__file__).resolve().parents[2] / 'assets' / 'contamination')
    if assets not in sys.path:
        sys.path.insert(0, assets)
    import jet_spill_live

    floor = SimpleNamespace(z=0.0, contains=lambda x, y: True)
    model = SimpleNamespace(
        rate=25, tick=0, lever_angle_deg=0.0, leaking=False, _amount=0.0,
        emitter=(4.8, 1.52, 0.462), born=[], splashes=[], floor=floor,
        rng=np.random.default_rng(0),
        _fall_time=lambda z0: np.sqrt(2.0 * max(z0, 0.01) / jet_spill_live.GRAVITY),
    )
    drawn = []
    ctrl = SimpleNamespace(model=model, floor=floor, draw=lambda: drawn.append(1))
    s.configure_jet_spill_model(ctrl, (4.8, 2.7), 1.0, jet_spill_live)
    model.h[model.wettable] = depth_m
    model.frozen = True
    return ctrl, jet_spill_live, drawn


def test_cleaning_works_after_leak_stopped():
    """누출이 멈춰 advance 가 step 을 안 돌려도 청소는 지워져야 한다 (예전엔 하나도 안 지워졌다)."""
    from types import SimpleNamespace

    ctrl, jet, drawn = _stopped_puddle()
    scenario = SimpleNamespace(controller=ctrl, jet_spill_live=jet)
    before = float(ctrl.model.h.sum())
    ctrl.begin_head_cleaning(4.8, 2.7, 2.0, 2.0, 0.0, 0.05)
    s.LeakScenario._step_cleaning(scenario, 0.5)
    assert float(ctrl.model.h.sum()) < before * 0.5
    assert drawn


def test_extractor_leaves_tenth_and_mop_clears_it():
    """흡입기는 젖은 넓이의 약 10% 를 얼룩으로 남기고, 대걸레가 그 얼룩을 닦는다."""
    ctrl, jet, _ = _stopped_puddle()
    model = ctrl.model
    wet0 = np.count_nonzero(model.h >= s.SPILL_THRESHOLD_M)
    ctrl.begin_head_cleaning(4.8, 2.7, 2.0, 2.0, 0.0, 0.05, 0.10)
    for _ in range(400):
        model.step()
    left = np.count_nonzero(model.h >= s.SPILL_THRESHOLD_M)
    assert 0.07 * wet0 <= left <= 0.13 * wet0
    # 가운데 한 덩어리: 남은 칸이 모두 누출 가운데 가까이 있다
    rows, cols = np.nonzero(model.h >= s.SPILL_THRESHOLD_M)
    wet_rows, wet_cols = np.nonzero(model.h_start > s.SPILL_THRESHOLD_M)
    assert abs(rows.mean() - wet_rows.mean()) <= 1 and abs(cols.mean() - wet_cols.mean()) <= 1
    disc = np.sqrt(left / np.pi) + 1.5            # 같은 칸 수의 원 반지름 (칸)
    assert np.hypot(rows - rows.mean(), cols - cols.mean()).max() <= disc
    for _ in range(100):           # 흡입기가 다시 지나가도 얼룩은 그대로
        model.step()
    assert np.count_nonzero(model.h >= s.SPILL_THRESHOLD_M) == left
    ctrl.begin_head_cleaning(4.8, 2.7, 2.0, 2.0, 0.0, 0.05, 0.0)
    for _ in range(100):
        model.step()
    assert np.count_nonzero(model.h >= s.SPILL_THRESHOLD_M) == 0


def test_finish_by_mop_leaves_what_is_left_by_default():
    """기본(MOP_CLEARS_LEFTOVER 끔)은 밀대가 끝나도 남은 칸을 지우지 않는다 (다음 회차가 닦는다)."""
    from types import SimpleNamespace

    ctrl, _jet, _ = _stopped_puddle()
    cleared = []
    s.LeakScenario.finish_by_mop(SimpleNamespace(controller=ctrl, _clear=lambda: cleared.append(1)))
    assert cleared == [] and not s.MOP_CLEARS_LEFTOVER


def test_finish_by_mop_clears_what_is_left(monkeypatch):
    """켜면 밀대 회차가 끝날 때 줄 밖에 남은 칸까지 지운다."""
    from types import SimpleNamespace

    monkeypatch.setattr(s, 'MOP_CLEARS_LEFTOVER', True)
    ctrl, _jet, _ = _stopped_puddle()
    cleared = []
    scenario = SimpleNamespace(controller=ctrl, _clear=lambda: cleared.append(1))
    s.LeakScenario.finish_by_mop(scenario)
    assert cleared == [1]
    s.LeakScenario.finish_by_mop(SimpleNamespace(controller=None, _clear=lambda: cleared.append(2)))
    assert cleared == [1]
