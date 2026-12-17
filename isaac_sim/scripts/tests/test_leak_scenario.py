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
    assert calls == [(1.0, 2.0, .24, .07, .5, s.CLEAN_DEPTH_RATE_MPS)]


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


def test_frozen_spill_advances_only_when_cleaning(monkeypatch):
    """분출도 물 튀김도 없이 청소 헤드가 누출 일부를 닦을 수 있다."""
    import sys
    from types import ModuleType, SimpleNamespace

    import jet_spill_live as jet

    pxr = ModuleType('pxr')
    pxr.Gf = pxr.UsdGeom = None
    monkeypatch.setitem(sys.modules, 'pxr', pxr)
    controller = jet.JetSpillController.__new__(jet.JetSpillController)
    controller.model = SimpleNamespace(born=[], splashes=[], tick=0)
    controller.floor = SimpleNamespace(z=0.0)
    controller.root = SimpleNamespace(GetAttribute=lambda _: SimpleNamespace(Get=lambda: False))
    controller.bottom_handle = None
    controller.accumulator = 0.0
    controller.draw = lambda: None
    s.configure_jet_spill_model(controller, (4.8, 2.7), 1.0, jet)
    model = controller.model
    model.frozen = True
    model.h[model.wettable] = s.INSTANT_DEPTH_M

    before = s.wet_size(model, s.SPILL_THRESHOLD_M, s.SPILL_CELL_M)[1]
    controller.advance(jet.STEP)
    assert model.tick == 0
    controller.begin_head_cleaning(4.8, 2.7, 0.25, 0.15, 0.0, s.CLEAN_DEPTH_RATE_MPS)
    controller.advance(jet.STEP)
    after = s.wet_size(model, s.SPILL_THRESHOLD_M, s.SPILL_CELL_M)[1]
    assert 0.0 < after < before


def test_gradual_spill_keeps_emitting_at_size_limit_until_valve_closes():
    """격자에서 0.990 m로 측정되는 S_2의 분출은 밸브에서 차단한다."""
    import math
    from types import SimpleNamespace
    from unittest.mock import Mock

    scenario = s.LeakScenario.__new__(s.LeakScenario)
    scenario.growing = True
    scenario.valve_opened = False
    scenario.valve_open_elapsed = 0.0
    scenario.valve_open_deadline = math.inf
    scenario.valve_id = 'IBC_South_2_Outlet'
    scenario.target_diameter = 1.0
    scenario.grow_speed = 1.0
    scenario.controller = Mock()
    scenario.controller.model = SimpleNamespace(target_reached=False, born=[])
    scenario._size = lambda: (0.99, 0.31185)
    valve = SimpleNamespace(angle_rad=lambda _: math.radians(valve.degrees), degrees=10.0)
    scenario._valve = lambda: (SimpleNamespace(_body_world=None), valve)

    scenario._advance_leak(0.02)
    scenario.controller.advance.assert_not_called()
    valve.degrees = 90.0
    scenario._advance_leak(0.02)
    assert scenario.valve_opened and scenario.growing and scenario.controller.model.target_reached
    scenario.controller.resolve.assert_not_called()
    scenario._advance_leak(0.02)
    assert scenario.controller.advance.call_count == 2
    valve.degrees = 5.0
    scenario._advance_leak(0.02)
    assert not scenario.growing and scenario.stop_reason == 'valve_closed'
    scenario.controller.resolve.assert_called_once()
