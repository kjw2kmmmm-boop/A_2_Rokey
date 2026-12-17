"""지게차 허용오차 설정 로딩·기본값 일치·재시도 판정·정착 시간 (Isaac 없이)."""
import asyncio
import importlib
import math
from pathlib import Path
import sys
import types

import forklift_full_cycle as full
import pytest
import yaml

FORKLIFT_DIR = Path(__file__).resolve().parents[2] / 'robot/forklift'
CONFIG_DIR = Path(__file__).resolve().parents[2] / 'config'
sys.path.insert(0, str(FORKLIFT_DIR))
import forklift_tolerances as tol  # noqa: E402


def test_default_yaml_matches_code_defaults_exactly():
    """기본 설정 파일 값은 config 化 전 코드 상수와 똑같아야 한다 (동작 불변)."""
    data = yaml.safe_load((CONFIG_DIR / 'forklift_tolerances.yaml').read_text(encoding='utf-8'))
    assert set(data) == set(tol.DEFAULT_TOLERANCES)
    for key, expected in tol.DEFAULT_TOLERANCES.items():
        assert data[key] == pytest.approx(float(expected)), key


def test_missing_file_falls_back_to_defaults():
    loaded = tol.load_tolerances(CONFIG_DIR / '없는_파일.yaml')
    assert loaded == tol.DEFAULT_TOLERANCES
    loaded['turn_tolerance_deg'] = 99.0
    assert tol.DEFAULT_TOLERANCES['turn_tolerance_deg'] == 2.0


def test_env_var_config_overrides_single_key(tmp_path, monkeypatch):
    path = tmp_path / 'test.yaml'
    path.write_text('turn_tolerance_deg: 7.0\n', encoding='utf-8')
    monkeypatch.setenv(tol.CONFIG_ENV_VAR, str(path))
    loaded = tol.load_tolerances()
    assert loaded['turn_tolerance_deg'] == 7.0
    assert loaded['dock_abort_lateral_m'] == tol.DEFAULT_TOLERANCES['dock_abort_lateral_m']


def test_sweep_config_robot_stop_is_user_value_with_hysteresis():
    """시험용 설정: robot_stop_m 0.5, clear 는 stop 보다 크게 (여유 0.3 m 유지)."""
    loaded = tol.load_tolerances(CONFIG_DIR / 'forklift_tolerances_sweep.yaml')
    assert loaded['robot_stop_m'] == 0.5
    assert loaded['robot_clear_m'] > loaded['robot_stop_m']
    assert loaded['robot_clear_m'] - loaded['robot_stop_m'] == pytest.approx(0.3)
    assert loaded['turn_tolerance_deg'] == 2.0  # 나머지는 기본값 상속


def test_validate_rejects_bad_combinations():
    bad = dict(tol.DEFAULT_TOLERANCES, robot_clear_m=1.0, robot_stop_m=1.8)
    with pytest.raises(ValueError, match='robot_clear_m'):
        tol.validate_tolerances(bad)
    bad = dict(tol.DEFAULT_TOLERANCES, dock_recover_lateral_m=0.20)
    with pytest.raises(ValueError, match='순서'):
        tol.validate_tolerances(bad)
    bad = dict(tol.DEFAULT_TOLERANCES, settle_sec=-1.0)
    with pytest.raises(ValueError, match='settle_sec'):
        tol.validate_tolerances(bad)


def test_classify_dock_error_zones():
    tolerances = dict(tol.DEFAULT_TOLERANCES, dock_recover_lateral_m=0.05,
                      dock_recover_heading_deg=3.0)
    assert tol.classify_dock_error(0.02, 1.0, tolerances) == 'ok'      # 경계 포함
    assert tol.classify_dock_error(0.05, 3.0, tolerances) == 'recover'
    assert tol.classify_dock_error(-0.04, 0.0, tolerances) == 'recover'
    assert tol.classify_dock_error(0.051, 0.0, tolerances) == 'abort'
    assert tol.classify_dock_error(0.0, 12.1, tolerances) == 'abort'


def test_stage_retry_unloaded_stages_and_limit():
    tolerances = tol.DEFAULT_TOLERANCES
    for stage in ('align_pickup', 'insert_forks', 'drive'):
        allowed, reason = tol.stage_retry_allowed(
            stage=stage, loaded=False, retries_done=0, tolerances=tolerances)
        assert allowed and reason == 'unloaded_backoff_retry'
    allowed, reason = tol.stage_retry_allowed(
        stage='drive', loaded=False, retries_done=2, tolerances=tolerances)
    assert not allowed and reason == 'max_retries_exceeded'
    allowed, _ = tol.stage_retry_allowed(
        stage='withdraw_forks', loaded=False, retries_done=0, tolerances=tolerances)
    assert not allowed


def test_stage_retry_loaded_requires_offset_and_tilt_within_limits():
    tolerances = tol.DEFAULT_TOLERANCES
    for stage in ('lift', 'lower', 'drive'):
        allowed, reason = tol.stage_retry_allowed(
            stage=stage, loaded=True, retries_done=0, tolerances=tolerances,
            fork_tank_offset_m=0.05, tank_tilt_deg=3.0)
        assert allowed and reason == 'loaded_within_limits', stage
    allowed, reason = tol.stage_retry_allowed(
        stage='lift', loaded=True, retries_done=0, tolerances=tolerances,
        fork_tank_offset_m=0.20, tank_tilt_deg=0.0)
    assert not allowed and reason == 'fork_tank_offset_exceeded'
    allowed, reason = tol.stage_retry_allowed(
        stage='lower', loaded=True, retries_done=0, tolerances=tolerances,
        fork_tank_offset_m=0.0, tank_tilt_deg=9.0)
    assert not allowed and reason == 'tank_tilt_exceeded'
    allowed, reason = tol.stage_retry_allowed(
        stage='lift', loaded=True, retries_done=0, tolerances=tolerances)
    assert not allowed and reason == 'loaded_measure_missing'
    allowed, reason = tol.stage_retry_allowed(
        stage='align_dropoff', loaded=True, retries_done=0, tolerances=tolerances,
        fork_tank_offset_m=0.0, tank_tilt_deg=0.0)
    assert not allowed and reason == 'stage_not_retryable_loaded'


def test_tilt_deg_from_up():
    assert tol.tilt_deg_from_up((0, 0, 1)) == pytest.approx(0.0)
    assert tol.tilt_deg_from_up((1, 0, 0)) == pytest.approx(90.0)
    assert tol.tilt_deg_from_up((0, 0, 2)) == pytest.approx(0.0)
    with pytest.raises(ValueError):
        tol.tilt_deg_from_up((0, 0, 0))


def test_robot_too_close_uses_current_module_values(monkeypatch):
    monkeypatch.setattr(full, 'ROBOT_STOP_M', 0.5)
    monkeypatch.setattr(full, 'ROBOT_CLEAR_M', 0.8)
    assert full.robot_too_close(0.4, stopped=False)
    assert not full.robot_too_close(0.6, stopped=False)
    assert full.robot_too_close(0.6, stopped=True)
    assert not full.robot_too_close(0.9, stopped=True)


def test_robot_too_close_fail_safe_when_clear_not_above_stop(monkeypatch):
    monkeypatch.setattr(full, 'ROBOT_STOP_M', 1.0)
    monkeypatch.setattr(full, 'ROBOT_CLEAR_M', 1.0)
    assert full.robot_too_close(99.0, stopped=False)


# --- forklift_cycle (Isaac 스텁) ---

def _stub_modules():
    omni = types.ModuleType('omni')
    omni.timeline = types.ModuleType('omni.timeline')
    omni.usd = types.ModuleType('omni.usd')
    omni.timeline.get_timeline_interface = lambda: None
    omni.usd.get_context = lambda: None
    pxr = types.ModuleType('pxr')
    pxr.Gf = types.SimpleNamespace()
    pxr.UsdGeom = types.SimpleNamespace()
    isaac_types = types.ModuleType('isaacsim.core.utils.types')
    isaac_types.ArticulationAction = object
    forklift_isaac = types.ModuleType('forklift_isaac')

    class IsaacForklift:
        def _step(self, dt):
            pass

        def _apply(self, speed, steer):
            pass

    forklift_isaac.IsaacForklift = IsaacForklift
    forklift_isaac.Waypoint = object
    return {
        'omni': omni, 'omni.timeline': omni.timeline, 'omni.usd': omni.usd, 'pxr': pxr,
        'isaacsim': types.ModuleType('isaacsim'),
        'isaacsim.core': types.ModuleType('isaacsim.core'),
        'isaacsim.core.utils': types.ModuleType('isaacsim.core.utils'),
        'isaacsim.core.utils.types': isaac_types,
        'forklift_isaac': forklift_isaac,
    }


@pytest.fixture
def cycle_module(monkeypatch):
    for name, module in _stub_modules().items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.syspath_prepend(str(FORKLIFT_DIR))
    for name in ('forklift_cycle', 'forklift_lane'):
        monkeypatch.delitem(sys.modules, name, raising=False)
    module = importlib.import_module('forklift_cycle')
    yield module
    for name in ('forklift_cycle', 'forklift_lane'):
        sys.modules.pop(name, None)


def test_cycle_constants_match_default_tolerances(cycle_module):
    defaults = tol.DEFAULT_TOLERANCES
    assert cycle_module.TURN_TOLERANCE_DEG == defaults['turn_tolerance_deg']
    assert cycle_module.DOCK_ABORT_LATERAL_M == defaults['dock_abort_lateral_m']
    assert cycle_module.DOCK_RECOVER_LATERAL_M == defaults['dock_recover_lateral_m']
    assert cycle_module.AISLE_ABORT_HEADING_DEG == defaults['aisle_abort_heading_deg']
    assert cycle_module.STEER_SETTLE_TOLERANCE_DEG == defaults['steer_settle_tolerance_deg']
    assert cycle_module.SETTLE_SEC == defaults['settle_sec'] == 2.0
    assert cycle_module.MAX_RETRIES == defaults['max_retries'] == 2


def test_wait_until_still_sleeps_settle_sec_before_returning(cycle_module, monkeypatch):
    cycle = object.__new__(cycle_module.Cycle)
    cycle.tolerances = dict(tol.DEFAULT_TOLERANCES)
    cycle.events = []
    cycle._measurements = lambda: {'axle_xy_m': [0.0, 0.0], 'wheel_rad_s': 0.0}
    cycle._log = lambda event, **details: cycle.events.append((event, details))
    sleeps = []

    async def recording_sleep(seconds):
        sleeps.append(seconds)

    monkeypatch.setattr(cycle_module.asyncio, 'sleep', recording_sleep)
    asyncio.new_event_loop().run_until_complete(cycle._wait_until_still('시험'))
    assert 2.0 in sleeps  # settle_sec 만큼 기다린 뒤에 정지 판정을 반환한다
    assert cycle.events[0][0] == 'vehicle_still'
    assert cycle.events[0][1]['settle_sec'] == 2.0


class _Kinematic:
    def __init__(self, xy, heading_deg):
        self.x, self.y = xy
        self.yaw = math.radians(heading_deg)
        self.steer = 0.0
        self.command = (0.0, 0.0)

    def apply(self, speed, steer):
        self.command = (float(speed), float(steer))

    def advance(self, dt):
        speed, _steer_command = self.command  # 조향 고착: 명령을 줘도 0으로 유지
        v = 3.0 * speed
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += v * math.tan(self.steer) / 1.19 * dt


def test_dock_aborts_immediately_beyond_recover_zone(cycle_module, monkeypatch):
    """최종 오차가 recover 구간을 넘으면 후진·재정렬 없이 중단 구간으로 처리한다."""
    import numpy as np
    vehicle = _Kinematic((10.4, 3.75), 92.0)  # 조향 고착: 방향 오차 2°가 남는다
    cycle = object.__new__(cycle_module.Cycle)
    cycle.events = []
    cycle.tolerances = {**tol.DEFAULT_TOLERANCES, 'dock_recover_heading_deg': 1.5}
    cycle.stage = object()
    cycle.driver = types.SimpleNamespace(
        direct_control=False, hold_angle=None, swivel=[0], _apply=vehicle.apply)
    cycle.art = types.SimpleNamespace(get_joint_positions=lambda: np.array([vehicle.steer]))
    cycle.timeline = types.SimpleNamespace(is_playing=lambda: True)
    monkeypatch.setattr(cycle_module.omni.usd, 'get_context',
                        lambda: types.SimpleNamespace(get_stage=lambda: cycle.stage))
    pallet = np.array([10.4, 4.5, 0.0])

    def snapshot():
        forward = np.array([math.cos(vehicle.yaw), math.sin(vehicle.yaw)])
        return np.array([vehicle.x, vehicle.y]), forward, pallet

    async def still(_reason):
        return None

    async def step_sleep(_seconds):
        vehicle.advance(0.05)

    cycle._snapshot = snapshot
    cycle._measurements = dict
    cycle._log = lambda event, **details: cycle.events.append((event, details))
    cycle._wait_until_still = still

    async def no_settle(_steer):
        return None

    cycle._settle_steer = no_settle  # 고착 차량은 조향 정착 검사도 건너뛴다 (기존 시험과 같은 방식)
    monkeypatch.setattr(cycle_module.asyncio, 'sleep', step_sleep)
    with pytest.raises(RuntimeError, match='중단 구간'):
        asyncio.new_event_loop().run_until_complete(
            cycle._dock(np.array([10.4, 6.0]), np.array([0.0, 1.0])))
    aborts = [d for e, d in cycle.events if e == 'dock_abort']
    assert len(aborts) == 1 and aborts[0]['classification'] == 'abort'
    assert not [1 for e, d in cycle.events if e == 'dock_retry']
    assert not [1 for e, d in cycle.events if e == 'lane_start' and d['reverse']]
