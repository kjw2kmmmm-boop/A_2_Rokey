"""leak_clean_bridge 의 Isaac 없는 부분: 요청 검사, 미리 계산한 경로, 순서와 안전 판단, 팔 설정으로 나오는 범위."""
from pathlib import Path
import sys
from types import SimpleNamespace

import leak_clean_bridge as b
import leak_scenario
import numpy as np
import pytest
import spill_physical_plan as plan_lib
from spill_response import DOCK_CENTER_XY_M
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'src' / 'solvent'))
HOME = [0.0, -0.785, -0.785, 0.0, -1.571, 0.0]


def _config(name):
    data = yaml.safe_load((REPO / 'src/solvent/config' / name).read_text())
    return next(iter(data.values()))['ros__parameters']


def _params():
    return plan_lib.CleanParams(holster=plan_lib.HolsterGeometry(center_xy_m=DOCK_CENTER_XY_M))


def _model(params):
    return plan_lib.ArmModel(plan_lib.default_mount(), plan_lib.default_m0609_joints(),
                             tcp_pose=plan_lib.make_pose((0.0, 0.0, params.tcp_offset_m)))


def test_parse_start():
    area, start_q = b.parse_start({'area': [0.7, -0.1, 0.9, 0.1], 'start_q': HOME})
    assert area == [0.7, -0.1, 0.9, 0.1] and start_q == HOME
    for bad in ({'area': [0.9, -0.1, 0.7, 0.1], 'start_q': HOME},
                {'area': [0.7, -0.1, 0.9], 'start_q': HOME},
                {'area': [0.7, -0.1, 0.9, float('nan')], 'start_q': HOME}):
        with pytest.raises(ValueError):
            b.parse_start(bad)


def test_topics_match_ros_side():
    from solvent.common import constants
    assert b.COMMAND_TOPIC == constants.SIM_CLEAN_COMMAND_TOPIC
    assert b.STATE_TOPIC == constants.SIM_CLEAN_STATE_TOPIC


def test_head_size_matches_arm_config():
    clean, tool = _config('clean_area.yaml'), plan_lib.ToolGeometry()
    assert (clean['head_length_m'], clean['head_width_m']) == tool.head_size_m[:2]


@pytest.mark.parametrize('lateral_m', [-0.06, 0.06])
def test_biggest_leak_at_clean_distance_has_a_plan(lateral_m):
    """leak_response.yaml 이 허용하는 가장 큰 누출과 가장 벗어난 위치에서도 경로가 나오고 부딪히지 않는다."""
    from solvent.arm.physical_clean import head_center_area
    response, clean = _config('leak_response.yaml'), _config('clean_area.yaml')
    assert abs(lateral_m) == response['lateral_tolerance_m']
    half, x = response['max_clean_diameter_m'] / 2, response['clean_distance_m']
    area = head_center_area([(x - half, lateral_m - half, x + half, lateral_m + half)], np.eye(4),
                            clean['head_length_m'], clean['head_width_m'], clean['area_margin_m'])
    params = _params()
    params.area_x_m, params.area_y_m = (area[0], area[2]), (area[1], area[3])
    params.floor_z_m = _config('arm_control.yaml')['floor_z_m']
    plan, gap, _hose = b.make_plan(plan_lib, _model(params), params, HOME)
    assert gap['deck_clearance_m'] >= 0.0 and gap['holster_penetration_m'] <= 0.0
    assert np.allclose(plan.segments[0].q[0], HOME)


def test_ready_plan_is_used_and_restored():
    original = plan_lib.plan_cleaning
    with pytest.raises(RuntimeError):
        with b.use_ready_plan(plan_lib, 'plan', {'a': 1}, {'b': 2}):
            assert plan_lib.plan_cleaning(None, None, start_q=1) == 'plan'
            assert plan_lib.clearance_report(1, 2, 3) == {'a': 1}
            assert plan_lib.hose_report(1, 2, 3, samples=5) == {'b': 2}
            raise RuntimeError
    assert plan_lib.plan_cleaning is original


def _bridge(stage_name, cleaner=None):
    """씬 없이 순서만 보는 다리. 차체 고정은 calls 에 적는다."""
    bridge = b.CleanBridge.__new__(b.CleanBridge)
    bridge.calls = []
    bridge.job_id, bridge.stage_name, bridge.message = 'a', stage_name, ''
    bridge.progress, bridge.fail_reason, bridge.paused_sec = 0.0, '', 0.0
    bridge.safe_to_move, bridge.cleaner, bridge.future = True, cleaner, None
    bridge._publish = lambda: None
    bridge._unlock_base = lambda: bridge.calls.append('unlock')
    return bridge


def _cleaner(**values):
    defaults = {'t': 60.0, 'failed': False, 'docked': True, 'running': False}
    values = {**defaults, **values}
    cleaner = SimpleNamespace(t=values['t'], failed=values['failed'],
                              plan=SimpleNamespace(duration_sec=60.0),
                              loop=SimpleNamespace(running=values['running']), stopped=False)
    cleaner.dock_confirmed = lambda: values['docked']
    cleaner.stop = lambda: setattr(cleaner, 'stopped', True)
    return cleaner


def test_base_is_released_only_after_tool_is_docked():
    bridge = _bridge(b.CLEANING, _cleaner())
    bridge._watch()
    assert bridge.stage_name == b.DONE and bridge.calls == ['unlock'] and bridge.safe_to_move


@pytest.mark.parametrize('values', [{'failed': True}, {'t': 30.0}, {'docked': False}])
def test_failure_while_moving_keeps_base_locked(values):
    bridge = _bridge(b.CLEANING, _cleaner(**values))
    bridge._watch()
    assert bridge.stage_name == b.FAILED and not bridge.calls and not bridge.safe_to_move
    assert bridge.cleaner.stopped


def test_failure_before_moving_releases_base():
    bridge = _bridge(b.PLANNING)
    bridge._fail('경로 없음')
    assert bridge.stage_name == b.FAILED and bridge.calls == ['unlock'] and bridge.safe_to_move


def test_cancel_stops_only_the_same_job():
    bridge = _bridge(b.CLEANING, _cleaner(running=True))
    bridge._on_command(SimpleNamespace(data='{"id": "b", "action": "cancel"}'))
    assert bridge.stage_name == b.CLEANING
    bridge._on_command(SimpleNamespace(data='{"id": "a", "action": "cancel"}'))
    assert bridge.stage_name == b.FAILED and bridge.cleaner.stopped


def test_lost_command_stops_motion():
    bridge = _bridge(b.CLEANING, _cleaner(running=True))
    bridge._rclpy = SimpleNamespace(spin_once=lambda *_a, **_k: None)
    bridge.node, bridge.published_sec = None, 0.0
    bridge.heard_sec = b.time.monotonic()
    bridge._on_update(0.01)
    assert bridge.stage_name == b.CLEANING
    bridge.heard_sec -= b.COMMAND_TIMEOUT_SEC + 0.1
    bridge._on_update(0.01)
    assert bridge.stage_name == b.FAILED and bridge.cleaner.stopped


def test_cleaner_spill_survives_removed_leak():
    """다 닦여 누출이 없어진 뒤에도 도구는 계속 움직이므로 오류가 나면 안 된다."""
    calls = []
    controller = SimpleNamespace(floor='floor', begin_cleaning=lambda *a: calls.append(a),
                                 end_cleaning=lambda: calls.append('end'))
    scenario = SimpleNamespace(controller=controller)
    spill = leak_scenario.CleanerSpill(scenario)
    spill.begin_cleaning(x=1.0, y=2.0, radius=0.1, depth_rate=0.004)
    assert calls == [(1.0, 2.0, leak_scenario.CLEAN_RADIUS_M, leak_scenario.CLEAN_DEPTH_RATE_MPS)]
    scenario.controller = None
    spill.begin_cleaning(x=1.0, y=2.0, radius=0.1, depth_rate=0.004)
    spill.end_cleaning()
    assert spill.floor == 'floor' and len(calls) == 1
