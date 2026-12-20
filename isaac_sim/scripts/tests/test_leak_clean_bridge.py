"""leak_clean_bridge 의 Isaac 없는 부분: 요청 검사, 순서와 안전 판단, 설정한 거리에서 두 도구 경로가 나오는지."""
from pathlib import Path
import sys
from types import SimpleNamespace

import leak_clean_bridge as b
import leak_scenario
import numpy as np
import pytest
import two_tool_clean_plan as plan_lib
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'src' / 'solvent'))
HOME = list(b.HOME_Q)


def _config(name):
    data = yaml.safe_load((REPO / 'src/solvent/config' / name).read_text())
    return next(iter(data.values()))['ros__parameters']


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
    assert b.NOTHING_TO_CLEAN == constants.NOTHING_TO_CLEAN


def test_request_head_matches_arm_config():
    clean = _config('clean_area.yaml')
    assert (clean['head_length_m'], clean['head_width_m']) == plan_lib.REQUEST_HEAD_M
    assert clean['area_margin_m'] == plan_lib.REQUEST_MARGIN_M


def _request(diameter_m, x_m, y_m=0.0):
    """지름 diameter_m 누출에 대해 arm_control_node 가 보내는 (area, waypoints)."""
    from solvent.arm.physical_clean import head_center_area
    clean, half, cell = _config('clean_area.yaml'), diameter_m / 2, 0.02
    count = int(np.ceil(diameter_m / cell))
    edges = (np.arange(count + 1) - count / 2) * cell
    centers = (edges[:-1] + edges[1:]) / 2
    wet = np.hypot(*np.meshgrid(centers, centers)) <= half
    grid = SimpleNamespace(x_edges_m=x_m + edges, y_edges_m=y_m + edges, width=count, height=count,
                           data=wet.astype(int).ravel(), header=SimpleNamespace(frame_id='map'))
    box = (x_m - half, y_m - half, x_m + half, y_m + half)
    head = clean['head_length_m'], clean['head_width_m']
    points, _ = plan_lib.grid_path(grid, [box], np.eye(4), *head, clean['sweep_step_m'], clean['area_margin_m'])
    return head_center_area([box], np.eye(4), *head, clean['area_margin_m']), points


@pytest.mark.parametrize('with_points', [True, False])
@pytest.mark.parametrize('diameter_m', [0.15, 0.5, 0.8])
def test_wet_grid_covers_the_leak(diameter_m, with_points):
    area, points = _request(diameter_m, 1.1, 0.05)
    grid = plan_lib.wet_grid(area, points if with_points else None)
    angle = np.linspace(0, 2 * np.pi, 60)
    for radius in np.linspace(0, diameter_m / 2 - 0.021, 8):
        cols = np.searchsorted(grid.x_edges_m, 1.1 + radius * np.cos(angle)) - 1
        rows = np.searchsorted(grid.y_edges_m, 0.05 + radius * np.sin(angle)) - 1
        assert grid.data.reshape(grid.height, grid.width)[rows, cols].all()
    assert grid.x_edges_m[-1] - grid.x_edges_m[0] < max(diameter_m, 0.18) + 0.05


def test_biggest_leak_at_clean_distance_has_a_plan():
    """leak_response.yaml 의 거리에서 한 번에 닦는 깊이만 한 누출은 두 도구가 전부 닦는다."""
    response = _config('leak_response.yaml')
    params = plan_lib.TwoToolParams(floor_z_m=_config('arm_control.yaml')['floor_z_m'])
    grid = plan_lib.wet_grid(*_request(response['clean_depth_m'], response['clean_distance_m']))
    plan, reports, kept = plan_lib.plan_reachable(plan_lib.default_model(params), params, grid, HOME)
    assert kept == 1.0 and min(report['min_clearance_m'] for report in reports) >= params.min_clearance_m
    assert np.allclose(plan.segments[0].q[0], HOME)


def test_smaller_part_is_cleaned_when_whole_leak_is_out_of_reach(monkeypatch):
    widths = []

    def plan(_model, _params, lanes, _start_q):
        widths.append(max(far - near for _, near, far in lanes['wet_extractor']))
        if len(widths) < 3:
            raise RuntimeError('안 닿음')
        return 'plan', []

    monkeypatch.setattr(plan_lib, 'plan_two_tool_cleaning', plan)
    grid = plan_lib.wet_grid(*_request(0.8, 1.1))
    assert plan_lib.plan_reachable(None, plan_lib.TwoToolParams(), grid, HOME) == ('plan', [], plan_lib.KEEP_STEPS[2])
    assert widths[0] > widths[1] > widths[2]


def _bridge(stage_name, cleaner=None):
    """씬 없이 순서만 보는 다리. 차체 고정은 calls 에 적는다."""
    bridge = b.CleanBridge.__new__(b.CleanBridge)
    bridge.calls = []
    bridge.job_id, bridge.stage_name, bridge.message = 'a', stage_name, ''
    bridge.progress = 0.0
    bridge.safe_to_move, bridge.cleaner = True, cleaner
    bridge._publish = lambda: None
    bridge._unlock_base = lambda: bridge.calls.append('unlock')
    bridge.scenario = SimpleNamespace(finish_by_mop=lambda: bridge.calls.append('finish'))
    bridge._reconnected = lambda: True
    return bridge


def _cleaner(**values):
    defaults = {'t': 60.0, 'failed': False, 'docked': True, 'running': False}
    values = {**defaults, **values}
    cleaner = SimpleNamespace(t=values['t'], failed=values['failed'], fail_reason='', kept=values.get('kept', 1.0),
                              plan=SimpleNamespace(duration_sec=60.0),
                              loop=SimpleNamespace(running=values['running']), stopped=False)
    cleaner.dock_confirmed = lambda: values['docked']
    cleaner.stop = lambda: setattr(cleaner, 'stopped', True)
    return cleaner


def test_base_is_released_only_after_tool_is_docked():
    bridge = _bridge(b.CLEANING, _cleaner())
    bridge._watch()
    assert bridge.stage_name == b.DONE and bridge.calls == ['unlock', 'finish'] and bridge.safe_to_move


@pytest.mark.parametrize('values', [{'failed': True}, {'t': 30.0}, {'docked': False}])
def test_failure_while_moving_keeps_base_locked(values):
    bridge = _bridge(b.CLEANING, _cleaner(**values))
    bridge._watch()
    assert bridge.stage_name == b.FAILED and not bridge.calls and not bridge.safe_to_move
    assert bridge.cleaner.stopped


class _Robot:
    def __init__(self, joints):
        self.joints = joints

    def get_joint_positions(self):
        return self.joints

    def get_dof_index(self, name):
        return int(name[-1]) - 1


@pytest.mark.parametrize('joints, ok', [(HOME, True), ([0.0] * 6, False), (None, False)])
def test_done_only_after_robot_connection_is_back(monkeypatch, joints, ok):
    """2026-12-14 Isaac: 도구를 반납한 뒤 팔이 명령을 받지 못해 재확인에서 멈췄다."""
    import builtins
    bridge = _bridge(b.CLEANING, _cleaner())
    del bridge._reconnected
    bridge.robot = None
    bridge.cleaner.plan.segments = [SimpleNamespace(q=[HOME])]
    monkeypatch.setattr(builtins, '_leak_valve_sim', None, raising=False)
    monkeypatch.setattr(b, 'renew_robot_handles', lambda _sim: _Robot(joints))
    bridge._watch()
    assert bridge.stage_name == b.CLEANING and not bridge.calls
    bridge.renewed_sec -= b.RECONNECT_WAIT_SEC
    if ok:
        bridge._watch()
        assert bridge.stage_name == b.DONE and bridge.calls == ['unlock', 'finish']
    else:
        with pytest.raises(RuntimeError):
            bridge._watch()
        assert not bridge.calls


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


def test_home_matches_arm_config():
    assert HOME == _config('amr_control.yaml')['home_joints_rad']


def test_planning_waits_then_cleans():
    cleaner = _cleaner(t=0.0, running=True, kept=0.85)
    ready, cleaner.plan = cleaner.plan, None
    bridge = _bridge(b.PLANNING, cleaner)
    bridge._step()
    assert bridge.stage_name == b.PLANNING
    cleaner.plan = ready
    bridge._step()
    assert bridge.stage_name == b.CLEANING and '85%' in bridge.message


def test_failed_planning_releases_base():
    cleaner = _cleaner(t=0.0, failed=True)
    cleaner.fail_reason = '안 닿음'
    bridge = _bridge(b.PLANNING, cleaner)
    bridge._step()
    assert bridge.stage_name == b.FAILED and bridge.calls == ['unlock'] and '안 닿음' in bridge.message


def test_base_stays_locked_when_tool_already_moves():
    """청소기가 움직이기 시작한 바로 그 프레임에 끊겨도 도구를 들고 있을 수 있다."""
    bridge = _bridge(b.PLANNING, _cleaner(t=0.01, running=True))
    bridge._fail('끊김')
    assert bridge.cleaner.stopped and not bridge.calls and not bridge.safe_to_move


@pytest.mark.parametrize('cleaned, stage', [(True, b.DONE), (False, b.FAILED)])
def test_second_clean_without_leak_is_done(cleaned, stage):
    """한 번 닦은 뒤에는 누출이 없으면 완료, 처음부터 없으면 실패."""
    bridge = _bridge(b.IDLE)
    bridge.cleaned, bridge.scenario = cleaned, SimpleNamespace(controller=None)
    bridge._start_job('b', [0.7, -0.1, 0.9, 0.1], HOME)
    assert bridge.stage_name == stage and bridge.safe_to_move and not bridge.calls
    assert (b.NOTHING_TO_CLEAN in bridge.message) == cleaned
