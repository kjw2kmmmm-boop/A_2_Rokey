"""leak_clean_bridge 의 Isaac 없는 부분: 요청 검사, 미리 계산한 경로, 순서와 안전 판단, 팔 설정으로 나오는 범위."""
from pathlib import Path
import sys
from types import SimpleNamespace

import leak_clean_bridge as b
import leak_scenario
import numpy as np
import pytest
import spill_physical_plan as plan_lib
import spill_response
from spill_response import DOCK_CENTER_XY_M
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'src' / 'solvent'))
HOME = list(b.HOME_Q)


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
    assert b.NOTHING_TO_CLEAN == constants.NOTHING_TO_CLEAN


def test_head_size_matches_arm_config():
    clean, tool = _config('clean_area.yaml'), plan_lib.ToolGeometry()
    assert (clean['head_length_m'], clean['head_width_m']) == tool.head_size_m[:2]


@pytest.mark.parametrize('lateral_m', [-0.10, 0.10])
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
    bridge._reconnected = lambda: True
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
        assert bridge.stage_name == b.DONE and bridge.calls == ['unlock']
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


def _held_tool(tilt_deg=0.0, shift_m=0.0):
    """도구를 들고 있는 청소기 흉내. 손가락 명령과 잠금을 calls 에 적는다."""
    rest = plan_lib.make_pose((0.035, -0.28, 0.724))
    angle = np.radians(tilt_deg)
    actual = plan_lib.make_pose((0.035 + shift_m, -0.28, 0.724),
                                (np.cos(angle / 2), 0.0, np.sin(angle / 2), 0.0))
    cleaner = SimpleNamespace(segment_name='', held=True, failed=False, reason='', calls=[],
                              plan=SimpleNamespace(tool_rest=rest), params=_params())

    def fail(reason):
        cleaner.failed, cleaner.reason = True, reason

    cleaner._fail = fail
    cleaner._tool_in_base = lambda: actual
    cleaner._block_offset_m = lambda: 0.003
    cleaner.palm_path, cleaner.tool_path, cleaner._body_world = 'palm', 'tool', lambda path: path
    grasp = SimpleNamespace(attached=False)

    def set_grasp(attached):
        grasp.attached = attached
        cleaner.calls.append('attach' if attached else 'release')

    grasp.attach, grasp.release = lambda *_: set_grasp(True), lambda: set_grasp(False)
    cleaner.grasp = grasp
    cleaner._lock_dock = lambda pose: cleaner.calls.append('lock')
    cleaner._drive_fingers = lambda closed, dt: cleaner.calls.append('close' if closed else 'open')
    b.guard_tool(cleaner, spill_response)
    return cleaner


def test_tool_is_locked_before_fingers_open():
    cleaner = _held_tool()
    cleaner.segment_name = b.RELEASE_SEGMENT
    cleaner._drive_fingers(False, 0.02)
    assert cleaner.calls == ['attach', 'lock', 'release', 'open'] and not cleaner.held and not cleaner.failed


def test_fingers_stay_closed_when_tool_is_not_in_dock():
    cleaner = _held_tool(shift_m=0.15)
    cleaner.segment_name = b.RELEASE_SEGMENT
    for _ in range(30):
        cleaner._drive_fingers(False, 0.02)
    assert cleaner.failed and cleaner.held and set(cleaner.calls) == {'attach', 'close'}


def test_tilted_tool_is_not_pushed_into_dock():
    """2026-12-14 Isaac: 24° 기운 도구를 그대로 밀어 넣어 거치대에 걸렸다."""
    cleaner = _held_tool(tilt_deg=24.0)
    cleaner.segment_name = '뒤로 옮기기'
    cleaner._drive_fingers(True, 0.02)
    assert not cleaner.failed
    cleaner.segment_name = b.INSERT_SEGMENT
    cleaner._drive_fingers(True, 0.02)
    assert cleaner.failed and '24.0°' in cleaner.reason


def test_guarded_segments_exist_in_plan():
    params = _params()
    names = [s.name for s in plan_lib.plan_cleaning(_model(params), params, start_q=HOME).segments]
    assert names.index(b.INSERT_SEGMENT) < names.index(b.RELEASE_SEGMENT)


def test_hose_is_redrawn_at_a_fixed_period():
    drawn = []
    cleaner = SimpleNamespace(_update_hose=lambda q, tool, dt: drawn.append(dt))
    b.slow_hose(cleaner)
    for _ in range(60):
        cleaner._update_hose(None, None, 1.0 / 60.0)
    assert 4 <= len(drawn) <= 6


@pytest.mark.parametrize('cleaned, stage', [(True, b.DONE), (False, b.FAILED)])
def test_second_clean_without_leak_is_done(cleaned, stage):
    """한 번 닦은 뒤에는 누출이 없으면 완료, 처음부터 없으면 실패."""
    bridge = _bridge(b.IDLE)
    bridge.cleaned, bridge.scenario = cleaned, SimpleNamespace(controller=None)
    bridge._start_job('b', [0.7, -0.1, 0.9, 0.1], HOME)
    assert bridge.stage_name == stage and bridge.safe_to_move and not bridge.calls
    assert (b.NOTHING_TO_CLEAN in bridge.message) == cleaned
