"""two_tool_clean.RequestedClean 의 순서 (Isaac 없이): 쉬는 상태 ↔ 청소, 여러 번 요청, 실패."""
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import two_tool_clean as c


class _Loop:
    running = False

    def start(self):
        self.running = True

    def stop(self):
        self.running = False


class _Context:
    def __enter__(self):
        return self

    def __exit__(self, *_):
        return False


@pytest.fixture
def cleaner(monkeypatch):
    """씬 대신 관절 상태만 joints 에 적는 청소기."""
    job = c.RequestedClean.__new__(c.RequestedClean)
    joints = {}
    monkeypatch.setattr(c.usd, 'remove_prim_if_exists', lambda _s, path: joints.pop(path, None))
    monkeypatch.setattr(c.phys, 'create_fixed_joint', lambda _s, path, *_: joints.__setitem__(path, True))
    monkeypatch.setattr(c.phys, 'set_joint_enabled', lambda _s, path, on: joints.__setitem__(path, on))
    job.joints, job.stage, job.base_path, job.drives = joints, None, 'base', []
    job.edit, job.loop, job.motion = _Context, _Loop(), c.plan_lib.TwoToolParams()
    job.model = c.plan_lib.default_model(job.motion)
    job.tools = {tool.name: tool for tool in c.plan_lib.TOOL_ORDER}
    job.rg2_asset_drive, job.held, job.cleaning_on, job.state = 'asset', False, False, 'IDLE'
    job.cells = []
    job._set_rg2_drive = job.drives.append
    job._make_upright = lambda name, _base: joints.__setitem__(f'{c.ROOT}/{name}_Upright', True)
    job._body_world = lambda _path: np.eye(4)
    job._floor_under = lambda _base, _x, _y: -0.026
    job._drive_fingers = lambda *_: None
    job._send_joints = job._watch_hand = lambda *_: None
    job._align_to_slot = lambda *_: None
    job._enter = job._leave = lambda _index: None
    job._rest(job._body_world)
    return job


def _states(job) -> tuple:
    return tuple({job.joints.get(f'{c.ROOT}/{name}_{kind}', False) for name in c.TOOL_PRIMS}
                 for kind in ('HeadLock', 'Upright'))


def _plan(fail=None):
    segment = SimpleNamespace(name='처음 자세로', tool='mop', gripper_closed=False, tool_attached=False, cleaning=False)
    plan = SimpleNamespace(segments=[segment], duration_sec=1.0, sample=lambda _t: (np.zeros(6), segment),
                           sample_tip=lambda _t: None)
    reports = [{'tool': name, 'hand_deg': 0.0, 'lanes': [1], 'min_clearance_m': 0.01, 'where': ''}
               for name in c.TOOL_PRIMS]

    def make(*_):
        if fail:
            raise RuntimeError(fail)
        return plan, reports, 0.85
    return make


def _until(job, state):
    end = time.monotonic() + 5.0
    while job.state != state and time.monotonic() < end:
        if job.loop.running:
            job._on_update(0.3)
        time.sleep(0.001)
    assert job.state == state, job.message


GRID = c.plan_lib.wet_grid([1.0, -0.1, 1.2, 0.1])


def test_tools_are_free_to_drive_before_and_after_each_job(cleaner, monkeypatch):
    """쉴 때 월드 기준 관절이 남아 있으면 로봇이 움직이지 못한다."""
    monkeypatch.setattr(c.plan_lib, 'plan_reachable', _plan())
    assert _states(cleaner) == ({True}, {False})
    for _ in range(2):
        cleaner.begin(GRID, [0.0] * 6)
        assert _states(cleaner) == ({True}, {False}) and cleaner.t == 0.0
        _until(cleaner, 'CLEANING')
        assert _states(cleaner) == ({False}, {True}) and cleaner.drives[-1] == c.RG2_DRIVE
        _until(cleaner, 'DONE')
        assert _states(cleaner) == ({True}, {False}) and cleaner.drives[-1] == 'asset'
        assert not cleaner.loop.running and cleaner.kept == 0.85


def test_failed_plan_leaves_tools_locked_and_can_retry(cleaner, monkeypatch):
    monkeypatch.setattr(c.plan_lib, 'plan_reachable', _plan('안 닿음'))
    cleaner.begin(GRID, [0.0] * 6)
    _until(cleaner, 'FAILED')
    assert cleaner.failed and cleaner.fail_reason == '안 닿음' and cleaner.t == 0.0
    assert _states(cleaner) == ({True}, {False})
    monkeypatch.setattr(c.plan_lib, 'plan_reachable', _plan())
    cleaner.begin(GRID, [0.0] * 6)
    _until(cleaner, 'DONE')


def test_obstacle_stops_before_planning(cleaner):
    def blocked(*_):
        raise RuntimeError('물체가 있습니다')

    cleaner._floor_under = blocked
    with pytest.raises(RuntimeError):
        cleaner.begin(GRID, [0.0] * 6)
    assert _states(cleaner) == ({True}, {False}) and not cleaner.loop.running


def test_module_imports_without_isaac():
    assert 'omni.usd' not in sys.modules
