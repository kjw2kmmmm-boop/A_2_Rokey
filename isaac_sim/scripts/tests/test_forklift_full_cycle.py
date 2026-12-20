"""forklift_full_cycle 의 Isaac 없는 부분: 로봇 근접 정지, 누출 뒤 재개, 팀 부품 가져오기."""
from pathlib import Path
from types import SimpleNamespace

import forklift_full_cycle as full
import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]


def test_robot_too_close_has_hysteresis_and_stops_when_unknown():
    """1.8 m 안이면 서고, 선 뒤에는 2.1 m 밖으로 나가야 다시 간다. 거리를 모르면 선다."""
    assert full.robot_too_close(1.7, stopped=False)
    assert not full.robot_too_close(1.9, stopped=False)
    assert full.robot_too_close(2.0, stopped=True)
    assert not full.robot_too_close(2.2, stopped=True)
    assert full.robot_too_close(float('nan'), stopped=False)


class _Body:
    def __init__(self, xy):
        self.xy = xy

    def get_world_pose(self):
        return np.array([*self.xy, 0.0]), np.array([1.0, 0.0, 0.0, 0.0])


class _Driver:
    def __init__(self):
        self.body, self.blocked, self.stopped, self.direct_control = _Body((3.1, 3.5)), None, 0, False
        self.articulation = SimpleNamespace(get_dof_index=lambda _name: 0)

    def set_obstacle(self, occupied):
        self.blocked = occupied

    def stop(self):
        self.stopped += 1


def _drive(robot_xy):
    _, Drive, _, _ = full._parts(REPO)
    driver, robot = _Driver(), _Body(robot_xy)
    drive = Drive(SimpleNamespace(driver=driver), {}, lambda stations=('A', 'B'): True, None, robot)
    drive._lift_usd_reader = driver.body           # 실제는 USD 에서 읽는다 (_lift_body_usd). 시험은 가짜 몸통
    return drive, driver, robot


def test_guard_blocks_route_while_robot_is_near():
    """로봇이 다가오면 경로 주행을 막고, 충분히 멀어지면 푼다."""
    drive, driver, robot = _drive((3.1, 5.0))      # 1.5 m
    drive._guard_robot()
    assert driver.blocked is True
    robot.xy = (3.1, 5.5)                          # 2.0 m: 아직 여유 안
    drive._guard_robot()
    assert driver.blocked is True
    robot.xy = (3.1, 6.0)                          # 2.5 m
    drive._guard_robot()
    assert driver.blocked is False and driver.stopped == 0


def test_guard_stops_turning_or_docking_step_and_task_manager_can_resume():
    """회전·도킹(직접 제어) 중 로봇이 가까우면 단계를 멈추고, 다음 단계 명령이 오면 정지 표시를 푼다."""
    drive, driver, _ = _drive((3.1, 4.5))
    driver.direct_control, drive._task = True, SimpleNamespace(cancel=lambda: None)
    drive._guard_robot()
    assert drive._halted and driver.stopped >= 1
    drive._task = None
    with pytest.raises(ValueError):                # 빈 칸 설정이라 좌표 확인에서 거절된다
        drive.execute({'action': 'drive', 'target': 'A', 'x_m': 10.4, 'y_m': 6.0, 'frame_id': 'isaac_usd_world',
                       'command': {'task_id': 'N_1'}}, lambda *_: None)
    assert not drive._halted                       # 거절돼도 '영구 정지'는 풀렸다


class _Cycle:
    """포크 높이에 따라 탱크 높이가 바뀌는 가짜 사이클 (포크가 0 m 위로 올라가면 탱크가 따라 뜬다)."""

    def __init__(self, driver, fork_m=0.12):
        self.driver, self.fork_m, self.tank_xy, self.axle_y = driver, fork_m, [1.0, 0.0], 0.0
        self.lifts, self.logs = [], []

    def _snapshot(self):
        tank_z = max(self.fork_m, 0.0)
        return (np.array([0.0, self.axle_y]), np.array([1.0, 0.0]),
                np.array([*self.tank_xy, tank_z]))

    async def _lift_to(self, target, action, *, pickup_floor_z=None):
        self.lifts.append((target, action, pickup_floor_z))
        self.fork_m = target

    async def _retreat(self, axle, heading):
        self.lifts.append(('retreat', None, None))
        self.axle_y = 0.0

    def _log(self, event, **details):
        self.logs.append(event)


def _carrying_drive(monkeypatch, carrying=True):
    drive, driver, _ = _drive((9.0, 9.0))
    cycle = _Cycle(driver)
    drive.cycle = cycle
    drive._sequence = SimpleNamespace(carrying=lambda: carrying, tank_id='N_1', label=lambda busy: 'drive:A')
    drive._offset = drive._relative() if carrying else None
    drive.observe = lambda: {'motion': 1, 'forks': 2 if cycle.fork_m > -0.05 else 1, 'load_tank_id': ''}
    base = type(drive).__mro__[1]
    performed = []

    async def fake_perform(self, action, site):
        performed.append((action, site, cycle.fork_m))
    monkeypatch.setattr(base, '_perform', fake_perform)
    return drive, cycle, performed


def test_safety_lower_then_relift_before_resumed_drive(monkeypatch):
    """누출 하강: 정지 뒤 포크를 내리고 탱크는 포크 위(수평)에 남는다. 재개 drive 는 먼저 다시 든다."""
    import asyncio
    drive, cycle, performed = _carrying_drive(monkeypatch)

    async def scenario():
        drive.lower_safely()
        await drive._safety_task
        assert cycle.fork_m == -0.08 and drive._safety_lowered
        assert drive._load() == 'N_1'               # 높이는 달라도 수평으로 포크 위면 실은 것으로 본다
        await drive._perform('drive', 'A')
    asyncio.run(scenario())
    assert [lift[1] for lift in cycle.lifts] == ['누출 안전 하강', '누출 뒤 재인양']
    assert performed == [('drive', 'A', 0.12)] and not drive._safety_lowered
    assert 'safety_lowered' in cycle.logs and 'safety_relifted' in cycle.logs


def test_safety_lower_refused_while_moving_and_relift_refused_if_tank_moved(monkeypatch):
    import asyncio
    drive, cycle, performed = _carrying_drive(monkeypatch)
    drive.observe = lambda: {'motion': 2, 'forks': 2, 'load_tank_id': ''}
    with pytest.raises(ValueError):
        drive.lower_safely()
    drive.observe = lambda: {'motion': 1, 'forks': 2, 'load_tank_id': ''}

    async def scenario():
        drive.lower_safely()
        await drive._safety_task
        cycle.tank_xy = [1.3, 0.0]                  # 바닥의 탱크가 포크 위에서 벗어났다
        with pytest.raises(RuntimeError):
            await drive._perform('drive', 'A')
    asyncio.run(scenario())
    assert performed == []


def test_safety_lower_without_load_clears_flag_and_lower_step_does_not_relift(monkeypatch):
    import asyncio
    drive, cycle, performed = _carrying_drive(monkeypatch, carrying=False)

    async def scenario():
        drive.lower_safely()
        await drive._safety_task
        assert not drive._safety_lowered
        await drive._perform('insert_forks', 'N_2')
    asyncio.run(scenario())
    assert [lift[1] for lift in cycle.lifts] == ['누출 안전 하강']
    assert performed == [('insert_forks', 'N_2', -0.08)]


def test_resent_failed_insert_backs_off_to_aisle_first(monkeypatch):
    """조율기가 실패한 삽입을 다시 보내면 칸 차로 안에서 바로 다시 넣지 않고 통로로 먼저 뺀다."""
    import asyncio
    drive, cycle, performed = _carrying_drive(monkeypatch, carrying=False)
    cycle.axle_y = 2.4                              # 칸 차로 안 (통로 중심 3.5 m 에서 멀다)
    drive._last_failed = ('insert_forks', 'N_2')
    asyncio.run(drive._perform('insert_forks', 'N_2'))
    assert cycle.lifts[0][0] == 'retreat' and performed == [('insert_forks', 'N_2', 0.12)]
    cycle.lifts.clear()
    asyncio.run(drive._perform('insert_forks', 'N_2'))   # 실패 기록이 지워졌으니 다시 후진하지 않는다
    assert cycle.lifts == []
