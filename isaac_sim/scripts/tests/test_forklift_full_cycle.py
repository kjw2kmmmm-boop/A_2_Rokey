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
    return Drive(SimpleNamespace(driver=driver), {}, lambda stations=('A', 'B'): True, None, robot), driver, robot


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
