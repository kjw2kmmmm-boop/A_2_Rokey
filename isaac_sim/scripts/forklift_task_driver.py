"""Task 지게차 단계를 기존 Isaac 주행기와 실제 관측에 연결한다."""

from collections.abc import Callable, Mapping
from math import isfinite

import numpy as np


class ForkliftTaskDriver:
    """검증된 경로 및 단계 실행기만 호출하고, 차체·포크 상태를 실측한다."""

    def __init__(self, driver, route_for_step: Callable[[dict], tuple], *,
                 read_loaded_tank: Callable[[], str | None],
                 fork_lowered_m: float, fork_tolerance_m: float,
                 stop_linear_mps: float, stop_angular_radps: float,
                 steps: Mapping[str, Callable] | None = None,
                 stop_auxiliary: Callable[[], None] | None = None,
                 lower_safely: Callable[[], None] | None = None) -> None:
        if (not isfinite(fork_lowered_m) or any(not isfinite(value) or value <= 0 for value in (
                fork_tolerance_m, stop_linear_mps, stop_angular_radps))):
            raise ValueError('포크 높이 또는 속도 허용값이 잘못됐습니다.')
        if (steps or lower_safely is not None) and stop_auxiliary is None:
            raise ValueError('포크·정렬 동작에는 취소·정지 실행기가 필요합니다.')
        self._driver = driver
        self._route = route_for_step
        self._loaded_tank = read_loaded_tank
        self._fork_index = driver.articulation.get_dof_index('lift_joint')
        self._fork_lowered_m = fork_lowered_m
        self._fork_tolerance_m = fork_tolerance_m
        self._stop_linear_mps = stop_linear_mps
        self._stop_angular_radps = stop_angular_radps
        self._steps = dict(steps or {})
        self._stop_auxiliary = stop_auxiliary
        self._lower = lower_safely

    def execute(self, command: dict, done: Callable[[bool, str], None]) -> None:
        """주행은 기존 경로 추종기에 넘기고 나머지는 등록된 동작만 실행한다."""
        action = command['action']
        if action == 'drive':
            route = self._route(command)
            if not route:
                raise ValueError('Task 목표에 대응하는 검증된 Isaac 지게차 경로가 없습니다.')
            self._driver.follow(route, lambda status: done(status == 'ok', status))
            return
        handler = self._steps.get(action)
        if handler is None:
            raise ValueError(f'Isaac에서 실행할 지게차 단계가 없습니다. {action}')
        handler(command, done)

    def observe(self) -> dict:
        """회전·병진 속도와 포크 위치를 읽는다. 읽을 수 없으면 UNKNOWN이다."""
        motion = 0
        forks = 0
        try:
            linear = np.linalg.norm(self._driver.body.get_linear_velocity())
            angular = np.linalg.norm(self._driver.body.get_angular_velocity())
            if isfinite(linear) and isfinite(angular):
                motion = 1 if (linear <= self._stop_linear_mps
                               and angular <= self._stop_angular_radps) else 2
            if self._fork_index is not None and self._fork_index >= 0:
                height = self._driver.articulation.get_joint_positions()[self._fork_index]
                if isfinite(height):
                    lowered = abs(height - self._fork_lowered_m) <= self._fork_tolerance_m
                    forks = 1 if lowered else 2
        except (IndexError, RuntimeError, TypeError, ValueError):
            pass
        except Exception as error:   # noqa: BLE001 — 물리 뷰가 잠깐 무효인 동안 (청소 뒤 관절 재생성) 은 UNKNOWN
            if 'from backend' not in str(error):
                raise
            motion, forks = 0, 0
        return {'motion': motion, 'forks': forks, 'load_tank_id': self._loaded_tank() or ''}

    def stop(self) -> None:
        """바퀴와 등록된 기타 동작을 정지시킨다."""
        self._driver.stop()
        if self._stop_auxiliary is not None:
            self._stop_auxiliary()

    def lower_safely(self) -> None:
        """실제 지게차 정지 이후에만 등록된 안전 하강을 실행한다."""
        if self._lower is None or self.observe()['motion'] != 1:
            raise ValueError('정지 관측 또는 안전 하강 실행기가 없습니다.')
        self._lower()
