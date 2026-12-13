"""Isaac 지게차의 도킹, 인양, 운반, 하역을 물리 관측으로 확인한다."""

from collections.abc import Callable
from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, pi, sin

import numpy as np

from .forklift_task_driver import ForkliftTaskDriver


@dataclass(frozen=True)
class HandlingLimits:
    """검증 씬의 전륜축·포크 기준과 완료 허용값. 거리(m), 각도(rad), 시간(s)."""

    standoff_m: float
    dock_m: float
    axle_offset_m: float
    lower_m: float
    raised_m: float
    reach_m: float
    heading_rad: float
    fork_m: float
    minimum_rise_m: float
    max_load_slip_m: float
    timeout_sec: float
    settled_sec: float

    def __post_init__(self) -> None:
        if (not all(map(isfinite, vars(self).values()))
                or not self.standoff_m > self.dock_m > self.reach_m > 0
                or not 0 < self.fork_m < self.raised_m - self.lower_m
                or not all(value > 0 for value in (
                    self.axle_offset_m, self.heading_rad, self.minimum_rise_m,
                    self.max_load_slip_m, self.settled_sec))
                or self.timeout_sec <= self.settled_sec):
            raise ValueError('지게차 도킹 또는 포크 기준이 잘못됐습니다.')


@dataclass
class _Operation:
    action: str
    site: str
    done: Callable[[bool, str], None]
    deadline: float
    route_ok: bool = True
    stable_since: float | None = None


class ForkliftHandling(ForkliftTaskDriver):
    """기존 주행기에 짧은 도킹 경로와 실측 기반 포크 단계를 연결한다."""

    def __init__(self, driver, placement, pipe_clear, route_for_step, now,
                 waypoint, set_fork, limits: HandlingLimits, *,
                 stop_linear_mps: float, stop_angular_radps: float) -> None:
        super().__init__(driver, route_for_step, read_loaded_tank=self._observed_load,
                         fork_lowered_m=limits.lower_m, fork_tolerance_m=limits.fork_m,
                         stop_linear_mps=stop_linear_mps, stop_angular_radps=stop_angular_radps)
        if self._fork_index is None or self._fork_index < 0:
            raise ValueError('지게차 lift_joint가 필요합니다.')
        self._placement, self._pipe_clear = placement, pipe_clear
        self._now, self._waypoint, self._set_fork = now, waypoint, set_fork
        self._limits = limits
        self._op = None
        self._state = 'idle'
        self._site = self._tank = self._load_offset = self._landed = None

    def _axle(self):
        pos, (w, x, y, z) = self._driver.body.get_world_pose()
        if not all(map(isfinite, (*pos, w, x, y, z))) or w*w+x*x+y*y+z*z < 0.5:
            raise ValueError('지게차 차체 자세를 읽을 수 없습니다.')
        yaw = atan2(2*(w*z+x*y), 1-2*(y*y+z*z)) + pi
        along = np.array([cos(yaw), sin(yaw)])
        return np.asarray(pos[:2]) + self._limits.axle_offset_m * along, along

    def _position(self, site, distance):
        slot = self._placement.slots[site]
        # 기존 주행 검토에서 북쪽은 +Y, 남쪽은 -Y에서 팔레트에 진입한다.
        along = np.array([-sin(slot.yaw_rad), cos(slot.yaw_rad)])
        return np.array([slot.x_m, slot.y_m]) - distance * along, along

    def _at(self, site, distance):
        goal, axis = self._position(site, distance)
        axle, along = self._axle()
        return (np.linalg.norm(goal - axle) <= self._limits.reach_m
                and along @ axis >= cos(self._limits.heading_rad))

    def _height(self):
        height = self._driver.articulation.get_joint_positions()[self._fork_index]
        if not isfinite(height):
            raise ValueError('포크 높이를 읽을 수 없습니다.')
        return height

    def _relative_load(self):
        tank = self._placement.tank_xyz(self._tank)
        if tank is None:
            return None
        axle, forward = self._axle()
        delta = tank[:2] - axle
        return np.array([forward @ delta, np.array([-forward[1], forward[0]]) @ delta, tank[2]])

    def _observed_load(self):
        if self._load_offset is None:
            return None
        try:
            offset = self._relative_load()
            if offset is not None and np.linalg.norm(offset - self._load_offset) <= (
                    self._limits.max_load_slip_m):
                return self._tank
        except (IndexError, RuntimeError, TypeError, ValueError):
            return None
        return None

    def _require_clear(self, site):
        if site in ('A', 'B') and not self._pipe_clear(site):
            raise ValueError('작업장 배관의 연결 해제 및 접힘 관측이 필요합니다.')

    def _start_route(self, op, route):
        if not route:
            raise ValueError('검증된 주행 경유점이 필요합니다.')
        op.route_ok = False

        def routed(status):
            if self._op is not op:
                return
            if status != 'ok':
                self._finish(False, '경로 추종 실패')
                return
            op.route_ok = True

        self._driver.follow(route, routed)

    def execute(self, command: dict, done) -> None:
        """순서와 현재 상태를 확인한 후 Task의 단일 단계를 시작한다."""
        if self._op is not None or self.observe()['motion'] != 1:
            raise ValueError('지게차 명령에는 실제 정지 관측이 필요합니다.')
        action, site = command['action'], command['target']
        slot = self._placement.slots[site]
        if (not all(isfinite(command[field]) for field in ('x_m', 'y_m'))
                or command['frame_id'] != slot.frame_id or hypot(
                command['x_m'] - slot.x_m, command['y_m'] - slot.y_m) > 1e-4):
            raise ValueError('Task 목표 좌표가 시설 배치 기준과 다릅니다.')
        op = _Operation(action, site, done, self._now() + self._limits.timeout_sec)
        self._op = op
        try:
            if action == 'drive':
                self._drive(command, op)
            else:
                self._maneuver(op)
        except (IndexError, RuntimeError, TypeError, ValueError, KeyError):
            self.stop()
            raise

    def _drive(self, command, op):
        self._require_clear(op.site)
        if self._state not in ('idle', 'raised'):
            raise ValueError('현재 포크 단계에서는 주행할 수 없습니다.')
        route = tuple(self._route(command))
        if not route:
            raise ValueError('검증된 주행 경유점이 필요합니다.')
        if self._state == 'raised':
            self._require_clear(self._site)
            if not self._observed_load() or self._site == op.site:
                raise ValueError('인양된 IBC 관측과 다른 목적지가 필요합니다.')
            start, _ = self._position(self._site, self._limits.standoff_m)
            route = (self._waypoint(*start, reverse=True), *route)
        self._start_route(op, route)

    def _maneuver(self, op):
        self._require_clear(op.site)
        expected = {'align_pickup': 'arrived', 'insert_forks': 'aligned', 'lift': 'inserted',
                    'align_dropoff': 'transported', 'lower': 'drop_aligned',
                    'withdraw_forks': 'landed'}
        if op.site != self._site or expected[op.action] != self._state:
            raise ValueError('앞선 지게차 단계 또는 작업 위치가 확인되지 않았습니다.')
        if op.action in ('align_pickup', 'insert_forks', 'lift'):
            tank = self._placement.tank_at(op.site)
            if (tank is None or (op.site not in ('A', 'B') and tank != op.site)
                    or (op.action != 'align_pickup' and tank != self._tank)):
                raise ValueError('반입·회수 대상 IBC의 배치가 확인되지 않았습니다.')
        if op.action == 'align_pickup':
            self._tank = tank
            self._fork(self._limits.lower_m)
        elif op.action in ('insert_forks', 'align_dropoff', 'withdraw_forks'):
            self._dock(op)
        elif op.action == 'lift':
            if not self._at(op.site, self._limits.dock_m):
                raise ValueError('포크 삽입 위치에서만 인양할 수 있습니다.')
            self._fork(self._limits.raised_m)
        elif op.action == 'lower':
            if (not self._observed_load() or not self._at(op.site, self._limits.dock_m)
                    or not self._placement.vacant(op.site, except_tank=self._tank)):
                raise ValueError('도킹 및 적재 IBC 관측 이후에만 하역할 수 있습니다.')
            self._fork(self._limits.lower_m)

    def _fork(self, height):
        self._set_fork(self._fork_index, height)

    def _dock(self, op):
        reverse = op.action == 'withdraw_forks'
        if not reverse and not self._at(op.site, self._limits.standoff_m):
            raise ValueError('정렬 기준 위치 및 각도에서만 도킹할 수 있습니다.')
        if op.action == 'insert_forks' and self.observe()['forks'] != 1:
            raise ValueError('포크를 내렸다는 관측이 필요합니다.')
        if op.action == 'align_dropoff' and (not self._observed_load()
                or not self._placement.vacant(op.site, except_tank=self._tank)):
            raise ValueError('하역에는 적재 IBC와 비어 있는 대상 위치가 필요합니다.')
        goal, _ = self._position(op.site, self._limits.standoff_m if reverse
                                 else self._limits.dock_m)
        self._start_route(op, (self._waypoint(*goal, reverse=reverse),))

    def _ready(self, op):
        if not op.route_ok or self.observe()['motion'] != 1:
            return False
        action, site = op.action, op.site
        if action in ('drive', 'align_pickup', 'withdraw_forks'):
            if not self._at(site, self._limits.standoff_m):
                return False
        elif not self._at(site, self._limits.dock_m):
            return False
        if action in ('lift', 'lower', 'align_pickup'):
            target = self._limits.raised_m if action == 'lift' else self._limits.lower_m
            velocity = self._driver.articulation.get_joint_velocities()[self._fork_index]
            if abs(self._height() - target) > self._limits.fork_m or not (
                    abs(velocity) <= self._stop_linear_mps):
                return False
        if action == 'lift':
            tank = self._placement.tank_xyz(self._tank)
            slot = self._placement.slots[site]
            return (tank is not None and tank[2] - self._placement.floors[site]
                    >= self._limits.minimum_rise_m and hypot(
                        tank[0] - slot.x_m, tank[1] - slot.y_m) <= self._placement.limits.xy_m)
        if action in ('lower', 'withdraw_forks'):
            return self._placement.tank_at(site) == self._tank
        return True

    def step(self) -> None:
        """관측이 지정 시간 동안 안정적일 때만 실행 결과를 반환한다."""
        op = self._op
        if op is None:
            return
        try:
            self._require_clear(op.site)
            if self._state == 'raised' and op.action == 'drive':
                self._require_clear(self._site)
            if self._load_offset is not None and op.action != 'lower' and not self._observed_load():
                raise ValueError('이송 중 IBC 적재 관측을 잃었습니다.')
            if op.action in ('align_dropoff', 'lower') and not self._placement.vacant(
                    op.site, except_tank=self._tank):
                raise ValueError('하역 위치가 비어 있는지 확인할 수 없습니다.')
            if op.action == 'withdraw_forks':
                tank = self._placement.tank_xyz(self._tank)
                if tank is None or np.linalg.norm(tank - self._landed) > (
                        self._placement.limits.floor_m):
                    raise ValueError('포크 인출 중 IBC가 하역 위치에서 움직였습니다.')
            now = self._now()
            if now >= op.deadline:
                raise ValueError('지게차 단계 관측 시간 초과')
            if not self._ready(op):
                op.stable_since = None
                return
            if op.stable_since is None:
                op.stable_since = now
                return
            if now - op.stable_since >= self._limits.settled_sec:
                self._finish(True, 'Isaac 물리 관측 확인')
        except (IndexError, RuntimeError, TypeError, ValueError) as error:
            self._finish(False, str(error))

    def _finish(self, success, detail):
        op = self._op
        if success:
            next_states = {'align_pickup': 'aligned', 'insert_forks': 'inserted',
                           'lift': 'raised', 'align_dropoff': 'drop_aligned',
                           'lower': 'landed', 'withdraw_forks': 'idle'}
            if op.action == 'drive':
                self._state = 'transported' if self._state == 'raised' else 'arrived'
            else:
                self._state = next_states[op.action]
            self._site = op.site
            if op.action == 'lift':
                self._load_offset = self._relative_load()
                if self._load_offset is None:
                    raise ValueError('인양 완료 시 IBC 상대 위치를 읽을 수 없습니다.')
            elif op.action == 'lower':
                self._landed = self._placement.tank_xyz(self._tank).copy()
                self._load_offset = None
            elif op.action == 'withdraw_forks':
                self._tank = self._landed = None
            self._op = None
        else:
            self.stop()
        op.done(success, detail)

    def stop(self) -> None:
        """바퀴를 정지하고 측정된 포크 높이를 유지한다."""
        self._op = None
        self._state = 'halted'
        self._driver.stop()
        try:
            self._fork(self._height())
        except (IndexError, RuntimeError, TypeError, ValueError):
            # 물리가 중단된 경우 마지막 포크 목표를 덮어쓸 수 없다.
            return
