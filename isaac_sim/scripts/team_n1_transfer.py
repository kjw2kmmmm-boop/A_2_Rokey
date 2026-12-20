"""팀 Isaac 시험 씬에서 지게차 이송 동작을 ROS 단계로 분리한다.

처음에는 N_1 → A 한 건만 받았다. 지금은 TM이 보내는 단계에서 IBC·출발 칸·도착 칸을
읽어 연속 이송(N_1 → A, A → N_1, N_2 → B …)을 차례로 받는다. 단계 순서 규칙은
forklift_transfer_plan.TransferSequence에 있다.
"""

import asyncio
from math import hypot, isfinite
from pathlib import Path
import sys

import numpy as np

from solvent.facility.fill_model import EMPTY_TANK_MASS_KG
from solvent.task_manager.forklift_adapter import load_facility_slots
from solvent.task_manager.safety_supervisor import StationObservation

from .fill_supply_controller import SupplyObservation, SupplyState
from .forklift_initial_plan import (INITIAL_TARGET, InitialPose, plan_initial_drive, pose_for_repo,
                                    validate_initial_drive)
from .forklift_task_driver import ForkliftTaskDriver
from .forklift_transfer_plan import (AISLE_CENTER_Y_M, RETREAT_MIN_DISTANCE_M, lane_direction_y,
                                     needs_retreat, TransferSequence)
from .task_ros_bridge import IsaacTaskEndpoint, SceneStationPort

# 기존 N_1 → A 단건 시험의 단계(호환용). 연속 이송은 TransferSequence가 판단한다.
_STEPS = (
    ('drive', 'N_1'), ('align_pickup', 'N_1'), ('insert_forks', 'N_1'), ('lift', 'N_1'),
    ('drive', 'A'), ('align_dropoff', 'A'), ('lower', 'A'), ('withdraw_forks', 'A'),
)
STATION_SITES = ('A', 'B')
WITHDRAW_DONE_M = .20           # 포크 인출을 다시 받았을 때 통로 중심까지 이만큼 이하면 이미 빠진 것으로 본다
PICKUP_SLOT_TOLERANCE_M = .10   # 인양 전 IBC가 출발 칸 중심에서 벗어나도 되는 거리


class _TeamDrive(ForkliftTaskDriver):
    """팀의 주행·회전·포크 함수와 플레이 중 실측을 ROS 명령에 연결한다."""

    def __init__(self, cycle, slots, clear, select_tank=None, initial_pose=None) -> None:
        super().__init__(cycle.driver, lambda _: (), read_loaded_tank=self._load,
                         fork_lowered_m=-.08, fork_tolerance_m=.025,
                         stop_linear_mps=.03, stop_angular_radps=.04)
        # clear(stations): 씬·재생 상태와 주어진 작업장 배관 접힘을 본다 (목적지 기준 인터락)
        self.cycle, self.slots, self.clear = cycle, slots, clear
        self._task_site = None
        self._initial_pose = initial_pose or InitialPose()
        self._initial_task = False
        # cycle._snapshot()이 어느 IBC를 재는지 바꾼다(이송마다 다른 IBC).
        self._select_tank = select_tank or (lambda _tank_id: None)
        self._sequence = TransferSequence()
        self._task = None
        self._pickup = self._landed = self._offset = None
        self._halted = False
        # 칸 좌표는 설정 파일 값을 쓴다. 보관 칸 프림은 IBC 자체라 옮기면 위치가 바뀐다.
        self._positions = {site: np.array([slot.x_m, slot.y_m]) for site, slot in slots.items()}

    @property
    def _index(self):
        """완료한 전체 단계 수(호환용: 단건 시험에서는 기존 _STEPS 위치와 같다)."""
        return self._sequence.completed * 8 + self._sequence.index

    def step_label(self) -> str:
        """로그용 현재 단계 이름: '<action>:<site>' 또는 'idle:<다음 단계>'."""
        return self._sequence.label(self._task is not None)

    def _relative(self):
        axle, forward, tank = self.cycle._snapshot()
        delta = tank[:2] - axle
        return np.array([forward @ delta, np.array([-forward[1], forward[0]]) @ delta, tank[2]])

    def _load(self):
        if self._offset is not None:
            try:
                if np.linalg.norm(self._relative() - self._offset) <= .10:
                    return self._sequence.tank_id
            except RuntimeError:
                return None
        return None

    def _guarded_stations(self, site=None) -> tuple:
        """
        이번 단계에서 접혀 있어야 하는 작업장 배관.

        지게차가 들어가는 작업장(명령 칸 또는 이송 목적지)만 본다. 다른 작업장이 연결 중이어도
        (예: A 주입 중 N_2→B 이송) 막지 않는다. 출발 칸 인양과 초기점 주행은 작업장을 보지 않는다.
        """
        sites = {site, self._sequence.target}
        return tuple(sorted(name for name in sites if name in STATION_SITES))

    def execute(self, command, done):
        """진행 중인 이송의 다음 단계(또는 새 이송의 첫 단계)만 받아 원자 동작을 호출한다."""
        key = command['action'], command['target']
        if self._halted or self._task is not None:
            raise ValueError('정지했거나 이전 단계가 아직 끝나지 않았습니다.')
        if key == ('drive', INITIAL_TARGET):
            self._execute_initial(command, done)
            return
        slot = self.slots.get(key[1])
        if (slot is None or not all(isfinite(command[field]) for field in ('x_m', 'y_m'))
                or hypot(slot.x_m - command['x_m'], slot.y_m - command['y_m']) > .001
                or command['frame_id'] != slot.frame_id
                or not self.clear(self._guarded_stations(key[1]))):
            raise ValueError('팀 씬의 목표 좌표와 정지된 시설 관측이 필요합니다.')
        self._sequence.check(*key, command['command']['task_id'])
        self._task_site = key[1]
        self._task = asyncio.ensure_future(self._perform(*key))
        self._task.add_done_callback(lambda task: self._done(task, done))

    def _execute_initial(self, command, done):
        """짐 없는 lift_initial 주행만 받는다 (이송 순서를 시작하지 않는다)."""
        if not self.clear(()) or not all(isfinite(command[field]) for field in ('x_m', 'y_m')):
            raise ValueError('팀 씬의 목표 좌표와 정지된 시설 관측이 필요합니다.')
        sequence = self._sequence
        validate_initial_drive(
            pose=self._initial_pose, x_m=command['x_m'], y_m=command['y_m'],
            carrying_tank=sequence.tank_id if sequence.carrying() else None,
            loaded_tank=self._load(),
            active_tank=sequence.tank_id if sequence.active else None)
        self._initial_task = True
        self._task_site = None
        self._task = asyncio.ensure_future(self._perform_initial())
        self._task.add_done_callback(lambda task: self._done(task, done))

    async def _perform_initial(self):
        """계획대로 후진(필요시)·통로 주행·지정 방향 회전 뒤 정지 확인까지 한다."""
        cycle = self.cycle
        axle, heading, _ = cycle._snapshot()
        for step in plan_initial_drive(axle, heading, self._initial_pose):
            if step[0] == 'retreat':
                await cycle._retreat(axle, heading)
            else:
                await cycle._go_to_initial(np.array(step[1]), step[2])
        await cycle._wait_until_still(INITIAL_TARGET)

    async def _perform(self, action, site):
        cycle = self.cycle
        tank_id = self._sequence.tank_id
        xy = self._positions[site]
        forward = np.array([0.0, lane_direction_y(float(xy[1]))])
        if action == 'drive':
            if self._sequence.index == 0:
                self._select_tank(tank_id)
            axle, heading, _ = cycle._snapshot()
            # 칸 차로 안(인양 직후 등)에 있으면 먼저 통로까지 후진한다.
            if needs_retreat(float(axle[1]), AISLE_CENTER_Y_M):
                await cycle._retreat(axle, heading)
            await cycle._go_to_slot(xy, forward)
        elif action == 'align_pickup':
            self._pickup = cycle._snapshot()[2].copy()
            if np.linalg.norm(self._pickup[:2] - xy) > PICKUP_SLOT_TOLERANCE_M:
                raise RuntimeError(f'{tank_id} IBC가 {site}에 없습니다.')
            await cycle._lift_to(-.08, 'ROS 포크 정렬')
        elif action in ('insert_forks', 'align_dropoff'):
            await cycle._dock(xy, forward)
        elif action == 'lift':
            if np.linalg.norm(cycle._snapshot()[2] - self._pickup) > .05:
                raise RuntimeError(f'인양 전에 {tank_id} 위치가 바뀌었습니다.')
            await cycle._lift_to(.12, 'ROS 인양', pickup_floor_z=float(self._pickup[2]))
            self._offset = self._relative()
        elif action == 'lower':
            await cycle._lift_to(-.08, 'ROS 하역')
            tank = cycle._snapshot()[2]
            if abs(tank[2] - self._pickup[2]) > .035 or np.linalg.norm(tank[:2] - xy) > .16:
                raise RuntimeError(f'{site}에 착지한 {tank_id}를 확인하지 못했습니다.')
            self._landed = tank.copy()
            self._offset = None
        elif action == 'withdraw_forks':
            axle, heading, _ = cycle._snapshot()
            # 누출 정지 뒤 재개하면 같은 단계를 처음부터 다시 받는데, 지게차는 이미 통로까지 빠져 있을 수 있다
            # (2026-12-18 108: _retreat 가 0.8 m 미만이라 거부 → 시퀀스 HOLD). 그 경우는 남은 만큼만 후진한다.
            along_y = float(heading[1])
            remaining_m = ((float(axle[1]) - AISLE_CENTER_Y_M) / along_y if abs(along_y) > .5
                           else RETREAT_MIN_DISTANCE_M)    # 차로 방향이 아니면 원래 _retreat 판단에 맡긴다
            if remaining_m <= WITHDRAW_DONE_M:
                print(f'[지게차] 포크 인출: 이미 통로에 있음 (남은 {remaining_m:+.2f} m), 후진 생략')
            elif remaining_m < RETREAT_MIN_DISTANCE_M:
                print(f'[지게차] 포크 인출: 남은 {remaining_m:.2f} m 만 후진 (재개)')
                await cycle._drive_to(axle - remaining_m * heading, reverse=True)
            else:
                await cycle._retreat(axle, heading)
            if np.linalg.norm(cycle._snapshot()[2] - self._landed) > .035:
                raise RuntimeError(f'포크 인출 중 {tank_id}가 이동했습니다.')
        await cycle._wait_until_still(action)

    def _done(self, task, callback):
        if self._task is not task:
            return
        self._task = None
        was_initial, self._initial_task = self._initial_task, False
        try:
            task.result()
        except (asyncio.CancelledError, AttributeError, RuntimeError,
                TypeError, ValueError) as error:
            self.stop()
            callback(False, str(error))
        else:
            if not was_initial:
                self._sequence.advance()
            callback(True, '팀 씬 동작 및 정지 확인')

    def step(self):
        """후진·이송 중 배관 상태 또는 실제 적재 관측을 잃으면 즉시 취소한다."""
        if self._task is None:
            return
        if not self.clear(self._guarded_stations(self._task_site)) or (self._sequence.carrying()
                                and self._load() != self._sequence.tank_id):
            self._driver.stop()
            self._task.cancel()

    def stop(self):
        """차체 이동을 멈추고 후속 ROS 단계의 재가동을 차단한다."""
        self._halted = True
        if self._task is not None:
            self._task.cancel()
        super().stop()


class _TeamScene:
    """팀 씬 변형에서 A/B 배관 접힘을 읽는 이송 전용 시설 경계."""

    def __init__(self, stage, slots) -> None:
        self.stage, self.slots = stage, slots

    def folded(self, site):
        prim = self.stage.GetPrimAtPath(self.slots[site].usd_prim_path + '/SwingFill')
        return bool(prim and prim.GetVariantSet('PipePose').GetVariantSelection() == 'Folded')

    def connected_tank_path(self, site):
        return None

    def supply_observation(self, site):
        return SupplyObservation(site, SupplyState.STOPPED, 0.)

    def request_cutoff(self, site):
        # 공급 제어기가 없는 이송 시험에서는 공급이 계속 비활성이다.
        pass

    stop_station = request_cutoff


class _TeamEndpoint(IsaacTaskEndpoint):
    def __init__(self, node, world, scene, stations, forklift, tanks, tank_paths, clock):
        super().__init__(node, world, scene, stations, forklift, lambda *_: None, tanks,
                         tank_paths, frame_id=scene.slots['A'].frame_id)
        self._trial_clock = clock

    def step(self):
        now = self._world.current_time
        if now > 0:
            self._trial_clock(now)
            for site in ('A', 'B'):
                self._stations.observe_station(
                    self._stations.run_id, now,
                    StationObservation(site, False, False if self._scene.folded(site) else None,
                                       None, None))
        super().step()

    def _start_lift(self, command):
        # demo_sequence는 lift_initial 목표를 map 프레임으로 보내므로 씬 프레임으로 맞춘다.
        # 좌표가 설정 초기 좌표와 맞는지는 _TeamDrive가 검사한다.
        if command.get('target') == INITIAL_TARGET and command.get('frame_id') == 'map':
            command = dict(command, frame_id=self._frame_id)
        super()._start_lift(command)

    def _start_facility(self, command):
        raise ValueError('이송 전용 시험에서 시설 동작은 비활성입니다.')

    def _send(self, packet):
        if packet.get('kind') == 'state':
            packet['trial_master_inactive'] = True
        super()._send(packet)


def attach_team_n1_trial(node, team_checkout, *, run_id: str):
    """재생 중인 팀 씬의 지게차 이송(연속 가능)을 현재 ROS 브리지에 연결한다.

    이름은 기존 N_1 → A 단건 시험과의 호환을 위해 그대로 둔다.
    """
    from inspect import getfile
    from tempfile import NamedTemporaryFile
    from types import SimpleNamespace
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleRigidPrim
    from pxr import UsdGeom
    from rosgraph_msgs.msg import Clock

    checkout = Path(team_checkout).resolve()
    expected_scene = checkout / 'isaac_sim/scenes/forklift_navigation_review.usda'
    context = omni.usd.get_context()
    stage = context.get_stage()
    if stage is None or Path(stage.GetRootLayer().realPath) != expected_scene:
        raise ValueError(f'팀 시험 씬을 먼저 열어 주세요. {expected_scene}')
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_playing():
        raise ValueError('Play를 누른 뒤 등록해 주세요.')
    config = Path(__file__).resolve().parents[2] / 'src/solvent/config'
    slots = load_facility_slots(config / 'facility_slots_team_trial.yaml')
    cache = UsdGeom.XformCache()
    for key, slot in slots.items():
        prim = stage.GetPrimAtPath(slot.usd_prim_path)
        if not prim or np.linalg.norm(
                np.asarray(cache.GetLocalToWorldTransform(prim).ExtractTranslation()[:2])
                - (slot.x_m, slot.y_m)) > .02:
            raise ValueError(f'팀 씬에서 {key} 슬롯 좌표를 확인할 수 없습니다.')
    tank_paths = {key: slot.usd_prim_path for key, slot in slots.items() if key not in ('A', 'B')}
    bodies = {key: SingleRigidPrim(prim_path=path) for key, path in tank_paths.items()}
    for body in bodies.values():
        body.initialize()
    scene = _TeamScene(stage, slots)

    def clear(stations=STATION_SITES):
        return (context.get_stage() == stage and timeline.is_playing()
                and all(scene.folded(site) for site in stations))

    if not clear():
        raise ValueError('팀 씬 A/B의 PipePose가 Folded여야 합니다.')
    team_source = checkout / 'isaac_sim/robot/forklift'
    sys.path.insert(0, str(team_source))
    try:
        import forklift_cycle
    finally:
        sys.path.remove(str(team_source))
    imported_sources = (forklift_cycle.__file__, getfile(forklift_cycle.IsaacForklift))
    if any(Path(source).resolve().parent != team_source for source in imported_sources):
        raise ValueError('다른 지게차 모듈이 로드됐습니다. 새 Isaac 세션에서 실행해 주세요.')
    with NamedTemporaryFile(prefix='team-n1-ros-', suffix='.jsonl', delete=False) as log:
        cycle = forklift_cycle.Cycle(log.name)

    def select_tank(tank_id):
        prim = stage.GetPrimAtPath(tank_paths[tank_id])
        if not prim:
            raise RuntimeError(f'{tank_id} IBC 프림을 찾지 못했습니다.')
        cycle.tank = prim

    forklift = _TeamDrive(cycle, slots, clear, select_tank,
                          initial_pose=pose_for_repo(checkout))

    def read_tanks():
        loaded = forklift._load()
        for key, body in bodies.items():
            pose, _ = body.get_world_pose()
            if pose is None or not np.isfinite(pose).all():
                continue
            location, phase = '', 0
            if key == loaded:
                location, phase = 'carrier', 2
            else:
                # 보관 칸(제자리)이면 1, 작업장(A/B)이면 3.
                for place, state in ((key, 1), *((site, 3) for site in STATION_SITES)):
                    slot = slots[place]
                    if np.linalg.norm(pose[:2] - (slot.x_m, slot.y_m)) <= .16:
                        if abs(pose[2] - cycle._slot_position('A')[2]) <= .035:
                            location, phase = place, state
                        break
            yield {'tank_id': key, 'location': location, 'phase': phase, 'volume_l': 0.,
                   'mass_kg': EMPTY_TANK_MASS_KG}

    class _WorldClock:
        @property
        def current_time(self):
            return timeline.get_current_time()

    clock_pub = node.create_publisher(Clock, '/clock', 10)

    def publish_clock(now):
        clock = Clock()
        ns = round(now * 1e9)
        clock.clock.sec, clock.clock.nanosec = divmod(ns, 10**9)
        clock_pub.publish(clock)

    try:
        endpoint = _TeamEndpoint(node, _WorldClock(), scene, SceneStationPort(run_id),
                                 forklift, read_tanks,
                                 {path: key for key, path in tank_paths.items()}, publish_clock)
        endpoint.attach()
    except (RuntimeError, ValueError, TypeError, AttributeError):
        cycle.stop()
        node.destroy_publisher(clock_pub)
        raise

    def close():
        try:
            endpoint.close()
        finally:
            cycle.stop()
            node.destroy_publisher(clock_pub)

    return SimpleNamespace(endpoint=endpoint, cycle=cycle, close=close)
