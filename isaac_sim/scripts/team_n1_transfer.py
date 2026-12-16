"""팀 Isaac 시험 씬에서 지게차 이송 동작을 ROS 단계로 분리한다.

처음에는 N_1 → A 한 건만 받았다. 지금은 TM이 보내는 단계에서 IBC·출발 칸·도착 칸을
읽어 연속 이송(N_1 → A, A → N_1, N_2 → B …)을 차례로 받는다. 단계 순서 규칙은
forklift_transfer_plan.TransferSequence에 있다.

병행 허용은 work_area_reason()이 판정한다. 다른 작업장이 활성(배관이 펼쳐진
곳)이면 명시적인 최신 경로 분리 관측이 있을 때만 이송을 받는다. PipePose와
고정 반경은 실제 분리 관측이 아니므로 실제 _TeamScene은 area_separated가
None(기본)을 돌려 HOLD하고, 모의 입력만 lane_separated의 구간 최소 거리
판정으로 허용 경로를 시험한다. 배관·반출 확인 신호를 읽을 수 없어도 사유를
남기고 HOLD한다(work_area_reason의 사유가 단계 결과로 나간다). 반출(작업장 →
보관 칸)은 흐름 정지·상부 밸브 닫힘 일치·해체·마스터 이탈 확인이 필요한데,
이 이송 시험 씬에는 그 관측이 없으므로 실제 경로는 HOLD로 막히고 모의
입력으로만 허용 경로를 시험한다.

시설 실측값이 없는 수량·질량·주입량은 원천 값을 None으로 보낸다. 관측 패킷
송신이 allow_nan=False로 직렬화하므로 NaN을 직접 넣지 않고, ROS 브리지가
None을 TankState.volume_l·mass_kg의 NaN(미확인)으로 바꾼다. 시설이 소유하는
공급 실측을 정상 수량 0으로 덮어쓰지 않는다.
"""

import asyncio
from math import hypot, isfinite
from pathlib import Path
import sys

import numpy as np

from solvent.task_manager.forklift_adapter import load_facility_slots
from solvent.task_manager.safety_supervisor import StationObservation

from .fill_supply_controller import SupplyObservation, SupplyState
from .forklift_task_driver import ForkliftTaskDriver
from .forklift_transfer_plan import (
    AISLE_CENTER_Y_M, TransferSequence, lane_direction_y, needs_retreat)
from .task_ros_bridge import IsaacTaskEndpoint, SceneStationPort

# 기존 N_1 → A 단건 시험의 단계(호환용). 연속 이송은 TransferSequence가 판단한다.
_STEPS = (
    ('drive', 'N_1'), ('align_pickup', 'N_1'), ('insert_forks', 'N_1'), ('lift', 'N_1'),
    ('drive', 'A'), ('align_dropoff', 'A'), ('lower', 'A'), ('withdraw_forks', 'A'),
)
STATION_SITES = ('A', 'B')
PICKUP_SLOT_TOLERANCE_M = .10   # 인양 전 IBC가 출발 칸 중심에서 벗어나도 되는 거리


def work_area_reason(scene, slots, sequence, alive) -> str:
    """
    이송 병행 허용 여부를 최신 관측으로 판정해, 막히면 HOLD 사유를 돌려준다.

    다른 작업장이 활성(배관이 펼쳐진 곳)이면 명시적인 최신 경로 분리 관측
    (scene.area_separated)이 참일 때만 병행을 허용한다. 관측이 없으면(None)
    실제 경로는 HOLD하고, 모의 입력으로만 허용 경로를 시험한다. 배관·반출
    확인 신호를 읽을 수 없어도 그 사유를 돌려 HOLD한다. 허용이면 빈 문자열이다.
    """
    if not alive():
        return '씬 재생 또는 관측이 없습니다.'
    if sequence is None or not sequence.active:
        return ''
    source, destination = sequence.source, sequence.target
    if source in STATION_SITES:
        # 반출: 흐름 정지·상부 밸브 닫힘 일치·해체·마스터 이탈 확인이 필요하다.
        clearance = scene.removal_ready(source)
        if clearance is None:
            return (f'[station={source}] 반출 확인 신호 없음: 흐름 정지·상부 밸브 '
                    '닫힘 일치·해체·마스터 이탈을 관측할 수 없습니다.')
        allowed, why = clearance
        if not allowed:
            return f'[station={source}] 반출 조건 미충족: {why}'
    active_sites = []
    for site in STATION_SITES:
        folded = scene.folded(site)
        if folded is None:
            return f'[station={site}] 배관 상태를 확인할 수 없습니다.'
        if folded is False:
            active_sites.append(site)
    if not active_sites:
        return ''
    # PipePose·고정 반경은 실제 분리 관측이 아니다. 실제 씬은 관측이
    # 없으므로(None) HOLD하고, 모의 씬만 명시적 관측으로 허용을 시험한다.
    separated = scene.area_separated(source, destination)
    if separated is None:
        return (f'[활성 {", ".join(active_sites)}] 명시적인 최신 경로 분리 관측이 '
                '없어 HOLD합니다.')
    if separated is not True:
        return f'[활성 {", ".join(active_sites)}] 경로 분리 관측이 거짓입니다.'
    return ''


class _TeamDrive(ForkliftTaskDriver):
    """팀의 주행·회전·포크 함수와 플레이 중 실측을 ROS 명령에 연결한다."""

    def __init__(self, cycle, slots, clear, select_tank=None) -> None:
        super().__init__(cycle.driver, lambda _: (), read_loaded_tank=self._load,
                         fork_lowered_m=-.08, fork_tolerance_m=.025,
                         stop_linear_mps=.03, stop_angular_radps=.04)
        self.cycle, self.slots, self.clear = cycle, slots, clear
        # cycle._snapshot()이 어느 IBC를 재는지 바꾼다(이송마다 다른 IBC).
        self._select_tank = select_tank or (lambda _tank_id: None)
        self._sequence = TransferSequence()
        self._task = None
        self._pickup = self._landed = self._offset = None
        self._halted = False
        # clear() 판정이 남긴 최신 사유와 이동 중 취소 사유(HOLD 로그용).
        self.last_gate_reason = ''
        self._halt_reason = ''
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

    def execute(self, command, done):
        """진행 중인 이송의 다음 단계(또는 새 이송의 첫 단계)만 받아 원자 동작을 호출한다."""
        key = command['action'], command['target']
        if self._halted or self._task is not None:
            raise ValueError('정지했거나 이전 단계가 아직 끝나지 않았습니다.')
        slot = self.slots.get(key[1])
        if (slot is None or not all(isfinite(command[field]) for field in ('x_m', 'y_m'))
                or hypot(slot.x_m - command['x_m'], slot.y_m - command['y_m']) > .001
                or command['frame_id'] != slot.frame_id):
            raise ValueError('팀 씬의 목표 좌표가 필요합니다.')
        # 순서를 먼저 확정해 이번 단계까지의 출발·도착 칸을 판정 재료로 쓴다.
        self._sequence.check(*key, command['command']['task_id'])
        if not self.clear():
            # 필요한 실제 신호가 없으면 사유를 남기고 HOLD: 동작을 시작하지 않는다.
            detail = self.last_gate_reason or '이송 경로·작업 영역 분리를 확인하지 못했습니다.'
            raise ValueError(f'HOLD: {detail}')
        self._task = asyncio.ensure_future(self._perform(*key))
        self._task.add_done_callback(lambda task: self._done(task, done))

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
            await cycle._retreat(axle, heading)
            if np.linalg.norm(cycle._snapshot()[2] - self._landed) > .035:
                raise RuntimeError(f'포크 인출 중 {tank_id}가 이동했습니다.')
        await cycle._wait_until_still(action)

    def _done(self, task, callback):
        if self._task is not task:
            return
        self._task = None
        try:
            task.result()
        except asyncio.CancelledError:
            self.stop()
            callback(False, self._halt_reason or '이송이 취소됐습니다.')
            self._halt_reason = ''
        except (AttributeError, RuntimeError,
                TypeError, ValueError) as error:
            self.stop()
            callback(False, str(error))
        else:
            self._sequence.advance()
            callback(True, '팀 씬 동작 및 정지 확인')

    def step(self):
        """후진·이송 중 분리 조건·적재 관측을 잃으면 사유와 함께 취소(HOLD)한다."""
        if self._task is None:
            return
        reason = ''
        if not self.clear():
            reason = (f'HOLD: {self.last_gate_reason or "이송 경로·작업 영역 분리 조건 상실"}')
        elif self._sequence.carrying() and self._load() != self._sequence.tank_id:
            reason = f'HOLD: 이송 중 {self._sequence.tank_id} 적재 관측 상실'
        if reason:
            self._halt_reason = reason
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
        """배관 접힘 여부. 프림·변이형을 읽을 수 없으면 None(미확인)을 돌려준다."""
        prim = self.stage.GetPrimAtPath(self.slots[site].usd_prim_path + '/SwingFill')
        if not prim:
            return None
        selection = prim.GetVariantSet('PipePose').GetVariantSelection()
        if not selection:
            return None
        return selection == 'Folded'

    def removal_ready(self, site):
        """
        반출 전 확인(흐름 정지·상부 밸브 닫힘 일치·해체·마스터 이탈).

        이 이송 시험 씬에는 해당 관측이 없으므로 None(미확인)을 돌려준다.
        실제 신호가 생기기 전까지 반출 경로는 work_area_reason이 HOLD로 막는다.
        """
        return None

    def area_separated(self, source, destination):
        """
        명시적인 최신 경로 분리 관측.

        PipePose와 고정 반경은 실제 분리 관측이 아니므로 이 시험 씬에서는
        None(미확인)을 돌려준다. 다른 작업장이 활성이면 work_area_reason이
        HOLD하고, 모의 입력(lane_separated)으로만 허용 경로를 시험한다.
        """
        return None

    def connected_tank_path(self, site):
        return None

    def supply_observation(self, site):
        # 공급 제어기가 없는 이송 시험에서는 공급이 계속 비활성이다. 주입량은
        # 시설 실측이 없으므로 원천 None(ROS에서 NaN 변환)으로 알린다.
        return SupplyObservation(site, SupplyState.STOPPED, None)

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

    def stage_alive():
        return context.get_stage() == stage and timeline.is_playing()

    # 초기화: 시험 씬은 두 작업장 배관이 모두 접힌 깨끗한 상태에서 시작한다.
    if not stage_alive() or any(scene.folded(site) is not True for site in ('A', 'B')):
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

    forklift = _TeamDrive(cycle, slots, None, select_tank)

    def clear():
        """이송 경로가 활성 작업 영역과 분리됐는지 최신 관측으로 판정한다."""
        reason = work_area_reason(scene, slots, forklift._sequence, stage_alive)
        forklift.last_gate_reason = reason
        return not reason

    forklift.clear = clear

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
            # 시설 실측값이 없는 수량·질량은 원천 None으로 보낸다. 관측 패킷은
            # allow_nan=False로 직렬화되므로 NaN을 직접 넣지 않고, ROS 브리지가
            # None을 TankState.volume_l·mass_kg의 NaN(미확인)으로 바꾼다.
            yield {'tank_id': key, 'location': location, 'phase': phase,
                   'volume_l': None, 'mass_kg': None}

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
