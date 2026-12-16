"""Isaac 실행 루프에서 Task 시설·지게차 명령과 관측의 ROS 전송을 연결한다."""

from collections.abc import Callable, Iterable
from dataclasses import dataclass
import json
from math import isfinite
from time import monotonic

from solvent.facility.isaac_transport import COMMAND_TOPIC, OBSERVATION_TOPIC, TRAFFIC_QOS_DEPTH
from solvent.task_manager.safety_supervisor import StationObservation
from solvent.task_manager.task_manager_core import FacilityOp

from .fill_scene_bridge import FillSceneBridge
from .fill_supply_controller import SupplyState

_STATIONS = ('A', 'B')
_TRI_STATE = {None: 0, False: 1, True: 2}


@dataclass(frozen=True)
class TankPlacement:
    """확인된 IBC 본체와 안착점 경로. 안착점이 없으면 아직 연결할 수 없다."""

    body_path: str
    mating_point_path: str | None = None
    world_frames: tuple | None = None
    coupling_blocked: str | None = None


class SceneStationPort:
    """씬 브리지의 관측을 모으고, 승인된 Task 명령을 실행할 때만 허용한다."""

    def __init__(self, run_id: str) -> None:
        self.run_id = run_id
        self.permitted = False
        self.states: dict[str, tuple[float, StationObservation]] = {}

    def dispatch_allowed(self, now_sec: float) -> bool:
        """Task 명령 실행 구간의 정상 배관·주입 동작 허가를 반환한다."""
        return self.permitted

    def observe_station(self, run_id: str, stamp: float, observation: StationObservation) -> bool:
        """씬 물리 스텝에서 얻은 작업장 관측을 저장한다."""
        if run_id != self.run_id:
            return False
        self.states[observation.station_id] = stamp, observation
        return True


class IsaacTaskEndpoint:
    """Isaac Python에서 표준 ROS 메시지만 사용해 시설 및 지게차를 연결한다."""

    def __init__(self, node, world, scene: FillSceneBridge, stations: SceneStationPort, forklift,
                 read_placement: Callable[[str, str], TankPlacement | None],
                 read_tanks: Callable[[], Iterable[dict]], tank_ids_by_path: dict[str, str], *,
                 frame_id: str, link_timeout_sec: float = 1.0,
                 reset_scene: Callable[[], bool] | None = None) -> None:
        from std_msgs.msg import String

        if not isfinite(link_timeout_sec) or link_timeout_sec <= 0:
            raise ValueError('Task 연결 기한은 양의 유한값이어야 합니다.')
        self._node, self._world, self._scene = node, world, scene
        self._stations, self._forklift = stations, forklift
        self._placement, self._read_tanks = read_placement, read_tanks
        self._tank_ids = tank_ids_by_path
        self._frame_id, self._timeout, self._reset_scene = frame_id, link_timeout_sec, reset_scene
        self._last_link = float('-inf')
        self._last_publish = 0.0
        self._active: dict[str, dict] = {}
        self._lift_request = None
        self._publisher = node.create_publisher(String, OBSERVATION_TOPIC, TRAFFIC_QOS_DEPTH)
        self._string = String
        self._subscription = node.create_subscription(
            String, COMMAND_TOPIC, self._receive, TRAFFIC_QOS_DEPTH,
        )
        self._update_subscription = None

    def attach(self) -> None:
        """Isaac Kit 실행 루프에서 전송을 처리하도록 등록한다."""
        import omni.kit.app

        if self._update_subscription is None:
            stream = omni.kit.app.get_app().get_update_event_stream()
            self._update_subscription = stream.create_subscription_to_pop(
                lambda event: self.step(),
            )

    def close(self) -> None:
        """해당 브리지를 해제하고 시설 및 지게차에 정지를 요청한다."""
        self._update_subscription = None
        self._stop_all()
        self._node.destroy_subscription(self._subscription)

    def step(self) -> None:
        """Isaac 업데이트 루프에서 ROS 콜백·동작 진행·관측 발행을 처리한다."""
        import rclpy

        rclpy.spin_once(self._node, timeout_sec=0.0)
        if not self._online() and (self._active or self._lift_request):
            self._stop_all()
        update_lift = getattr(self._forklift, 'step', None)
        if update_lift is not None:
            update_lift()
        for station, command in tuple(self._active.items()):
            try:
                self._poll_facility(station, command)
            except (RuntimeError, ValueError) as error:
                self._scene.stop_station(station)
                self._complete_station(station, False, str(error))
        if self._world.current_time - self._last_publish >= 0.1:
            try:
                self._publish_state()
            except (RuntimeError, TypeError, ValueError) as error:
                self._node.get_logger().warning(f'Isaac 상태 샘플 거부. {error}')
            self._last_publish = self._world.current_time

    def _online(self) -> bool:
        return monotonic() - self._last_link <= self._timeout

    def _receive(self, message) -> None:
        request_id = None
        try:
            command = json.loads(message.data)
            kind = command['kind']
            request_id = command.get('request_id')
            if kind == 'heartbeat':
                self._last_link = monotonic()
            elif kind == 'stop_all':
                self._stop_all()
            elif kind == 'cancel':
                self._cancel(request_id)
            elif kind == 'cutoff':
                self._scene.request_cutoff(command['station_id'])
            elif kind == 'lift_safety':
                self._stop_lift()
                if command['action'] == 4:
                    self._forklift.lower_safely()
            elif not self._online():
                self._result(request_id, False, 'Task 연결이 유효하지 않습니다.')
            elif kind == 'facility':
                self._check_run(command)
                self._start_facility(command)
            elif kind == 'forklift':
                self._check_run(command)
                self._start_lift(command)
            elif kind == 'reset':
                self._stop_all()
                started_at = self._world.current_time
                ok = self._reset_scene is not None and self._reset_scene() is True
                ok = ok and self._world.current_time >= started_at
                self._result(request_id, ok, '씬 초기화 확인' if ok else '씬 초기화 실행기 없음')
        except (AttributeError, KeyError, TypeError, ValueError, RuntimeError) as error:
            self._node.get_logger().warning(f'Isaac 명령 거부. {error}')
            self._result(request_id, False, str(error))

    def _check_run(self, command: dict) -> None:
        if command['command']['run_id'] != self._stations.run_id:
            raise ValueError('현재 Isaac 실행과 명령의 run_id가 다릅니다.')

    def _start_facility(self, command: dict) -> None:
        station = command['station_id']
        operation = FacilityOp(command['operation'])
        if station not in _STATIONS or station in self._active:
            raise ValueError('유효한 유휴 작업장과 시설 동작이 필요합니다.')
        if operation is FacilityOp.FILL:
            other_active = any(active['operation'] == FacilityOp.FILL.value
                               for active in self._active.values())
            other_stopped = all(
                self._scene.supply_observation(other).state is SupplyState.STOPPED
                for other in _STATIONS if other != station)
            if other_active or not other_stopped:
                raise ValueError('다른 작업장이 실제로 정지한 뒤에만 주입할 수 있습니다.')
        self._stations.permitted = True
        try:
            if operation is FacilityOp.CONNECT:
                placement = self._placement(station, command['tank_id'])
                if placement is None:
                    raise ValueError('해당 IBC의 실제 작업장 배치가 필요합니다.')
                if placement.coupling_blocked:
                    raise ValueError(placement.coupling_blocked)
                self._scene.deploy_pipe(station, tank_placed=True)
            elif operation is FacilityOp.FILL:
                path = self._scene.connected_tank_path(station)
                if self._tank_ids.get(path) != command['tank_id'] or command['target_l'] is None:
                    raise ValueError('연결된 대상 IBC와 주입 목표량이 필요합니다.')
                self._scene.begin_fill(station, target_l=command['target_l'])
            else:
                self._scene.fold_pipe(station)
        finally:
            self._stations.permitted = False
        self._active[station] = {**command, 'started_sec': self._world.current_time}

    def _poll_facility(self, station: str, command: dict) -> None:
        operation = FacilityOp(command['operation'])
        if operation is FacilityOp.CONNECT:
            path = self._scene.connected_tank_path(station)
            if self._tank_ids.get(path) == command['tank_id']:
                self._complete_station(station, True)
            elif self._scene.pipe_at(station, 'deployed'):
                seat = self._placement(station, command['tank_id'])
                if seat is None or seat.coupling_blocked:
                    raise ValueError('배관 전개 후 IBC 배치 또는 주입구 조건을 잃었습니다.')
                if seat.mating_point_path is not None:
                    options = {'seat_confirmed': True}
                    if seat.world_frames is not None:
                        options['world_frames'] = seat.world_frames
                    self._scene.connect_coupler(station, seat.body_path, seat.mating_point_path,
                                                **options)
        elif operation is FacilityOp.FILL:
            sample = self._stations.states.get(station)
            if sample is None:
                return
            observed_sec, observed = sample
            if (observed_sec <= command['started_sec']
                    or not 0 <= self._world.current_time - observed_sec <= self._timeout):
                return
            if self._tank_ids.get(self._scene.connected_tank_path(station)) != command['tank_id']:
                raise ValueError('주입 중 연결된 IBC가 명령 대상과 일치하지 않습니다.')
            volume_l = observed.volume_l
            if (observed.pipe_connected is True and observed.supply_flowing is False
                    and volume_l is not None and isfinite(volume_l) and volume_l >= 0
                    and self._scene.supply_observation(station).state is SupplyState.STOPPED):
                self._complete_station(station, volume_l >= command['target_l'],
                                       volume_l=volume_l)
        elif self._scene.pipe_at(station, 'folded'):
            self._complete_station(station, True)

    def _start_lift(self, command: dict) -> None:
        if self._lift_request is not None or command['frame_id'] != self._frame_id:
            raise ValueError('지게차 유휴 상태와 일치하는 좌표계가 필요합니다.')
        request_id = command['request_id']
        self._lift_request = request_id
        try:
            self._forklift.execute(command, lambda ok, detail:
                                   self._finish_lift(request_id, ok, detail))
        except (KeyError, RuntimeError, ValueError, TypeError):
            self._lift_request = None
            raise

    def _finish_lift(self, request_id: str, ok: bool, detail: str) -> None:
        if self._lift_request == request_id:
            self._lift_request = None
            self._result(request_id, ok, detail)

    def _complete_station(self, station: str, ok: bool, detail: str = '', **fields) -> None:
        command = self._active.pop(station)
        self._result(command['request_id'], ok, detail, **fields)

    def _cancel(self, request_id: str) -> None:
        if request_id is not None and self._lift_request == request_id:
            self._stop_lift()
        for station, command in tuple(self._active.items()):
            if command['request_id'] == request_id:
                self._scene.stop_station(station)
                self._complete_station(station, False, '시설 작업 취소')

    def _stop_lift(self) -> None:
        request_id, self._lift_request = self._lift_request, None
        self._forklift.stop()
        self._result(request_id, False, '지게차 정지 요청')

    def _stop_all(self) -> None:
        for station in _STATIONS:
            self._scene.stop_station(station)
            if station in self._active:
                self._complete_station(station, False, '시설 정지 요청')
        self._stop_lift()

    def _publish_state(self) -> None:
        rows = []
        stamp = self._world.current_time
        for station, (observed_sec, status) in self._stations.states.items():
            if not 0 <= stamp - observed_sec <= self._timeout:
                continue
            tank_path = self._scene.connected_tank_path(station)
            rows.append({'station_id': station, 'stamp_sec': observed_sec,
                         'supply_flow': _TRI_STATE[status.supply_flowing],
                         'pipe_state': _TRI_STATE[status.pipe_connected],
                         'tank_id': self._tank_ids.get(tank_path, ''),
                         'volume_l': status.volume_l,
                         'remaining_fill_sec': status.remaining_fill_sec})
            active = self._active.get(station)
            if (active is not None and active['operation'] == FacilityOp.FILL.value
                    and observed_sec > active['started_sec'] and status.pipe_connected is True
                    and self._tank_ids.get(tank_path) == active['tank_id']
                    and status.volume_l is not None and isfinite(status.volume_l)
                    and status.volume_l >= 0):
                self._send({
                    'kind': 'facility_feedback', 'request_id': active['request_id'],
                    'command': active['command'], 'station_id': station,
                    'tank_id': active['tank_id'], 'stamp_sec': observed_sec,
                    'published_sec': stamp, 'volume_l': status.volume_l,
                })
        self._send({'kind': 'state', 'stamp_sec': stamp, 'frame_id': self._frame_id,
                    'stations': rows, 'tanks': list(self._read_tanks()),
                    'lift': self._forklift.observe()})

    def _result(self, request_id: str | None, ok: bool, detail: str, **fields) -> None:
        if request_id is not None:
            self._send({'kind': 'result', 'request_id': request_id, 'success': ok,
                        'message': detail, 'failure_code': '' if ok else 'ISAAC_FAILED', **fields})

    def _send(self, packet: dict) -> None:
        self._publisher.publish(self._string(data=json.dumps(packet, allow_nan=False)))
