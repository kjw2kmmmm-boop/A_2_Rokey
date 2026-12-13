"""창고 씬의 A/B 물리 스텝을 주입 제어기와 중앙 안전 감독기에 연결한다."""

from collections.abc import Callable, Iterable, Mapping

from solvent.task_manager.safety_supervisor import (
    ActionKind,
    SafetyAction,
    SafetySupervisor,
    StationObservation,
)

from .fill_supply_controller import StationSupply, SupplyObservation, SupplyState
from .ibc_fill_visual import IbcFillVisual
from .lever_valve_scene import LeverValves
from .runtime_couplers import RuntimeCouplers
from .scene_pipe_observation import PipeJointBinding, PipeObservation, ScenePipeReader
from .swing_pipe_motion import SwingPipeMotion

_CALLBACK = 'solvent_fill_supply'
_STATION_ROOT = '/World/IBC/Filling'
_VOLUME_ATTR = 'fill:volumeLiters'


class FillSceneBridge:
    """A/B 주입량을 씬 세션 레이어에 기록하고 감독기에 직접 전달한다."""

    def __init__(self, world, stage, supervisor: SafetySupervisor,
                 read_pipe: Callable[[str], PipeObservation] | None = None, *,
                 pipe_joints: Mapping[str, PipeJointBinding] | None = None,
                 pipe_bodies: Mapping[str, str] | None = None,
                 tank_paths: tuple[str, ...] | None = None,
                 read_valve_open: Callable[[str], bool | None] | None = None,
                 install_lever_valves: bool = False,
                 automate_pipe_motion: bool = False,
                 coupler_extra_drop_m: float = 0.0,
                 show_fill_visual: bool = False) -> None:
        station_root = stage.GetPrimAtPath(_STATION_ROOT)
        station_ids = [prim.GetAttribute('station:id').Get()
                       for prim in station_root.GetChildren()]
        if set(station_ids) != {'A', 'B'} or len(station_ids) != 2:
            raise ValueError('창고 씬에 A와 B 작업장이 각각 하나 있어야 합니다.')
        self._world = world
        self._stage = stage
        self._supervisor = supervisor
        self._run_id = supervisor.run_id
        self._pipe_motion = None
        if automate_pipe_motion:
            if pipe_joints is not None or read_pipe is not None:
                raise ValueError('자동 배관 동작은 런타임 커플러를 사용해야 합니다.')
            if pipe_bodies is None:
                pipe_bodies = {'A': '/World/SwingFill/North/Coupler',
                               'B': '/World/SwingFill/South/Coupler'}
        self._couplers = None
        if pipe_bodies is not None:
            if pipe_joints is not None or read_pipe is not None:
                raise ValueError('런타임 커플러와 별도 관측 입력을 동시에 지정할 수 없습니다.')
            self._couplers = RuntimeCouplers(stage, pipe_bodies, tank_paths=tank_paths)
            pipe_joints = self._couplers.bindings
            tank_paths = self._couplers.tank_paths
        if read_pipe is None:
            if tank_paths is None:
                storage = stage.GetPrimAtPath('/World/IBC/Storage')
                tank_paths = tuple(str(prim.GetPath()) for prim in storage.GetChildren())
            read_pipe = ScenePipeReader(stage, pipe_joints or {}, tank_paths)
        self._read_pipe = read_pipe
        self._fill_visual = IbcFillVisual(stage) if show_fill_visual else None
        if install_lever_valves:
            if read_valve_open is not None:
                raise ValueError('레버 밸브 설치와 별도 열림 관측을 동시에 지정할 수 없습니다.')
            read_valve_open = LeverValves(stage).is_open
        self._read_valve_open = read_valve_open
        if automate_pipe_motion:
            self._pipe_motion = SwingPipeMotion(stage, extra_drop_m=coupler_extra_drop_m)
            if supervisor.rollback_timeout_sec <= self._pipe_motion.rollback_duration_sec:
                raise ValueError('롤백 대기 기한은 상승·회전 시간의 합보다 길어야 합니다.')
        self._supplies = {key: StationSupply(key) for key in ('A', 'B')}
        self._tank_paths: dict[str, str] = {}
        self._last_step_sec = world.current_time
        world.add_physics_callback(_CALLBACK, callback_fn=self._step)

    def connect_coupler(self, station_id: str, tank_body_path: str,
                        mating_point_path: str, *, seat_confirmed: bool,
                        time_code: float | None = None, world_frames: tuple | None = None) -> None:
        """안착 관측을 받은 뒤 해당 작업장의 런타임 관절을 생성한다."""
        if self._couplers is None:
            raise ValueError('런타임 커플러에 A/B 배관 본체 경로를 지정해야 합니다.')
        if self._pipe_motion and not self._pipe_motion.is_at(station_id, 'deployed'):
            raise ValueError('배관이 작업 자세에 도달한 뒤에 커플러를 연결할 수 있습니다.')
        self._couplers.connect(station_id, tank_body_path, mating_point_path,
                               seat_confirmed=seat_confirmed, time_code=time_code,
                               world_frames=world_frames)

    def deploy_pipe(self, station_id: str, *, tank_placed: bool) -> None:
        """Task 정상 작업으로 배관을 펼치고 연결 높이까지 내리는 동작을 요청한다."""
        now_sec = self._world.current_time
        if (self._pipe_motion is None or tank_placed is not True
                or not self._supervisor.dispatch_allowed(now_sec)):
            raise ValueError('자동 배관 동작, IBC 배치 완료 및 중앙 작업 허가가 필요합니다.')
        self._pipe_motion.request(station_id, 'deploy', now_sec)

    def begin_fill(self, station_id: str, *, target_l: float | None = None) -> None:
        """관측 대상이 유지되는 경우 명시적인 정상 작업 명령으로 주입한다."""
        pipe = self._read_pipe(station_id)
        if (pipe.connected is not True or not pipe.tank_path
                or pipe.tank_path != self._tank_paths.get(station_id)
                or not self._valve_is_open(station_id)
                or not self._supervisor.dispatch_allowed(self._world.current_time)):
            raise ValueError('대상 IBC, 배관 연결, 밸브 열림 및 중앙 작업 허가가 필요합니다.')
        if target_l is None:
            self._supplies[station_id].begin_fill(pipe_connected=True)
        else:
            self._supplies[station_id].begin_fill(pipe_connected=True, target_l=target_l)

    def pipe_at(self, station_id: str, pose: str) -> bool:
        """Isaac 배관 자세 적용이 완료됐는지 반환한다."""
        return self._pipe_motion is not None and self._pipe_motion.is_at(station_id, pose)

    def connected_tank_path(self, station_id: str) -> str | None:
        """관측된 관절이 가리키는 IBC 경로를 반환한다."""
        pipe = self._read_pipe(station_id)
        return pipe.tank_path if pipe.connected is True else None

    def supply_observation(self, station_id: str) -> SupplyObservation:
        """마지막 물리 스텝의 공급 결과를 반환한다."""
        return self._supplies[station_id].observe()

    def request_cutoff(self, station_id: str) -> None:
        """시설 공급 차단을 다음 물리 스텝에 적용한다."""
        self._supplies[station_id].request_cutoff()

    def stop_station(self, station_id: str) -> None:
        """공급 차단을 요청하고 진행 중인 배관 자세 동작을 중지한다."""
        self.request_cutoff(station_id)
        if self._pipe_motion is not None:
            self._pipe_motion.stop(station_id)

    def fold_pipe(self, station_id: str) -> None:
        """해당 작업장의 공급 정지 확인 후 관절을 해제하고 배관을 접는다."""
        if self._pipe_motion is None or self._couplers is None:
            raise ValueError('자동 배관·커플러 설정이 필요합니다.')
        if self.supply_observation(station_id).state is not SupplyState.STOPPED:
            raise ValueError('공급 정지 확인 후에만 배관을 접을 수 있습니다.')
        self._couplers.disconnect(station_id)
        self._pipe_motion.request(station_id, 'rollback', self._world.current_time)

    def _valve_is_open(self, station_id: str) -> bool:
        return self._read_valve_open is not None and self._read_valve_open(station_id) is True

    def apply_cutoffs(self, actions: Iterable[SafetyAction]) -> None:
        """감독기의 공급 차단 요청을 해당 작업장에 전달한다."""
        for action in actions:
            if (action.kind is ActionKind.CUTOFF_SUPPLY
                    and action.target in self._supplies):
                self._supplies[action.target].request_cutoff()

    def apply_facility_actions(self, actions: Iterable[SafetyAction]) -> None:
        """Task가 보낸 공급 차단과 배관 롤백을 씬에서 실행한다."""
        actions = tuple(actions)
        self.apply_cutoffs(actions)
        for action in actions:
            if action.kind is ActionKind.ROLLBACK_PIPE and self._pipe_motion is not None:
                if not all(supply.observe().state is SupplyState.STOPPED
                           for supply in self._supplies.values()):
                    raise ValueError('A/B 공급 정지 확인 후에만 배관을 접을 수 있습니다.')
                self.fold_pipe(action.target)

    def _step(self, dt_sec: float) -> None:
        now_sec = self._world.current_time
        if now_sec < self._last_step_sec or self._run_id != self._supervisor.run_id:
            self.close()
            return
        self._last_step_sec = now_sec
        if self._pipe_motion is not None:
            self._pipe_motion.step(now_sec)
        pipes = {station_id: self._read_pipe(station_id) for station_id in self._supplies}
        for station_id, pipe in pipes.items():
            self._step_station(station_id, pipe, pipes, dt_sec, now_sec)

    def _step_station(self, station_id: str, pipe: PipeObservation,
                      pipes: dict[str, PipeObservation], dt_sec: float, now_sec: float) -> None:
        supply = self._supplies[station_id]
        tank_path = self._tank_paths.get(station_id)
        observed_path = pipe.tank_path if pipe.connected is True else None
        if observed_path and any(other != station_id and other_pipe.tank_path == observed_path
                                 for other, other_pipe in pipes.items()):
            observed_path = None
        if observed_path != tank_path and supply.observe().state is not SupplyState.FLOWING:
            supply = self._bind_tank(station_id, observed_path)
            tank_path = self._tank_paths.get(station_id)
        connected = bool(tank_path and observed_path == tank_path and pipe.connected is True
                         and self._stage.GetPrimAtPath(tank_path))
        observation = supply.step(dt_sec, pipe_connected=connected
                                  and self._valve_is_open(station_id))
        if connected:
            self._write_volume(tank_path, observation.volume_l)
        if self._fill_visual is not None:
            inlet = None
            if connected and observation.state is SupplyState.FLOWING and self._couplers:
                joint_path = self._couplers.bindings[station_id].joint_path
                joint = self._stage.GetPrimAtPath(joint_path)
                anchor = joint.GetAttribute('physics:localPos1').Get() if joint else None
                if anchor is not None:
                    inlet = tuple(anchor)
            try:
                self._fill_visual.update(station_id, tank_path if connected else None,
                                         observation.volume_l, inlet=inlet, now_sec=now_sec)
            except (AttributeError, RuntimeError, TypeError, ValueError) as error:
                # 시각화 오류를 공급 제어와 정지 관측에서 격리한다.
                import carb
                carb.log_error(f'IBC 주입 시각화 중지. {error}')
                self._fill_visual = None
        reported_pipe = pipe.connected if pipe.connected is not True or connected else None
        if self._pipe_motion is not None and reported_pipe is not True:
            reported_pipe = (False if self._pipe_motion.is_at(station_id, 'folded') else None)
        self._supervisor.observe_station(self._run_id, now_sec, StationObservation(
            station_id, observation.state is SupplyState.FLOWING, reported_pipe,
            observation.volume_l if connected else None,
            supply.remaining_fill_sec(),
        ))

    def _bind_tank(self, station_id: str, tank_path: str | None) -> StationSupply:
        prim = self._stage.GetPrimAtPath(tank_path) if tank_path else None
        volume = None
        if prim:
            volume = prim.GetAttribute(_VOLUME_ATTR).Get()
            self._tank_paths[station_id] = tank_path
        else:
            self._tank_paths.pop(station_id, None)
        supply = StationSupply(station_id, 0.0 if volume is None else volume)
        self._supplies[station_id] = supply
        return supply

    def _write_volume(self, tank_path: str, volume_l: float) -> None:
        from pxr import Sdf, Usd

        prim = self._stage.GetPrimAtPath(tank_path)
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            attribute = prim.GetAttribute(_VOLUME_ATTR)
            if not attribute:
                attribute = prim.CreateAttribute(_VOLUME_ATTR, Sdf.ValueTypeNames.Double)
            if not attribute.Set(volume_l):
                raise RuntimeError(f'{tank_path}에 주입량을 기록하지 못했습니다.')

    def close(self) -> None:
        """씬 연결을 해제한다. 새 실행은 새 제어기와 감독기로 명시적으로 시작한다."""
        self._world.remove_physics_callback(_CALLBACK)
        if self._fill_visual is not None:
            self._fill_visual.close()
