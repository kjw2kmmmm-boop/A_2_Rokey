"""N_1 단독 시연에서 실제 밸브 열림 확인 후 주입을 시작한다."""
from math import isfinite

from pxr import Usd, UsdPhysics
from solvent.task_manager.task_manager_core import FacilityOp

from isaac_sim.scripts.fill_supply_controller import SupplyState
from isaac_sim.scripts.swing_pipe_motion import SWING_FILL_ROOTS
from isaac_sim.scripts.task_ros_bridge import IsaacTaskEndpoint

OPEN_DEG = 90.0
CLOSED_DEG = 0.0
OPEN_TIMEOUT_SEC = 3.0
STIFFNESS_NM_PER_DEG = 0.20
DAMPING_NM_SEC_PER_DEG = 0.02
MAX_TORQUE_NM = 2.0


class AutomaticFillEndpoint(IsaacTaskEndpoint):
    """시설 요청과 기존 안전 정지 흐름에 시연용 밸브 구동을 연결한다."""

    def install_valves(self, stage, evidence):
        """기존 레버 관절에 한계가 있는 회전 구동을 세션 레이어에 설치한다."""
        self.valve_evidence = evidence
        self.valve_drives = {}
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for station, root in SWING_FILL_ROOTS.items():
                prim = stage.GetPrimAtPath(f'{root}/RuntimeLeverValve/Rotate')
                if not prim.IsA(UsdPhysics.RevoluteJoint):
                    raise RuntimeError(f'레버 회전 관절을 찾을 수 없습니다. {station}')
                drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
                drive.CreateTypeAttr('force')
                drive.CreateStiffnessAttr(STIFFNESS_NM_PER_DEG)
                drive.CreateDampingAttr(DAMPING_NM_SEC_PER_DEG)
                drive.CreateMaxForceAttr(MAX_TORQUE_NM)
                self.valve_drives[station] = drive.CreateTargetPositionAttr(CLOSED_DEG)
        self.valve_stage = stage
        cutoff = self._scene.request_cutoff

        def cutoff_and_close(station):
            cutoff(station)
            self.command_valve(station, CLOSED_DEG)

        self._scene.request_cutoff = cutoff_and_close

    def command_valve(self, station, angle_deg):
        """공급 판정에 사용하는 실제 레버 관절의 목표 각도를 설정한다."""
        attr = self.valve_drives[station]
        with Usd.EditContext(self.valve_stage, self.valve_stage.GetSessionLayer()):
            if attr.Get() != angle_deg:
                if not attr.Set(angle_deg):
                    raise RuntimeError(f'밸브 목표 각도 적용 실패. {station}')
                self.valve_evidence.write(event='valve_target', station=station,
                                          sim_sec=self._world.current_time, angle_deg=angle_deg)

    def _start_facility(self, command):
        if FacilityOp(command['operation']) is not FacilityOp.FILL:
            return super()._start_facility(command)
        station = command['station_id']
        if station not in self.valve_drives or station in self._active:
            raise ValueError('유효한 유휴 주입 작업장이 필요합니다.')
        path = self._scene.connected_tank_path(station)
        target = command['target_l']
        if (self._tank_ids.get(path) != command['tank_id'] or target is None
                or not isfinite(target) or target <= 0):
            raise ValueError('실제 연결된 대상 IBC 및 목표 주입량이 필요합니다.')
        if any(other != station and (other in self._active
               or self._scene.supply_observation(other).state is not SupplyState.STOPPED)
               for other in self.valve_drives):
            raise ValueError('다른 작업장의 정지 확인이 필요합니다.')
        self.command_valve(station, OPEN_DEG)
        now = self._world.current_time
        self._active[station] = {**command, 'opening_since': now, 'started_sec': now}

    def _poll_facility(self, station, command):
        if 'opening_since' not in command:
            return super()._poll_facility(station, command)
        path = self._scene.connected_tank_path(station)
        if self._tank_ids.get(path) != command['tank_id']:
            raise ValueError('밸브 구동 중 연결된 IBC를 잃었습니다.')
        if self._scene._valve_is_open(station):
            self.valve_evidence.write(event='valve_open_observed', station=station,
                                      sim_sec=self._world.current_time)
            del self._active[station]
            try:
                fill = command.copy()
                del fill['opening_since']
                super()._start_facility(fill)
            except (ValueError, RuntimeError):
                self._active[station] = command
                raise
        elif self._world.current_time - command['opening_since'] >= OPEN_TIMEOUT_SEC:
            raise ValueError('3초 안에 실제 레버 열림을 확인하지 못했습니다.')

    def _complete_station(self, station, ok, detail='', **fields):
        if FacilityOp(self._active[station]['operation']) is FacilityOp.FILL:
            self.command_valve(station, CLOSED_DEG)
        super()._complete_station(station, ok, detail, **fields)
