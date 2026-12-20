"""
우리 통합 실행 씬(ridgeback_m0609_navigation.usda)에 팀 지게차(ForkliftB)를 붙여 Task Manager 의 /lift/step 을 받게 한다.

팀 연결(team_n1_transfer.attach_team_n1_trial, sohojin)은 팀 지게차 씬에서만 켜지고 /clock 을 직접 보낸다. 우리 씬은
/clock 을 로봇 에셋의 ROS_Clock 그래프가 보내므로, 팀 부품(_TeamDrive, _TeamScene, _TeamEndpoint)을 그대로 쓰되
  - 씬 파일 검사 대신 지게차·칸 자리만 확인하고
  - /clock 은 보내지 않는다 (두 곳에서 보내면 시각이 섞인다). 관측 시각은 /clock 과 같은 시뮬레이션 시간이다
  - 마스터 로봇 '정지' 가짜 상태를 보내지 않는다 (master_status 노드가 실제 상태를 보낸다)
  - 누출로 멈춘 뒤 Task Manager 가 같은 단계를 다시 보내면 이어 간다 (팀 시험은 한 번 멈추면 끝이었다)
  - 마스터 로봇이 가까우면 지게차를 세운다 (팀 지게차는 고정 경로만 따라가고 장애물을 보지 않는다)
  - 시설(배관 연결·주입·접기)은 fake_fill_facility 가 시간으로 흉내 낸다. N_1~N_3 만 돌리고 S_1~S_3 은 이미 채운 것으로 본다
    위 밸브 열기·잠그기는 ROS 쪽 fill_valve_coordinator 노드가 주입 앞뒤로 마스터 로봇에게 시킨다

순서 (2_run_remotely.py 가 한다): add_forklift(stage, repo) 는 재생 전, start(repo) 는 재생 뒤.
ROS 쪽: ros2 launch solvent leak_response_isaac.launch.py forklift:=isaac (task_manager·isaac_bridge 지게차 모드)
되돌리기: import builtins; builtins._forklift_full_cycle.close()
"""
import asyncio
import importlib.util
from pathlib import Path
import sys
import time

import numpy as np

FORKLIFT_PATH = '/World/Forklift'
FORKLIFT_SCENE = 'isaac_sim/scenes/forklift_navigation_review.usda'   # 팀 지게차 씬 (지게차 자리·카메라)
SLOTS_FILE = 'src/solvent/config/facility_slots_team_trial.yaml'
TEAM_FORKLIFT_DIR = 'isaac_sim/robot/forklift'
RUN_ID = 'full-cycle'                   # leak_response.launch.py FULL_CYCLE_RUN_ID 와 같아야 한다
ROBOT_BASE_PATH = '/ridgeback/base_link'
# 허용오차·정지거리는 isaac_sim/config/forklift_tolerances.yaml 에서 읽는다 (기본값은 기존 상수와 같음).
# 파일을 못 읽으면 아래 기본값으로 동작한다. 시험 설정은 FORKLIFT_TOLERANCE_CONFIG 로 가리킨다.
try:
    _tol_spec = importlib.util.spec_from_file_location(
        'forklift_tolerances_shared',
        Path(__file__).resolve().parents[1] / 'robot/forklift/forklift_tolerances.py')
    _TOLMOD = importlib.util.module_from_spec(_tol_spec)
    _tol_spec.loader.exec_module(_TOLMOD)
    _TOLERANCES = _TOLMOD.load_tolerances()
except Exception as _tol_error:
    print(f'[지게차 허용오차] 설정 로딩 실패, 기본 정지거리 사용: {_tol_error}')
    _TOLMOD, _TOLERANCES = None, {}

# 지게차 몸통 중심 ↔ 로봇 중심 (m). 지게차(0.8 배) 반 길이 약 1.0 m + 로봇 반 대각선 약 0.6 m 에 여유를 더했다
ROBOT_STOP_M = float(_TOLERANCES.get('robot_stop_m', 1.8))
ROBOT_CLEAR_M = float(_TOLERANCES.get('robot_clear_m', 2.1))   # 멈춘 뒤 이만큼 멀어져야 다시 간다 (멈춤·출발 반복을 막는 여유)
SLOT_TOLERANCE_M = float(_TOLERANCES.get('slot_tolerance_m', 0.02))  # 칸 설정 좌표와 씬의 IBC 자리 차이 허용 (팀 연결과 같은 값)
LINK_TIMEOUT_SEC = 5.0                  # 노트북 끊김 판정 (실제 s). leak_response.launch.py FULL_CYCLE_LINK_TIMEOUT_SEC 와 같게
LIFT_POSE_TOPIC = '/lift/robot_pose'    # leak_detector 가 이 자리를 누출 감시에서 가린다 (common.constants 형식)
# 탱크를 들거나 내려놓는 칸 중심. leak_detector 가 그 둘레 배경을 다시 배운다 (common.constants.LIFT_LOAD_POSE_TOPIC)
LIFT_LOAD_POSE_TOPIC = '/lift/load_pose'
LOAD_AT_SLOT_M = 0.5                     # 다루는 탱크가 칸 중심에서 이 거리 안이면 '그 칸에서 들고 내리는 중'
LIFT_POSE_FRAME = 'map'                 # ⚠ map = Isaac world 로 본다 (로봇 위치와 같은 가정, 미확인)
LIFT_POSE_PERIOD_SEC = 0.1              # 시뮬레이션 s
ATTACH_TRY_SEC = 60.0                   # 재생 직후 물리가 준비되기 전이면 이 시간 동안 다시 시도한다 (실제 s)
ATTACH_WAIT_FRAMES = 30                 # 재생 뒤 처음 시도하기 전에 기다리는 프레임
ATTACH_RETRY_FRAMES = 60                # 실패한 뒤 다시 시도하기까지 기다리는 프레임
# 팀 씬처럼 타임라인 끝 시각이 1 프레임이면 재생 중에도 시각이 0 근처를 맴돈다 (forklift_final_drive 와 같은 처리)
MIN_TIMELINE_SPAN_SEC = 3600.0
TIMELINE_END_SEC = 1.0e6


def robot_too_close(distance_m: float, stopped: bool, stop_m: float = None,
                    clear_m: float = None) -> bool:
    """지게차를 세워야 하는지. 이미 세웠으면 clear_m 보다 멀어질 때까지 세워 둔다. 거리를 모르면(nan) 세운다.

    stop_m/clear_m 을 생략하면 모듈 전역값(설정 파일에서 읽은 값)을 그때그때 쓴다.
    clear 가 stop 이하인 잘못된 설정이면 안전 쪽으로 계속 세워 둔다.
    """
    stop_m = ROBOT_STOP_M if stop_m is None else stop_m
    clear_m = ROBOT_CLEAR_M if clear_m is None else clear_m
    if clear_m <= stop_m:
        return True
    if not np.isfinite(distance_m):
        return True
    return distance_m < (clear_m if stopped else stop_m)


def add_forklift(stage, repo) -> str:
    """재생 전에 부른다. 팀 지게차 씬의 /World/Forklift 를 세션 레이어에 참조로 붙인다 (파일은 안 바꾼다)."""
    from pxr import Usd
    scene = Path(repo) / FORKLIFT_SCENE
    if not scene.is_file():
        raise FileNotFoundError(f'팀 지게차 씬이 없음: {scene}')
    if stage.GetPrimAtPath(FORKLIFT_PATH):
        import omni.timeline
        _keep_timeline_running(omni.timeline.get_timeline_interface())
        return '이미 있음'
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        prim = stage.DefinePrim(FORKLIFT_PATH, 'Xform')
        prim.GetReferences().AddReference(str(scene), FORKLIFT_PATH)
    if not stage.GetPrimAtPath(FORKLIFT_PATH + '/body'):
        raise RuntimeError('지게차 모델을 못 읽음. NVIDIA 원격 USD 라 Isaac PC 에 인터넷이 필요하다')
    # 재생 전에 늘린다. 씬을 다시 열면 끝 시각은 1 프레임으로 돌아가는데 반복 끔은 남아 있어서,
    # 재생하자마자 끝에 닿아 멈췄다 (2026-12-17 Isaac 에서 확인)
    import omni.timeline
    _keep_timeline_running(omni.timeline.get_timeline_interface())
    return '붙임'


def _keep_timeline_running(timeline) -> None:
    """타임라인 끝 시각이 짧으면 세션에서만 늘린다. forklift_final_drive 를 가져오면 카메라 기록(cv2)까지 따라와 옮겨 적었다."""
    start_sec = timeline.get_start_time()
    if timeline.get_end_time() - start_sec < MIN_TIMELINE_SPAN_SEC:
        timeline.set_end_time(start_sec + TIMELINE_END_SEC)
        timeline.set_looping(False)
        print(f'[지게차] 타임라인 끝 시각을 {TIMELINE_END_SEC:.0f} s 로 늘림 (저장 안 함)')


def _ros_clock():
    """
    /clock 과 같은 값의 시뮬레이션 시각. 관측 시각이 매니저 시계와 같아야 한다.

    SimulationManager.get_simulation_time() 은 재생 뒤부터 세서 /clock(세션 전체 누적)과 1000 s 넘게 달랐다.
    Isaac 안의 rclpy 노드는 같은 프로세스의 /clock 을 구독하지 못했다. 그래서 /clock 그래프와 같은
    get_sim_time_monotonic 을 읽는다 (2026-12-17 Isaac 에서 /clock 과 같은 값 확인).
    """
    from isaacsim.core.nodes.bindings import _isaacsim_core_nodes
    interface = _isaacsim_core_nodes.acquire_interface()

    class RosClock:
        @property
        def current_time(self) -> float:
            return float(interface.get_sim_time_monotonic())
    return RosClock()


class _UsdPose:
    """물리 객체를 만들지 않고 USD 월드 자세만 읽는다. get_world_pose() 는 SingleRigidPrim 과 같은 (위치, wxyz)."""

    def __init__(self, stage, path: str) -> None:
        """path: 읽을 프림. 없으면 RuntimeError."""
        self._prim = stage.GetPrimAtPath(path)
        if not self._prim.IsValid():
            raise RuntimeError(f'{path} 프림이 없음')

    def get_world_pose(self):
        """(위치 np.array(3), 쿼터니언 np.array([w, x, y, z]))."""
        import omni.usd
        matrix = omni.usd.get_world_transform_matrix(self._prim)
        rotation = matrix.ExtractRotationQuat()
        return (np.array(matrix.ExtractTranslation(), dtype=float),
                np.array([rotation.GetReal(), *rotation.GetImaginary()], dtype=float))


def _rigid_path(stage, root: str) -> str:
    """탱크 루트 또는 그 아래 Base 중 켜져 있는 강체 하나의 경로. 없거나 둘이면 ValueError."""
    from pxr import UsdPhysics
    paths = []
    for path in (root, root + '/Base'):
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsActive() and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get() is not False:
                paths.append(path)
    if len(paths) != 1:
        raise ValueError(f'{root} 탱크 강체가 없거나 둘 이상: {paths}')
    return paths[0]


def _parts(repo: Path):
    """팀 부품을 가져와 우리 실행에 맞게 고친 클래스 두 개."""
    for path in (str(repo / 'src/solvent'), str(repo)):
        if path not in sys.path:
            sys.path.append(path)
    from isaac_sim.scripts import team_n1_transfer as team
    from isaac_sim.scripts.fill_supply_controller import SupplyObservation, SupplyState
    from isaac_sim.scripts.task_ros_bridge import IsaacTaskEndpoint
    from solvent.task_manager.safety_supervisor import StationObservation

    class Drive(team._TeamDrive):
        """누출 뒤 재개 + 로봇이 가까우면 정지."""

        def __init__(self, cycle, slots, clear, select_tank, robot_body, on_first_command=None,
                     initial_pose=None) -> None:
            super().__init__(cycle, slots, clear, select_tank, initial_pose=initial_pose)
            self._robot_body, self._robot_stopped = robot_body, False
            self._on_first_command = on_first_command
            # 누출 안전 하강 (Task Manager LOWER_FORKS): 정지한 자리에서 포크만 내려 탱크를 바닥에 둔다.
            # 포크는 탱크 밑에 그대로 있으므로 재개 때 같은 자리에서 다시 들고 이어 간다 (_relift_after_safety).
            self._safety_task = None
            self._safety_lowered = False
            self._last_failed = None     # 마지막으로 실패·취소된 (action, site): 다시 받으면 먼저 후진

        def _lift_body_usd(self) -> '_UsdPose':
            """지게차 몸통 자세를 USD 에서 읽는 객체 (물리 뷰와 무관). 처음 부를 때 만든다."""
            reader = getattr(self, '_lift_usd_reader', None)
            if reader is None:
                reader = self._lift_usd_reader = _UsdPose(self.cycle.stage, FORKLIFT_PATH + '/body')
            return reader

        def lower_safely(self) -> None:
            """정지 관측 뒤에만 포크를 내린다 (task_ros_bridge lift_safety action 4). 이미 내려가 있으면 그대로."""
            seen = self.observe()
            if seen['motion'] != 1:
                raise ValueError('지게차 정지 관측 전에는 포크를 내리지 않습니다.')
            if self._safety_task is not None and not self._safety_task.done():
                return
            if seen['forks'] == 1:
                print('[지게차] 안전 하강 요청: 포크가 이미 내려가 있음')
                return
            self._safety_task = asyncio.ensure_future(self._safety_lower())

        async def _safety_lower(self) -> None:
            try:
                carrying = self._sequence.carrying()
                if carrying and self._offset is not None:
                    self._safety_lowered = True   # _load 를 수평 위치로만 판정 (내린 동안 높이가 달라진다)
                load = '실음' if carrying else '없음'
                print(f'[지게차] 누출 안전 하강 시작 (탱크 {load})')
                await self.cycle._lift_to(-.08, '누출 안전 하강')
                self._retry_log('safety_lowered', carrying=carrying,
                                step=self.step_label())
                print('[지게차] 누출 안전 하강 완료: 재개 때 같은 자리에서 다시 든다')
            except asyncio.CancelledError:
                raise
            except Exception as error:
                # 하강 미확인은 Task Manager 가 포크 하강 기한 초과로 HOLD 한다 (안전 쪽)
                self._retry_log('safety_lower_failed', error=str(error))
                print(f'[지게차] ⚠ 누출 안전 하강 실패: {error}')

        def _load(self):
            if getattr(self, '_safety_lowered', False) and self._offset is not None:
                try:
                    delta = self._relative()[:2] - self._offset[:2]
                except RuntimeError:
                    return None
                return self._sequence.tank_id if np.linalg.norm(delta) <= .10 else None
            return team._TeamDrive._load(self)

        async def _relift_after_safety(self) -> None:
            """안전 하강으로 바닥에 둔 탱크를 같은 자리에서 다시 든다. 포크 위에서 벗어났으면 실패."""
            if self._load() != self._sequence.tank_id:
                raise RuntimeError('안전 하강 뒤 포크 위 탱크 위치가 바뀌어 다시 들 수 없습니다.')
            floor_z = float(self.cycle._snapshot()[2][2])
            await self.cycle._lift_to(.12, '누출 뒤 재인양', pickup_floor_z=floor_z)
            self._safety_lowered = False
            self._offset = self._relative()
            self._retry_log('safety_relifted', step=self.step_label())
            print('[지게차] 누출 뒤 재인양 완료, 단계 이어 감')

        def execute(self, command, done):
            if self._safety_task is not None and not self._safety_task.done():
                raise ValueError('누출 안전 하강이 아직 끝나지 않았습니다.')
            if self._on_first_command is not None:
                self._on_first_command()
            # Task Manager 는 누출 대응을 끝내고 복구 승인을 받은 뒤에만 다음 지게차 단계를 보낸다
            if self._halted and self._task is None:
                print(f'[지게차] 정지 뒤 다시 받은 단계로 이어 감: {command["action"]} → {command["target"]}')
                self._halted = False
            super().execute(command, done)

        def _retry_log(self, event, **details) -> None:
            """재시도 기록을 사이클 jsonl 로그에도 남긴다. 로그 실패가 원래 오류를 가리지 않는다."""
            try:
                self.cycle._log(event, **details)
            except Exception as error:
                print(f'[지게차] ⚠ 재시도 로그 실패 ({event}): {error}')

        def _loaded_retry_measure(self):
            """짐 재시도 판정용 포크-탱크 오프셋(m)과 탱크 기울기(deg). 못 재면 None."""
            offset = tilt = None
            try:
                if self._offset is not None:
                    offset = float(np.linalg.norm(self._relative() - self._offset))
                elif self._pickup is not None:
                    tank = self.cycle._snapshot()[2]
                    offset = float(np.linalg.norm(
                        np.asarray(tank[:2], dtype=float) - np.asarray(self._pickup[:2], dtype=float)))
            except Exception as error:
                print(f'[지게차] ⚠ 포크-탱크 오프셋 측정 실패: {error}')
            try:
                tilt = float(self.cycle.tank_tilt_deg())
            except Exception as error:
                print(f'[지게차] ⚠ 탱크 기울기 측정 실패: {error}')
            return offset, tilt

        async def _backoff_unloaded(self) -> None:
            """짐 없을 때 재시도 전에 통로까지 후진해 포크를 뺀다. 못 빼면 그대로 재시도한다."""
            try:
                axle, heading, _ = self.cycle._snapshot()
                await self.cycle._retreat(axle, heading)
            except Exception as error:
                self._retry_log('stage_retry_backoff_failed', error=str(error))
                print(f'[지게차] ⚠ 재시도 전 후진 실패, 그대로 재시도: {error}')

        async def _perform(self, action, site):
            """단계 재시도 래퍼. 짐 없을 때와 짐 있을 때의 허용 조건은 forklift_tolerances 참조."""
            self.cycle.retry_slow = False
            retries = 0
            failed_before, self._last_failed = self._last_failed, None
            if self._safety_lowered:
                if self._sequence.carrying() and action in ('drive', 'align_dropoff'):
                    await self._relift_after_safety()
                else:
                    self._safety_lowered = False
            elif failed_before == (action, site) and action == 'insert_forks':
                # 조율기가 실패한 삽입을 다시 보냈다: 차로 안에서 틀어진 채 다시 넣지 않고 통로로 먼저 뺀다
                axle, _, _ = self.cycle._snapshot()
                if team.needs_retreat(float(axle[1]), team.AISLE_CENTER_Y_M):
                    await self._backoff_unloaded()
            while True:
                try:
                    return await team._TeamDrive._perform(self, action, site)
                except asyncio.CancelledError:
                    self._last_failed = (action, site)
                    raise
                except Exception as error:
                    loaded = (action in ('lift', 'lower')
                              or (action == 'drive' and self._sequence.carrying()))
                    offset, tilt = self._loaded_retry_measure() if loaded else (None, None)
                    if _TOLMOD is None:
                        allowed, reason = False, 'tolerances_module_missing'
                    else:
                        allowed, reason = _TOLMOD.stage_retry_allowed(
                            stage=action, loaded=loaded, retries_done=retries,
                            tolerances=_TOLERANCES, fork_tank_offset_m=offset,
                            tank_tilt_deg=tilt)
                    details = {
                        'attempt': retries + 1,
                        'max_retries': int(_TOLERANCES.get('max_retries', 2)),
                        'stage': f'{action}:{site}', 'loaded': loaded, 'reason': reason,
                        'error': str(error), 'fork_tank_offset_m': offset, 'tank_tilt_deg': tilt,
                    }
                    if not allowed:
                        self._retry_log('stage_retry_denied', **details)
                        self._last_failed = (action, site)
                        raise
                    retries += 1
                    self._retry_log('stage_retry', **details)
                    print(f"[지게차] 단계 재시도 {retries}/{details['max_retries']} "
                          f"({action}:{site}, {reason})")
                    if loaded:
                        # 느린 재시도: _lift_to 구간을 잘게 나눠 차로 속도를 절반으로 늦춘다.
                        self.cycle.retry_slow = True
                    else:
                        await self._backoff_unloaded()

        def step(self):
            self._guard_robot()
            if self._task is not None and not getattr(self, '_told', False):
                clear = self.clear(self._guarded_stations(self._task_site))
                load = self._load() if self._sequence.carrying() else self._sequence.tank_id
                if not clear or load != self._sequence.tank_id:
                    # 팀 step 이 이 프레임에 취소한다. 원인이 남지 않아 여기서 남긴다
                    print(f'[지게차] ⚠ 단계 취소 ({self.step_label()}): 배관 접힘 {clear}, '
                          f'실은 탱크 {load} (기대 {self._sequence.tank_id})')
                    self._told = True
            if self._task is None:
                self._told = False
            super().step()

        def _done(self, task, callback):
            def report(ok, detail):
                if not ok:
                    print(f'[지게차] ⚠ 단계 실패 ({self.step_label()}): {detail}')
                callback(ok, detail)
            super()._done(task, report)

        def _guard_robot(self) -> None:
            try:
                # 물리 뷰 대신 USD 에서 읽는다: 다른 스크립트가 관절을 바꿔 뷰가 무효가 되면 텐서 읽기가 매 프레임
                # 실패했다 (2026-12-18 108, 두 도구 청소 종료 뒤 10분). 물리가 매 프레임 USD 에 자세를 써 준다
                forklift, _ = self._lift_body_usd().get_world_pose()
                robot, _ = self._robot_body.get_world_pose()
                distance = float(np.linalg.norm(np.asarray(forklift[:2]) - np.asarray(robot[:2])))
            except Exception as error:  # noqa: B902 - 못 읽으면 거리 모름(nan) → robot_too_close 가 판단
                if not isinstance(error, (AttributeError, RuntimeError, TypeError, ValueError)):
                    print(f'[지게차] ⚠ 마스터 거리 읽기 실패: {error}')
                distance = float('nan')
            stop = robot_too_close(distance, self._robot_stopped)
            if stop != self._robot_stopped:
                print(f'[지게차] 마스터 로봇 {distance:.2f} m: ' + ('멈춤' if stop else '다시 감'))
                self._robot_stopped = stop
            self.cycle.driver.set_obstacle(stop)
            # 회전·도킹은 직접 제어라 장애물 표시를 보지 않는다. 그때 가까우면 단계를 멈춘다 (Task Manager 가 정지로 본다)
            if stop and self._task is not None and getattr(self.cycle.driver, 'direct_control', False):
                print('[지게차] ⚠ 회전·도킹 중 마스터 로봇이 가까워 단계를 멈춤')
                self.stop()

    class Scene(team._TeamScene):
        """
        엔드포인트가 읽는 시설 경계.

        folded() 는 USD PipePose 와 가짜 시설 상태가 둘 다 접힘이어야 True (지게차 clear() 용).
        가짜 시설은 USD 배관을 움직이지 않으므로 USD 만 보면 연결 중에도 접힘으로 보인다.
        배관 연결·주입 관측은 가짜 시설에서 읽는다.
        """

        def __init__(self, stage, slots, facility, tank_paths) -> None:
            super().__init__(stage, slots)
            self.facility, self._paths = facility, tank_paths

        def folded(self, site):
            return super().folded(site) and self.facility.folded(site)

        def connected_tank_path(self, site):
            tank_id = self.facility.connected_tank(site)
            return self._paths.get(tank_id) if tank_id else None

        def pipe_at(self, site, pose):
            if pose == 'folded':
                return self.facility.folded(site)
            return self.facility.connected_tank(site) is not None

        def supply_observation(self, site):
            state = SupplyState.FLOWING if self.facility.flowing(site) else SupplyState.STOPPED
            return SupplyObservation(site, state, self.facility.volume_at(site))

        def request_cutoff(self, site):
            self.facility.stop(site)

        stop_station = request_cutoff

    class Endpoint(team._TeamEndpoint):
        """
        가짜 시설 동작을 받고, 마스터 로봇 비활성 표시를 빼고 보낸다 (_TeamEndpoint._send 를 건너뛴다).

        locate(tank_id): 탱크가 지금 있는 자리 (제자리 ID, A, B, carrier, '').
        """

        def __init__(self, *args, locate, load_slot, **kwargs) -> None:
            from geometry_msgs.msg import PoseStamped
            super().__init__(*args, **kwargs)
            self._timeout = LINK_TIMEOUT_SEC     # 팀 엔드포인트는 1 s 고정이라 덮어쓴다
            self._locate = locate
            # 매니저 '초기화': 씬을 되돌리지는 않는다. 배관이 모두 접히고 공급이 멈췄으면 받아들이고,
            # 탱크가 처음 자리인지는 매니저가 다음 관측으로 확인한다 (아니면 매니저 쪽에서 초기화 실패)
            self._reset_scene = self._accept_reset
            self._pose_msg = PoseStamped
            self._pose_pub = self._node.create_publisher(PoseStamped, LIFT_POSE_TOPIC, 10)
            self._load_pub = self._node.create_publisher(PoseStamped, LIFT_LOAD_POSE_TOPIC, 10)
            self._load_slot = load_slot
            self._last_pose = float('-inf')

        def _accept_reset(self) -> bool:
            facility = self._scene.facility
            ok = all(facility.folded(site) and not facility.flowing(site) for site in team.STATION_SITES)
            print(f'[시설] 매니저 초기화 요청: {"받음" if ok else "거부 (배관 연결·공급 중)"}')
            return ok

        def _publish_lift_pose(self, now: float) -> None:
            """지게차 몸통 자리를 보낸다. 못 읽으면 안 보낸다 (감지기는 오래된 자리를 가리지 않는다)."""
            if now - self._last_pose < LIFT_POSE_PERIOD_SEC:
                return
            try:
                # USD 에서 읽는다 (_guard_robot 과 같은 이유: 물리 뷰가 무효가 돼도 자리 발행이 끊기지 않게.
                # 끊기면 누출 감지기가 지게차를 가리지 않아 가짜 유출이 잡혔다, 2026-12-18 full-cycle-spill-2)
                position, wxyz = self._forklift._lift_body_usd().get_world_pose()
            except Exception as error:  # noqa: B902 - 못 읽으면 이번에는 안 보낸다
                print(f'[지게차] ⚠ 지게차 자리 읽기 실패: {error}')
                return
            if position is None or not np.isfinite(position).all() or not np.isfinite(wxyz).all():
                return
            self._last_pose = now
            self._send_pose(self._pose_pub, position, wxyz, now)
            # 칸에서 들고 내리는 동안만 보낸다. 안 오면 감지기는 배경을 그대로 둔다 (운반 경로 누출은 계속 감지)
            slot = self._load_slot()
            if slot is not None:
                self._send_pose(self._load_pub, (slot[0], slot[1], 0.0), (1.0, 0.0, 0.0, 0.0), now)

        def _send_pose(self, publisher, position, wxyz, now: float) -> None:
            msg = self._pose_msg()
            msg.header.frame_id = LIFT_POSE_FRAME
            msg.header.stamp.sec = int(now)
            msg.header.stamp.nanosec = int((now - int(now)) * 1e9)
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in position)
            msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = (
                float(v) for v in wxyz)
            publisher.publish(msg)

        def step(self):
            facility = self._scene.facility
            facility.advance()
            now = self._world.current_time
            for site in team.STATION_SITES:
                self._stations.observe_station(self._stations.run_id, now,
                                               StationObservation(site, *facility.observation(site)))
            self._publish_lift_pose(now)
            IsaacTaskEndpoint.step(self)        # _TeamEndpoint.step 은 /clock 과 접힘만 보내서 건너뛴다

        def _start_facility(self, command):
            station, operation, tank_id = command['station_id'], command['operation'], command['tank_id']
            if station not in team.STATION_SITES or station in self._active or operation not in range(4):
                raise ValueError('유효한 유휴 작업장과 시설 동작이 필요합니다.')
            facility = self._scene.facility
            if operation == 0:
                if self._locate(tank_id) != station:
                    raise ValueError(f'{tank_id} 가 {station} 에 놓여 있지 않습니다.')
                facility.connect(station, tank_id)
            elif operation == 3:
                if command['target_l'] is None:
                    raise ValueError('주입 목표량이 필요합니다.')
                facility.begin_fill(station, tank_id, float(command['target_l']))
            else:
                if operation == 2 and any(facility.flowing(site) for site in team.STATION_SITES):
                    raise ValueError('롤백에는 A/B 모두 공급 정지가 필요합니다.')
                facility.fold(station)
            names = {0: '배관 연결', 1: '배관 분리', 2: '롤백', 3: '주입'}
            print(f'[시설] {station} {names[operation]} 시작 ({tank_id})')
            self._active[station] = command

        def _complete_station(self, station, ok, detail='', **fields):
            command = self._active.get(station)
            if command is not None:
                print(f'[시설] {station} 동작 {command["operation"]} {"완료" if ok else "실패"} '
                      f'({command["tank_id"]}, {self._scene.facility.volume_at(station):.0f} L) {detail}')
            super()._complete_station(station, ok, detail, **fields)

        def _send(self, packet):
            IsaacTaskEndpoint._send(self, packet)

        def close(self):
            try:
                super().close()
            finally:
                self._node.destroy_publisher(self._pose_pub)
                self._node.destroy_publisher(self._load_pub)

    return team, Drive, Endpoint, Scene


IBC_MASS_CONFIG = 'isaac_sim/config/forklift_ibc_mass.yaml'


def _apply_fixed_ibc_mass(repo, stage, tank_paths):
    """설정 fixed_ibc_mass_kg 가 있으면 모든 IBC 루트 질량을 그 값으로 고정하고 전·후를 출력한다."""
    import yaml
    path = Path(repo) / IBC_MASS_CONFIG
    value = (yaml.safe_load(path.read_text(encoding='utf-8')) or {}).get('fixed_ibc_mass_kg') if path.is_file() else None
    if value is None:
        return
    mass_kg = float(value)
    if not np.isfinite(mass_kg) or mass_kg <= 0:
        raise ValueError(f'fixed_ibc_mass_kg 는 양수여야 함: {value}')
    from isaac_sim.scripts.isaac_common.physics_utils import apply_fixed_mass_kg
    for key, root in tank_paths.items():
        before = apply_fixed_mass_kg(stage, root, mass_kg)
        print(f'[지게차] IBC 질량 고정 {key}: {before} → {mass_kg:.1f} kg ({root})')


DEMO_SCENE = 'isaac_sim/scenes/demo_final.usda'   # 1차 시연 최종 조립 씬 (2026-12-18 사용자 결정)


def _require_demo_scene(stage, repo) -> None:
    """시연은 최종 조립 씬에서만 돈다. 다른 씬이면 시작하지 않는다 (씬·에셋 혼선 방지)."""
    opened = Path(stage.GetRootLayer().realPath or '').resolve()
    expected = (Path(repo) / DEMO_SCENE).resolve()
    if opened != expected:
        raise RuntimeError(f'시연 씬이 아님: {opened} (이 씬을 열 것: {expected})')


def attach(repo, node):
    """재생 중에 부른다. 팀 지게차를 Task 연결에 붙이고 핸들을 돌려준다. 준비가 안 됐으면 예외."""
    from types import SimpleNamespace
    from tempfile import NamedTemporaryFile
    import omni.timeline
    import omni.usd
    from pxr import UsdGeom
    repo = Path(repo).resolve()
    team, Drive, Endpoint, Scene = _parts(repo)
    from isaac_sim.scripts.fake_fill_facility import FakeFillFacility
    from isaac_sim.scripts.task_ros_bridge import SceneStationPort
    from solvent.facility.fill_model import mass_from_volume_kg
    from solvent.task_manager.forklift_adapter import load_facility_slots

    context, timeline = omni.usd.get_context(), omni.timeline.get_timeline_interface()
    stage = context.get_stage()
    _require_demo_scene(stage, repo)
    if not timeline.is_playing():
        raise RuntimeError('재생 중이 아님')
    if not stage.GetPrimAtPath(FORKLIFT_PATH + '/body'):
        raise RuntimeError('지게차가 씬에 없음 (add_forklift 를 재생 전에 불러야 한다)')
    _keep_timeline_running(timeline)      # 타임라인이 0 근처를 맴돌면 팀 지게차 내부 대기가 멈춘다
    slots = load_facility_slots(repo / SLOTS_FILE)
    cache = UsdGeom.XformCache()
    for key, slot in slots.items():
        prim = stage.GetPrimAtPath(slot.usd_prim_path)
        if not prim or np.linalg.norm(np.asarray(cache.GetLocalToWorldTransform(prim).ExtractTranslation()[:2])
                                      - (slot.x_m, slot.y_m)) > SLOT_TOLERANCE_M:
            raise ValueError(f'{key} 칸 좌표가 씬과 다름 ({slot.usd_prim_path})')
    tank_paths = {key: slot.usd_prim_path for key, slot in slots.items() if key not in ('A', 'B')}
    _apply_fixed_ibc_mass(repo, stage, tank_paths)
    # 탱크·로봇 위치는 USD 에서 읽기만 한다 (물리가 매 프레임 USD 에 써 준다). SingleRigidPrim 을 만들면
    # 루트에는 강체가 하나 더 붙고(겹친 강체), Base 에 만들면 탱크 articulation 이 Base 하나만 남아 밸브 손잡이가
    # 떨어져 공중에 떴다 (2026-12-17 Isaac 시험: N_3 에 만든 뒤 링크 5 → 1, 손잡이 제자리).
    body_paths = {key: _rigid_path(stage, path) for key, path in tank_paths.items()}
    bodies = {key: _UsdPose(stage, path) for key, path in body_paths.items()}
    robot_body = _UsdPose(stage, ROBOT_BASE_PATH)
    world = _ros_clock()
    print(f'[지게차] 관측 시각은 /clock 을 씀 (지금 {world.current_time:.1f} s)')
    facility = FakeFillFacility(lambda: world.current_time, tuple(tank_paths))
    scene = Scene(stage, slots, facility, tank_paths)

    def clear(stations=('A', 'B')):
        # 목적지 기준: 지게차가 들어가는 작업장 배관만 접혀 있으면 된다 (_TeamDrive._guarded_stations)
        return (context.get_stage() == stage and timeline.is_playing()
                and all(scene.folded(site) for site in stations))

    if not clear():
        raise ValueError('A/B 배관(PipePose)이 Folded 가 아님')
    team_dir = repo / TEAM_FORKLIFT_DIR
    sys.path.insert(0, str(team_dir))
    try:
        import forklift_cycle
    finally:
        sys.path.remove(str(team_dir))
    with NamedTemporaryFile(prefix='full-cycle-forklift-', suffix='.jsonl', delete=False) as log:
        cycle = forklift_cycle.Cycle(log.name, tolerances=_TOLERANCES or None)

    def select_tank(tank_id):
        prim = stage.GetPrimAtPath(body_paths[tank_id])
        if not prim:
            raise RuntimeError(f'{tank_id} IBC 프림을 찾지 못했습니다.')
        cycle.tank = prim

    def release_prefilled():
        if facility.release_prefilled():
            print(f'[시설] 실행 시작 확인: {", ".join(facility.prefilled)} 는 이미 채운 것으로 봄')

    from isaac_sim.scripts.forklift_initial_plan import pose_for_repo
    forklift = Drive(cycle, slots, clear, select_tank, robot_body, release_prefilled,
                     initial_pose=pose_for_repo(repo))

    def locate(key):
        """팀 read_tanks 와 같은 자리 판정: 칸 가운데 16 cm, 바닥 높이 3.5 cm 안."""
        if key == forklift._load():
            return 'carrier'
        pose, _ = bodies[key].get_world_pose()
        if pose is None or not np.isfinite(pose).all():
            return ''
        # 지게차가 지금 다루는 탱크가 바닥에서 떠 있으면(들어 올리는 중·내려놓는 중) 운반 중으로 본다.
        # 팀 _load() 는 인양이 끝나야 실음으로 쳐서, 그 사이 '모름'이 나가 매니저가 관측 단절 HOLD 했다 (2026-12-17)
        handled = key == forklift._sequence.tank_id and forklift._task is not None
        for place in (key, *team.STATION_SITES):
            slot = slots[place]
            if np.linalg.norm(pose[:2] - (slot.x_m, slot.y_m)) <= .16:
                if abs(pose[2] - cycle._slot_position('A')[2]) <= .035:
                    return place
                return 'carrier' if handled else ''
        return 'carrier' if handled else ''

    def load_slot():
        """지게차가 다루는 탱크가 칸(제자리·A·B) 중심 LOAD_AT_SLOT_M 안이면 그 칸 (x, y), 아니면 None."""
        sequence = forklift._sequence
        tank_id = sequence.tank_id
        if not tank_id or tank_id not in bodies or (forklift._task is None and not sequence.carrying()):
            return None
        pose, _ = bodies[tank_id].get_world_pose()
        for place in (tank_id, *team.STATION_SITES):
            slot = slots[place]
            if np.linalg.norm(pose[:2] - (slot.x_m, slot.y_m)) <= LOAD_AT_SLOT_M:
                return slot.x_m, slot.y_m
        return None

    def read_tanks():
        for key in bodies:
            location = locate(key)
            volume = facility.volumes[key]
            yield {'tank_id': key, 'location': location, 'phase': facility.tank_phase(key, location),
                   'volume_l': volume, 'mass_kg': mass_from_volume_kg(volume)}

    try:
        endpoint = Endpoint(node, world, scene, SceneStationPort(RUN_ID), forklift, read_tanks,
                            {path: key for key, path in tank_paths.items()}, lambda _now: None, locate=locate, load_slot=load_slot)
        endpoint.attach()
    except (RuntimeError, ValueError, TypeError, AttributeError):
        cycle.stop()
        raise

    def close():
        try:
            endpoint.close()
        finally:
            cycle.stop()
    print(f'[지게차] Task 연결 완료 (run_id={RUN_ID}, 기록 {log.name})')
    return SimpleNamespace(endpoint=endpoint, cycle=cycle, forklift=forklift, facility=facility, close=close)


class FullCycleForklift:
    """
    재생 뒤 비동기 작업에서 attach 를 시도하고, 붙으면 핸들을 들고 있는다.

    프레임 콜백 안에서 붙이면(물리 뷰 생성·물리 콜백 등록) 2026-12-17 Isaac 이 멈췄다. 팀이 Script Editor 에서
    하듯 프레임 사이(비동기 작업)에서 붙인다.
    """

    def __init__(self, repo) -> None:
        """repo: Isaac 이 받은 저장소 사본 폴더."""
        import rclpy
        self.repo, self.handle, self.error = Path(repo), None, ''
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('forklift_full_cycle')
        self._task = None
        self._closed = False

    def start(self) -> 'FullCycleForklift':
        """붙이기 작업을 시작한다."""
        import asyncio
        self._task = asyncio.ensure_future(self._attach_soon())
        return self

    async def _attach_soon(self) -> None:
        import traceback
        import omni.kit.app
        app = omni.kit.app.get_app()
        deadline = time.monotonic() + ATTACH_TRY_SEC
        for _ in range(ATTACH_WAIT_FRAMES):           # 재생 직후 물리가 몇 번 돈 뒤에 붙인다
            await app.next_update_async()
        while not self._closed:
            print('[지게차] Task 연결 시도')
            try:
                self.handle = attach(self.repo, self.node)
                return
            except Exception as error:   # 원인을 그대로 남기고 다시 시도한다 (Isaac 예외 종류가 많다)
                self.error = ''.join(traceback.format_exception(error))[-3000:]
                if time.monotonic() > deadline:
                    print(f'[지게차] ⚠ 연결 포기 ({ATTACH_TRY_SEC:.0f} s)\n{self.error}')
                    return
                print(f'[지게차] 연결 다시 시도 예정: {error}')
            for _ in range(ATTACH_RETRY_FRAMES):
                await app.next_update_async()

    def close(self) -> None:
        """연결을 끊는다 (지게차는 그 자리에 선다)."""
        self._closed = True
        if self._task is not None and not self._task.done():
            self._task.cancel()
        try:
            if self.handle is not None:
                self.handle.close()
        finally:
            # 끊다가 예외가 나도 ROS 노드는 지운다. 남으면 같은 이름 노드가 쌓였다 (2026-12-17 Isaac)
            self.handle = None
            self.node.destroy_node()

    stop = close                          # 2_run_remotely.stop_previous 가 stop() 을 부른다


def start(repo) -> FullCycleForklift:
    """재생 뒤 부른다. 이전 연결이 있으면 끊고 새로 붙인다."""
    import builtins
    previous = getattr(builtins, '_forklift_full_cycle', None)
    if previous is not None:
        previous.close()
    builtins._forklift_full_cycle = FullCycleForklift(repo).start()
    return builtins._forklift_full_cycle
