"""
demo_sequence_node: 시연 순서 조율기(DemoSequence)를 ROS 2에 연결한다.

순수 모듈 solvent.task_manager.demo_sequence 가 순서를 정하고, 이 노드는
  - 관측 토픽을 DemoSequence.on_* 입력(문자열)으로 바꾸고
  - DemoSequence가 돌려준 Command를 기존 인터페이스로 보내고 결과를 on_result로 돌려준다.

명령 (CmdKind → 인터페이스)
  LIFT_STEP     /lift/step (ForkliftStep)
  FACILITY_OP   /facility/operation_isaac (FacilityOperation)
  CUTOFF        /facility/cutoff_supply (CutoffSupply)
  OPEN_VALVE    /amr_control/open_valve (CloseValve)
  CLOSE_VALVE   /amr_control/close_valve (CloseValve)
  MASTER_HOME   navigate_to_pose (NavigateToPose, 홈 좌표 파라미터)
  STOP_MANAGER  /task_manager/stop (Trigger)
서버가 없거나 결과가 기한 안에 안 오면 실패 결과로 넘긴다(조율기가 HOLD/재시도 판단).

관측 (토픽 → DemoSequence 입력)
  /facility/station_state (StationState)   → on_station (숫자 상수를 문자열로 변환)
  /lift/status, /master/status (RobotStatus) → on_robot (motion 문자열)
  /lift/robot_pose, /master/robot_pose (PoseStamped) → on_robot (xy)
  /task_manager/safety_status (SafetyStatus) → on_safety
  /leak_event (std_msgs/String JSON)       → on_leak_event
  /facility/tank_state (TankState)         → on_inventory (DB 재고 대체)

DB 재고: /db/get_history(GetHistory)의 HistoryRecord에는 탱크 칸·양 필드가 없어
재고로 쓸 수 없다 (2026-12-18 확인). 그래서 /facility/tank_state를 재고 대신 쓰고
그 사실을 로그에 남긴다. 나중에 DB 재고 서비스가 수치 필드를 갖게 되면 교체한다.

서비스 (제공)
  /demo_sequence/start (Trigger): 시연 한 판 시작 (IDLE에서만)
발행
  /demo_sequence/status (std_msgs/String JSON): mode, hold_reason, step_states, milestones (1 Hz)
파라미터
  config/demo_sequence.yaml 의 demo_sequence.ros__parameters 전체 + records_path,
  nav_action_name, home_frame_id, facility_slots_file
  records_path 가 비어 있지 않으면 조율기 records를 그 jsonl에 append한다.
시간
  self.get_clock().now() (use_sim_time 지원). tick 10 Hz.
안전
  종료 시(stop_safely) 진행 중이면 /task_manager/stop 과 두 작업장 cutoff를 요청한다(HOLD와 같은 처리).
  위 밸브는 건드리지 않는다(현장 확인).
"""
from __future__ import annotations

import json
import math
import time
from typing import Any, Callable, Mapping

from . import ros_names as names
from .demo_sequence import CmdKind, Command, config_from_params, DemoSequence, Mode, xy_param
from .forklift_adapter import FACILITY_SLOTS_FILE, load_facility_slots
from ..common.constants import (
    CLOSE_VALVE_ACTION, ISAAC_FACILITY_OPERATION_ACTION, LEAK_EVENT_TOPIC, OPEN_VALVE_ACTION,
    ROBOT_POSE_TOPIC_FORMAT,
)

try:
    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import PoseStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from solvent_interfaces.action import CloseValve, FacilityOperation, ForkliftStep
    from solvent_interfaces.msg import (
        CommandKey as CommandKeyMsg, RobotStatus, SafetyStatus, StationState, TankState,
    )
    from solvent_interfaces.srv import CutoffSupply
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from ..common.node_runner import run_node
    from ..common.ros_msgs import parse_json_string
    _ROS_OK = True
except Exception:  # ROS 없는 시험 환경에서는 변환 함수만 쓸 수 있게 한다
    rclpy = None
    Node = object  # type: ignore[assignment,misc]
    _ROS_OK = False

DEMO_START_SERVICE = '/demo_sequence/start'
DEMO_STATUS_TOPIC = '/demo_sequence/status'
NAV2_STATE_PERIOD_SEC = 1.0   # Nav2 활성 상태 확인 주기 (s)
TICK_PERIOD_SEC = 0.1
STATUS_PERIOD_SEC = 1.0
INVENTORY_PUSH_PERIOD_SEC = 0.5

# ---- 순수 변환 함수 (ROS 없이 시험 가능) ---------------------------------------------------

_FLOW = {1: 'STOPPED', 2: 'FLOWING'}          # StationState.FLOW_STOPPED/FLOW_FLOWING
_PIPE = {1: 'DISCONNECTED', 2: 'CONNECTED'}    # StationState.PIPE_*
_MOTION = {1: 'STOPPED', 2: 'MOVING'}          # RobotStatus.MOTION_*
_SAFETY_MODE = {0: 'CLEAR', 1: 'LEAK_RESPONSE', 2: 'RECOVERING', 3: 'HOLD', 4: 'ESTOP'}
_OPERATION = {'CONNECT': 0, 'DISCONNECT': 1, 'ROLLBACK': 2, 'FILL': 3}  # FacilityOperation.OP_*


def flow_str(value: int) -> str:
    """StationState.supply_flow 숫자 → 'STOPPED'/'FLOWING'. 모르면 'UNKNOWN'."""
    return _FLOW.get(int(value), 'UNKNOWN')


def pipe_str(value: int) -> str:
    """StationState.pipe_state 숫자 → 'CONNECTED'/'DISCONNECTED'. 모르면 'UNKNOWN'."""
    return _PIPE.get(int(value), 'UNKNOWN')


def motion_str(value: int) -> str:
    """RobotStatus.motion 숫자 → 'STOPPED'/'MOVING'. 모르면 'UNKNOWN'."""
    return _MOTION.get(int(value), 'UNKNOWN')


# 누출 때 취소할 마스터 목표 종류 (CmdKind 이름)
MASTER_GOAL_KINDS = frozenset({'OPEN_VALVE', 'CLOSE_VALVE', 'MASTER_HOME'})
TM_RUN_STATE_RUNNING = 'RUNNING'  # SafetyStatus.run_state 문자열 (SafetyStatus.msg)


def safety_mode_str(value: int) -> str:
    """SafetyStatus.mode 숫자 → mode 문자열. 모르면 'UNKNOWN'."""
    return _SAFETY_MODE.get(int(value), 'UNKNOWN')


def operation_code(name: str) -> int:
    """시설 동작 이름 → 숫자 상수. 모르면 ValueError."""
    try:
        return _OPERATION[str(name)]
    except KeyError:
        raise ValueError(f'알 수 없는 시설 동작: {name!r} (가능: {sorted(_OPERATION)})') from None


def command_request_fields(command: Command, run_id: str, home_xy_yaw: tuple,
                           slots_pose: Mapping[str, tuple], home_frame: str = 'map') -> dict:
    """
    Command → 보낼 요청 필드 dict (ROS 메시지 만들기 전 단계).

    home_xy_yaw: (x_m, y_m, yaw_rad). slots_pose: 이름 → (frame_id, x_m, y_m, yaw_rad).
    target/type 은 인터페이스 이름과 메시지 종류를 적는다.
    """
    args = dict(command.args)
    cid = command.command_id
    if command.kind == CmdKind.LIFT_STEP:
        target = str(args.get('target', ''))
        frame, x_m, y_m, yaw = slots_pose.get(target, (home_frame, 0.0, 0.0, 0.0))
        return {'target': names.FORKLIFT_STEP_ACTION, 'type': 'ForkliftStep',
                # CommandKey.task_id 는 IBC ID (CommandKey.msg). 목적지(A/B)가 아니다
                'step_run_id': run_id, 'step_task_id': str(args.get('tank_id') or target),
                'step_command_id': cid,
                'action': str(args.get('action', '')), 'target_name': target,
                'pose_frame': frame, 'pose_x_m': float(x_m), 'pose_y_m': float(y_m),
                'pose_yaw_rad': float(yaw)}
    if command.kind == CmdKind.FACILITY_OP:
        tank_id = str(args.get('tank_id', ''))
        return {'target': ISAAC_FACILITY_OPERATION_ACTION, 'type': 'FacilityOperation',
                'command_run_id': run_id, 'command_task_id': tank_id, 'command_id': cid,
                'operation_name': str(args.get('operation', '')),
                'operation': operation_code(str(args.get('operation', ''))),
                'station_id': str(args.get('station_id', '')), 'tank_id': tank_id,
                'target_l': float(args.get('target_l', 0.0))}
    if command.kind == CmdKind.CUTOFF:
        station_id = str(args.get('station_id', ''))
        return {'target': names.CUTOFF_SUPPLY_SERVICE, 'type': 'CutoffSupply',
                'command_run_id': run_id, 'command_task_id': station_id, 'command_id': cid,
                'station_id': station_id, 'reason': str(args.get('reason', ''))}
    if command.kind in (CmdKind.OPEN_VALVE, CmdKind.CLOSE_VALVE):
        topic = OPEN_VALVE_ACTION if command.kind == CmdKind.OPEN_VALVE else CLOSE_VALVE_ACTION
        return {'target': topic, 'type': 'CloseValve', 'command_id': cid,
                'valve_id': str(args.get('valve_id', '')), 'navigate': bool(args.get('navigate',
                                                                                     True))}
    if command.kind == CmdKind.MASTER_HOME:
        return {'target': 'navigate_to_pose', 'type': 'NavigateToPose', 'command_id': cid,
                'pose_frame': home_frame, 'pose_x_m': float(home_xy_yaw[0]),
                'pose_y_m': float(home_xy_yaw[1]), 'pose_yaw_rad': float(home_xy_yaw[2])}
    if command.kind == CmdKind.STOP_MANAGER:
        return {'target': names.TASK_STOP_SERVICE, 'type': 'Trigger', 'command_id': cid}
    if command.kind == CmdKind.RESUME_MANAGER:
        return {'target': names.TASK_RESUME_SERVICE, 'type': 'Trigger', 'command_id': cid}
    raise ValueError(f'알 수 없는 명령 종류: {command.kind!r}')


def nav_outcome(status: int, succeeded_status: int = 4) -> tuple:
    """이동 결과 상태 → (성공, 코드, 메시지). ABORTED는 조율기 재시도 코드로 바꾼다."""
    if status == succeeded_status:
        return True, '', 'navigate_to_pose 성공'
    if status == 6:   # GoalStatus.STATUS_ABORTED
        return False, 'NAV2_ABORTED', 'navigate_to_pose 중단(ABORTED)'
    if status == 5:   # GoalStatus.STATUS_CANCELED
        return False, 'NAV_CANCELLED', 'navigate_to_pose 취소됨'
    return False, 'NAV_FAILED', f'navigate_to_pose 실패 상태 {status}'


def inventory_from_tank_states(tanks: Mapping[str, tuple]) -> dict:
    """
    tank_id → (location, volume_l) → on_inventory용 {tank_id: {'slot', 'volume_l'}}.

    양이 유한하지 않으면(모름) 그 탱크는 넣지 않는다(시작 조건이 열리지 않아 안전).
    """
    result = {}
    for tank_id, (location, volume_l) in tanks.items():
        volume = float(volume_l)
        if math.isfinite(volume):
            result[str(tank_id)] = {'slot': str(location), 'volume_l': volume}
    return result


class DemoSequenceNode(Node):  # type: ignore[valid-type,misc]
    """DemoSequence를 ROS 2 인터페이스에 연결한다."""

    def __init__(self) -> None:
        super().__init__('demo_sequence')
        params = self._declare_all()
        # 검증 실패면 ValueError → run_node가 fatal로 시작을 거부한다
        self._cfg = config_from_params(params)
        self._lift_initial_xy = xy_param(params['lift_initial_xy_m'], 'lift_initial_xy_m')
        tolerance = float(params['lift_initial_tolerance_m'])
        if not math.isfinite(tolerance) or tolerance <= 0:
            raise ValueError(f'lift_initial_tolerance_m 은 양수여야 합니다: {tolerance}')
        self._home_xy_yaw = (*xy_param(params['master_home_xy_m'], 'master_home_xy_m'),
                             _finite_yaw(params['master_home_yaw_rad'], 'master_home_yaw_rad'))
        _finite_yaw(params['lift_initial_yaw_rad'], 'lift_initial_yaw_rad')
        self._records_path = str(params['records_path'])
        self._nav_action_name = str(params['nav_action_name'])
        self._nav2_lifecycle_node = str(params['nav2_lifecycle_node']).strip('/')
        self._nav2_active = False
        self._nav2_state_client = None
        if self._nav2_lifecycle_node:
            self._nav2_state_client = self.create_client(
                GetState, f'/{self._nav2_lifecycle_node}/get_state')
        self._home_frame = str(params['home_frame_id'])
        share_config = _share_config_path(str(params['facility_slots_file']))
        slots = load_facility_slots(share_config)
        # Isaac 브리지는 지게차 명령 frame_id 가 칸 파일 프레임(scene.slots['A'].frame_id,
        # isaac_usd_world)과 같아야 받는다 (task_ros_bridge._start_lift). 기본은 칸 파일 프레임 그대로.
        goal_frame = str(params['lift_goal_frame_id'])
        self._slots_pose = {name: (goal_frame or s.frame_id, s.x_m, s.y_m, s.yaw_rad) for name,
                            s in slots.items()}
        # 초기 좌표도 칸과 같은 프레임으로 보낸다 (map 으로 보내면 브리지가 거부)
        initial_frame = goal_frame or (slots['A'].frame_id if 'A' in slots else self._home_frame)
        self._slots_pose['lift_initial'] = (
            initial_frame, self._lift_initial_xy[0], self._lift_initial_xy[1],
            float(params['lift_initial_yaw_rad']))
        self._seq = DemoSequence(self._cfg, lift_initial_xy_m=self._lift_initial_xy,
                                 initial_tolerance_m=tolerance)
        self._pending: dict = {}          # command_id → {deadline, handle, outcome}
        self._robot_motion: dict = {}      # robot_id → 마지막 motion 문자열
        self._tank_cache: dict = {}        # tank_id → (location, volume_l, 받은 시각 s)
        self._last_inventory_mono = 0.0
        self._records_written = 0

        group = None
        self._lift_client = ActionClient(self, ForkliftStep, names.FORKLIFT_STEP_ACTION,
                                         callback_group=group)
        self._facility_client = ActionClient(self, FacilityOperation,
                                             ISAAC_FACILITY_OPERATION_ACTION,
                                             callback_group=group)
        self._open_client = ActionClient(self, CloseValve, OPEN_VALVE_ACTION, callback_group=group)
        self._close_client = ActionClient(self, CloseValve, CLOSE_VALVE_ACTION,
                                          callback_group=group)
        self._nav_client = ActionClient(self, NavigateToPose, self._nav_action_name,
                                        callback_group=group)
        self._cutoff_client = self.create_client(CutoffSupply, names.CUTOFF_SUPPLY_SERVICE)
        self._stop_client = self.create_client(Trigger, names.TASK_STOP_SERVICE)
        self._resume_client = self.create_client(Trigger, names.TASK_RESUME_SERVICE)
        self._status_pub = self.create_publisher(String, DEMO_STATUS_TOPIC, 10)
        self.create_subscription(StationState, names.STATION_STATE_TOPIC, self._on_station, 10)
        self.create_subscription(TankState, names.TANK_STATE_TOPIC, self._on_tank, 20)
        self.create_subscription(RobotStatus, names.MASTER_STATUS_TOPIC,
                                 lambda m: self._on_robot_status('master', m), 10)
        self.create_subscription(RobotStatus, names.LIFT_STATUS_TOPIC,
                                 lambda m: self._on_robot_status('lift', m), 10)
        self.create_subscription(PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id='master'),
                                 lambda m: self._on_robot_pose('master', m), 10)
        self.create_subscription(PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id='lift'),
                                 lambda m: self._on_robot_pose('lift', m), 10)
        self._tm_run_state = ''
        self._master_stopped_for_leak = False
        self._cancel_on_accept: set = set()
        self.create_subscription(SafetyStatus, names.SAFETY_STATUS_TOPIC, self._on_safety, 10)
        self.create_subscription(String, LEAK_EVENT_TOPIC, self._on_leak_event, 10)
        self.create_service(Trigger, DEMO_START_SERVICE, self._on_start)
        self.create_timer(TICK_PERIOD_SEC, self._on_tick)
        self.create_timer(STATUS_PERIOD_SEC, self._publish_status)
        self.create_timer(NAV2_STATE_PERIOD_SEC, self._poll_nav2_state)
        self.get_logger().info(
            f'[run={self._cfg.run_id}] 시연 순서 조율 시작 (탱크 {self._cfg.tank_a}→A, '
            f'{self._cfg.tank_b}→B, 목표 {self._cfg.target_fill_l:.0f} L). '
            f'{DEMO_START_SERVICE} 호출 대기. 재고는 /facility/tank_state로 대체(DB 서비스에 재고 필드 없음)')

    def _declare_all(self) -> dict:
        """demo_sequence.yaml 파라미터를 선언하고 값을 모은다 (launch가 yaml을 넘긴다)."""
        d = self.declare_parameter
        base = self._cfg_defaults()
        values = {}
        for name in ('run_id', 'tank_a', 'tank_b', 'target_fill_l', 'station_a_xy_m',
                     'station_b_xy_m',
                     'lift_clear_distance_m', 'command_timeout_sec', 'fill_timeout_sec',
                     'gate_timeout_sec',
                     'confirm_timeout_sec', 'isolate_timeout_sec', 'leak_response_timeout_sec',
                     'approval_timeout_sec', 'safety_max_age_sec', 'station_max_age_sec',
                     'robot_max_age_sec',
                     'nav_retry_wait_sec', 'nav_max_attempts', 'nav_wait_codes',
                     'empty_tank_max_l',
                     'inventory_max_age_sec', 'finish_cycle', 'resume_after_leak',
                     'valve_max_attempts', 'lift_max_attempts', 'auto_resume_max_attempts',
                     'auto_resume_settle_sec'):
            values[name] = d(name, base[name]).value
        values['lift_initial_xy_m'] = list(d('lift_initial_xy_m', [2.0, 3.5]).value)
        values['lift_initial_yaw_rad'] = float(d('lift_initial_yaw_rad', math.pi).value)
        values['lift_initial_tolerance_m'] = float(d('lift_initial_tolerance_m', 0.5).value)
        values['master_home_xy_m'] = list(d('master_home_xy_m', [1.0, 6.0]).value)
        values['master_home_yaw_rad'] = float(d('master_home_yaw_rad', 0.0).value)
        values['records_path'] = str(d('records_path', '').value)
        values['nav_action_name'] = str(d('nav_action_name', 'navigate_to_pose').value)
        # Nav2 는 액션 서버가 떠 있어도 활성화 전이면 목표를 거절한다
        # (108, 2026-12-17 launch_1217_215338). 빈 문자열이면 확인하지 않는다 (Nav2 없는 mock).
        values['nav2_lifecycle_node'] = str(d('nav2_lifecycle_node', 'bt_navigator').value)
        values['home_frame_id'] = str(d('home_frame_id', 'map').value)
        values['lift_goal_frame_id'] = str(d('lift_goal_frame_id', '').value)  # 빈 값: 칸 파일 프레임
        values['facility_slots_file'] = str(d('facility_slots_file', FACILITY_SLOTS_FILE).value)
        return values

    @staticmethod
    def _cfg_defaults() -> dict:
        from .demo_sequence import DemoConfig
        cfg = DemoConfig()
        return {'run_id': cfg.run_id, 'tank_a': cfg.tank_a, 'tank_b': cfg.tank_b,
                'target_fill_l': cfg.target_fill_l,
                'station_a_xy_m': list(cfg.station_xy_m['A']),
                'station_b_xy_m': list(cfg.station_xy_m['B']),
                'lift_clear_distance_m': cfg.lift_clear_distance_m,
                'command_timeout_sec': cfg.command_timeout_sec,
                'fill_timeout_sec': cfg.fill_timeout_sec,
                'gate_timeout_sec': cfg.gate_timeout_sec,
                'confirm_timeout_sec': cfg.confirm_timeout_sec,
                'isolate_timeout_sec': cfg.isolate_timeout_sec,
                'leak_response_timeout_sec': cfg.leak_response_timeout_sec,
                'approval_timeout_sec': cfg.approval_timeout_sec,
                'safety_max_age_sec': cfg.safety_max_age_sec,
                'station_max_age_sec': cfg.station_max_age_sec,
                'robot_max_age_sec': cfg.robot_max_age_sec,
                'nav_retry_wait_sec': cfg.nav_retry_wait_sec,
                'nav_max_attempts': cfg.nav_max_attempts,
                'nav_wait_codes': list(cfg.nav_wait_codes),
                'empty_tank_max_l': cfg.empty_tank_max_l,
                'inventory_max_age_sec': cfg.inventory_max_age_sec,
                'finish_cycle': cfg.finish_cycle,
                'resume_after_leak': cfg.resume_after_leak,
                'valve_max_attempts': cfg.valve_max_attempts,
                'lift_max_attempts': cfg.lift_max_attempts,
                'auto_resume_max_attempts': cfg.auto_resume_max_attempts,
                'auto_resume_settle_sec': cfg.auto_resume_settle_sec}

    # ---- 시간·기록 --------------------------------------------------------------------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _flush_records(self) -> None:
        new = self._seq.records[self._records_written:]
        self._records_written = len(self._seq.records)
        if not new or not self._records_path:
            return
        try:
            with open(self._records_path, 'a', encoding='utf-8') as stream:
                for record in new:
                    stream.write(json.dumps(record, ensure_ascii=False) + '\n')
        except OSError as error:
            self.get_logger().error(f'records 쓰기 실패({self._records_path}): {error}')

    def _handle(self, commands: list) -> None:
        self._flush_records()
        if self._seq.mode == Mode.LEAK and not self._master_stopped_for_leak:
            self._master_stopped_for_leak = True
            self._cancel_master_goals()
        for command in commands:
            self._execute(command)

    def _report_result(self, command_id: str, success: bool, code: str = '',
                       message: str = '') -> None:
        self._pending.pop(command_id, None)
        commands = self._seq.on_result(self._now(), command_id, success, code, message)
        self._handle(commands)

    # ---- 시작 서비스·주기 --------------------------------------------------------------------
    def _on_start(self, request, response):
        if self._seq.mode != Mode.IDLE:
            response.success = False
            response.message = f'이미 시작됨 (mode={self._seq.mode.name}). 노드를 재시작하세요.'
            return response
        if self._tm_run_state == TM_RUN_STATE_RUNNING:
            # TM 이 자체 배정을 돌리는 중이면 같은 지게차·시설에 명령이 이중으로 간다
            response.success = False
            response.message = ('시작 거부: Task Manager 가 RUNNING (자체 배정 중). '
                                '시연은 /task_manager/start 없이 실행하세요.')
            self.get_logger().error(f'[run={self._cfg.run_id}] {response.message}')
            return response
        missing = self._missing_servers()
        if missing:
            # Isaac·Nav2 가 늦게 뜨면 첫 명령이 '서버 없음' 으로 바로 HOLD 된다. 시작 전에 막는다
            response.success = False
            response.message = f'시작 거부: 준비 안 된 서버 {missing}. 뜬 뒤 다시 start 하세요.'
            self.get_logger().warn(f'[run={self._cfg.run_id}] {response.message}')
            return response
        commands = self._seq.start(self._now())
        self.get_logger().info(f'[run={self._cfg.run_id}] 시연 시작 요청 접수')
        self._handle(commands)
        response.success, response.message = True, '시연 순서 시작'
        return response

    def _missing_servers(self) -> list:
        """시연에 필요한 액션·서비스 서버 중 아직 없는 이름들."""
        checks = [(self._lift_client.server_is_ready(), names.FORKLIFT_STEP_ACTION),
                  (self._facility_client.server_is_ready(), ISAAC_FACILITY_OPERATION_ACTION),
                  (self._open_client.server_is_ready(), OPEN_VALVE_ACTION),
                  (self._close_client.server_is_ready(), CLOSE_VALVE_ACTION),
                  (self._nav_client.server_is_ready(), self._nav_action_name),
                  (self._cutoff_client.service_is_ready(), names.CUTOFF_SUPPLY_SERVICE),
                  (self._stop_client.service_is_ready(), names.TASK_STOP_SERVICE)]
        if self._nav2_lifecycle_node:
            checks.append((self._nav2_active, f'{self._nav2_lifecycle_node} (ACTIVE 아님)'))
        return [name for ready, name in checks if not ready]

    def _poll_nav2_state(self) -> None:
        """Nav2 lifecycle 상태를 비동기로 물어 캐시한다 (콜백 안에서 기다리지 않는다)."""
        client = self._nav2_state_client
        if client is None:
            return
        if not client.service_is_ready():
            self._nav2_active = False
            return

        def done(future: Any) -> None:
            result = future.result()
            self._nav2_active = (result is not None
                                 and result.current_state.id == State.PRIMARY_STATE_ACTIVE)

        client.call_async(GetState.Request()).add_done_callback(done)

    def _on_tick(self) -> None:
        self._check_timeouts()
        if self._seq.mode in (Mode.NORMAL, Mode.LEAK):
            self._handle(self._seq.tick(self._now()))

    def _publish_status(self) -> None:
        payload = {'mode': self._seq.mode.name, 'hold_reason': self._seq.hold_reason,
                   'step_states': self._seq.step_states(),
                   'milestones': sorted(self._seq.milestones())}
        self._status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _check_timeouts(self) -> None:
        now_mono = self._now()   # 시뮬레이션 시계: Isaac 이 실시간보다 느려도 기한이 일찍 끝나지 않게
        for command_id, pending in list(self._pending.items()):
            if now_mono <= pending['deadline']:
                continue
            handle = pending.get('handle')
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception as error:  # noqa: B902 - 취소 실패를 남기고 결과는 실패로 넘긴다
                    self.get_logger().warn(f'[{command_id}] 기한 초과 취소 실패: {error}')
            self.get_logger().error(f'[{command_id}] 결과 기한 초과({pending["kind"]})')
            self._report_result(command_id, False, 'TIMEOUT', f'{pending["kind"]} 결과 기한 초과')

    # ---- 명령 실행 ---------------------------------------------------------------------------
    def _execute(self, command: Command) -> None:
        try:
            fields = command_request_fields(command, self._cfg.run_id, self._home_xy_yaw,
                                            self._slots_pose, self._home_frame)
        except (ValueError, TypeError) as error:
            self.get_logger().error(f'[{command.command_id}] 명령을 만들 수 없음: {error}')
            self._report_result(command.command_id, False, 'BAD_COMMAND', str(error))
            return
        # navigate_to_pose 이름은 파라미터로 바꿀 수 있다
        if command.kind == CmdKind.MASTER_HOME:
            fields['target'] = self._nav_action_name
        self.get_logger().info(
            f'[{command.command_id}] {command.kind.name} → {fields["target"]} ({fields["type"]})')
        if command.kind == CmdKind.LIFT_STEP:
            goal = ForkliftStep.Goal(
                step=self._key(fields['step_run_id'], fields['step_task_id'],
                               fields['step_command_id']),
                action=fields['action'], target=fields['target_name'],
                target_pose=self._pose(fields['pose_frame'], fields['pose_x_m'],
                                       fields['pose_y_m'],
                                       fields['pose_yaw_rad']))
            self._send_action(self._lift_client, goal, command, self._cfg.command_timeout_sec,
                              lambda w: _action_outcome(w, '지게차 단계'))
        elif command.kind == CmdKind.FACILITY_OP:
            goal = FacilityOperation.Goal(
                command=self._key(fields['command_run_id'], fields['command_task_id'],
                                  fields['command_id']),
                operation=fields['operation'], station_id=fields['station_id'],
                tank_id=fields['tank_id'],
                target_l=fields['target_l'])
            self._send_action(self._facility_client, goal, command, self._cfg.fill_timeout_sec,
                              lambda w: _action_outcome(w, '시설 동작'))
        elif command.kind in (CmdKind.OPEN_VALVE, CmdKind.CLOSE_VALVE):
            client = (
                self._open_client if command.kind == CmdKind.OPEN_VALVE else self._close_client)
            goal = CloseValve.Goal(valve_id=fields['valve_id'], navigate=fields['navigate'])
            label = '위 밸브 열기' if command.kind == CmdKind.OPEN_VALVE else '위 밸브 잠그기'
            self._send_action(client, goal, command, self._cfg.command_timeout_sec,
                              lambda w, label=label: _action_outcome(w, label))
        elif command.kind == CmdKind.MASTER_HOME:
            goal = NavigateToPose.Goal(pose=self._pose(fields['pose_frame'], fields['pose_x_m'],
                                                       fields['pose_y_m'], fields['pose_yaw_rad']))
            self._send_action(self._nav_client, goal, command, self._cfg.command_timeout_sec,
                              lambda w: nav_outcome(w.status, GoalStatus.STATUS_SUCCEEDED))
        elif command.kind == CmdKind.CUTOFF:
            request = CutoffSupply.Request(
                command=self._key(fields['command_run_id'], fields['command_task_id'],
                                  fields['command_id']),
                station_id=fields['station_id'], reason=fields['reason'])
            self._send_service(self._cutoff_client, request, command,
                               self._cfg.command_timeout_sec,
                               lambda r: (bool(r.accepted),
                                          '' if r.accepted else 'CUTOFF_REJECTED', r.message))
        elif command.kind == CmdKind.STOP_MANAGER:
            self._send_service(self._stop_client, Trigger.Request(), command,
                               self._cfg.command_timeout_sec,
                               lambda r: (bool(r.success), '' if r.success else 'STOP_REJECTED',
                                          r.message))
        elif command.kind == CmdKind.RESUME_MANAGER:
            self._send_service(self._resume_client, Trigger.Request(), command,
                               self._cfg.command_timeout_sec,
                               lambda r: (bool(r.success), '' if r.success else 'RESUME_REJECTED',
                                          r.message))

    @staticmethod
    def _key(run_id: str, task_id: str, command_id: str):
        return CommandKeyMsg(run_id=run_id, task_id=task_id, command_id=command_id)

    def _pose(self, frame_id: str, x_m: float, y_m: float, yaw_rad: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x_m), float(y_m)
        pose.pose.orientation.z, pose.pose.orientation.w = (
            math.sin(yaw_rad / 2), math.cos(yaw_rad / 2))
        return pose

    def _send_action(self, client, goal, command: Command, timeout_sec: float,
                     outcome: Callable) -> None:
        if not client.server_is_ready():
            self.get_logger().error(
                f'[{command.command_id}] {command.kind.name} 서버 없음: '
                '거부하지 않고 실패로 넘김')
            self._report_result(command.command_id, False, 'SERVER_UNAVAILABLE',
                                f'{command.kind.name} 서버 없음')
            return
        self._pending[command.command_id] = {'deadline': self._now() + timeout_sec,
                                             'handle': None, 'kind': command.kind.name}
        command_id = command.command_id

        def on_goal(future) -> None:
            try:
                handle = future.result()
            except Exception as error:  # noqa: B902 - 통신 예외는 실패 결과로 넘긴다
                self._report_result(command_id, False, 'GOAL_ERROR', f'목표 수락 실패: {error!r}')
                return
            if not handle.accepted:
                self._report_result(command_id, False, 'GOAL_REJECTED', '목표 거부됨')
                return
            if command_id in self._pending:
                self._pending[command_id]['handle'] = handle
            if command_id in self._cancel_on_accept:
                self._cancel_on_accept.discard(command_id)
                self.get_logger().error(f'[{command_id}] 누출 전 보낸 마스터 목표, 수락 즉시 취소')
                handle.cancel_goal_async()

            def on_result(result_future) -> None:
                try:
                    wrapped = result_future.result()
                except Exception as error:  # noqa: B902 - 통신 예외는 실패 결과로 넘긴다
                    self._report_result(command_id, False, 'RESULT_ERROR', f'결과 실패: {error!r}')
                    return
                success, code, message = outcome(wrapped)
                self._report_result(command_id, success, code, message)
            handle.get_result_async().add_done_callback(on_result)
        client.send_goal_async(goal).add_done_callback(on_goal)

    def _send_service(self, client, request, command: Command, timeout_sec: float,
                      outcome: Callable) -> None:
        if not client.service_is_ready():
            self.get_logger().error(f'[{command.command_id}] {command.kind.name} 서비스 없음')
            self._report_result(command.command_id, False, 'SERVER_UNAVAILABLE',
                                f'{command.kind.name} 서비스 없음')
            return
        self._pending[command.command_id] = {'deadline': self._now() + timeout_sec,
                                             'handle': None, 'kind': command.kind.name}
        command_id = command.command_id

        def on_response(future) -> None:
            try:
                response = future.result()
            except Exception as error:  # noqa: B902 - 통신 예외는 실패 결과로 넘긴다
                self._report_result(command_id, False, 'SERVICE_ERROR', f'응답 실패: {error!r}')
                return
            success, code, message = outcome(response)
            self._report_result(command_id, success, code, message)
        client.call_async(request).add_done_callback(on_response)

    # ---- 관측 --------------------------------------------------------------------------------
    def _on_station(self, msg: StationState) -> None:
        if msg.station_id not in ('A', 'B'):
            self.get_logger().warn(f'[station={msg.station_id}] A/B가 아닌 작업장 상태, 무시',
                                   throttle_duration_sec=5.0)
            return
        commands = self._seq.on_station(self._now(), msg.station_id, flow_str(msg.supply_flow),
                                        pipe_str(msg.pipe_state), float(msg.volume_l), msg.tank_id)
        self._handle(commands)

    def _on_safety(self, msg: SafetyStatus) -> None:
        self._tm_run_state = str(msg.run_state)
        commands = self._seq.on_safety(self._now(), safety_mode_str(msg.mode), msg.leak_phase,
                                       bool(msg.dispatch_allowed), bool(msg.safety_confirmed),
                                       incident_id=str(msg.incident_id), reason=str(msg.reason))
        self._handle(commands)

    def _on_robot_status(self, robot_id: str, msg: RobotStatus) -> None:
        motion = motion_str(msg.motion)
        self._robot_motion[robot_id] = motion
        self._handle(self._seq.on_robot(self._now(), robot_id, motion, None))

    def _on_robot_pose(self, robot_id: str, msg: PoseStamped) -> None:
        motion = self._robot_motion.get(robot_id, 'UNKNOWN')
        xy = (float(msg.pose.position.x), float(msg.pose.position.y))
        self._handle(self._seq.on_robot(self._now(), robot_id, motion, xy))

    def _on_tank(self, msg: TankState) -> None:
        now = self._now()
        self._tank_cache[msg.tank_id] = (msg.location, float(msg.volume_l), now)
        if time.monotonic() - self._last_inventory_mono < INVENTORY_PUSH_PERIOD_SEC:
            return
        self._last_inventory_mono = time.monotonic()
        fresh = {tid: (loc, vol) for tid, (loc, vol, t) in self._tank_cache.items()
                 if now - t <= self._cfg.inventory_max_age_sec}
        tanks = inventory_from_tank_states(fresh)
        self._handle(self._seq.on_inventory(now, tanks, source='ros:/facility/tank_state'))

    def _on_leak_event(self, msg: String) -> None:
        data = parse_json_string(msg)
        if data is None:
            self.get_logger().warn('/leak_event JSON 형식이 아님, 무시')
            return
        stage = str(data.get('stage', ''))
        detail = {k: v for k, v in data.items() if k != 'stage'}
        self._handle(self._seq.on_leak_event(self._now(), stage, detail))

    def _cancel_master_goals(self) -> None:
        """
        누출 진입 시 마스터의 진행 중 목표(밸브·귀환)를 취소해 멈춘다.

        TM 감독기는 SAFE_STOP 을 보내지만 Isaac 모드에서는 마스터 쪽 실행기가 없다
        (isaac_bridge_node 는 지게차만 처리). 취소된 목표의 결과는 늦은 결과로만 기록된다.
        """
        for command_id, pending in list(self._pending.items()):
            if pending.get('kind') not in MASTER_GOAL_KINDS:
                continue
            handle = pending.get('handle')
            if handle is None:
                # 수락되는 즉시 취소한다 (on_goal)
                self._cancel_on_accept.add(command_id)
                self.get_logger().error(f'[{command_id}] 누출: 수락 전 마스터 목표, 수락 즉시 취소 예약')
                continue
            self.get_logger().error(f'[{command_id}] 누출: 마스터 {pending["kind"]} 목표 취소(정지)')
            handle.cancel_goal_async()

    # ---- 종료 ----------------------------------------------------------------------------------
    def stop_safely(self) -> None:
        """종료 시 진행 중이면 매니저 정지·두 작업장 공급 차단을 요청한다(HOLD와 같은 처리)."""
        try:
            for pending in list(self._pending.values()):
                if pending.get('handle') is not None:
                    pending['handle'].cancel_goal_async()
            self._pending.clear()
            if self._seq.mode in (Mode.NORMAL, Mode.LEAK):
                self.get_logger().warn('종료: 진행 중이라 매니저 정지·두 작업장 공급 차단을 요청합니다')
                self._request_stop_and_cutoffs('demo_sequence 종료')
            else:
                self.get_logger().info(f'종료: mode={self._seq.mode.name}, 정지 요청 없음')
        except Exception as error:  # noqa: B902 - 종료 경로에서는 로그만 남긴다
            self.get_logger().error(f'stop_safely 실패: {error}')

    def _request_stop_and_cutoffs(self, reason: str) -> None:
        if self._stop_client.service_is_ready():
            self._stop_client.call_async(Trigger.Request())
        else:
            self.get_logger().error(f'{names.TASK_STOP_SERVICE} 서버 없음, 종료 정지 요청 실패')
        for station_id in ('A', 'B'):
            if not self._cutoff_client.service_is_ready():
                self.get_logger().error(f'{names.CUTOFF_SUPPLY_SERVICE} 서버 없음, {station_id} 차단 실패')
                continue
            command_id = f'{self._cfg.run_id}/shutdown/cutoff_{station_id}'
            self._cutoff_client.call_async(CutoffSupply.Request(
                command=self._key(self._cfg.run_id, station_id, command_id),
                station_id=station_id, reason=reason))


def _finite_yaw(value: Any, label: str) -> float:
    yaw = float(value)
    if not math.isfinite(yaw):
        raise ValueError(f'{label} 은(는) 유한한 값이어야 합니다: {value!r}')
    return yaw


def _share_config_path(filename: str) -> str:
    from pathlib import Path
    return str(Path(get_package_share_directory('solvent')) / 'config' / filename)


def _action_outcome(wrapped, label: str) -> tuple:
    """액션 결과 래퍼 → (성공, 코드, 메시지). success 필드가 있으면 그 값을 쓴다."""
    result = getattr(wrapped, 'result', None)
    status = getattr(wrapped, 'status', None)
    if result is None:
        return False, 'NO_RESULT', f'{label} 결과 없음 (상태 {status})'
    success_attr = getattr(result, 'success', None)
    message = str(getattr(result, 'message', ''))
    code = str(getattr(result, 'failure_code', '') or '')
    succeeded = status == getattr(GoalStatus, 'STATUS_SUCCEEDED', 4)
    if success_attr is None:
        return bool(succeeded), '' if succeeded else (code or 'ACTION_FAILED'), message
    ok = bool(success_attr) and succeeded
    return ok, '' if ok else (code or 'ACTION_FAILED'), message


def main(args=None) -> int:
    """노드를 실행한다 (AGENTS.md 7번 형태는 run_node가 제공한다)."""
    if not _ROS_OK:
        raise RuntimeError('rclpy를 찾을 수 없어 demo_sequence_node를 실행할 수 없습니다.')
    return run_node(DemoSequenceNode, args=args)


if __name__ == '__main__':
    raise SystemExit(main())
