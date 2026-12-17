"""
task_manager_node: 1차 통합 중앙 지휘 노드.

판단은 모두 TaskManagerCore(순수 Python)가 하고, 이 노드는 메시지를 코어 입력으로 바꾸고
코어가 돌려준 명령을 서비스·액션·토픽으로 보내기만 한다.

구독
  /facility/station_state (solvent_interfaces/StationState): 작업장 실제 상태
  /facility/tank_state (solvent_interfaces/TankState): IBC 실제 상태
  /master/status, /lift/status (solvent_interfaces/RobotStatus): 로봇 실제 상태
  /leak_event (std_msgs/String, JSON): CV 유출 이벤트. stage == detected 만 사용
    {"stage": "detected", "event_id": "<문자열, 필수>", "x": <m, 필수>, "y": <m, 필수>,
     "source": "cctv"(선택), "zone": ""(선택)}. x/y는 map 기준, 유한한 숫자여야 한다.
    형식이 틀리면 경고 후 무시한다. 점 위치를 ±leak_region_half_size_m 사각형으로 바꾼다.
발행
  /task_manager/safety_status (solvent_interfaces/SafetyStatus): 상태 요약 (tick마다)
  /task_manager/safety_actions (solvent_interfaces/SafetyAction): 감독기 동작 요청
서비스 (제공)
  /task_manager/start, /stop, /emergency_stop, /approve_recovery, /reset,
  /release_estop, /resume, /confirm_valve_closed, /close_incident (std_srvs/Trigger)
    release_estop: 비상정지 이후 정지가 관측되면 HOLD로만 해제 (자동 재가동 없음)
    resume: HOLD(열린 사고·대기 중 명령 없음)에서 같은 run을 이어서 진행
    confirm_valve_closed: HOLD에서 운영자가 IBC 하부 밸브 폐쇄를 현장 확인 (IBC 밸브 원인일 때)
    close_incident: HOLD에 남은 유출 사건을 운영자 확인으로 닫음 (이후 reset만 허용)
    reset: 정지·완료 상태에서 시설 초기화를 요청하고, 초기 조건이 관측되면 새 run_id로 시작
  /task_manager/leak_report (solvent_interfaces/LeakReport): 누출원·툴·청소 결과 보고
서비스·액션 (호출)
  /facility/cutoff_supply (CutoffSupply), /facility/operation (FacilityOperation)
  /lift/step (ForkliftStep), /amr_control/close_valve (CloseValve)
  /facility/reset (std_srvs/Trigger): 시설·시뮬레이션 초기 조건 복원
파라미터
  config/task_manager.yaml 의 값 전체 + tick_period_sec, frame_id, run_id,
  leak_region_half_size_m (JSON 이벤트의 점 위치를 사각형으로 바꿀 때 반경, m),
  clock_stall_timeout_sec(2.0), clock_rewind_tolerance_sec(1.0), fallback_repeat_sec(1.0)

안전
  - 응답·액션 결과만으로 정지를 판단하지 않는다. 정지는 상태 토픽 관측으로 감독기가 확인한다.
  - 상태 토픽이 끊기면 감독기가 HOLD로 가고 공급 차단·정지를 다시 요청한다.
  - 서버가 없으면 명령을 버리지 않고 다음 주기에 다시 보낸다(경고 로그).
    다시 보낼 때도 코어의 안전예외 점검(screen)을 거쳐, 정지·누출 대응 중에는 정상 작업이 나가지 않는다.
  - 안전예외가 취소를 요청하면 진행 중인 액션 목표를 취소한다. 결과 기한이 지나도 취소한다.
  - 종료 시 정지·차단 요청을 발행한다. 실제 정지는 받는 쪽 watchdog이 보장해야 한다.
  - 코어나 어떤 콜백(구독·서비스·결과)이 예외를 내면 진행 중 액션을 취소하고, 코어를 거치지 않는
    대체 정지(로봇 비상정지 + 공급 차단)를 보낸 뒤 고장 상태로 잠근다. 대체 정지는
    fallback_repeat_sec마다 다시 보낸다. 고장 중에도 emergency_stop은 받는다(대체 정지 즉시 발행).
  - 목표 수락 전에 취소가 요청되면 기억했다가 수락되는 즉시 취소한다.

팀 계약 (다른 노드가 지켜야 하는 것)
  - LeakReport.attempt: 청소 결과의 시도 번호. START_CLEANING SafetyAction의 action_id 끝
    `/a<attempt>`의 숫자를 그대로 돌려준다.
  - SafetyAction CLOSE_IBC_VALVE(kind 6)의 target은 밸브 이름이 아니라 IBC ID(N_1 등)다.
    1차(valve_close_by: robot_report)에는 마스터 로봇이 그 IBC 범위에 들어가 밸브를 닫고
    누출원 해결(kind 1)을 보고하면 폐쇄로 본다. 요청 후 valve_report_min_delay_sec 전의
    보고는 거절된다.
  - LeakReport 응답이 accepted=False면 message의 이유를 보고 고친 뒤 다시 보낸다. 이미 반영된
    보고의 재전송은 accepted=True("이미 반영됨")로 답하므로 그때는 멈춘다.
  - 정지(HOLD)·비상정지 중 온 LeakReport는 accepted=True, "반영하지 않았습니다. 다시 보내지
    마세요"로 답한다(그 단계는 다시 오지 않는다). 누출 지속(kind 2)은 예외로, 운영자를 부르고
    error 로그를 남긴다(이미 정지 상태라 더 멈출 것은 없다).
  - /leak_event의 event_id는 유출 하나에 하나다. 같은 event_id를 다시 보내면 위치가 바뀌었어도
    무시한다(처음 받은 영역을 쓴다). 유출이 퍼지거나 옮겨 가면 새 event_id로 보낸다(겹치면 같은
    사건에 영역이 더해진다). 청소가 끝난 사건의 event_id가 같은 자리에서 closed_event_memory_sec
    안에 다시 오면 재발행으로 보고 무시하고, 그 뒤나 다른 자리면 새 유출로 받는다.
  - 누출 대응 중 정지(stop)하면 같은 실행은 재개할 수 없다. 현장 확인 →
    confirm_valve_closed(IBC 밸브 원인일 때) → close_incident → reset 순서로만 다시 시작한다.
  - 밸브 대상 IBC를 정할 수 없으면(유출 근처에 액체 든 IBC 없음, 운반 중 IBC와 놓인 IBC가
    함께 근처) CLOSE_IBC_VALVE를 내보내지 않고 바로 정지하고 운영자를 부른다.
  - 1차 범위: 회수 운반 중 유출로 지게차가 IBC를 경로 중간에 내려놓으면 복구 승인을 받지
    않는다. 현장에서 IBC를 정리한 뒤 close_incident → reset으로 다시 시작한다(내려놓은 IBC의
    실제 위치를 확인할 수단이 아직 없어서다).

시간
  - Isaac 연동은 모든 노드를 use_sim_time:=true(/clock)로 띄운다. TM에 오는 header.stamp는
    Isaac 시뮬레이션 시간이어야 한다. Mock 실행은 wall time이다.
  - 관측 stamp가 노드 시계와 크게 다르면 경고한다(use_sim_time 설정 불일치 의심).
  - tick 타이머는 단조 시계로 돈다. /clock을 처음 받기 전에는 코어를 만들지 않고(서비스 거절),
    /clock이 clock_stall_timeout_sec 이상 멈추면 정상 운영 중(CLEAR, 배정기 RUNNING)일 때만 정지
    요청(누출 대응 중에는 정지가 대응을 끊으므로 error 로그만), 멈춘 동안 start·resume·
    approve_recovery·reset은 거절, 시각이 되돌아가면(Isaac Stop/Play)
    열린 유출 사건이 없을 때만 새 실행으로 다시 만들고 있으면 고장 잠금한다.
"""

from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Callable, Optional

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from solvent_interfaces.action import CloseValve, FacilityOperation, ForkliftStep
from solvent_interfaces.msg import (
    CommandKey as CommandKeyMsg,
    RobotStatus,
    SafetyAction as SafetyActionMsg,
    SafetyStatus,
    SpillRegion,
    StationState,
    TankState,
)
from solvent_interfaces.srv import CutoffSupply, LeakReport
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from . import ros_names as names
from .command_contract import CommandKey
from .forklift_adapter import FACILITY_SLOTS_FILE, load_facility_slots
from .node_guards import ClockEvent, ClockWatch, parse_leak_event, RepeatLimiter
from .normal_controller import RunState
from .normal_scheduler import TankObservation, TankPhase
from .safety_supervisor import ActionKind, SafetyMode
from .task_config import NODE_NAME, parse_task_config, TASK_CONFIG_FILE
from .task_manager_core import (
    CancelCommand,
    CloseValveCommand,
    Command,
    command_id,
    CutoffCommand,
    FacilityCommand,
    ForkliftCommand,
    LeakReportKind,
    ResetCommand,
    ROBOT_IDS,
    SAFETY_TASK_ID,
    SafetyRequest,
    STATIONS,
    TaskManagerCore,
)
from ..vision.spill_tracker import AreaVerdict, Box, Detection

_PHASES = {
    TankState.PHASE_EMPTY: TankPhase.EMPTY, TankState.PHASE_IN_TRANSIT: TankPhase.IN_TRANSIT,
    TankState.PHASE_PLACED: TankPhase.PLACED, TankState.PHASE_FULL: TankPhase.FULL,
    TankState.PHASE_DISCONNECTED: TankPhase.DISCONNECTED,
    TankState.PHASE_RETURNED: TankPhase.RETURNED,
}
_MODES = {
    SafetyMode.CLEAR: SafetyStatus.MODE_CLEAR,
    SafetyMode.LEAK_RESPONSE: SafetyStatus.MODE_LEAK_RESPONSE,
    SafetyMode.RECOVERING: SafetyStatus.MODE_RECOVERING,
    SafetyMode.HOLD: SafetyStatus.MODE_HOLD, SafetyMode.ESTOP: SafetyStatus.MODE_ESTOP,
}
_VERDICTS = {LeakReport.Request.VERDICT_CLEAN: AreaVerdict.CLEAN,
             LeakReport.Request.VERDICT_REMAIN: AreaVerdict.REMAIN}
_TRI_FLOW = {StationState.FLOW_STOPPED: False, StationState.FLOW_FLOWING: True}
_TRI_PIPE = {StationState.PIPE_DISCONNECTED: False, StationState.PIPE_CONNECTED: True}
_TRI_MOTION = {RobotStatus.MOTION_STOPPED: True, RobotStatus.MOTION_MOVING: False}
_TRI_FORKS = {RobotStatus.FORKS_LOWERED: False, RobotStatus.FORKS_RAISED: True}
# 시계가 멈춘 동안 받지 않는 운영자 서비스(작업을 움직이게 하는 것). 정지 계열은 언제나 받는다.
_MOTION_SERVICES = frozenset({'start', 'resume', 'approve_recovery', 'reset'})
# 관측 stamp와 노드 시계의 차이가 이보다 크면 시간 기준(use_sim_time) 불일치를 의심한다.
STAMP_SKEW_WARN_SEC = 60.0


def key_msg(key: CommandKey) -> CommandKeyMsg:
    return CommandKeyMsg(run_id=key.run_id, task_id=key.task_id, command_id=key.command_id)


def _finite_or_none(value: float) -> Optional[float]:
    return value if math.isfinite(value) else None


def clamp_future_stamp(stamp_sec: float, now_sec: float, tolerance_sec: float) -> float:
    """
    발행 노드가 /clock 을 먼저 받아 조금 앞선 stamp 는 지금 시각으로 맞춘다 (모두 초).

    그대로 두면 감독기가 방금 온 관측을 '관측 단절'로 보고 정지한다. 허용 범위를 넘게 앞선 값은 그대로 둔다.
    """
    return now_sec if now_sec < stamp_sec <= now_sec + tolerance_sec else stamp_sec


class TaskManagerNode(Node):
    """TaskManagerCore를 ROS 2에 연결한다."""

    def __init__(self) -> None:
        super().__init__('task_manager')
        share = Path(get_package_share_directory('solvent')) / 'config'
        self._config = self._load_config(share / TASK_CONFIG_FILE)
        self._n1_delivery_trial = self.declare_parameter('n1_delivery_trial', False).value
        slots_file = 'facility_slots_team_trial.yaml' if self._n1_delivery_trial else FACILITY_SLOTS_FILE
        self._slots = load_facility_slots(share / slots_file)
        default_frame = self._slots['A'].frame_id if self._n1_delivery_trial else 'map'
        self.frame_id = self.declare_parameter('frame_id', default_frame).value
        if self._n1_delivery_trial and self.frame_id != default_frame:
            raise ValueError('N_1 시험은 팀 Isaac 씬 좌표계와 일치해야 합니다.')
        self.half_size_m = float(self.declare_parameter('leak_region_half_size_m', 0.3).value)
        tick_sec = float(self.declare_parameter('tick_period_sec', 0.1).value)
        stall_sec = float(self.declare_parameter('clock_stall_timeout_sec', 2.0).value)
        rewind_sec = float(self.declare_parameter('clock_rewind_tolerance_sec', 1.0).value)
        repeat_sec = float(self.declare_parameter('fallback_repeat_sec', 1.0).value)
        default_run = datetime.now(timezone.utc).strftime('run-%Y%m%dT%H%M%SZ')
        self.run_id = self.declare_parameter('run_id', default_run).value
        if self.half_size_m <= 0 or tick_sec <= 0:
            raise ValueError('leak_region_half_size_m, tick_period_sec는 양수여야 합니다.')
        self._use_sim_time = bool(self.get_parameter('use_sim_time').value)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._clock_watch = ClockWatch(stall_sec, rewind_sec)
        self._fallback_limiter = RepeatLimiter(repeat_sec)
        # /clock을 받기 전(시각 0)에 만들면 생성 시각이 0이 돼 시작 유예가 무의미해진다.
        self.core: Optional[TaskManagerCore] = None
        self._retry: list[Command] = []
        self._goal_handles: dict[str, object] = {}
        self._pending_goals: set[str] = set()
        self._cancel_on_accept: dict[str, str] = {}
        self._logged_events = 0
        self._logged_errors = 0
        self._retry_run_id = self.run_id
        self._faulted = False
        self._clock_stalled = False
        self._fallback_count = 0
        self._create_interfaces()
        # 단조 시계 타이머: /clock이 멈춰도 감시와 대체 정지는 계속 돈다.
        self.create_timer(tick_sec, self._tick, clock=self._steady)
        self._ensure_core(self._now())
        self.get_logger().info(
            f'[run={self.run_id}] Task Manager 시작 (use_sim_time={self._use_sim_time}, '
            'Start 서비스 대기)')

    def _create_interfaces(self) -> None:
        """토픽·서비스·액션 클라이언트를 만든다."""
        self.status_pub = self.create_publisher(SafetyStatus, names.SAFETY_STATUS_TOPIC, 10)
        self.action_pub = self.create_publisher(SafetyActionMsg, names.SAFETY_ACTION_TOPIC, 10)
        self.history_pub = self.create_publisher(String, names.HISTORY_EVENT_TOPIC, 50)
        for msg_type, topic, handler, depth in (
                (StationState, names.STATION_STATE_TOPIC, self._on_station, 10),
                (TankState, names.TANK_STATE_TOPIC, self._on_tank, 20),
                (RobotStatus, names.MASTER_STATUS_TOPIC, self._robot_handler(ROBOT_IDS[0]), 10),
                (RobotStatus, names.LIFT_STATUS_TOPIC, self._robot_handler(ROBOT_IDS[1]), 10),
                (String, names.LEAK_EVENT_TOPIC, self._on_leak_event, 10)):
            self.create_subscription(msg_type, topic, self._guarded(topic, handler), depth)
        for name, method in (
                (names.TASK_START_SERVICE, 'start'),
                (names.TASK_STOP_SERVICE, 'stop'),
                (names.TASK_EMERGENCY_STOP_SERVICE, 'emergency_stop'),
                (names.TASK_APPROVE_RECOVERY_SERVICE, 'approve_recovery'),
                (names.TASK_RESET_SERVICE, 'reset'),
                (names.TASK_RELEASE_ESTOP_SERVICE, 'release_estop'),
                (names.TASK_RESUME_SERVICE, 'resume'),
                (names.TASK_CONFIRM_VALVE_SERVICE, 'confirm_valve_closed'),
                (names.TASK_CLOSE_INCIDENT_SERVICE, 'close_incident')):
            self.create_service(Trigger, name, self._guarded_service(
                name, 'success', self._trigger(name, method)))
        self.create_service(LeakReport, names.TASK_LEAK_REPORT_SERVICE, self._guarded_service(
            names.TASK_LEAK_REPORT_SERVICE, 'accepted', self._on_leak_report))
        self.cutoff_client = self.create_client(CutoffSupply, names.CUTOFF_SUPPLY_SERVICE)
        self.reset_client = self.create_client(Trigger, names.FACILITY_RESET_SERVICE)
        self.forklift_client = ActionClient(self, ForkliftStep, names.FORKLIFT_STEP_ACTION)
        self.facility_client = ActionClient(
            self, FacilityOperation, names.FACILITY_OPERATION_ACTION)
        self.valve_client = ActionClient(self, CloseValve, names.CLOSE_VALVE_ACTION)

    def _load_config(self, default_path: Path):
        """share의 yaml을 기본값으로 선언하고, 덮어쓴 파라미터까지 한 번에 검증한다."""
        with open(default_path, encoding='utf-8') as stream:
            defaults = yaml.safe_load(stream)[NODE_NAME]['ros__parameters']
        values = {name: self.declare_parameter(name, value).value
                  for name, value in defaults.items()}
        return parse_task_config({NODE_NAME: {'ros__parameters': values}})

    def _ensure_core(self, now: float) -> bool:
        """유효한 시각(> 0)이 생기면 코어를 만든다. 이미 있거나 만들었으면 True."""
        if self.core is None and now > 0:
            self.core = TaskManagerCore(self.run_id, self._config, self._slots, now,
                                        self.frame_id, n1_delivery_trial=self._n1_delivery_trial)
        return self.core is not None

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _steady_now(self) -> float:
        return self._steady.now().nanoseconds * 1e-9

    def _stamp(self, header) -> float:
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        if stamp <= 0:
            self.get_logger().warn('header.stamp가 0입니다. 수신 시각으로 대신합니다(발행 쪽에서 '
                                   'stamp를 채우세요).', throttle_duration_sec=10.0)
            return self._now()
        if abs(stamp - self._now()) > STAMP_SKEW_WARN_SEC:
            self.get_logger().warn(
                f'관측 stamp({stamp:.1f}s)와 노드 시계({self._now():.1f}s)가 크게 다릅니다. '
                'Isaac 연동이면 모든 노드를 use_sim_time:=true로 실행하세요.',
                throttle_duration_sec=10.0)
        return clamp_future_stamp(stamp, self._now(), self._config.future_tolerance_sec)

    # ---- 예외 → 고장 잠금 ------------------------------------------------------
    def _guarded(self, name: str, callback: Callable, run_when_faulted: bool = False) -> Callable:
        """
        콜백 예외를 노드 종료 대신 고장 잠금(대체 정지)으로 바꾼다.

        고장 중에는 콜백을 건너뛴다. 단 액션 수락·결과 콜백(run_when_faulted)은 고장 중에도 돌려,
        고장 뒤에 수락된 목표를 바로 취소하고 목표 목록을 정리한다(3차 평가 C-2, N3).
        """
        def wrapper(*args):
            if self._faulted and not run_when_faulted:
                return None
            try:
                return callback(*args)
            except Exception as error:  # noqa: B902 - 어떤 예외든 정지로 끝내야 한다
                self._enter_fault(f'{name} 처리 중 예외', error)
                return None
        return wrapper

    def _guarded_service(self, name: str, flag: str, callback: Callable) -> Callable:
        """서비스 콜백 예외는 고장 잠금 후 실패 응답으로 돌려준다."""
        def wrapper(request, response):
            try:
                return callback(request, response)
            except Exception as error:  # noqa: B902 - 어떤 예외든 정지로 끝내야 한다
                self._enter_fault(f'{name} 처리 중 예외', error)
                setattr(response, flag, False)
                response.message = f'내부 오류로 고장 상태가 됐습니다: {error!r}'
                return response
        return wrapper

    def _enter_fault(self, reason: str, error: BaseException) -> None:
        """진행 중 액션을 모두 취소하고 대체 정지를 보낸 뒤 고장 상태로 잠근다."""
        first = not self._faulted
        self._faulted = True
        self.get_logger().fatal(f'{reason}: {error!r} → 대체 정지, 고장 잠금 (노드 재시작 필요)')
        if first:
            self._cancel_all('고장 잠금')
            self._fallback_stop()

    # ---- 관측 ---------------------------------------------------------------
    def _rejected(self, kind: str, target: str, accepted: bool) -> None:
        """코어가 받지 않은 관측(run 불일치, 오래됨, 미래 시각)을 알린다."""
        if not accepted:
            self.get_logger().warn(f'[{kind}={target}] 관측 거절(run·stamp 확인)',
                                   throttle_duration_sec=5.0)

    def _on_station(self, msg: StationState) -> None:
        if self.core is None:
            return
        self._rejected('station', msg.station_id, self.core.observe_station(
            msg.station_id, self._stamp(msg.header), _TRI_FLOW.get(msg.supply_flow),
            _TRI_PIPE.get(msg.pipe_state), msg.tank_id, _finite_or_none(msg.volume_l),
            _finite_or_none(msg.remaining_fill_sec)))

    def _on_tank(self, msg: TankState) -> None:
        if self.core is None:
            return
        phase = _PHASES.get(msg.phase)
        if phase is None:
            self.get_logger().warn(f'[tank={msg.tank_id}] 단계 모름, 무시',
                                   throttle_duration_sec=5.0)
            return
        self._rejected('tank', msg.tank_id, self.core.observe_tank(
            self._stamp(msg.header), TankObservation(msg.tank_id, msg.location, phase)))

    def _robot_handler(self, expected_id: str) -> Callable:
        """토픽별 로봇 ID를 확인하는 구독 콜백을 만든다."""
        def handler(msg: RobotStatus) -> None:
            if msg.robot_id != expected_id:
                # 다른 로봇 토픽에 잘못 발행하면 정지 확인을 엉뚱한 로봇으로 하게 된다.
                self.get_logger().warn(
                    f'[robot={msg.robot_id}] {expected_id} 상태 토픽에 다른 robot_id, 무시',
                    throttle_duration_sec=5.0)
                return
            self._on_robot(msg)
        return handler

    def _on_robot(self, msg: RobotStatus) -> None:
        if self.core is None:
            return
        self._rejected('robot', msg.robot_id, self.core.observe_robot(
            msg.robot_id, self._stamp(msg.header), _TRI_MOTION.get(msg.motion),
            _TRI_FORKS.get(msg.forks)))

    def _on_leak_event(self, msg: String) -> None:
        try:
            event = parse_leak_event(msg.data)
        except ValueError as error:   # json.JSONDecodeError도 ValueError다
            self.get_logger().warn(f'/leak_event 형식 오류, 무시: {error}')
            return
        if event is None:
            return
        if self.core is None:
            self.get_logger().error(f'[event={event.event_id}] 시계 대기 중이라 유출 감지를 반영 못 함')
            return
        size = self.half_size_m
        box = Box(event.x_m - size, event.y_m - size, event.x_m + size, event.y_m + size)
        detection = Detection(event.event_id, event.source, event.zone, self.frame_id,
                              self._now(), (box,))
        ok, reason = self.core.report_detection(detection, self._now())
        message = f'[event={event.event_id}] 유출 감지 반영={ok}: {reason}'
        # rclpy는 같은 호출 위치에서 로그 수준이 바뀌면 예외를 낸다. 수준마다 호출을 나눈다.
        if ok:
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)

    # ---- 서비스 -------------------------------------------------------------
    def _trigger(self, name: str, method: str) -> Callable:
        def callback(request, response):
            if self._faulted:
                if method == 'emergency_stop':
                    self._fallback_stop()
                    response.success = True
                    response.message = '고장 상태: 대체 비상정지·공급 차단을 다시 보냈습니다.'
                else:
                    response.success = False
                    response.message = '내부 오류로 고장 상태입니다. 노드를 재시작하세요.'
                return response
            now = self._now()
            if not self._ensure_core(now):
                response.success = False
                response.message = '시뮬레이션 시계(/clock)를 기다리는 중입니다.'
                return response
            if self._clock_stalled and method in _MOTION_SERVICES:
                response.success = False
                response.message = '시뮬레이션 시계(/clock)가 멈춰 있습니다. 시계가 돌아온 뒤 다시 요청하세요.'
                return response
            response.success, response.message = getattr(self.core, method)(now)
            self.get_logger().info(f'{name}: {response.success} {response.message}')
            return response
        return callback

    def _on_leak_report(self, request, response):
        if self._faulted or self.core is None:
            response.accepted = False
            response.message = '고장 상태이거나 시계 대기 중입니다.'
            return response
        try:
            kind = LeakReportKind(request.kind)
        except ValueError:
            response.accepted, response.message = False, f'알 수 없는 kind: {request.kind}'
            return response
        try:
            remaining = tuple(Box(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m)
                              for r in request.remaining)
        except ValueError as error:
            response.accepted, response.message = False, f'remaining 영역 오류: {error}'
            return response
        response.accepted, response.message = self.core.report_leak_step(
            self._now(), kind, request.incident_id, request.attempt,
            _VERDICTS.get(request.verdict, AreaVerdict.UNKNOWN), self._stamp(request.header),
            request.header.frame_id or self.frame_id, remaining)
        message = f'[incident={request.incident_id}] 보고 {kind.name}: {response.message}'
        if response.accepted:
            self.get_logger().info(message)
        else:
            # 거절된 보고는 보낸 쪽이 매 주기 다시 보내므로 빈도를 제한한다.
            self.get_logger().warn(message, throttle_duration_sec=2.0)
        return response

    # ---- 주기 처리 ------------------------------------------------------------
    def _tick(self) -> None:
        steady = self._steady_now()
        if self._faulted:
            if self._fallback_limiter.ready(steady):
                self._fallback_stop()
                self._publish_fault_status()
            return
        try:
            now = self._now()
            event = self._clock_watch.update(now, steady) if self._use_sim_time else ClockEvent.OK
            if event == ClockEvent.WAITING or not self._ensure_core(now):
                self.get_logger().warn('시뮬레이션 시계(/clock) 대기 중', throttle_duration_sec=5.0)
                return
            self._check_clock(event, now)
            self._tick_core(now)
        except Exception as error:  # noqa: B902 - 어떤 예외든 대체 정지로 끝내야 한다
            self._enter_fault('주기 처리 중 예외', error)

    def _check_clock(self, event: ClockEvent, now: float) -> None:
        if event == ClockEvent.STALLED:
            if not self._clock_stalled:
                self._clock_stalled = True
                mode = self.core.supervisor.mode
                if mode == SafetyMode.CLEAR and self.core.controller.state == RunState.RUNNING:
                    self.get_logger().error('시뮬레이션 시계(/clock) 정지 → 정지 요청')
                    self.core.stop(now, '시뮬레이션 시계(/clock) 정지')
                else:
                    # 누출 대응 중 정지하면 대응을 끊고 리셋만 남는다(3차 평가 X4). 시계가 멈추면
                    # 시뮬레이션도 멈춘 것이므로 대응 상태를 유지하고 운영자에게 알린다.
                    self.get_logger().error(
                        f'시뮬레이션 시계(/clock) 정지 (안전 상태 {mode.name} 유지). '
                        'Isaac 상태를 확인하세요.')
            return
        self._clock_stalled = False
        if event == ClockEvent.REWOUND:
            ok, message = self.core.restart_after_clock_reset(now)
            if not ok:
                raise RuntimeError(message)
            self._cancel_all('시간 되돌아감')
            self.get_logger().warn(
                f'시뮬레이션 시간 되돌아감 → 새 실행 {message} '
                f'(안전 상태 {self.core.supervisor.mode.name})')

    def _cancel_all(self, reason: str) -> None:
        """진행 중 목표를 모두 취소하고, 수락 전 목표는 수락 즉시 취소하게 기억한다."""
        for identifier in list(self._pending_goals):
            self._cancel_on_accept[identifier] = reason
        for identifier, handle in list(self._goal_handles.items()):
            self.get_logger().warn(f'[{identifier}] {reason}으로 액션 취소')
            handle.cancel_goal_async()

    def _tick_core(self, now: float) -> None:
        if self.core.run_id != self._retry_run_id:
            # reset으로 run이 바뀌면 이전 run의 명령은 다시 보내지 않는다.
            self._retry, self._retry_run_id = [], self.core.run_id
        # 다시 보낼 명령도 안전예외 점검을 다시 거친다(평가 #1: 재전송이 HOLD를 우회하던 문제).
        commands = self.core.screen(self._retry, now) + self.core.tick(now)
        self._retry = []
        for command in commands:
            if not self._send(command) and command not in self._retry:
                self._retry.append(command)
        self._publish_status(now)
        for event in self.core.take_history_events():
            event['event_utc'] = datetime.now(timezone.utc).isoformat()
            self.history_pub.publish(String(data=json.dumps(event)))
        for event in self.core.events[self._logged_events:]:
            self.get_logger().info(event)
        self._logged_events = len(self.core.events)
        for error in self.core.errors[self._logged_errors:]:
            self.get_logger().error(error)
        self._logged_errors = len(self.core.errors)

    def _fallback_stop(self) -> None:
        """코어 없이 로봇 비상정지와 공급 차단을 요청한다(고장·종료 실패 대비)."""
        stamp = self.get_clock().now()
        run_id = self.core.run_id if self.core is not None else self.run_id
        # 받는 쪽이 같은 action_id를 중복으로 버리지 않게 발행마다 번호를 붙인다.
        self._fallback_count += 1
        for robot_id in ROBOT_IDS:
            msg = SafetyActionMsg(action_id=f'fallback-estop-{robot_id}-{self._fallback_count}',
                                  kind=ActionKind.EMERGENCY_STOP_ROBOT.value, target=robot_id,
                                  reason='task_manager 내부 오류 대체 정지')
            msg.header.stamp = stamp.to_msg()
            msg.header.frame_id = self.frame_id
            self.action_pub.publish(msg)
        if self.cutoff_client.service_is_ready():
            for station_id in STATIONS:
                key = CommandKeyMsg(
                    run_id=run_id, task_id=SAFETY_TASK_ID,
                    command_id=f'fallback-cutoff-{station_id}-{self._fallback_count}')
                self.cutoff_client.call_async(CutoffSupply.Request(
                    command=key, station_id=station_id, reason='task_manager 내부 오류'))
        else:
            self.get_logger().error(f'{names.CUTOFF_SUPPLY_SERVICE} 서버 없음, 대체 차단 실패',
                                    throttle_duration_sec=5.0)
        self.get_logger().error('고장 상태: 대체 정지·차단 요청 발행 (노드 재시작 필요)',
                                throttle_duration_sec=5.0)

    def _send(self, command: Command) -> bool:
        """명령을 보낸다. 서버가 아직 없으면 False(다음 주기에 다시 보냄)."""
        if isinstance(command, SafetyRequest):
            self._publish_action(command)
            return True
        if isinstance(command, CutoffCommand):
            if not self.cutoff_client.service_is_ready():
                return self._not_ready(names.CUTOFF_SUPPLY_SERVICE)
            station_id = command.station_id
            self.cutoff_client.call_async(CutoffSupply.Request(
                command=key_msg(command.key), station_id=station_id,
                reason=command.reason)).add_done_callback(self._guarded(
                    'cutoff 응답', lambda future: self._on_cutoff_response(station_id, future)))
            return True
        if isinstance(command, CancelCommand):
            self._cancel(command.command_id, command.reason)
            return True
        if isinstance(command, ResetCommand):
            if not self.reset_client.service_is_ready():
                return self._not_ready(names.FACILITY_RESET_SERVICE)
            self.reset_client.call_async(Trigger.Request()).add_done_callback(
                self._guarded('reset 응답', self._on_reset_response))
            return True
        return self._send_action(command)

    def _send_action(self, command: Command) -> bool:
        core = self.core
        if isinstance(command, ForkliftCommand):
            step = command.step
            goal = ForkliftStep.Goal(step=key_msg(step.step_key), action=step.action,
                                     target=step.target)
            goal.target_pose.header.frame_id = step.location.frame_id
            goal.target_pose.pose.position.x = step.location.x_m
            goal.target_pose.pose.position.y = step.location.y_m
            goal.target_pose.pose.orientation.z = math.sin(step.location.yaw_rad / 2)
            goal.target_pose.pose.orientation.w = math.cos(step.location.yaw_rad / 2)
            return self._send_goal(self.forklift_client, names.FORKLIFT_STEP_ACTION, goal,
                                   lambda ok: core.on_forklift_result(
                                       step.step_key, ok, self._now()), command_id(command))
        if isinstance(command, FacilityCommand):
            goal = FacilityOperation.Goal(
                command=key_msg(command.key), operation=command.operation.value,
                station_id=command.station_id, tank_id=command.tank_id,
                target_l=command.target_l)
            identifier = command_id(command)
            return self._send_goal(self.facility_client, names.FACILITY_OPERATION_ACTION, goal,
                                   lambda ok: core.on_facility_result(
                                       command.key, ok, self._now()), identifier,
                                   feedback_callback=self._guarded(
                                       '시설 주입량',
                                       lambda message: self._on_fill_feedback(
                                           identifier, command, message.feedback.volume_l)))
        if isinstance(command, CloseValveCommand):
            goal = CloseValve.Goal(valve_id=command.valve_id, navigate=True)
            return self._send_goal(self.valve_client, names.CLOSE_VALVE_ACTION, goal,
                                   lambda ok: core.on_close_valve_result(
                                       command.incident_id, ok, self._now()),
                                   command_id(command))
        self.get_logger().error(f'알 수 없는 명령: {command!r}')
        return True

    def _cancel(self, identifier: str, reason: str) -> None:
        """진행 중 목표를 취소한다. 아직 수락 전이면 기억했다가 수락 즉시 취소한다."""
        handle = self._goal_handles.get(identifier)
        if handle is not None:
            self.get_logger().warn(f'[{identifier}] 액션 취소: {reason}')
            handle.cancel_goal_async()
        elif identifier in self._pending_goals:
            self.get_logger().warn(f'[{identifier}] 수락 전 취소 요청, 수락 즉시 취소: {reason}')
            self._cancel_on_accept[identifier] = reason

    def _on_cutoff_response(self, station_id: str, future) -> None:
        """접수 거절만 알린다. 실제 차단은 감독기가 supply_flow 관측으로 확인·재요청한다."""
        response, error = self._future_result(future)
        if response is None or not response.accepted:
            message = response.message if response is not None else error
            self.get_logger().error(f'[station={station_id}] 공급 차단 요청 거절: {message}')

    def _future_result(self, future):
        """완료된 future의 결과와 실패 이유를 돌려준다. 예외도 None(실패)으로 바꾼다."""
        try:
            result = future.result()
        except Exception as error:  # noqa: B902 - 통신 예외는 실패로 처리하고 기록한다
            return None, f'예외: {error!r}'
        return result, '응답 없음'

    def _on_reset_response(self, future) -> None:
        """접수만 확인한다. 완료는 코어가 초기 조건 관측으로 판단한다."""
        response, error = self._future_result(future)
        if response is None or not response.success:
            message = response.message if response is not None else error
            self.get_logger().error(f'{names.FACILITY_RESET_SERVICE} 거절: {message}')
            if self.core is not None:
                self.core.on_reset_rejected(self._now(), message)

    def _not_ready(self, name: str) -> bool:
        self.get_logger().warn(f'{name} 서버 없음, 다음 주기에 다시 보냄',
                               throttle_duration_sec=5.0)
        return False

    def _on_fill_feedback(self, identifier: str, command: FacilityCommand,
                          volume_l: float) -> None:
        """진행 중 시설 액션의 수량을 기록한다. 완료 처리는 Result가 맡는다."""
        if identifier in self._goal_handles and math.isfinite(volume_l) and volume_l >= 0:
            self.get_logger().debug(
                f'run={command.key.run_id} task={command.key.task_id} '
                f'cmd={command.key.command_id} target={command.tank_id}@{command.station_id} '
                f'stage=fill result=progress volume_l={volume_l:.2f}',
                throttle_duration_sec=1.0)

    def _send_goal(self, client: ActionClient, name: str, goal, on_result,
                   identifier: str, feedback_callback: Callable | None = None) -> bool:
        if not client.server_is_ready():
            return self._not_ready(name)

        def on_done(result_future) -> None:
            self._goal_handles.pop(identifier, None)
            if self._faulted:
                return   # 고장 중에는 코어를 쓰지 않는다. 목표 목록만 정리한다.
            wrapped, error = self._future_result(result_future)
            result = getattr(wrapped, 'result', None)
            if result is None:
                self.get_logger().error(f'[{identifier}] {name} 결과 없음, 실패 처리: {error}')
                on_result(False)
                return
            if not result.success:
                self.get_logger().warn(
                    f'[{identifier}] {name} 실패 상세 '
                    f'{getattr(result, "failure_code", "")} {getattr(result, "message", "")}')
            on_result(bool(result.success))

        def on_goal(future) -> None:
            self._pending_goals.discard(identifier)
            handle, error = self._future_result(future)
            if handle is None or not handle.accepted:
                self._cancel_on_accept.pop(identifier, None)
                self.get_logger().warn(f'[{identifier}] {name} 목표 거부: {error}')
                if not self._faulted:
                    on_result(False)
                return
            if name == names.CLOSE_VALVE_ACTION:
                self.get_logger().info(f'[{identifier}] {name} ROBOT_ACTION_ACCEPTED=True')
            self._goal_handles[identifier] = handle
            reason = self._cancel_on_accept.pop(identifier, None)
            if self._faulted:
                reason = reason or '고장 잠금'
            if reason is not None:
                self.get_logger().warn(f'[{identifier}] 수락 직후 취소: {reason}')
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(
                self._guarded(f'{name} 결과', on_done, run_when_faulted=True))

        self._pending_goals.add(identifier)
        goal_options = {} if feedback_callback is None else {'feedback_callback': feedback_callback}
        client.send_goal_async(goal, **goal_options).add_done_callback(
            self._guarded(f'{name} 수락', on_goal, run_when_faulted=True))
        return True

    def _publish_action(self, request: SafetyRequest) -> None:
        action = request.action
        msg = SafetyActionMsg(action_id=action.action_id, kind=action.kind.value,
                              target=action.target, reason=action.reason,
                              incident_id=request.incident_id)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.regions = [SpillRegion(x_min_m=r.x_min_m, y_min_m=r.y_min_m, x_max_m=r.x_max_m,
                                   y_max_m=r.y_max_m) for r in request.regions]
        self.action_pub.publish(msg)
        # 일반 동작은 core.events 로그로 남는다. 비상정지·운영자 요청만 error로 한 번 더 남긴다.
        if action.kind.name.startswith(('EMERGENCY', 'REQUEST_OPERATOR')):
            self.get_logger().error(
                f'[action={action.action_id}] {action.kind.name} → {action.target}: '
                f'{action.reason}')

    def _publish_status(self, now: float) -> None:
        status = self.core.status(now)
        msg = SafetyStatus(
            run_id=status.run_id, run_state=status.run_state, mode=_MODES[status.mode],
            leak_phase=status.leak_phase, incident_id=status.incident_id,
            dispatch_allowed=status.dispatch_allowed, safety_confirmed=status.safety_confirmed,
            tie_unresolved=status.tie_unresolved, recovery_blocker=status.recovery_blocker,
            reason=status.reason)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(msg)

    def _publish_fault_status(self) -> None:
        """
        고장 잠금 중에도 상태를 알린다. 코어를 쓰지 않고 비상정지 상태로 발행한다.

        예전에는 고장 뒤 상태 발행이 멈춰, 프론트와 로봇이 TM이 멈춘 것인지 알 수 없었다.
        """
        msg = SafetyStatus(
            run_id=self.core.run_id if self.core is not None else self.run_id,
            run_state='FAULT', mode=SafetyStatus.MODE_ESTOP, dispatch_allowed=False,
            safety_confirmed=False,
            reason='task_manager 내부 오류로 고장 잠금. 대체 정지 발행 중, 노드 재시작 필요')
        msg.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(msg)

    def stop_safely(self) -> None:
        """종료 시 공급 차단·로봇 정지 요청과 진행 중 액션 취소를 보낸다(최선의 노력)."""
        try:
            if self._faulted or self.core is None:
                raise RuntimeError('고장 상태이거나 코어 없음')
            self.core.stop(self._now(), 'task_manager 종료')
            for command in self.core.tick(self._now()):
                if isinstance(command, (SafetyRequest, CutoffCommand, CancelCommand)):
                    self._send(command)
        except Exception as error:  # noqa: B902 - 종료 경로는 어떤 경우에도 정지 요청을 보낸다
            self.get_logger().error(f'종료 처리 중 코어 사용 불가({error!r}), 대체 정지 사용')
            self._fallback_stop()
        self._cancel_all('종료')


def main(args=None) -> None:
    # 기본 설정이면 Ctrl+C 때 ROS가 먼저 종료돼 finally에서 정지 요청을 보낼 수 없다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TaskManagerNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_safely()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
