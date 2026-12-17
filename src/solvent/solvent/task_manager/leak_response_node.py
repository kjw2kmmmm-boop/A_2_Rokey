"""
leak_response_node: 매니저의 누출 대응 실행부. 매니저 지시를 받아 네비·팔·비전을 차례로 부르고 결과를 보고한다.

task_manager 는 '무엇을 할 단계인지'(공급 차단 → 확인 → 준비 → 청소)를 정하고, 이 노드는 그 단계를 마스터 로봇으로
실제 수행한다. 순서 판단은 leak_response_flow.LeakResponseFlow (ROS 없음)에 있다.

구독
  /task_manager/safety_status (SafetyStatus): 지금 단계. 끊기면 로봇을 멈춘다
  /task_manager/safety_actions (SafetyAction): 밸브 잠금·청소 시작·정지 지시
  /leak_event (std_msgs/String JSON, stage=detected): CCTV 가 찾은 누출 위치
  /leak_detector/spill (SpillDetection): CCTV 가 잰 누출 범위
  TF map → base_link: 누출까지 거리 계산
발행
  /leak_event (std_msgs/String JSON): 대응 단계 (approaching, checking, ...). 프론트엔드 표시용
액션 클라이언트
  /spill_approach/navigate (NavigateToSpill), /arm_control/move_arm (MoveArm),
  /arm_control/clean_area (CleanArea), /amr_control/close_valve (CloseValve)
서비스 클라이언트
  /vision/verify_area (VerifyArea), /task_manager/leak_report (LeakReport),
  /task_manager/stop (Trigger): 대응을 끝낼 수 없을 때
파라미터: config/leak_response.yaml

안전
  - 매니저가 정지(HOLD, ESTOP)하거나 상태가 끊기거나 이 노드가 종료되면 진행 중인 액션을 취소한다
  - 모든 호출에 시간 제한이 있다. 넘으면 취소하고 매니저에 정지를 요청한다
  - 로봇을 직접 움직이지 않는다. 각 액션 서버가 자기 정지를 확인한다
"""
from dataclasses import fields, replace
import math
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from solvent.common.async_call import PendingCall
from solvent.common.constants import (
    LEAK_CLEAN_PASSES_TOPIC,
    BASE_FRAME, CLEAN_AREA_ACTION, CLOSE_VALVE_ACTION, LEAK_EVENT_TOPIC, MAP_FRAME,
    MOVE_ARM_ACTION, NAVIGATE_TO_SPILL_ACTION, ROBOT_IDS, SPILL_DETECTION_TOPIC,
    SIM_CLEAN_STATE_TOPIC, TASK_STOP_SERVICE, VERIFY_AREA_SERVICE,
)
from solvent.common.geometry import angle_difference, quaternion_to_yaw
from solvent.nav.spill_names import ODOM
from solvent.common.node_runner import run_node
from solvent.common.payloads import leak_event, LEAK_STAGE_DETECTED
from solvent.common.ros_msgs import (
    make_pose_stamped, parse_json_string, require_positive, to_json_string,
)
from solvent.common.watchdog import FreshnessWatch
from solvent.task_manager.leak_response_flow import (
    Command, FlowConfig, LeakResponseFlow, Observation, Op, State, Verdict,
)
from solvent.task_manager.node_guards import LeakEventInput, parse_leak_event
from solvent.task_manager.ros_names import (
    SAFETY_ACTION_TOPIC, SAFETY_STATUS_TOPIC, TASK_LEAK_REPORT_SERVICE,
)
from solvent.task_manager.task_manager_core import valve_id_for_tank
from solvent.vision.spill_tracker import Box
from solvent_interfaces.action import CleanArea, CloseValve, MoveArm, NavigateToSpill
from solvent_interfaces.msg import SafetyAction, SafetyStatus, SpillDetection, SpillRegion, SpillCircle
from solvent_interfaces.srv import LeakReport, VerifyArea
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

MASTER_ROBOT_ID = ROBOT_IDS[0]
RUNNING_MODES = (SafetyStatus.MODE_LEAK_RESPONSE, SafetyStatus.MODE_RECOVERING)
STOP_KINDS = (SafetyAction.KIND_SAFE_STOP_ROBOT, SafetyAction.KIND_EMERGENCY_STOP_ROBOT)
# 호출별 시간 제한 기본값 (s). 파라미터 이름은 '<이름>_timeout_sec'
DEFAULT_TIMEOUTS = {'server': 5.0, 'valve': 300.0, 'arm': 120.0, 'nav': 240.0, 'clean': 400.0,
                    'verify': 20.0, 'report': 5.0}
HOME_CONFIRM_TIMEOUT_SEC = 15.0
HOME_STOP_SAMPLE_COUNT = 3
HOME_STOP_LINEAR_MPS = 0.02
HOME_STOP_ANGULAR_RAD_S = 0.03
MAX_POSE_AGE_SEC = 1.0      # 이보다 오래된 로봇 위치로는 거리를 재지 않는다


def attempt_from_action_id(action_id: str) -> Optional[int]:
    """Task Manager 의 action_id 끝 '/a<번호>' → 청소 회차. 형식이 다르면 None."""
    tail = action_id.rsplit('/', 1)[-1]
    return int(tail[1:]) if tail[:1] == 'a' and tail[1:].isdigit() else None


def to_boxes(regions) -> tuple:
    """SpillRegion[] → Box 튜플. 값이 잘못되면 ValueError."""
    return tuple(Box(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in regions)


def to_regions(boxes) -> list:
    """Box 들 → SpillRegion[]."""
    return [SpillRegion(x_min_m=b.x_min_m, y_min_m=b.y_min_m, x_max_m=b.x_max_m,
                        y_max_m=b.y_max_m) for b in boxes]


class ActionCall:
    """액션 하나를 막지 않고 진행한다: 접수 → 결과. 취소하면 접수가 늦게 와도 바로 취소한다."""

    def __init__(self, client: ActionClient, goal, label: str, accept_sec: float,
                 result_sec: float) -> None:
        """accept_sec: 접수 제한 시간, result_sec: 결과 제한 시간 (s)."""
        self._label = label
        self._result_sec = result_sec
        self._handle = None
        self._cancelled = False
        future = client.send_goal_async(goal)
        future.add_done_callback(self._on_accepted)
        self._pending = PendingCall(future, time.monotonic(), accept_sec, f'{label} 접수')

    def _on_accepted(self, future) -> None:
        if future.cancelled() or future.exception() is not None:
            return
        self._handle = future.result()
        if self._cancelled:
            self.cancel()

    def poll(self) -> Optional[tuple]:
        """진행 중이면 None, 끝났으면 (성공 여부, 설명, 액션 결과 또는 None)."""
        status = self._pending.poll(time.monotonic())
        if status == PendingCall.PENDING:
            return None
        if status != PendingCall.DONE:
            self.cancel()
            return False, self._pending.error, None
        reply = self._pending.result
        if hasattr(reply, 'accepted'):
            if not reply.accepted:
                return False, f'{self._label}: 요청이 거절됨 (다른 작업 중이거나 준비 안 됨)', None
            self._pending = PendingCall(reply.get_result_async(), time.monotonic(),
                                        self._result_sec, self._label)
            return None
        done = reply.result
        arrived = reply.status == GoalStatus.STATUS_SUCCEEDED
        if not hasattr(done, 'success'):    # Nav2 결과에는 success·message 가 없다
            return arrived, '' if arrived else f'{self._label} 실패 (상태 {reply.status})', done
        return arrived and done.success, done.message, done

    def cancel(self) -> None:
        """서버에 취소를 보낸다. 접수 전이면 접수되는 순간 취소한다."""
        self._cancelled = True
        if self._handle is not None and self._handle.accepted:
            self._handle.cancel_goal_async()


class ServiceCall:
    """서비스 하나를 막지 않고 부른다."""

    def __init__(self, client, request, label: str, timeout_sec: float) -> None:
        """timeout_sec: 응답 제한 시간 (s)."""
        self._pending = PendingCall(client.call_async(request), time.monotonic(), timeout_sec,
                                    label)

    def poll(self) -> Optional[tuple]:
        """진행 중이면 None, 끝났으면 (응답 받음, 오류 설명, 응답 또는 None)."""
        status = self._pending.poll(time.monotonic())
        if status == PendingCall.PENDING:
            return None
        return status == PendingCall.DONE, self._pending.error or '', self._pending.result

    def cancel(self) -> None:
        """응답을 버린다 (계산·보고만 하는 서비스라 로봇이 움직이지 않는다)."""
        self._pending.future.cancel()


class WaitCall:
    """정해진 시간만 기다린다 (노드 시계 기준)."""

    def __init__(self, node: 'LeakResponseNode', duration_sec: float) -> None:
        """duration_sec: 기다릴 시간 (s)."""
        self._node = node
        self._until = node.now_sec() + duration_sec

    def poll(self) -> Optional[tuple]:
        """시간이 되면 (True, '', None)."""
        return (True, '', None) if self._node.now_sec() >= self._until else None

    def cancel(self) -> None:
        """할 일이 없다."""


class HomeStopCall:
    """도착 이후 새 odom으로 복귀 위치·방향과 정지를 확인한다."""

    def __init__(self, node: 'LeakResponseNode') -> None:
        self.node = node
        self.deadline = time.monotonic() + node.home_confirm_timeout_sec
        self.last_odom_stamp = node.now_sec()
        self.stopped_samples = 0

    def poll(self) -> Optional[tuple]:
        if time.monotonic() >= self.deadline:
            return False, '복귀 위치 또는 정지 확인 시간 초과', None
        sample = self.node.home_odom
        if sample is None or sample[0] <= self.last_odom_stamp:
            return None
        stamp, stationary = sample
        self.last_odom_stamp = stamp
        pose = self.node._robot_pose()
        home = self.node.home_pose
        at_home = (pose is not None
                   and math.dist(pose[:2], home[:2]) <= self.node.home_xy_tolerance_m
                   and abs(angle_difference(pose[2], home[2])) <= self.node.home_yaw_tolerance_rad)
        self.stopped_samples = self.stopped_samples + 1 if stationary and at_home else 0
        if self.stopped_samples >= HOME_STOP_SAMPLE_COUNT:
            return True, (f'복귀 좌표 ({pose[0]:.3f}, {pose[1]:.3f}) m, '
                          f'방향 {pose[2]:.3f} rad, 정지 확인'), None
        return None

    def cancel(self) -> None:
        """확인 대기에는 이동 명령이 없다."""


class LeakResponseNode(Node):
    """LeakResponseFlow 를 ROS 로 실행한다. 콜백과 타이머가 한 스레드에서 돈다."""

    def __init__(self) -> None:
        """파라미터를 읽고 통신을 연다. 값이 잘못되면 ValueError (시작하지 않음)."""
        super().__init__('leak_response')
        values = {item.name: self.declare_parameter(item.name, item.default).value
                  for item in fields(FlowConfig)}
        self.flow = LeakResponseFlow(FlowConfig(**values), self.now_sec, self._log_state)
        self.timeouts = {name: self._positive(f'{name}_timeout_sec', default)
                         for name, default in DEFAULT_TIMEOUTS.items()}
        self.home_pose = tuple(self.declare_parameter(f'home_{axis}', value).value
                               for axis, value in (('x_m', 1.0), ('y_m', 6.0), ('yaw_rad', 0.0)))
        if not all(map(math.isfinite, self.home_pose)):
            raise ValueError('복귀 좌표는 유한값이어야 합니다')
        self.home_xy_tolerance_m = self._positive('home_xy_tolerance_m', 0.05)
        self.home_yaw_tolerance_rad = self._positive('home_yaw_tolerance_rad', 0.10)
        self.home_confirm_timeout_sec = self._positive('home_confirm_timeout_sec', HOME_CONFIRM_TIMEOUT_SEC)
        self.home_odom = None
        self.clean_safe = None
        if self.flow.config.home_return_enabled:
            self.create_subscription(Odometry, ODOM, self._on_home_odom, qos_profile_sensor_data)
            if self.flow.config.grid_clean_enabled:
                self.create_subscription(String, SIM_CLEAN_STATE_TOPIC, self._on_clean_state, 10)
        self.default_half_m = self._positive('default_spill_half_m', 0.25)
        self.status_watch = FreshnessWatch(self._positive('status_timeout_sec', 2.0))
        self.latest_event: Optional[LeakEventInput] = None   # CCTV 가 마지막으로 알린 누출
        self.event: Optional[LeakEventInput] = None          # 지금 대응 중인 누출
        self.spills: dict = {}                               # event_id → CCTV 범위 (Box 튜플)
        self.call = None
        self.call_command: Optional[Command] = None
        self.sent_stage: Optional[str] = None
        self.stop_requested = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(SafetyStatus, SAFETY_STATUS_TOPIC, self._on_status, 10)
        self.create_subscription(SafetyAction, SAFETY_ACTION_TOPIC, self._on_action, 50)
        self.create_subscription(String, LEAK_EVENT_TOPIC, self._on_leak_event, 20)
        self.create_subscription(UInt8, LEAK_CLEAN_PASSES_TOPIC, self._on_clean_passes, 10)
        self.create_subscription(SpillDetection, SPILL_DETECTION_TOPIC, self._on_spill, 20)
        self.event_pub = self.create_publisher(String, LEAK_EVENT_TOPIC, 10)
        self.nav_client = ActionClient(self, NavigateToSpill, NAVIGATE_TO_SPILL_ACTION)
        self.back_off_client = ActionClient(
            self, NavigateToPose, self.declare_parameter('nav_action_name', 'navigate_to_pose').value)
        self.arm_client = ActionClient(self, MoveArm, MOVE_ARM_ACTION)
        self.clean_client = ActionClient(self, CleanArea, CLEAN_AREA_ACTION)
        self.valve_client = ActionClient(self, CloseValve, CLOSE_VALVE_ACTION)
        self.verify_client = self.create_client(VerifyArea, VERIFY_AREA_SERVICE)
        self.report_client = self.create_client(LeakReport, TASK_LEAK_REPORT_SERVICE)
        self.stop_client = self.create_client(Trigger, TASK_STOP_SERVICE)
        self.create_timer(self._positive('tick_sec', 0.1), self._tick)
        self.get_logger().info(
            f'누출 대응 준비: 청소 거리 {self.flow.config.clean_distance_m:.2f} m')

    def _positive(self, name: str, default: float) -> float:
        return require_positive(name, self.declare_parameter(name, default).value)

    def now_sec(self) -> float:
        """노드 시계 (s). use_sim_time 이면 시뮬레이션 시간."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _log_state(self, old: State, new: State, reason: str) -> None:
        text = f'[incident={self.flow.incident_id}] {old.name} → {new.name}: {reason}'
        if new == State.FAILED:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    # ── 구독 ─────────────────────────────────────────────
    def _on_home_odom(self, msg: Odometry) -> None:
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        twist = msg.twist.twist
        stationary = (math.hypot(twist.linear.x, twist.linear.y) <= HOME_STOP_LINEAR_MPS
                      and abs(twist.angular.z) <= HOME_STOP_ANGULAR_RAD_S)
        self.home_odom = (stamp, stationary)

    def _on_clean_state(self, msg: String) -> None:
        state = parse_json_string(msg)
        self.clean_safe = (time.monotonic(), state is not None and state.get('safe_to_move') is True)

    def _on_clean_passes(self, msg: UInt8) -> None:
        """화면에서 고른 청소 횟수 (1 = 첫 반만, 2 = 반씩 두 번). 다음 재확인부터 쓴다."""
        try:
            self.flow.config = replace(self.flow.config, clean_passes=int(msg.data))
        except ValueError as error:
            self.get_logger().warn(f'청소 횟수 무시: {error}')
            return
        self.get_logger().info(f'청소 횟수 {msg.data}번으로 설정')

    def _on_leak_event(self, msg: String) -> None:
        data = parse_json_string(msg)
        if data is None or data.get('stage') != LEAK_STAGE_DETECTED:
            return                      # 이 노드가 보낸 단계 알림도 여기서 걸러진다
        try:
            self.latest_event = parse_leak_event(msg.data)
        except ValueError as error:
            self.get_logger().warn(f'위치를 쓸 수 없는 누출 이벤트: {error}')

    def _on_spill(self, msg: SpillDetection) -> None:
        if msg.header.frame_id != MAP_FRAME or not msg.regions:
            return
        try:
            self.spills[msg.event_id] = to_boxes(msg.regions)
        except ValueError as error:
            self.get_logger().warn(f'[event={msg.event_id}] 범위 형식 오류: {error}',
                                   throttle_duration_sec=5.0)
            return
        if self.event is not None and msg.event_id == self.event.event_id:
            self.flow.update_regions(self.spills[msg.event_id])

    def _on_status(self, msg: SafetyStatus) -> None:
        self.status_watch.mark(time.monotonic())
        if msg.mode not in RUNNING_MODES:
            if self.flow.state != State.IDLE:
                self._abort(f'매니저가 누출 대응을 끝냄 (mode={msg.mode}): {msg.reason}')
            return
        if msg.mode == SafetyStatus.MODE_LEAK_RESPONSE:
            self._maybe_start(msg.incident_id)
        self.flow.on_phase(msg.leak_phase)

    def _maybe_start(self, incident_id: str) -> None:
        if not self.flow.can_start(incident_id):
            return
        event = self.latest_event
        if event is None:
            self.get_logger().error(f'[incident={incident_id}] 누출 위치를 받지 못해 출발할 수 없음',
                                    throttle_duration_sec=5.0)
            return
        half = self.default_half_m
        regions = self.spills.get(event.event_id) or (
            Box(event.x_m - half, event.y_m - half, event.x_m + half, event.y_m + half),)
        self.flow.start(incident_id, regions)
        self.event, self.sent_stage, self.stop_requested = event, None, False

    def _on_action(self, msg: SafetyAction) -> None:
        if msg.kind in STOP_KINDS:
            if msg.target == MASTER_ROBOT_ID and self.flow.active:
                self._abort(f'정지 지시: {msg.reason}')
            return
        if msg.kind not in (SafetyAction.KIND_CLOSE_IBC_VALVE, SafetyAction.KIND_START_CLEANING):
            return
        self._maybe_start(msg.incident_id)     # 지시가 상태보다 먼저 올 수 있다
        if self.flow.incident_id != msg.incident_id:
            self.get_logger().warn(f'[incident={msg.incident_id}] 맡지 않은 사건의 지시라 무시')
        elif msg.kind == SafetyAction.KIND_CLOSE_IBC_VALVE:
            self.flow.on_valve_order(msg.target)
        else:
            attempt = attempt_from_action_id(msg.action_id)
            if attempt is None:
                self.flow.fail(f'청소 회차를 알 수 없음: {msg.action_id}')
            else:
                self.flow.on_clean_order(attempt)

    # ── 주기 처리 ────────────────────────────────────────
    def _tick(self) -> None:
        if self.flow.active and not self.status_watch.is_fresh(time.monotonic()):
            self._abort('매니저 상태가 끊김')
        self._poll_call()
        self._sync_call()
        self._publish_stage()
        if self.flow.state == State.FAILED and not self.stop_requested:
            self._request_stop(self.flow.failure)

    def _poll_call(self) -> None:
        reply = self.call.poll() if self.call is not None else None
        if reply is None:
            return
        command, self.call, self.call_command = self.call_command, None, None
        success, message, payload = reply
        observation = None
        valve_closed_verified = (command.op == Op.CLOSE_VALVE and success
                                 and payload.valve_id == valve_id_for_tank(command.tank_id)
                                 and math.isfinite(payload.valve_angle_rad))
        if command.op == Op.VERIFY and success:
            success, message, observation = self._read_verify(payload)
        elif command.op == Op.REPORT and success:
            success, message = payload.accepted, payload.message
        if command.op != Op.WAIT:
            text = (f'[incident={self.flow.incident_id}][cmd={command.number}] '
                    f'[attempt={command.attempt}][{self.flow.state.name}] {command.op.name} '
                    f'{"성공" if success else "실패"}: {message}')
            if success:
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
        self.flow.on_result(command.number, success, message, observation,
                            valve_closed_verified=valve_closed_verified)

    def _sync_call(self) -> None:
        """Flow 가 원하는 명령과 실제 진행 중인 호출을 맞춘다."""
        wanted = self.flow.command
        if self.call is not None and (
                wanted is None or wanted.number != self.call_command.number):
            self._cancel_call()
        if wanted is None or self.call is not None:
            return
        if wanted.op != Op.WAIT:
            self.get_logger().info(f'[incident={self.flow.incident_id}][cmd={wanted.number}] '
                                   f'[attempt={wanted.attempt}][{self.flow.state.name}] '
                                   f'{wanted.op.name} START detail={wanted.include_grid}')
        try:
            self.call = self._start_call(wanted)
        except (RuntimeError, ValueError, LookupError) as error:
            self.get_logger().error(f'{wanted.op.name} 을 시작하지 못함: {error}')
            self.flow.on_result(wanted.number, False, str(error))
            return
        self.call_command = wanted

    def _cancel_call(self) -> None:
        if self.call is not None:
            self.get_logger().warn(f'진행 중인 {self.call_command.op.name} 취소')
            self.call.cancel()
            self.call = self.call_command = None

    def _start_call(self, command: Command):
        if command.op == Op.CONFIRM_HOME:
            return HomeStopCall(self)
        if command.op == Op.WAIT:
            return WaitCall(self, command.duration_sec)
        incident = self.flow.incident_id
        if command.op == Op.VERIFY:
            request = VerifyArea.Request(incident_id=incident, attempt=command.attempt,
                                         regions=to_regions(command.regions), include_grid=command.include_grid)
            client, name, limit = self.verify_client, '비전 확인', 'verify'
        elif command.op == Op.REPORT:
            request = LeakReport.Request(
                kind=command.report.value, incident_id=incident, attempt=command.attempt,
                verdict=command.verdict.value, remaining=to_regions(command.regions))
            client, name, limit = self.report_client, '매니저 보고', 'report'
        else:
            return self._start_action(command, incident)
        request.header.frame_id = MAP_FRAME
        request.header.stamp = command.stamp or self.get_clock().now().to_msg()
        if not client.service_is_ready():
            raise RuntimeError(f'{name} 서비스가 없음')
        return ServiceCall(client, request, name, self.timeouts[limit])

    def _start_action(self, command: Command, incident: str) -> ActionCall:
        regions = to_regions(command.regions)
        if command.op == Op.CLOSE_VALVE:
            client, name, limit = self.valve_client, '밸브 잠금', 'valve'
            goal = CloseValve.Goal(valve_id=valve_id_for_tank(command.tank_id), navigate=True)
        elif command.op in (Op.FOLD, Op.LOOK):
            client, name, limit = self.arm_client, '팔 자세', 'arm'
            pose = MoveArm.Goal.POSE_HOME if command.op == Op.FOLD else MoveArm.Goal.POSE_LOOK_DOWN
            goal = MoveArm.Goal(pose=pose, incident_id=incident, regions=regions)
        elif command.op == Op.GO_HOME:
            if self.flow.config.grid_clean_enabled:
                if (self.clean_safe is None or not self.clean_safe[1]
                        or time.monotonic() - self.clean_safe[0] > self.status_watch.timeout_sec):
                    raise RuntimeError('청소 도구 거치·차체 이동 가능 상태 미확인')
            client, name, limit = self.back_off_client, '시작 위치 복귀', 'nav'
            goal = NavigateToPose.Goal(pose=make_pose_stamped(
                *self.home_pose, MAP_FRAME, self.get_clock().now().to_msg()))
        elif command.op == Op.BACK_OFF:
            client, name, limit = self.back_off_client, '뒤로 물러나기', 'nav'
            goal = self._back_off_goal(command.distance_m)
        elif command.op in (Op.APPROACH, Op.ADJUST):
            client, name, limit = self.nav_client, '누출 앞 이동', 'nav'
            mode = (NavigateToSpill.Goal.MODE_APPROACH if command.op == Op.APPROACH
                    else NavigateToSpill.Goal.MODE_ADJUST)
            goal = NavigateToSpill.Goal(mode=mode, incident_id=incident, regions=regions,
                                        distance_m=command.distance_m,
                                        target_circles=[SpillCircle(center_x_m=x, center_y_m=y, radius_m=r)
                                                        for x,y,r in command.target_circles],
                                        hazard_circles=[SpillCircle(center_x_m=x, center_y_m=y, radius_m=r)
                                                        for x,y,r in command.hazard_circles])
        else:
            client, name, limit = self.clean_client, '청소', 'clean'
            goal = CleanArea.Goal(incident_id=incident, attempt=command.attempt, regions=regions)
            if command.grid is not None:
                goal.use_grid = True
                goal.grid = command.grid
        if command.op not in (Op.CLOSE_VALVE, Op.BACK_OFF, Op.GO_HOME):   # 이 둘은 header 가 없다
            goal.header.frame_id = MAP_FRAME
            goal.header.stamp = self.get_clock().now().to_msg()
        if not client.server_is_ready():
            raise RuntimeError(f'{name} 액션 서버가 없음')
        return ActionCall(client, goal, name, self.timeouts['server'], self.timeouts[limit])

    def _back_off_goal(self, distance_m: float) -> NavigateToPose.Goal:
        """지금 방향 그대로 distance_m(m) 뒤의 Nav2 목표. 위치를 모르면 RuntimeError."""
        pose = self._robot_pose()
        if pose is None:
            raise RuntimeError('로봇 위치를 몰라 물러날 수 없음')
        x_m, y_m, yaw_rad = pose
        return NavigateToPose.Goal(pose=make_pose_stamped(
            x_m - distance_m * math.cos(yaw_rad), y_m - distance_m * math.sin(yaw_rad), yaw_rad,
            MAP_FRAME, self.get_clock().now().to_msg()))

    def _read_verify(self, reply: VerifyArea.Response) -> tuple:
        if not reply.success:
            return False, reply.message, None
        try:
            verdict, regions = Verdict(reply.verdict), to_boxes(reply.remaining)
        except ValueError as error:
            return False, f'비전 응답 형식 오류: {error}', None
        text = f'{verdict.name}, 넓이 {reply.residual_area_m2:.3f} m2, 보인 비율 {reply.coverage:.2f}'
        return True, text, Observation(verdict, regions, reply.residual_area_m2,
                                       self._robot_pose(), reply.header.stamp, reply.coverage,
                                       tuple((c.center_x_m, c.center_y_m, c.radius_m) for c in reply.circles),
                                       reply.grid if reply.grid.width and reply.grid.height else None)

    def _robot_pose(self) -> Optional[tuple]:
        """지금 로봇 위치 (x m, y m, yaw rad). 없거나 오래됐으면 None."""
        try:
            tf = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except TransformException as error:
            self.get_logger().warn(f'로봇 위치 없음: {error}')
            return None
        age = self.now_sec() - Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        if abs(age) > MAX_POSE_AGE_SEC:
            self.get_logger().warn(f'로봇 위치가 오래됨: {age:.1f} s')
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        pose = (t.x, t.y, quaternion_to_yaw(r.x, r.y, r.z, r.w))
        return pose if all(map(math.isfinite, pose)) else None

    # ── 정지·알림 ────────────────────────────────────────
    def _abort(self, reason: str) -> None:
        self.flow.abort(reason)
        self._cancel_call()
        self._publish_stage()

    def _request_stop(self, reason: str) -> None:
        """대응을 끝낼 수 없다 → 매니저를 정지시켜 운영자를 부른다."""
        if not self.stop_client.service_is_ready():
            self.get_logger().error(f'매니저 정지 서비스가 없음: {reason}', throttle_duration_sec=5.0)
            return
        self.stop_requested = True
        self.get_logger().error(f'매니저에 정지 요청: {reason}')
        self.stop_client.call_async(Trigger.Request())

    def _publish_stage(self) -> None:
        """단계가 바뀌었을 때만 알린다. 감지 때와 같은 event_id 를 써야 화면에서 이어진다."""
        stage, event = self.flow.ui_stage, self.event
        if stage is None or event is None or stage == self.sent_stage:
            return
        self.sent_stage = stage
        self.event_pub.publish(to_json_string(leak_event(
            event.event_id, event.zone, stage, event.source, event.x_m, event.y_m,
            message=self.flow.detail)))

    def stop_safely(self) -> None:
        """종료 때 진행 중인 액션을 취소한다 (run_node 가 부른다)."""
        self._abort('노드 종료')


def main(args=None) -> int:
    """노드를 실행한다."""
    return run_node(LeakResponseNode, args=args)


if __name__ == '__main__':
    raise SystemExit(main())
