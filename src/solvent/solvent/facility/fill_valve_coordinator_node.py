"""
fill_valve_coordinator_node: 주입(FILL) 앞뒤로 마스터 로봇이 탱크 위 밸브를 열고 잠그게 한다 (지게차 전체 사이클).

task_manager 는 시설에 FILL 만 보내고 위 밸브는 다루지 않는다. 이 노드가 /facility/operation 을 대신 받아
  FILL: 위 밸브 열기 → isaac_bridge 에 FILL (로봇은 옆에서 기다림) → 위 밸브 잠그기 → 로봇 복귀 → 결과
  CONNECT / DISCONNECT / ROLLBACK: isaac_bridge 에 그대로 넘긴다
순서와 실패 처리는 fill_valve_job.py 맨 위에 있다. launch 에서 isaac_bridge 의 /facility/operation 을
/facility/operation_isaac 로 바꿔 띄운다 (leak_response.launch.py forklift:=isaac).

액션 서버
  /facility/operation (FacilityOperation): task_manager 가 보낸다
액션 클라이언트
  /facility/operation_isaac (FacilityOperation): isaac_bridge
  /amr_control/open_valve, /amr_control/close_valve (CloseValve): 위 밸브 (valve_id = IBC_North_1_Top 등)
  navigate_to_pose (nav2_msgs/NavigateToPose): 밸브를 잠근 뒤 복귀 (지게차가 탱크를 가지러 오는 길을 비운다)
서비스 클라이언트
  /facility/cutoff_supply (CutoffSupply): 위 밸브를 못 잠갔을 때 두 작업장 공급 차단
  /task_manager/stop (Trigger): 밸브 실패 때 매니저 정지 (HOLD)
구독
  /task_manager/safety_status (SafetyStatus): 정상(CLEAR)인지. 끊기면 정상이 아닌 것으로 본다
  /leak_event (std_msgs/String JSON): 누출이 생기면 바로 로봇 동작을 취소해 누출 대응에 넘긴다
  /lift/robot_pose (PoseStamped): 지게차가 작업장에서 lift_clear_distance_m 넘게 떠난 뒤에 밸브를 열러 간다
      (지게차는 내려놓은 뒤 다음 탱크를 가지러 떠난다. 위치가 끊기면 지게차 쪽 근접 정지를 믿고 그냥 간다)
발행
  /facility/notice (std_msgs/String): 화면 알림
파라미터: config/fill_valve_coordinator.yaml
"""
from math import cos, hypot, isfinite, sin
from pathlib import Path
from time import monotonic
from typing import Optional

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.task import Future
from solvent.common.constants import (
    CLOSE_VALVE_ACTION, FACILITY_NOTICE_TOPIC, ISAAC_FACILITY_OPERATION_ACTION, LEAK_EVENT_TOPIC,
    OPEN_VALVE_ACTION, ROBOT_POSE_TOPIC_FORMAT,
)
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import parse_json_string, require_positive
from solvent.facility.fill_valve_job import Do, FillValveJob, top_valve_id
from solvent.task_manager import ros_names as names
from solvent.task_manager.forklift_adapter import FACILITY_SLOTS_FILE, load_facility_slots
from solvent_interfaces.action import CloseValve, FacilityOperation
from solvent_interfaces.msg import SafetyStatus
from solvent_interfaces.srv import CutoffSupply
from std_msgs.msg import String
from std_srvs.srv import Trigger

STATIONS = ('A', 'B')
LEAK_OVER_STAGES = ('done', 'failed')    # 이 단계의 /leak_event 는 누출 시작 신호가 아니다
POLL_SEC = 0.2                           # 서버 준비·결과 확인 주기 (실제 s)


class FillValveCoordinatorNode(Node):
    """task_manager 의 시설 동작을 받아 FILL 앞뒤로 위 밸브를 다룬다."""

    def __init__(self) -> None:
        super().__init__('fill_valve_coordinator')
        declare = self.declare_parameter
        self.valve_timeout_sec = require_positive('valve_timeout_sec', declare('valve_timeout_sec', 900.0).value)
        self.fill_timeout_sec = require_positive('fill_timeout_sec', declare('fill_timeout_sec', 900.0).value)
        self.home_timeout_sec = require_positive('home_timeout_sec', declare('home_timeout_sec', 600.0).value)
        self.server_wait_sec = require_positive('server_wait_sec', declare('server_wait_sec', 5.0).value)
        self.safety_max_age_sec = require_positive('safety_max_age_sec',
                                                   declare('safety_max_age_sec', 3.0).value)
        self.stop_manager_on_failure = bool(declare('stop_manager_on_failure', True).value)
        self.home = tuple(float(declare(f'home_{name}', default).value)
                          for name, default in (('x_m', 1.0), ('y_m', 6.0), ('yaw_rad', 0.0)))
        if not all(isfinite(value) for value in self.home):
            raise ValueError(f'복귀 자리는 유한값이어야 합니다: {self.home}')
        self.home_frame = str(declare('home_frame_id', 'map').value)
        self.lift_clear_m = require_positive('lift_clear_distance_m', declare('lift_clear_distance_m', 3.5).value)
        self.lift_clear_timeout_sec = require_positive(
            'lift_clear_timeout_sec', declare('lift_clear_timeout_sec', 600.0).value)
        self.lift_pose_max_age_sec = require_positive(
            'lift_pose_max_age_sec', declare('lift_pose_max_age_sec', 2.0).value)
        slots = load_facility_slots(Path(get_package_share_directory('solvent')) / 'config' / FACILITY_SLOTS_FILE)
        self.stations_xy = {name: (slots[name].x_m, slots[name].y_m) for name in STATIONS}
        self._lift_pose: Optional[tuple] = None    # (받은 steady 시각, x, y)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)

        group = ReentrantCallbackGroup()
        self.inner = ActionClient(self, FacilityOperation, ISAAC_FACILITY_OPERATION_ACTION, callback_group=group)
        self.open_client = ActionClient(self, CloseValve, OPEN_VALVE_ACTION, callback_group=group)
        self.close_client = ActionClient(self, CloseValve, CLOSE_VALVE_ACTION, callback_group=group)
        self.nav_client = ActionClient(self, NavigateToPose, declare('nav_action_name', 'navigate_to_pose').value,
                                       callback_group=group)
        self.cutoff_client = self.create_client(CutoffSupply, names.CUTOFF_SUPPLY_SERVICE, callback_group=group)
        self.stop_client = self.create_client(Trigger, names.TASK_STOP_SERVICE, callback_group=group)
        self.notice_pub = self.create_publisher(String, FACILITY_NOTICE_TOPIC, 10)
        self.create_subscription(SafetyStatus, names.SAFETY_STATUS_TOPIC, self._on_safety, 10)
        self.create_subscription(String, LEAK_EVENT_TOPIC, self._on_leak_event, 10)
        self.create_subscription(PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id='lift'),
                                 self._on_lift_pose, 10)
        self.server = ActionServer(self, FacilityOperation, names.FACILITY_OPERATION_ACTION, self._execute,
                                   callback_group=group, cancel_callback=lambda _goal: CancelResponse.ACCEPT)

        self.open_valves: set = set()          # 위 밸브가 열린 채인 탱크
        self._safety: Optional[tuple] = None   # (받은 steady 시각, CLEAR 인지)
        self._job: Optional[FillValveJob] = None
        self._robot_handle = None
        self._yielded = False                  # 누출 대응에 로봇을 넘기려고 로봇 동작을 취소했는지
        self.get_logger().info(
            f'위 밸브 조정 시작: 복귀 ({self.home[0]:.2f}, {self.home[1]:.2f}) {self.home_frame}, '
            f'밸브 실패 때 매니저 정지 {self.stop_manager_on_failure}')

    # ---- 안전 상태 ----------------------------------------------------------------------------------------------
    def _clear(self) -> bool:
        """매니저가 정상(CLEAR)이고 누출 대응 중이 아니다. 상태가 오래됐으면 False."""
        if self._safety is None:
            return False
        stamp, clear = self._safety
        return clear and monotonic() - stamp <= self.safety_max_age_sec

    def _on_safety(self, msg: SafetyStatus) -> None:
        was_clear = self._clear()
        self._safety = monotonic(), msg.mode == SafetyStatus.MODE_CLEAR and not msg.leak_phase
        if was_clear and not self._clear():
            self._yield_robot(f'매니저 모드 {msg.mode} {msg.leak_phase}')

    def _on_lift_pose(self, msg: PoseStamped) -> None:
        self._lift_pose = monotonic(), msg.pose.position.x, msg.pose.position.y

    async def _wait_lift_clear(self, station: str, label: str) -> tuple:
        """지게차가 작업장에서 떠날 때까지 기다린다. 반환: (계속해도 되는지, 설명)."""
        x_m, y_m = self.stations_xy[station]
        deadline, told = monotonic() + self.lift_clear_timeout_sec, False
        while True:
            if self._yielded or not self._clear():
                return False, '누출 대응·정지로 대기 중단'
            pose = self._lift_pose
            if pose is None or monotonic() - pose[0] > self.lift_pose_max_age_sec:
                self.get_logger().warn(f'{label} 지게차 위치 없음. 지게차 근접 정지를 믿고 밸브로 감',
                                       throttle_duration_sec=30.0)
                return True, ''
            distance = hypot(pose[1] - x_m, pose[2] - y_m)
            if distance >= self.lift_clear_m:
                return True, ''
            if monotonic() >= deadline:
                return False, f'지게차가 {station} 에서 떠나지 않음 ({distance:.1f} m, {self.lift_clear_timeout_sec:.0f} s)'
            if not told:
                self.get_logger().info(f'{label} 지게차가 {station} 에서 떠나기를 기다림 ({distance:.1f} m)')
                told = True
            await self._wait(Future(executor=self.executor), POLL_SEC)

    def _on_leak_event(self, msg: String) -> None:
        data = parse_json_string(msg)
        if data is not None and str(data.get('stage', '')) not in LEAK_OVER_STAGES:
            self._yield_robot(f'누출 이벤트 {data.get("stage")}')

    def _yield_robot(self, reason: str) -> None:
        """밸브·복귀 동작 중이면 취소해 로봇을 누출 대응에 넘긴다."""
        if self._job is None or not any(a.do == Do.CANCEL_ROBOT for a in self._job.on_safety_lost()):
            return
        if not self._yielded:
            self.get_logger().warn(f'[tank={self._job.tank_id}] 로봇 동작 취소, 누출 대응에 넘김: {reason}')
        self._yielded = True
        if self._robot_handle is not None:
            self._robot_handle.cancel_goal_async()

    # ---- 대기 도우미 --------------------------------------------------------------------------------------------
    def _wait(self, future, timeout_sec: float) -> Future:
        """대기: future 가 끝나거나 timeout_sec(실제 s)이 지나면 끝나는 Future. 결과: 끝났으면 future, 아니면 None."""
        done = Future(executor=self.executor)

        def finish(value) -> None:
            if not done.done():
                done.set_result(value)
        timer = self.create_timer(timeout_sec, lambda: finish(None), clock=self._steady)
        future.add_done_callback(finish)
        done.add_done_callback(lambda _: self.destroy_timer(timer))
        return done

    async def _server_ready(self, client: ActionClient) -> bool:
        """서버를 server_wait_sec 동안 POLL_SEC 마다 확인한다 (콜백을 막지 않게 타이머로 기다린다)."""
        deadline = monotonic() + self.server_wait_sec
        while not client.server_is_ready():
            if monotonic() >= deadline:
                return False
            await self._wait(Future(executor=self.executor), POLL_SEC)
        return True

    async def _robot_goal(self, client: ActionClient, goal, timeout_sec: float, label: str) -> tuple:
        """로봇 액션 하나. 반환: (성공, 설명)."""
        if not await self._server_ready(client):
            return False, f'{label} 서버 없음'
        if self._yielded:
            return False, '누출 대응으로 취소'
        sent = await self._wait(client.send_goal_async(goal), self.server_wait_sec)
        if sent is None or not sent.result().accepted:
            return False, f'{label} 목표 거부 또는 응답 없음 (로봇이 다른 일을 하는 중일 수 있음)'
        self._robot_handle = sent.result()
        try:
            if self._yielded:
                self._robot_handle.cancel_goal_async()
            finished = await self._wait(self._robot_handle.get_result_async(), timeout_sec)
            if finished is None:
                self._robot_handle.cancel_goal_async()
                return False, f'{label} 시간 초과 ({timeout_sec:.0f} s)'
            reply = finished.result()
        finally:
            self._robot_handle = None
        if reply.status == GoalStatus.STATUS_CANCELED:
            return False, f'{label} 취소됨'
        succeeded = reply.status == GoalStatus.STATUS_SUCCEEDED
        if hasattr(reply.result, 'success'):
            return bool(reply.result.success) and succeeded, reply.result.message
        return succeeded, f'{label} 상태 {reply.status}'

    # ---- 액션 서버 ----------------------------------------------------------------------------------------------
    async def _execute(self, goal_handle):
        request = goal_handle.request
        if request.operation != FacilityOperation.Goal.OP_FILL:
            return self._finish(goal_handle, *await self._inner(goal_handle))
        if self._job is not None:
            return self._finish(goal_handle, False, 'FILL_BUSY', '다른 주입이 진행 중', None)
        try:
            top_valve_id(request.tank_id)
        except ValueError as error:
            return self._finish(goal_handle, False, 'INVALID_TANK', str(error), None)
        self._job = FillValveJob(request.tank_id, request.station_id, self.open_valves,
                                 self.stop_manager_on_failure)
        self._yielded = False
        label = f'[tank={request.tank_id}][station={request.station_id}]'
        self.get_logger().info(f'{label} 주입 요청')
        try:
            return await self._run_fill(goal_handle, label)
        finally:
            self._job = None

    async def _run_fill(self, goal_handle, label: str):
        job, request = self._job, goal_handle.request
        actions, volume = job.start(self._clear()), None
        while True:
            pending = None
            for action in actions:
                if action.do == Do.NOTICE:
                    self._notice(action.text)
                elif action.do == Do.CUTOFF_ALL:
                    self._cutoff_all(request.command, label)
                elif action.do == Do.STOP_MANAGER:
                    self._stop_manager(label)
                elif action.do == Do.FINISH:
                    return self._finish(goal_handle, action.success, action.code, action.text, volume)
                elif action.do != Do.CANCEL_ROBOT:
                    pending = action.do
            if pending is None:
                return self._finish(goal_handle, False, 'INTERNAL', '다음 단계 없음', volume)
            self.get_logger().info(f'{label} {pending.name}')
            if pending == Do.OPEN_VALVE:
                ok, message = await self._wait_lift_clear(request.station_id, label)
                if ok:
                    ok, message = await self._robot_goal(self.open_client, self._valve_goal(job.tank_id),
                                                         self.valve_timeout_sec, '위 밸브 열기')
                actions = job.on_open_cancelled() if (not ok and self._yielded) else job.on_open(ok, message)
            elif pending == Do.FILL:
                ok, code, message, volume = await self._inner(goal_handle)
                actions = job.on_fill(ok, code, message, self._clear())
            elif pending == Do.CLOSE_VALVE:
                # 주입이 정상으로 끝났으면 로봇을 다시 쓴다. 누출 대응 중이면 취소 표시를 남긴다
                self._yielded = not self._clear()
                ok, message = await self._robot_goal(self.close_client, self._valve_goal(job.tank_id),
                                                     self.valve_timeout_sec, '위 밸브 잠그기')
                actions = job.on_close(ok, message, cancelled=not ok and self._yielded)
            else:
                ok, message = await self._robot_goal(self.nav_client, self._home_goal(),
                                                     self.home_timeout_sec, '복귀')
                actions = job.on_home(ok, message)

    async def _inner(self, goal_handle) -> tuple:
        """요청을 그대로 isaac_bridge 에 넘기고 결과를 기다린다. 반환: (성공, 코드, 설명, 최종 L 또는 None)."""
        if not await self._server_ready(self.inner):
            return False, 'ISAAC_OFFLINE', 'isaac_bridge 시설 서버 없음', None
        request = goal_handle.request
        goal = FacilityOperation.Goal(command=request.command, operation=request.operation,
                                      station_id=request.station_id, tank_id=request.tank_id,
                                      target_l=request.target_l)
        sent = await self._wait(self.inner.send_goal_async(
            goal, feedback_callback=lambda fb: goal_handle.publish_feedback(fb.feedback)), self.server_wait_sec)
        if sent is None or not sent.result().accepted:
            return False, 'ISAAC_REJECTED', 'isaac_bridge 가 받지 않음', None
        handle = sent.result()
        result_future = handle.get_result_async()
        deadline = monotonic() + self.fill_timeout_sec
        while not result_future.done():
            if goal_handle.is_cancel_requested or monotonic() >= deadline:
                handle.cancel_goal_async()
                deadline = float('inf')       # 한 번만 취소하고 취소 결과를 기다린다 (isaac_bridge 가 기한을 둔다)
            await self._wait(result_future, POLL_SEC)
        result = result_future.result().result
        volume = float(result.final_volume_l) if isfinite(result.final_volume_l) else None
        return bool(result.success), result.failure_code, result.message, volume

    def _finish(self, goal_handle, ok: bool, code: str, message: str, volume: Optional[float]):
        result = FacilityOperation.Result(success=ok and not goal_handle.is_cancel_requested,
                                          failure_code='' if ok else code, message=message,
                                          final_volume_l=float('nan') if volume is None else volume)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        request = goal_handle.request
        text = (f'[station={request.station_id}][tank={request.tank_id}] 시설 동작 {request.operation} '
                f'{"성공" if result.success else "실패"} {code} {message}')
        # rclpy 는 한 줄에서 로그 수준이 바뀌면 ValueError 를 낸다. 호출하는 줄을 나눈다
        if result.success:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        return result

    # ---- 지시 실행 ----------------------------------------------------------------------------------------------
    @staticmethod
    def _valve_goal(tank_id: str) -> CloseValve.Goal:
        return CloseValve.Goal(valve_id=top_valve_id(tank_id), navigate=True)

    def _home_goal(self) -> NavigateToPose.Goal:
        pose = PoseStamped()
        pose.header.frame_id = self.home_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = self.home[0], self.home[1]
        pose.pose.orientation.z, pose.pose.orientation.w = sin(self.home[2] / 2), cos(self.home[2] / 2)
        return NavigateToPose.Goal(pose=pose)

    def _notice(self, text: str) -> None:
        if '실패' in text or '열림' in text:
            self.get_logger().error(text)
        else:
            self.get_logger().warn(text)
        self.notice_pub.publish(String(data=text))

    def _cutoff_all(self, command, label: str) -> None:
        if not self.cutoff_client.service_is_ready():
            self.get_logger().error(f'{label} 공급 차단 서비스 없음. 현장에서 공급을 멈춰야 함')
            return
        for station in STATIONS:
            future = self.cutoff_client.call_async(CutoffSupply.Request(
                command=command, station_id=station, reason='위 밸브를 잠그지 못함'))
            future.add_done_callback(lambda f, station=station: self._log_call(f, f'{label} {station} 공급 차단'))

    def _stop_manager(self, label: str) -> None:
        if not self.stop_client.service_is_ready():
            self.get_logger().error(f'{label} 매니저 정지 서비스 없음')
            return
        future = self.stop_client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self._log_call(f, f'{label} 매니저 정지'))

    def _log_call(self, future, label: str) -> None:
        try:
            reply = future.result()
        except Exception as error:      # 서비스 호출 실패 종류가 많다. 남기고 계속한다
            self.get_logger().error(f'{label} 실패: {error}')
            return
        ok = getattr(reply, 'accepted', getattr(reply, 'success', False))
        text = f'{label}: {ok} {reply.message}'
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)

    def stop_safely(self) -> None:
        """종료 때: 진행 중인 로봇 동작을 취소한다. 위 밸브가 열린 탱크가 있으면 알린다."""
        if self._robot_handle is not None:
            self._robot_handle.cancel_goal_async()
        if self.open_valves:
            self.get_logger().error(f'종료: 위 밸브가 열린 채인 탱크 {sorted(self.open_valves)}. 현장 확인')


def main(args=None) -> int:
    """노드를 실행한다."""
    return run_node(FillValveCoordinatorNode, args=args)


if __name__ == '__main__':
    raise SystemExit(main())
