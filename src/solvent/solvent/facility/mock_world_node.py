"""
mock_world_node: Isaac 없이 ROS 통합을 확인하기 위한 Mock 시설·로봇 노드 (시험 전용).

MockWorld(순수 Python)를 ROS로 감싼다. task_manager_node는 상대가 Isaac인지 Mock인지
모른다. 실제 밸브·로봇을 움직이지 않는다.

발행
  /facility/station_state (StationState), /facility/tank_state (TankState)
  /master/status, /lift/status (RobotStatus)
  /leak_event (std_msgs/String JSON): inject_leak 서비스 호출 시 CV 대신 발행
서비스 (제공)
  /facility/cutoff_supply (CutoffSupply)
  /mock_world/inject_leak (std_srvs/Trigger): 유출 1건 발생
  /facility/reset (std_srvs/Trigger): 초기 조건으로 복원 (기다리던 액션은 실패로 끝남)
액션 (제공)
  /facility/operation (FacilityOperation), /lift/step (ForkliftStep),
  /amr_control/close_valve (CloseValve)
구독
  /task_manager/safety_actions (SafetyAction): 정지·포크 하강·청소 요청
  /task_manager/safety_status (SafetyStatus): auto_respond일 때 누출원·툴 보고 시점 판단
서비스 (호출)
  /task_manager/leak_report (LeakReport): 청소 결과, (auto_respond) 누출원 해결·툴 준비
파라미터
  time_scale (가상 시간 배속), publish_period_sec, spill_x_m, spill_y_m,
  auto_respond (로봇 담당 보고를 흉내 낼지), goal_timeout_sec (액션 최대 대기)

안전(시험용)
  - 액션은 goal_timeout_sec 안에 끝나지 않으면 실패로 끝낸다(무한 대기 금지).
  - 정지 요청을 받으면 진행 중인 지게차 단계를 실패로 끝낸다.
"""

import json
import threading
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from solvent_interfaces.action import CloseValve, FacilityOperation, ForkliftStep
from solvent_interfaces.msg import (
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

from .mock_world import MockWorld, Result
from ..task_manager import ros_names as names
from ..task_manager.command_contract import CommandKey
from ..task_manager.forklift_adapter import ForkliftStep as CoreStep, SlotLocation
from ..task_manager.normal_scheduler import TankPhase
from ..task_manager.safety_supervisor import ActionKind, SafetyAction
from ..task_manager.task_manager_core import (
    CancelCommand,
    CloseValveCommand,
    command_id,
    CutoffCommand,
    FacilityCommand,
    FacilityOp,
    FORKLIFT_ID,
    ForkliftCommand,
    MASTER_ROBOT_ID,
    SafetyRequest,
)
from ..vision.spill_tracker import AreaVerdict, Box

_PHASES = {
    TankPhase.EMPTY: TankState.PHASE_EMPTY, TankPhase.IN_TRANSIT: TankState.PHASE_IN_TRANSIT,
    TankPhase.PLACED: TankState.PHASE_PLACED, TankPhase.FULL: TankState.PHASE_FULL,
    TankPhase.DISCONNECTED: TankState.PHASE_DISCONNECTED,
    TankPhase.RETURNED: TankState.PHASE_RETURNED,
}
_VERDICTS = {AreaVerdict.CLEAN: LeakReport.Request.VERDICT_CLEAN,
             AreaVerdict.REMAIN: LeakReport.Request.VERDICT_REMAIN}
NAN = float('nan')


def _key(msg) -> CommandKey:
    return CommandKey(msg.run_id, msg.task_id, msg.command_id)


# 목표 취소 요청을 확인하는 주기(s). 짧을수록 취소 반응이 빠르다.
CANCEL_POLL_SEC = 0.05


class MockWorldNode(Node):
    """MockWorld를 ROS 2 인터페이스로 노출한다."""

    def __init__(self) -> None:
        super().__init__('mock_world')
        self.time_scale = float(self.declare_parameter('time_scale', 5.0).value)
        period = float(self.declare_parameter('publish_period_sec', 0.1).value)
        self.spill_x = float(self.declare_parameter('spill_x_m', 10.8).value)
        self.spill_y = float(self.declare_parameter('spill_y_m', 5.15).value)
        self.auto_respond = bool(self.declare_parameter('auto_respond', True).value)
        self.goal_timeout = float(self.declare_parameter('goal_timeout_sec', 120.0).value)
        if self.time_scale <= 0 or period <= 0 or self.goal_timeout <= 0:
            raise ValueError('time_scale, publish_period_sec, goal_timeout_sec는 양수여야 합니다.')
        self.period = period
        self.world = MockWorld()
        self.lock = threading.Lock()
        self.waiters: dict[object, tuple[threading.Event, list[bool]]] = {}
        self.responded: set[tuple[str, str]] = set()
        self.leak_count = 0
        group = ReentrantCallbackGroup()

        self.station_pub = self.create_publisher(StationState, names.STATION_STATE_TOPIC, 10)
        self.tank_pub = self.create_publisher(TankState, names.TANK_STATE_TOPIC, 20)
        self.robot_pubs = {
            MASTER_ROBOT_ID: self.create_publisher(RobotStatus, names.MASTER_STATUS_TOPIC, 10),
            FORKLIFT_ID: self.create_publisher(RobotStatus, names.LIFT_STATUS_TOPIC, 10)}
        self.leak_pub = self.create_publisher(String, names.LEAK_EVENT_TOPIC, 10)
        self.create_service(CutoffSupply, names.CUTOFF_SUPPLY_SERVICE, self._on_cutoff,
                            callback_group=group)
        self.create_service(Trigger, names.MOCK_INJECT_LEAK_SERVICE, self._on_inject,
                            callback_group=group)
        self.create_service(Trigger, names.FACILITY_RESET_SERVICE, self._on_reset,
                            callback_group=group)
        # 실제 장치처럼 취소를 받는다. 취소된 목표는 중단(실패) 결과로 끝난다.
        for action, topic, execute in (
                (FacilityOperation, names.FACILITY_OPERATION_ACTION, self._execute_facility),
                (ForkliftStep, names.FORKLIFT_STEP_ACTION, self._execute_forklift),
                (CloseValve, names.CLOSE_VALVE_ACTION, self._execute_valve)):
            ActionServer(self, action, topic, execute, callback_group=group,
                         cancel_callback=lambda _request: CancelResponse.ACCEPT)
        self.create_subscription(SafetyActionMsg, names.SAFETY_ACTION_TOPIC,
                                 self._on_safety_action, 20, callback_group=group)
        self.create_subscription(SafetyStatus, names.SAFETY_STATUS_TOPIC, self._on_status, 10,
                                 callback_group=group)
        self.report_client = self.create_client(LeakReport, names.TASK_LEAK_REPORT_SERVICE,
                                                callback_group=group)
        self.create_timer(period, self._step, callback_group=group)
        self.get_logger().info(f'Mock 세계 시작 (time_scale={self.time_scale})')

    # ---- 명령 수신 ------------------------------------------------------------
    def _apply(self, command, wait_key: Optional[object] = None, goal_handle=None) -> bool:
        """
        명령을 MockWorld에 넣고, wait_key가 있으면 결과가 나올 때까지 기다린다.

        기다리는 동안 목표 취소가 요청되면 MockWorld에 취소를 넣어 중단 결과로 끝낸다.
        """
        event, box = threading.Event(), []
        with self.lock:
            if wait_key is not None:
                self.waiters[wait_key] = (event, box)
            immediate = self.world.apply(command)
            if immediate is not None:
                self._dispatch(immediate)
        if wait_key is None:
            return True
        waited, cancelled = 0.0, False
        while not event.wait(CANCEL_POLL_SEC):
            waited += CANCEL_POLL_SEC
            if goal_handle is not None and goal_handle.is_cancel_requested and not cancelled:
                cancelled = True
                with self.lock:
                    aborted = self.world.apply(CancelCommand(command_id(command), '목표 취소'))
                    if aborted is not None:
                        self._dispatch(aborted)
            if waited >= self.goal_timeout:
                with self.lock:
                    self.waiters.pop(wait_key, None)
                self.get_logger().warn(f'[{wait_key}] 시간 초과, 실패로 종료')
                return False
        return box[0]

    def _on_reset(self, request, response):
        with self.lock:
            self.world.reset()
            self.responded.clear()
            # 초기화로 사라진 동작을 기다리던 액션은 실패로 끝낸다.
            for event, box in self.waiters.values():
                box.append(False)
                event.set()
            self.waiters.clear()
        self.get_logger().info('초기 조건으로 복원')
        response.success, response.message = True, '초기 조건으로 복원했습니다.'
        return response

    def _on_cutoff(self, request, response):
        self._apply(CutoffCommand(_key(request.command), request.station_id, request.reason))
        response.accepted, response.message = True, '차단 요청 접수 (정지는 상태 토픽으로 확인)'
        return response

    def _execute_facility(self, goal_handle):
        g = goal_handle.request
        try:
            operation = FacilityOp(g.operation)
        except ValueError:
            return self._finish(goal_handle, FacilityOperation.Result(
                success=False, failure_code='INVALID_OPERATION',
                message='지원하지 않는 시설 동작입니다.', final_volume_l=NAN))
        key = _key(g.command)
        ok = self._apply(FacilityCommand(key, operation, g.station_id, g.tank_id,
                                         g.target_l), key, goal_handle)
        with self.lock:
            volume = self.world.facility.query_tank(g.tank_id).volume_l if g.tank_id else NAN
        return self._finish(goal_handle, FacilityOperation.Result(
            success=ok, failure_code='' if ok else 'FAILED', final_volume_l=volume))

    def _execute_forklift(self, goal_handle):
        g = goal_handle.request
        key = _key(g.step)
        root = CommandKey(key.run_id, key.task_id, key.command_id.split('/')[0])
        location = SlotLocation(g.target, '', g.target_pose.header.frame_id,
                                g.target_pose.pose.position.x, g.target_pose.pose.position.y,
                                0.0)
        ok = self._apply(ForkliftCommand(CoreStep(root, g.action, g.target, key, location)), key,
                         goal_handle)
        return self._finish(goal_handle, ForkliftStep.Result(
            success=ok, failure_code='' if ok else 'FAILED'))

    def _execute_valve(self, goal_handle):
        g = goal_handle.request
        with self.lock:
            incident = self.current_incident
        wait_key = ('valve', incident)
        ok = self._apply(CloseValveCommand(incident, g.valve_id, ''), wait_key, goal_handle)
        return self._finish(goal_handle, CloseValve.Result(
            success=ok, message='Mock 밸브 잠금', valve_id=g.valve_id,
            valve_angle_rad=1.5708 if ok else NAN))

    @staticmethod
    def _finish(goal_handle, result):
        if result.success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _on_safety_action(self, msg: SafetyActionMsg) -> None:
        try:
            kind = ActionKind(msg.kind)
        except ValueError:
            return
        regions = tuple(Box(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in msg.regions)
        if kind is ActionKind.CUTOFF_SUPPLY:
            return  # 공급 차단은 서비스로 받는다.
        self._apply(SafetyRequest(SafetyAction(msg.action_id, kind, msg.target, msg.reason),
                                  msg.incident_id, regions))

    # ---- 유출·자동 응답 -------------------------------------------------------
    current_incident = ''

    def _on_inject(self, request, response):
        self.leak_count += 1
        event_id = f'mock-leak-{self.leak_count}'
        self.leak_pub.publish(String(data=json.dumps({
            'event_id': event_id, 'zone': 'floor', 'stage': 'detected', 'source': 'cctv_ne',
            'x': self.spill_x, 'y': self.spill_y})))
        response.success, response.message = True, f'{event_id} 발행'
        return response

    def _on_status(self, msg: SafetyStatus) -> None:
        with self.lock:
            self.current_incident = msg.incident_id
        if not self.auto_respond or not msg.incident_id:
            return
        kinds = {'INSPECT_SOURCE': LeakReport.Request.KIND_SOURCE_RESOLVED,
                 'AWAIT_TOOL': LeakReport.Request.KIND_TOOL_READY}
        kind = kinds.get(msg.leak_phase)
        marker = (msg.incident_id, msg.leak_phase)
        if kind is not None and marker not in self.responded:
            self.responded.add(marker)
            self._report(LeakReport.Request(kind=kind, incident_id=msg.incident_id), marker)

    def _report(self, request, marker: Optional[tuple[str, str]] = None) -> None:
        """보고한다. 받지 않은 보고(accepted=False)는 marker를 지워 다음 상태 수신 때 다시 보낸다."""
        if not self.report_client.service_is_ready():
            self.get_logger().warn('leak_report 서비스 없음')
            self.responded.discard(marker)
            return
        request.header.stamp = self.get_clock().now().to_msg()
        request.header.frame_id = request.header.frame_id or 'map'

        def on_response(future) -> None:
            response = future.result() if future.exception() is None else None
            if response is None or not response.accepted:
                self.get_logger().info(
                    f'보고 거절, 다시 보냄: {response.message if response else "응답 없음"}',
                    throttle_duration_sec=2.0)
                self.responded.discard(marker)

        self.report_client.call_async(request).add_done_callback(on_response)

    # ---- 주기 처리 ------------------------------------------------------------
    def _step(self) -> None:
        with self.lock:
            for result in self.world.advance(self.period * self.time_scale):
                self._dispatch(result)
            stations, tanks, robots = (self.world.stations(), self.world.tanks(),
                                       self.world.robots())
        stamp = self.get_clock().now().to_msg()
        for s in stations:
            msg = StationState(
                station_id=s.station_id, tank_id=s.tank_id,
                supply_flow=StationState.FLOW_FLOWING if s.supply_flowing
                else StationState.FLOW_STOPPED,
                pipe_state=StationState.PIPE_CONNECTED if s.pipe_connected
                else StationState.PIPE_DISCONNECTED,
                volume_l=NAN if s.volume_l is None else float(s.volume_l),
                remaining_fill_sec=NAN)
            msg.header.stamp = stamp
            self.station_pub.publish(msg)
        for t in tanks:
            msg = TankState(tank_id=t.tank_id, location=t.location, phase=_PHASES[t.phase],
                            volume_l=float(t.volume_l), mass_kg=float(t.mass_kg))
            msg.header.stamp = stamp
            self.tank_pub.publish(msg)
        for r in robots:
            msg = RobotStatus(
                robot_id=r.robot_id, load_tank_id=r.load_tank_id,
                motion=RobotStatus.MOTION_STOPPED if r.stopped else RobotStatus.MOTION_MOVING,
                forks=RobotStatus.FORKS_UNKNOWN if r.forks_raised is None
                else RobotStatus.FORKS_RAISED if r.forks_raised else RobotStatus.FORKS_LOWERED)
            msg.header.stamp = stamp
            self.robot_pubs[r.robot_id].publish(msg)

    def _dispatch(self, result: Result) -> None:
        """결과를 기다리는 액션에 넘기거나, 청소 결과를 Task Manager에 보고한다(lock 보유 중)."""
        if result.kind == 'clean':
            request = LeakReport.Request(
                kind=LeakReport.Request.KIND_CLEAN_RESULT, incident_id=result.incident_id,
                attempt=result.attempt,
                verdict=_VERDICTS.get(result.verdict, LeakReport.Request.VERDICT_UNKNOWN))
            request.remaining = [SpillRegion(x_min_m=b.x_min_m, y_min_m=b.y_min_m,
                                             x_max_m=b.x_max_m, y_max_m=b.y_max_m)
                                 for b in result.remaining]
            self._report(request)
            return
        wait_key = ('valve', result.incident_id) if result.kind == 'close_valve' else result.key
        waiter = self.waiters.pop(wait_key, None)
        if waiter is not None:
            waiter[1].append(result.success)
            waiter[0].set()


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MockWorldNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
