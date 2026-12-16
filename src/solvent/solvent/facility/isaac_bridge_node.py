"""Task의 타입 있는 인터페이스를 Isaac의 표준 String 전송에 연결한다."""

import json
from math import isfinite
from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from solvent_interfaces.action import FacilityOperation, ForkliftStep
from solvent_interfaces.msg import RobotStatus, SafetyAction, StationState, TankState
from solvent_interfaces.srv import CutoffSupply
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .isaac_transport import COMMAND_TOPIC, OBSERVATION_TOPIC, TRAFFIC_QOS_DEPTH
from ..task_manager import ros_names as names
from ..task_manager.task_manager_core import FORKLIFT_ID, MASTER_ROBOT_ID


def _key(command) -> dict[str, str]:
    return {name: getattr(command, name) for name in ('run_id', 'task_id', 'command_id')}


class IsaacBridgeNode(Node):
    """실제 Isaac 관측만 기존 Task 상태 토픽에 발행한다."""

    def __init__(self) -> None:
        super().__init__('isaac_bridge')
        self._timeout = self.declare_parameter('goal_timeout_sec', 120.0).value
        self._max_age = self.declare_parameter('link_timeout_sec', 1.0).value
        if any(not isfinite(value) or value <= 0 for value in (self._timeout, self._max_age)):
            raise ValueError('Isaac 연결 기한은 양의 유한값이어야 합니다.')
        self._last_observation = None
        self._pending = {}
        self._feedback_stamps: dict[str, float] = {}
        self._command = self.create_publisher(String, COMMAND_TOPIC, TRAFFIC_QOS_DEPTH)
        self._station = self.create_publisher(StationState, names.STATION_STATE_TOPIC, 10)
        self._tank = self.create_publisher(TankState, names.TANK_STATE_TOPIC, 20)
        self._lift = self.create_publisher(RobotStatus, names.LIFT_STATUS_TOPIC, 10)
        n1_trial = self.declare_parameter('n1_delivery_trial', False).value
        self._trial_master = (self.create_publisher(RobotStatus, names.MASTER_STATUS_TOPIC, 10)
                              if n1_trial else None)
        self.create_subscription(String, OBSERVATION_TOPIC, self._observe, TRAFFIC_QOS_DEPTH)
        self.create_subscription(SafetyAction, names.SAFETY_ACTION_TOPIC, self._safety, 20)
        group = ReentrantCallbackGroup()
        self.create_service(CutoffSupply, names.CUTOFF_SUPPLY_SERVICE, self._cutoff,
                            callback_group=group)
        self.create_service(Trigger, names.FACILITY_RESET_SERVICE, self._reset,
                            callback_group=group)
        self._servers = [
            ActionServer(self, action, topic, execute, callback_group=group,
                         cancel_callback=lambda goal: CancelResponse.ACCEPT)
            for action, topic, execute in (
                (FacilityOperation, names.FACILITY_OPERATION_ACTION, self._facility),
                (ForkliftStep, names.FORKLIFT_STEP_ACTION, self._forklift),
            )
        ]
        self.create_timer(0.05, self._expire, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.2, lambda: self._send('heartbeat'),
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _online(self) -> bool:
        return (self._last_observation is not None
                and monotonic() - self._last_observation <= self._max_age)

    def _send(self, kind: str, **fields) -> None:
        self._command.publish(String(data=json.dumps({'kind': kind, **fields}, allow_nan=False)))

    def _cutoff(self, request, response):
        response.accepted = self._online() and request.station_id in ('A', 'B')
        if response.accepted:
            self._send('cutoff', command=_key(request.command), station_id=request.station_id)
        response.message = '차단 요청 전송' if response.accepted else 'Isaac 시설 관측 없음'
        return response

    async def _reset(self, request, response):
        result = await self._request('reset', None, {})
        response.success = result['success']
        response.message = result.get('message', '')
        return response

    async def _facility(self, goal):
        request = goal.request
        if request.operation not in (
                FacilityOperation.Goal.OP_CONNECT, FacilityOperation.Goal.OP_DISCONNECT,
                FacilityOperation.Goal.OP_FILL):
            return self._finish(goal, FacilityOperation.Result(final_volume_l=float('nan')), {
                'success': False, 'failure_code': 'INVALID_OPERATION',
                'message': '지원하지 않는 시설 동작입니다.',
            })
        target_l = request.target_l if isfinite(request.target_l) else None
        data = await self._request('facility', goal, {
            'command': _key(request.command), 'operation': request.operation,
            'station_id': request.station_id, 'tank_id': request.tank_id, 'target_l': target_l,
        })
        result = FacilityOperation.Result(final_volume_l=_optional_float(data.get('volume_l')))
        return self._finish(goal, result, data)

    async def _forklift(self, goal):
        request = goal.request
        pose = request.target_pose.pose
        data = await self._request('forklift', goal, {
            'command': _key(request.step), 'action': request.action, 'target': request.target,
            'frame_id': request.target_pose.header.frame_id,
            'x_m': pose.position.x, 'y_m': pose.position.y, 'z_m': pose.position.z,
            'orientation_xyzw': [pose.orientation.x, pose.orientation.y,
                                 pose.orientation.z, pose.orientation.w],
        })
        return self._finish(goal, ForkliftStep.Result(), data)

    async def _request(self, kind: str, goal, fields: dict) -> dict:
        if not self._online():
            return {'success': False, 'failure_code': 'ISAAC_OFFLINE'}
        request_id = uuid4().hex
        future = Future(executor=self.executor)
        try:
            self._send(kind, request_id=request_id, **fields)
        except ValueError:
            return {'success': False, 'failure_code': 'INVALID_COMMAND'}
        self._pending[request_id] = (future, goal, monotonic() + self._timeout)
        return await future

    def _finish(self, goal, result, data: dict):
        result.success = data['success'] and not goal.is_cancel_requested
        result.failure_code = data.get('failure_code', '')
        result.message = data.get('message', '')
        if goal.is_cancel_requested:
            goal.canceled()
        elif result.success:
            goal.succeed()
        else:
            goal.abort()
        return result

    def _expire(self) -> None:
        for request_id, (future, goal, deadline) in tuple(self._pending.items()):
            cancelled = goal is not None and goal.is_cancel_requested
            if cancelled or monotonic() >= deadline or not self._online():
                self._send('cancel', request_id=request_id)
                del self._pending[request_id]
                self._feedback_stamps.pop(request_id, None)
                future.set_result({'success': False,
                                   'failure_code': 'CANCELLED' if cancelled else 'ISAAC_TIMEOUT'})

    def _safety(self, message: SafetyAction) -> None:
        if message.target == FORKLIFT_ID and message.kind in (
            message.KIND_SAFE_STOP_ROBOT, message.KIND_EMERGENCY_STOP_ROBOT,
            message.KIND_LOWER_FORKS,
        ):
            self._send('lift_safety', action_id=message.action_id, action=message.kind)

    def _observe(self, message: String) -> None:
        try:
            packet = json.loads(message.data)
            if packet['kind'] == 'result':
                self._receive_result(packet)
            elif packet['kind'] == 'facility_feedback':
                self._receive_facility_feedback(packet)
            elif packet['kind'] == 'state':
                self._publish_observed(packet)
                self._last_observation = monotonic()
        except (AttributeError, KeyError, TypeError, ValueError,
                OverflowError, AssertionError) as error:
            self.get_logger().warning(f'Isaac 관측 거부. {error}', throttle_duration_sec=5.0)

    def _receive_result(self, packet: dict) -> None:
        if type(packet['success']) is not bool:
            raise ValueError('Isaac 결과의 success 필드는 bool이어야 합니다.')
        for key in ('failure_code', 'message'):
            if not isinstance(packet.get(key, ''), str):
                raise ValueError(f'결과의 {key} 필드는 문자열이어야 합니다.')
        request_id = packet['request_id']
        pending = self._pending.pop(request_id, None)
        self._feedback_stamps.pop(request_id, None)
        if pending is not None:
            pending[0].set_result(packet)

    def _receive_facility_feedback(self, packet: dict) -> None:
        """활성 주입 목표와 일치하는 최신 관측만 Feedback으로 보낸다."""
        request_id = packet['request_id']
        pending = self._pending.get(request_id)
        if pending is None:
            return
        _, goal, deadline = pending
        if (goal is None or goal.is_cancel_requested or monotonic() >= deadline
                or not self._online()):
            return
        request = goal.request
        if (not isinstance(request, FacilityOperation.Goal)
                or request.operation != FacilityOperation.Goal.OP_FILL
                or packet['command'] != _key(request.command)
                or packet['station_id'] != request.station_id
                or packet['tank_id'] != request.tank_id):
            return
        stamp = _optional_float(packet['stamp_sec'])
        published = _optional_float(packet['published_sec'])
        volume_l = _optional_float(packet['volume_l'])
        if (not 0 <= published - stamp <= self._max_age or not stamp >= 0
                or not stamp > self._feedback_stamps.get(request_id, float('-inf'))
                or not volume_l >= 0):
            return
        goal.publish_feedback(FacilityOperation.Feedback(volume_l=volume_l))
        self._feedback_stamps[request_id] = stamp

    def _publish_observed(self, packet: dict) -> None:
        from rclpy.time import Time

        stamp = packet['stamp_sec']
        if type(stamp) not in (int, float) or not isfinite(stamp) or stamp < 0:
            raise ValueError('Isaac 시뮬레이션 관측 시각이 필요합니다.')
        stations = [StationState(station_id=row['station_id'], supply_flow=row['supply_flow'],
                                 pipe_state=row['pipe_state'], tank_id=row.get('tank_id', ''),
                                 volume_l=_optional_float(row.get('volume_l')),
                                 remaining_fill_sec=_optional_float(row.get('remaining_fill_sec')))
                    for row in packet['stations']]
        tanks = [TankState(tank_id=row['tank_id'], location=row['location'], phase=row['phase'],
                           volume_l=_optional_float(row.get('volume_l')),
                           mass_kg=_optional_float(row.get('mass_kg')))
                 for row in packet['tanks']]
        lift = packet.get('lift')
        messages = [(self._station, msg, row['stamp_sec'])
                    for msg, row in zip(stations, packet['stations'], strict=True)]
        messages += [(self._tank, msg, stamp) for msg in tanks]
        if lift is not None:
            messages.append((self._lift, RobotStatus(
                robot_id=FORKLIFT_ID, motion=lift['motion'], forks=lift['forks'],
                load_tank_id=lift.get('load_tank_id', ''),
            ), stamp))
        if self._trial_master is not None and packet.get('trial_master_inactive') is True:
            messages.append((self._trial_master, RobotStatus(
                robot_id=MASTER_ROBOT_ID, motion=RobotStatus.MOTION_STOPPED,
                forks=RobotStatus.FORKS_UNKNOWN,
            ), stamp))
        for _, _, observed_sec in messages:
            if (type(observed_sec) not in (int, float) or not isfinite(observed_sec)
                    or not 0 < observed_sec <= stamp):
                raise ValueError('Isaac 상태의 실제 관측 시각이 잘못됐습니다.')
        for publisher, output, observed_sec in messages:
            output.header.stamp = Time(seconds=observed_sec).to_msg()
            output.header.frame_id = packet.get('frame_id', '')
            publisher.publish(output)

    def stop_on_shutdown(self) -> None:
        """종료할 때 가능한 범위에서 Isaac 차단·지게차 정지를 요청한다."""
        self._send('stop_all')


def _optional_float(value: object) -> float:
    if type(value) in (int, float) and isfinite(value):
        return float(value)
    return float('nan')


def main() -> None:
    """Isaac 브리지를 직렬 ROS 실행기로 실행한다."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = IsaacBridgeNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.stop_on_shutdown()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
