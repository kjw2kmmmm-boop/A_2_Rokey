"""
leak_scenario_node: 시험용 누출을 만든다. 프론트엔드에서 고른 탱크를 바닥 위치로 바꿔 시뮬레이터에 전달한다.

누출 감지·대응은 하지 않는다. 시뮬레이터 바닥에 생긴 누출을 CCTV(leak_detector)가 찾아야 대응이 시작된다.

서비스
  /leak_scenario/inject (solvent_interfaces/srv/InjectLeak): 고른 탱크 앞에 누출 만들기. 한 번에 하나
  /leak_scenario/clear (std_srvs/Trigger): 만든 누출 치우기
발행
  /leak_scenario/state (std_msgs/String JSON): 고를 수 있는 탱크, 지름 범위, 시뮬레이터 연결, 지금 누출
  /sim/leak_command (std_msgs/String JSON): 시뮬레이터에 보내는 요청 {id, action, x, y, diameter_m}
구독
  /sim/leak_state (std_msgs/String JSON): 시뮬레이터 상태
    {reply_id, success, message, active, leaking, x, y, diameter_m}
파라미터: config/leak_scenario.yaml
"""
import math
import time
from typing import Optional
from uuid import uuid4

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from solvent.common.constants import (
    LEAK_CLEAR_SERVICE, LEAK_INJECT_SERVICE, LEAK_SCENARIO_STATE_TOPIC, SIM_LEAK_COMMAND_TOPIC,
    SIM_LEAK_STATE_TOPIC,
)
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import parse_json_string, require_positive, to_json_string
from solvent.common.watchdog import FreshnessWatch
from solvent_interfaces.srv import InjectLeak
from std_msgs.msg import String
from std_srvs.srv import Trigger

EXPIRE_PERIOD_SEC = 0.1


def build_tanks(ids: list, names: list, xs: list, ys: list) -> dict:
    """파라미터 목록 4개 → {탱크 ID: {id, name, x, y}}. 길이가 다르거나 ID 가 겹치면 ValueError."""
    if not ids or len({len(ids), len(names), len(xs), len(ys)}) != 1 or len(set(ids)) != len(ids):
        raise ValueError('tank_ids, tank_names, spill_x_m, spill_y_m 는 길이가 같고 ID 가 달라야 합니다')
    if not all(math.isfinite(float(v)) for v in [*xs, *ys]):
        raise ValueError('spill_x_m, spill_y_m 는 유한한 숫자여야 합니다')
    return {str(tank_id): {'id': str(tank_id), 'name': str(name), 'x': float(x), 'y': float(y)}
            for tank_id, name, x, y in zip(ids, names, xs, ys)}


class LeakScenarioNode(Node):
    """탱크 선택 → 시뮬레이터 누출."""

    def __init__(self) -> None:
        """값이 잘못되면 ValueError (시작하지 않음)."""
        super().__init__('leak_scenario')
        declare = self.declare_parameter
        self.tanks = build_tanks(
            list(declare('tank_ids', ['N_1']).value), list(declare('tank_names', ['북쪽 1번']).value),
            list(declare('spill_x_m', [3.1]).value), list(declare('spill_y_m', [5.15]).value))
        self.limits = {name: self._positive(f'{name}_diameter_m', default)
                       for name, default in (('min', 0.10), ('default', 0.30), ('max', 0.45))}
        if not self.limits['min'] <= self.limits['default'] <= self.limits['max']:
            raise ValueError('min ≤ default ≤ max_diameter_m 이어야 합니다')
        self.fixed_puddle_length = self._positive('fixed_puddle_length_m', 0.50)
        if not 0.10 <= self.fixed_puddle_length <= 1.0:
            raise ValueError('fixed_puddle_length_m 은 0.10~1.00 m 범위여야 합니다')
        self.reply_timeout = self._positive('reply_timeout_sec', 4.0)
        self.sim_watch = FreshnessWatch(self._positive('sim_timeout_sec', 3.0))
        self.sim_state: dict = {}
        self.tank_id = ''
        self.pending: dict = {}            # 요청 ID → (Future, 마감 monotonic s)
        group = ReentrantCallbackGroup()
        steady = Clock(clock_type=ClockType.STEADY_TIME)   # 시뮬레이션이 멈춰도 응답한다
        self.command_pub = self.create_publisher(String, SIM_LEAK_COMMAND_TOPIC, 10)
        self.state_pub = self.create_publisher(String, LEAK_SCENARIO_STATE_TOPIC, 10)
        self.create_subscription(String, SIM_LEAK_STATE_TOPIC, self._on_sim_state, 10,
                                 callback_group=group)
        self.create_service(InjectLeak, LEAK_INJECT_SERVICE, self._on_inject, callback_group=group)
        self.create_service(Trigger, LEAK_CLEAR_SERVICE, self._on_clear, callback_group=group)
        self.create_timer(self._positive('publish_period_sec', 1.0), self._publish_state,
                          callback_group=group, clock=steady)
        self.create_timer(EXPIRE_PERIOD_SEC, self._expire, callback_group=group, clock=steady)
        self.get_logger().info(f'누출 시험 준비: 탱크 {", ".join(self.tanks)}')

    def _positive(self, name: str, default: float) -> float:
        return require_positive(name, self.declare_parameter(name, default).value)

    @property
    def connected(self) -> bool:
        """시뮬레이터 상태가 들어오고 있는지."""
        return self.sim_watch.is_fresh(time.monotonic())

    def _on_sim_state(self, msg: String) -> None:
        data = parse_json_string(msg)
        if data is None:
            self.get_logger().warn('시뮬레이터 누출 상태 형식 오류', throttle_duration_sec=5.0)
            return
        self.sim_state = data
        self.sim_watch.mark(time.monotonic())
        waiting = self.pending.pop(data.get('reply_id'), None)
        if waiting is not None:
            waiting[0].set_result((bool(data.get('success')), str(data.get('message', ''))))
            self._publish_state()

    def _expire(self) -> None:
        for request_id, (future, deadline) in tuple(self.pending.items()):
            if time.monotonic() > deadline:
                del self.pending[request_id]
                future.set_result((False, '시뮬레이터가 응답하지 않습니다 (시간 초과)'))

    async def _request(self, action: str, **values) -> tuple:
        """시뮬레이터에 요청하고 (성공, 설명) 을 기다린다."""
        if not self.connected:
            return False, ('시뮬레이터가 연결되지 않았습니다 '
                           '(Isaac 에서 isaac_sim/scripts/leak_scenario.py 실행 확인)')
        request_id = uuid4().hex
        future = Future(executor=self.executor)
        self.pending[request_id] = (future, time.monotonic() + self.reply_timeout)
        self.command_pub.publish(to_json_string({'id': request_id, 'action': action, **values}))
        return await future

    def _inject_problem(self, tank: Optional[dict], request: InjectLeak.Request) -> str:
        if tank is None:
            return f'모르는 탱크입니다: {request.tank_id}'
        if request.severity not in ('', 'Weak', 'Medium', 'Strong', 'Instant'):
            return f'모르는 누출 시험 속도: {request.severity}'
        low, high = self.limits['min'], self.limits['max']
        if request.diameter_m and not low <= request.diameter_m <= high:
            return f'지름은 {low:.2f}~{high:.2f} m 이어야 합니다: {request.diameter_m:.2f}'
        if self.connected and self.sim_state.get('active'):
            return '이미 누출이 있습니다. 먼저 치우세요'
        return ''

    async def _on_inject(self, request: InjectLeak.Request, response: InjectLeak.Response):
        tank = self.tanks.get(request.tank_id)
        response.message = self._inject_problem(tank, request)
        if not response.message:
            diameter = request.diameter_m or self.limits['default']
            response.success, text = await self._request(
                'spawn', x=tank['x'], y=tank['y'], diameter_m=diameter, tank_id=request.tank_id,
                severity=request.severity, fixed_puddle_length_m=self.fixed_puddle_length)
            response.x_m, response.y_m = tank['x'], tank['y']
            response.message = (f'{tank["name"]} 앞 누출 시험 요청 접수'
                                if response.success else text)
            if response.success:
                self.tank_id = request.tank_id
        self.get_logger().info(f'[tank={request.tank_id}] 누출 만들기: {response.message}')
        return response

    async def _on_clear(self, _request, response: Trigger.Response):
        response.success, text = await self._request('clear')
        response.message = '누출을 치웠습니다' if response.success else text
        self.get_logger().info(f'누출 치우기: {response.message}')
        return response

    def _publish_state(self) -> None:
        state, active = self.sim_state, None
        if self.connected and state.get('active'):
            active = {'tank_id': self.tank_id, 'leaking': bool(state.get('leaking')),
                      'x': state.get('x'), 'y': state.get('y'),
                      'diameter_m': state.get('diameter_m'), 'valve_id': state.get('valve_id'),
                      'waiting_for_valve': state.get('waiting_for_valve', False),
                      'target_reached': state.get('target_reached', False),
                      'stop_reason': state.get('stop_reason', '')}
        self.state_pub.publish(to_json_string({
            'connected': self.connected, 'tanks': list(self.tanks.values()),
            'diameter': self.limits, 'fixed_puddle_length_m': self.fixed_puddle_length,
            'active': active}))


def main(args=None) -> int:
    """노드를 실행한다. 서비스가 시뮬레이터 응답을 기다리는 동안에도 다른 콜백이 돈다."""
    return run_node(LeakScenarioNode, args=args, executor=SingleThreadedExecutor)


if __name__ == '__main__':
    raise SystemExit(main())
