"""시험 운영자 흉내: 시작 → (A 잠금 이동 시작 시) 유출 주입 → (청소 DONE 시) 복구 승인. 결과를 final.json 에."""
import json
import sys
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

out = sys.argv[1]
limit = float(sys.argv[2]) if len(sys.argv) > 2 else 400.0
rclpy.init()
node = rclpy.create_node('test_operator')
state = {'d': None}
node.create_subscription(String, '/demo_sequence/status', lambda m: state.update(d=json.loads(m.data)), 10)
from action_msgs.msg import GoalStatusArray  # noqa: E402
# A 잠금(첫 close_valve) 목표가 실행되기 시작한 순간을 바로 안다 (status 1 Hz 보다 빠름)
state['close_started'] = False
node.create_subscription(GoalStatusArray, '/amr_control/close_valve/_action/status',
                         lambda m: state.update(close_started=state['close_started'] or any(s.status == 2 for s in m.status_list)), 10)
log = []


def call(name: str) -> str:
    cli = node.create_client(Trigger, name)
    if not cli.wait_for_service(timeout_sec=5.0):
        return 'NO_SERVICE'
    fut = cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    r = fut.result()
    return f'{r.success} {r.message}' if r else 'TIMEOUT'


def inject(tank_id: str) -> str:
    from solvent_interfaces.srv import InjectLeak
    cli = node.create_client(InjectLeak, '/leak_scenario/inject')
    if not cli.wait_for_service(timeout_sec=5.0):
        return 'NO_SERVICE'
    fut = cli.call_async(InjectLeak.Request(tank_id=tank_id))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    r = fut.result()
    return f'{r.success} {r.message} ({r.x_m:.2f},{r.y_m:.2f})' if r else 'TIMEOUT'


t0 = time.monotonic()
log.append(('start', call('/demo_sequence/start')))
injected = approved = False
while time.monotonic() - t0 < limit:
    rclpy.spin_once(node, timeout_sec=0.2)
    d = state['d'] or {}
    ss = d.get('step_states', {})
    if not injected and state['close_started']:
        log.append((round(time.monotonic() - t0, 1), 'inject_leak S_3', inject('S_3')))
        injected = True
    if not approved and ss.get('X02_leak_response_done') == 'DONE':
        log.append((round(time.monotonic() - t0, 1), 'approve_recovery', call('/task_manager/approve_recovery')))
        approved = True
    if d.get('mode') in ('COMPLETED', 'HOLD'):
        break
json.dump({'elapsed_sec': round(time.monotonic() - t0, 1), 'operator_log': log, 'final': state['d']},
          open(out, 'w'), ensure_ascii=False, indent=1)
node.destroy_node()
rclpy.try_shutdown()
