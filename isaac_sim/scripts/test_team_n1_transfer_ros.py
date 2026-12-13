"""실제 ROS Task와 브리지로 오프라인 N_1 → A 단건을 검증한다."""

import json
from time import monotonic

import pytest


def test_team_n1_trial_uses_ros_and_stops_after_withdrawal():
    """팀 좌표, 여덟 단계 순서, 하역 후 추가 배정 금지를 확인한다."""
    rclpy = pytest.importorskip('rclpy')
    actions = pytest.importorskip('solvent_interfaces.action')
    if not hasattr(actions, 'ForkliftStep'):
        pytest.skip('생성된 지게차 메시지가 필요합니다.')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.time import Time
    from solvent.facility.isaac_bridge_node import IsaacBridgeNode
    from solvent.facility.isaac_transport import COMMAND_TOPIC, OBSERVATION_TOPIC
    from solvent.task_manager.normal_scheduler import TANK_ORDER
    from solvent.task_manager.task_manager_node import TaskManagerNode
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true',
                     '-p', 'n1_delivery_trial:=true', '-p', 'run_id:=team-n1'], domain_id=89)
    task, bridge = TaskManagerNode(), IsaacBridgeNode()
    isaac = rclpy.create_node('test_team_transfer')
    executor = SingleThreadedExecutor()
    for node in (task, bridge, isaac):
        executor.add_node(node)
    observations = isaac.create_publisher(String, OBSERVATION_TOPIC, 10)
    steps = []
    location, phase = 'N_1', 1

    def on_command(msg):
        nonlocal location, phase
        packet = json.loads(msg.data)
        if packet['kind'] == 'forklift':
            steps.append((packet['action'], packet['target'], packet['x_m'], packet['y_m']))
            assert packet['frame_id'] == 'isaac_usd_world'
            if packet['action'] == 'lift':
                location, phase = 'carrier', 2
            elif packet['action'] == 'lower':
                location, phase = 'A', 3
            observations.publish(String(data=json.dumps({
                'kind': 'result', 'request_id': packet['request_id'], 'success': True,
            })))
        assert packet['kind'] != 'facility', packet

    subscription = isaac.create_subscription(String, COMMAND_TOPIC, on_command, 10)
    start = isaac.create_client(Trigger, '/task_manager/start')
    current_time = 1.
    ticks = 0

    def pump():
        nonlocal current_time, ticks
        ticks += 1
        current_time += .025
        task.get_clock().set_ros_time_override(Time(seconds=current_time))
        if ticks % 4 == 0:
            observations.publish(String(data=json.dumps({
                'kind': 'state', 'stamp_sec': current_time, 'frame_id': 'isaac_usd_world',
                'trial_master_inactive': True,
                'stations': [{'station_id': site, 'stamp_sec': current_time,
                              'supply_flow': 1, 'pipe_state': 1} for site in ('A', 'B')],
                'tanks': [{'tank_id': key, 'location': location if key == 'N_1' else key,
                           'phase': phase if key == 'N_1' else 1, 'volume_l': 0.}
                          for key in TANK_ORDER],
                'lift': {'motion': 1, 'forks': 2 if phase == 2 else 1,
                         'load_tank_id': 'N_1' if phase == 2 else ''},
            })))
        for _ in range(14):
            executor.spin_once(timeout_sec=.001)

    def wait_until(condition):
        deadline = monotonic() + 12.
        while not condition():
            assert monotonic() < deadline, (steps, task.core.status(current_time))
            pump()

    try:
        wait_until(lambda: task.core is not None and len(task.core.stations) == 2
                   and task.core.world.snapshot(current_time, 1.) is not None
                   and task.core.supervisor.dispatch_allowed(current_time))
        future = start.call_async(Trigger.Request())
        wait_until(future.done)
        assert future.result().success, future.result().message
        wait_until(lambda: task.core.controller.state.name == 'COMPLETED')
        for _ in range(40):
            pump()
        assert steps == [
            ('drive', 'N_1', 3.1, 6.), ('align_pickup', 'N_1', 3.1, 6.),
            ('insert_forks', 'N_1', 3.1, 6.), ('lift', 'N_1', 3.1, 6.),
            ('drive', 'A', 10.4, 6.), ('align_dropoff', 'A', 10.4, 6.),
            ('lower', 'A', 10.4, 6.), ('withdraw_forks', 'A', 10.4, 6.),
        ]
    finally:
        isaac.destroy_subscription(subscription)
        executor.shutdown()
        for node in (isaac, bridge, task):
            node.destroy_node()
        rclpy.try_shutdown()
