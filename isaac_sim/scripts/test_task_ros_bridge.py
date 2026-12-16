"""Isaac 대역, ROS 브리지와 실제 Task 노드 사이 왕복을 검증한다."""

from time import monotonic
from types import SimpleNamespace

from isaac_sim.scripts.fill_supply_controller import SupplyObservation, SupplyState
from isaac_sim.scripts.forklift_task_driver import ForkliftTaskDriver
from isaac_sim.scripts.task_ros_bridge import IsaacTaskEndpoint, SceneStationPort
import pytest
from solvent.task_manager.safety_supervisor import StationObservation


def test_forklift_reports_measured_state_and_rejects_missing_step() -> None:
    """기존 주행기를 재사용하고, 미구현 포크 단계에 성공을 반환하지 않는다."""
    articulation = SimpleNamespace(get_dof_index=lambda name: 0,
                                   get_joint_positions=lambda: [-0.08])
    body = SimpleNamespace(get_linear_velocity=lambda: [0.25, 0, 0],
                           get_angular_velocity=lambda: [0, 0, 0])
    driver = SimpleNamespace(articulation=articulation, body=body,
                             follow=lambda route, done: done('ok'))
    adapter = ForkliftTaskDriver(
        driver, lambda command: ('진입 경유점',), read_loaded_tank=lambda: 'N_1',
        fork_lowered_m=-0.08, fork_tolerance_m=0.01,
        stop_linear_mps=0.02, stop_angular_radps=0.05,
    )
    assert adapter.observe() == {'motion': 2, 'forks': 1, 'load_tank_id': 'N_1'}
    results = []
    adapter.execute({'action': 'drive'}, lambda ok, reason: results.append(ok))
    assert results == [True]
    with pytest.raises(ValueError, match='lift'):
        adapter.execute({'action': 'lift'}, lambda ok, reason: results.append(ok))
    assert results == [True]


def test_isaac_endpoint_routes_observations_and_commands_through_ros() -> None:
    """차단·시설·지게차 명령과 상태 시각을 ROS에서 확인한다."""
    rclpy = pytest.importorskip('rclpy')
    actions = pytest.importorskip('solvent_interfaces.action')
    if not hasattr(actions, 'ForkliftStep'):
        pytest.skip('생성한 Isaac 시설·지게차 ROS 인터페이스가 필요합니다.')
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.time import Time
    from solvent.facility.isaac_bridge_node import IsaacBridgeNode
    from solvent.task_manager.task_manager_core import FORKLIFT_ID
    from solvent.task_manager.task_manager_node import TaskManagerNode
    from solvent_interfaces.action import FacilityOperation, ForkliftStep
    from solvent_interfaces.srv import CutoffSupply

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'], domain_id=88)
    task = TaskManagerNode()
    bridge = IsaacBridgeNode()
    isaac = rclpy.create_node('test_isaac_station')
    client = rclpy.create_node('test_isaac_client')
    executor = SingleThreadedExecutor()
    for node in (task, bridge, client):
        executor.add_node(node)
    port = SceneStationPort(task.run_id)
    world = SimpleNamespace(current_time=1.0)
    commands = []
    folded = set()
    supply = dict.fromkeys(('A', 'B'), SupplyState.FLOWING)
    volumes = dict.fromkeys(('A', 'B'), 42.0)

    def fold(station: str) -> None:
        folded.add(station)

    def cutoff(station: str) -> None:
        commands.append(('cutoff', station))

    def drive(command: dict, done) -> None:
        commands.append(('drive', command['command']['command_id']))
        done(True, '도착')

    scene = SimpleNamespace(
        supply_observation=lambda station: SupplyObservation(station, supply[station], volumes[station]),
        connected_tank_path=lambda station: None if station in folded else '/World/Tank1',
        request_cutoff=cutoff, fold_pipe=fold, pipe_at=lambda station, pose: station in folded,
        stop_station=cutoff,
        begin_fill=lambda station, target_l: supply.update({station: SupplyState.FLOWING}),
    )
    lift = SimpleNamespace(execute=drive, stop=lambda: None,
                           observe=lambda: {'motion': 1, 'forks': 1, 'load_tank_id': ''})
    endpoint = IsaacTaskEndpoint(isaac, world, scene, port, lift, lambda *_: None,
                                 lambda: [{'tank_id': 'N_1', 'location': 'A', 'phase': 3}],
                                 {'/World/Tank1': 'N_1'}, frame_id='isaac_usd_world')

    def spin_until(predicate) -> None:
        deadline = monotonic() + 5.0
        while not predicate():
            assert monotonic() < deadline
            world.current_time += 0.02
            task.get_clock().set_ros_time_override(Time(seconds=world.current_time))
            for station in supply:
                port.observe_station(port.run_id, world.current_time, StationObservation(
                    station, supply[station] is SupplyState.FLOWING,
                    station not in folded, volumes[station]))
            endpoint.step()
            executor.spin_once(timeout_sec=0.015)

    try:
        spin_until(lambda: task.core is not None and 'A' in task.core.stations
                   and bridge._online() and endpoint._online())
        assert task.core.stations['A'].supply_flowing is True
        cutoff_client = client.create_client(CutoffSupply, '/facility/cutoff_supply')
        spin_until(cutoff_client.service_is_ready)
        future = cutoff_client.call_async(CutoffSupply.Request(station_id='A'))
        spin_until(lambda: future.done() and bool(commands))
        assert future.result().accepted and commands[0] == ('cutoff', 'A')
        assert task.core.stations['A'].supply_flowing is True  # 접수만으로 정지되지 않는다.
        supply.update(A=SupplyState.STOPPED, B=SupplyState.STOPPED)
        spin_until(lambda: task.core.stations['A'].supply_flowing is False)

        facility = ActionClient(client, FacilityOperation, '/facility/operation')
        spin_until(facility.server_is_ready)
        feedback = []
        fill = FacilityOperation.Goal(
            station_id='A', tank_id='N_1', target_l=50.0,
            operation=FacilityOperation.Goal.OP_FILL)
        fill.command.run_id = task.run_id
        fill.command.task_id = 'N_1'
        fill.command.command_id = 'fill-1'
        fill_goal = facility.send_goal_async(
            fill, feedback_callback=lambda message: feedback.append(message.feedback.volume_l))
        spin_until(fill_goal.done)
        fill_result = fill_goal.result().get_result_async()
        spin_until(lambda: bool(feedback))
        assert feedback and all(volume == 42.0 for volume in feedback)
        request_id = endpoint._active['A']['request_id']
        current_stamp = bridge._feedback_stamps[request_id]
        packet = {
            'request_id': request_id, 'command': endpoint._active['A']['command'],
            'station_id': 'A', 'tank_id': 'N_1', 'stamp_sec': current_stamp,
            'published_sec': current_stamp, 'volume_l': 777.0,
        }
        bridge._receive_facility_feedback(packet)
        bridge._receive_facility_feedback({
            **packet, 'tank_id': 'N_2', 'stamp_sec': current_stamp + 0.01,
            'published_sec': current_stamp + 0.01,
        })
        volumes['A'] = 50.0
        spin_until(lambda: 50.0 in feedback)
        assert 777.0 not in feedback
        assert not fill_result.done()
        supply['A'] = SupplyState.STOPPED
        spin_until(fill_result.done)
        assert fill_result.result().result.success
        assert fill_result.result().result.final_volume_l == 50.0

        facility_goal = FacilityOperation.Goal(station_id='A', operation=2)
        facility_goal.command.run_id = task.run_id
        goal_future = facility.send_goal_async(facility_goal)
        spin_until(goal_future.done)
        result = goal_future.result().get_result_async()
        spin_until(result.done)
        assert not result.result().result.success
        assert result.result().result.failure_code == 'INVALID_OPERATION'
        assert not folded
        assert task.core.stations['A'].pipe_connected is True

        facility_goal.operation = FacilityOperation.Goal.OP_DISCONNECT
        goal_future = facility.send_goal_async(facility_goal)
        spin_until(goal_future.done)
        result = goal_future.result().get_result_async()
        spin_until(result.done)
        assert result.result().result.success
        spin_until(lambda: task.core.stations['A'].pipe_connected is False)

        forklift = ActionClient(client, ForkliftStep, '/lift/step')
        spin_until(forklift.server_is_ready)
        goal = ForkliftStep.Goal(action='drive', target='A')
        goal.step.run_id = task.run_id
        goal.step.command_id = 'job/drive'
        goal.target_pose.header.frame_id = 'isaac_usd_world'
        goal_future = forklift.send_goal_async(goal)
        spin_until(goal_future.done)
        result = goal_future.result().get_result_async()
        spin_until(result.done)
        assert result.result().result.success and ('drive', 'job/drive') in commands
        assert task.core.supervisor._robots[FORKLIFT_ID][1].stopped is True
    finally:
        endpoint.close()
        executor.shutdown()
        for node in (client, isaac, bridge, task):
            node.destroy_node()
        rclpy.try_shutdown()
