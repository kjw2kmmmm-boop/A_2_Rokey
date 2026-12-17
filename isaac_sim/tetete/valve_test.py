#!/usr/bin/env python3
"""
밸브 열기·잠그기만 시험한다. 로봇을 밸브 앞에 바로 세우므로 주행(Nav2)은 쓰지 않는다.

    python3 ~/a2_merge/isaac_sim/tetete/valve_test.py leak    # 누출: 보관 칸 탱크의 열린 아래 밸브를 잠근다
    python3 ~/a2_merge/isaac_sim/tetete/valve_test.py fill    # 주입: 작업장 A 의 탱크 위 밸브를 열고, 다 넣은 뒤 잠근다

    --tank N_2 --station B        다른 탱크·작업장
    --offset-cm 5 -3 --offset-deg 4   로봇을 정지점에서 일부러 벗어나게 세운다 (map x, y, 방향)
    --isaac 10.10.0.2             Isaac PC 주소 (기본은 start_all.py 와 같다, 같은 PC 면 127.0.0.1)
    --fake                        Isaac 없이 가짜 로봇·카메라로 흐름만 본다

PC 2 에 Isaac Sim 이 켜져 있으면 된다. 실행할 때마다 씬을 새로 연다. 씬을 저장(Ctrl+S)하지 않는다.
"""
import argparse
import importlib.util
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SETTINGS_LINE = '    settings = {}      # valve_test.py'
FAKE_DOMAIN_ID = '79'            # Isaac 이 쓰는 도메인과 섞이지 않게
OPEN_DEG = 90.0
ACTION_LIMIT_SEC, READY_LIMIT_SEC = 600.0, 120.0
ROSBRIDGE_PORT = 9090
START_TOLERANCE_DEG = 5.0
MAX_POSE_ERROR_M, MAX_YAW_ERROR_DEG = 0.05, 3.0


def load(path: Path, name: str):
    """파일 경로로 모듈을 불러온다."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def say(text: str) -> None:
    """시각과 함께 출력."""
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


def make_scenario(args: argparse.Namespace) -> dict:
    """시험할 밸브, 탱크 자리, 로봇 자리, 밸브 시작 각도, 보낼 명령을 정한다. 값이 틀리면 ValueError."""
    from solvent.arm.valve_operate_plan import load_operate_specs, load_tank_places, side_spec, spec_at_place, tank_id_of
    import yaml
    data = yaml.safe_load((REPO / 'src/solvent/config/valves.yaml').read_text(encoding='utf-8'))
    specs = load_operate_specs(data)
    places = load_tank_places(data, specs)
    names = {name.rsplit('_', 1)[1]: name for name in specs if tank_id_of(name) == args.tank}
    if not names:
        raise ValueError(f'없는 탱크: {args.tank} (예: N_1 ~ N_4, S_1 ~ S_4)')
    leak = args.scenario == 'leak'
    valve_id, place = (names['Outlet'], args.tank) if leak else (names['Top'], args.station)
    spec = spec_at_place(specs[valve_id], place, places)
    if leak and not args.front:
        spec = side_spec(spec)          # amr_control 이 쓰는 것과 같은 옆 정지점에 세운다
    x_m, y_m, yaw = places.places[place]
    return {
        'valve_id': valve_id, 'tank_id': args.tank, 'approach': 'front' if args.front else 'side', 'place': place, 'spec': spec,
        'tank': '_'.join(valve_id.split('_')[1:3]), 'tank_pose': (x_m, y_m, math.degrees(yaw)),
        'robot_pose': (spec.stop[0] + args.offset_cm[0] / 100.0, spec.stop[1] + args.offset_cm[1] / 100.0,
                       math.degrees(spec.stop[2]) + args.offset_deg),
        'start_deg': {names['Outlet']: OPEN_DEG if leak else 0.0, names['Top']: 0.0},
        'steps': ([('잠그기 (누출 막기)', False)] if leak else
                  [('열기 (폐액을 넣기 전)', True), ('잠그기 (다 넣은 뒤)', False)]),
    }


def prepare_isaac(tools, scenario: dict, isaac: str):
    """Isaac 에 시험 씬을 준비시킨다. 반환: (코드 서버, Isaac 의 ROS_DOMAIN_ID). 실패하면 RuntimeError."""
    serve, setup = tools.load('1_laptop_serve_code.py'), tools.IsaacSetup()
    address = tools.code_server_address(isaac)
    code = (HERE / '8_valve_remotely.py').read_text(encoding='utf-8')
    if SETTINGS_LINE not in code or tools.BAKED_URL not in code:
        raise RuntimeError('8_valve_remotely.py 의 settings 또는 주소 줄을 찾지 못했습니다')
    settings = {key: scenario[key] for key in ('tank', 'tank_pose', 'robot_pose', 'start_deg')}
    code = code.replace(SETTINGS_LINE, f'    settings = {settings!r}  #')
    code = code.replace(tools.BAKED_URL, f'http://{address[0]}:{address[1]}')
    handler = setup.handler(serve.make_handler(serve.make_bundle(REPO), threading.Event()))
    try:
        server = serve.ThreadingHTTPServer(address, handler)
    except OSError as error:
        raise RuntimeError(f'코드 서버 {address[0]}:{address[1]} 를 열지 못했습니다. '
                           f'Isaac PC 와 잇는 랜선·유선 주소를 확인하세요 ({error})') from error
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        setup.run(isaac, code.encode('utf-8'), say)
    except BaseException:
        server.shutdown()
        raise
    return server, setup.domain


class ValveTest:
    """ROS 쪽: 로봇 자리와 탱크 자리를 알리고, 팔 노드를 켜서 밸브 명령을 보낸다."""

    def __init__(self, scenario: dict, fake: bool):
        """통신을 연다. fake 면 가짜 로봇도 켠다."""
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import MultiThreadedExecutor
        from sensor_msgs.msg import JointState
        from solvent.common.constants import CLOSE_VALVE_ACTION, MOVE_ARM_ACTION, OPEN_VALVE_ACTION, VALVE_STATES_TOPIC
        from solvent.task_manager.ros_names import TANK_STATE_TOPIC
        from solvent_interfaces.action import CloseValve, MoveArm
        from solvent_interfaces.msg import TankState
        from tf2_ros import Buffer, TransformListener
        self.scenario, self.fake, self.launch, self.angle = scenario, fake, None, None
        self.rclpy, self.TankState = rclpy, TankState
        self.node = rclpy.create_node('valve_test')
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.node.create_subscription(JointState, VALVE_STATES_TOPIC, self._on_valve, 10)
        self.tank_pub = self.node.create_publisher(TankState, TANK_STATE_TOPIC, 10)
        self.node.create_timer(0.2, self._publish_tank)
        self.tf = Buffer(node=self.node)
        self.listener = TransformListener(self.tf, self.node)
        self.move = ActionClient(self.node, MoveArm, MOVE_ARM_ACTION)
        self.valve = {opening: ActionClient(self.node, CloseValve, name)
                      for name, opening in ((CLOSE_VALVE_ACTION, False), (OPEN_VALVE_ACTION, True))}
        self.robot = self._start_fake() if fake else None
        if not fake:
            self._publish_start_pose()

    def _start_fake(self):
        sys.path.insert(0, str(REPO / 'src/solvent/test'))
        from fake_valve_robot import FakeRobot, robot_pose
        robot = FakeRobot(self.scenario['spec'], robot_pose(*self.scenario['robot_pose']),
                          math.radians(self.scenario['start_deg'][self.scenario['valve_id']]))
        self.executor.add_node(robot)
        return robot

    def _publish_start_pose(self) -> None:
        """Nav2(AMCL) 대신 map → odom 을 알린다. 재생할 때 로봇 자리가 odom 원점이다."""
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import StaticTransformBroadcaster
        x_m, y_m, yaw_deg = self.scenario['robot_pose']
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = x_m, y_m
        half = math.radians(yaw_deg) / 2.0
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(half), math.cos(half)
        self.broadcaster = StaticTransformBroadcaster(self.node)
        self.broadcaster.sendTransform(tf)

    def _on_valve(self, msg) -> None:
        angles = dict(zip(msg.name, msg.position))
        self.angle = angles.get(self.scenario['valve_id'], self.angle)

    def _publish_tank(self) -> None:
        msg = self.TankState(tank_id=self.scenario['tank_id'], location=self.scenario['place'])
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.tank_pub.publish(msg)

    def wait(self, ready, seconds: float, problem: str) -> None:
        """ready() 가 참이 될 때까지 기다린다. 시간이 넘거나 팔 노드가 꺼지면 RuntimeError."""
        end = time.monotonic() + seconds
        while not ready():
            if time.monotonic() > end:
                raise RuntimeError(problem)
            if self.launch is not None and self.launch.poll() is not None:
                raise RuntimeError('팔 노드(arm_control)가 꺼졌습니다 (위 내용)')
            self.executor.spin_once(timeout_sec=0.1)

    def _check_pose(self) -> None:
        from rclpy.time import Time
        from solvent.common.geometry import quaternion_to_yaw
        self.wait(lambda: self.tf.can_transform('map', 'base_link', Time()), 30.0,
                  'map → base_link TF 가 없습니다 (Isaac 이 odom → base_link 를 보내는지, ROS_DOMAIN_ID 확인)')
        pose = self.tf.lookup_transform('map', 'base_link', Time()).transform
        at, turn = pose.translation, pose.rotation
        want = self.scenario['robot_pose']
        error = math.hypot(at.x - want[0], at.y - want[1])
        if error > MAX_POSE_ERROR_M:
            raise RuntimeError(f'로봇이 세운 자리에서 {error * 100:.0f} cm 벗어나 있습니다')
        yaw_deg = math.degrees(quaternion_to_yaw(turn.x, turn.y, turn.z, turn.w))
        yaw_error = abs((yaw_deg - want[2] + 180.0) % 360.0 - 180.0)
        if yaw_error > MAX_YAW_ERROR_DEG:
            raise RuntimeError(f'로봇 방향이 세운 방향과 {yaw_error:.0f}° 다릅니다')

    def _send(self, client, goal, label: str):
        self.wait(client.server_is_ready, READY_LIMIT_SEC, f'{label}: 액션 서버가 없습니다')

        def on_feedback(msg) -> None:
            say(f'   {label}: {msg.feedback.stage}')
        sent = client.send_goal_async(goal, feedback_callback=on_feedback)
        self.wait(sent.done, 10.0, f'{label}: 답이 없습니다')
        if not sent.result().accepted:
            raise RuntimeError(f'{label}: 거절됨 (팔 노드 출력 확인)')
        done = sent.result().get_result_async()
        try:
            self.wait(done.done, ACTION_LIMIT_SEC, f'{label}: {ACTION_LIMIT_SEC:.0f}초 안에 끝나지 않음')
        except BaseException:
            sent.result().cancel_goal_async()
            self.executor.spin_once(timeout_sec=0.5)
            raise
        result = done.result().result
        if not result.success:
            raise RuntimeError(f'{label}: {result.message}')
        return result

    def run(self, hold_sec: float) -> None:
        """시나리오를 끝까지 한다. 실패하면 RuntimeError."""
        from solvent.common.constants import VALVE_STATES_TOPIC
        from solvent_interfaces.action import CloseValve, MoveArm
        self.launch = subprocess.Popen(
            ['ros2', 'launch', 'solvent', 'arm_control.launch.py', f'use_sim_time:={str(not self.fake).lower()}',
             f'valve_approach:={self.scenario["approach"]}'],
            start_new_session=True)
        self.wait(lambda: self.angle is not None, 30.0, '/valve_states 가 오지 않습니다')
        self._check_pose()
        for topic in (VALVE_STATES_TOPIC, '/clock'):
            if self.node.count_publishers(topic) > 1:
                raise RuntimeError(f'{topic} 를 보내는 곳이 둘 이상입니다. 같은 ROS_DOMAIN_ID 를 쓰는 다른 Isaac 을 정지하세요')
        # 시작 각도가 아니면 로봇이 할 일이 없어 '이미 잠김' 으로 끝난다. 그걸 성공으로 보지 않는다
        start_deg = self.scenario['start_deg'][self.scenario['valve_id']]
        self.wait(lambda: abs(math.degrees(self.angle) - start_deg) < START_TOLERANCE_DEG, 20.0,
                  f'밸브가 시작 각도 {start_deg:.0f}° 가 되지 않습니다')
        say(f'{self.scenario["valve_id"]} 지금 {math.degrees(self.angle):.0f}° (0 = 잠김, 90 = 열림)')
        self._send(self.move, MoveArm.Goal(pose=MoveArm.Goal.POSE_HOME, incident_id='valve_test'), '팔 접기')
        for index, (label, opening) in enumerate(self.scenario['steps']):
            if index:
                say(f'폐액을 넣는 중이라고 치고 {hold_sec:.0f}초 기다립니다')
                end = time.monotonic() + hold_sec
                self.wait(lambda: time.monotonic() > end, hold_sec + 5.0, '')
            say(f'===== {label} =====')
            result = self._send(self.valve[opening], CloseValve.Goal(
                valve_id=self.scenario['valve_id'], navigate=False), label)
            say(f'{label}: {result.message}')

    def close(self) -> None:
        """팔 노드를 끈다 (팔은 지금 자세에 멈춘다)."""
        if self.launch is not None and self.launch.poll() is None:
            os.killpg(self.launch.pid, signal.SIGINT)
            try:
                self.launch.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                os.killpg(self.launch.pid, signal.SIGKILL)
        self.executor.shutdown(timeout_sec=3.0)
        self.node.destroy_node()


def main() -> int:
    """시험 한 번. 성공하면 0."""
    parser = argparse.ArgumentParser(description='밸브 단독 시험')
    parser.add_argument('scenario', choices=['leak', 'fill'], help='leak: 아래 밸브 잠그기, fill: 위 밸브 열고 잠그기')
    parser.add_argument('--tank', default='N_2')
    parser.add_argument('--station', default='A', choices=['A', 'B'], help='fill 에서 탱크가 놓일 작업장')
    parser.add_argument('--offset-cm', nargs=2, type=float, default=(0.0, 0.0), metavar=('X', 'Y'))
    parser.add_argument('--offset-deg', type=float, default=0.0)
    parser.add_argument('--hold-sec', type=float, default=5.0, help='fill 에서 열고 잠그기 사이 시간')
    parser.add_argument('--isaac', default='10.10.0.1')
    parser.add_argument('--fake', action='store_true')
    parser.add_argument('--front', action='store_true', help='leak 를 예전처럼 정면에서 잠근다 (기본은 오른쪽 옆)')
    args = parser.parse_args()
    tools = load(HERE / 'start_all.py', 'start_all')
    tools.__file__ = __file__              # 환경을 갈아끼운 뒤 start_all.py 가 아니라 이 파일로 다시 시작하게
    tools.use_clean_environment()
    server = test = None
    try:
        scenario = make_scenario(args)
        say(f'{scenario["valve_id"]}, 탱크 자리 {scenario["place"]}, 로봇 자리 '
            f'({scenario["robot_pose"][0]:.2f}, {scenario["robot_pose"][1]:.2f}) m {scenario["robot_pose"][2]:.0f}°')
        if args.fake:
            os.environ['ROS_DOMAIN_ID'] = FAKE_DOMAIN_ID
        else:
            # 화면(8000)·영상(8080) 은 이 시험에 안 쓴다. rosbridge 가 켜져 있으면 풀사이클이 도는 중이다
            needed = [f'({port})' for port in (tools.LAPTOP[1], ROSBRIDGE_PORT)]
            busy = [name for name in tools.busy_ports() if name.endswith(tuple(needed))]
            if busy:
                raise RuntimeError(f'이미 켜져 있습니다: {", ".join(busy)}. 먼저 끄세요')
            server, os.environ['ROS_DOMAIN_ID'] = prepare_isaac(tools, scenario, args.isaac)
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        test = ValveTest(scenario, args.fake)
        test.run(args.hold_sec)
        say(f'===== 성공{" (가짜 로봇)" if args.fake else ""} =====')
        return 0
    except (RuntimeError, ValueError) as error:
        say(f'===== 실패: {error} =====')
        return 1
    except KeyboardInterrupt:
        say('===== 사용자가 끝냄 =====')
        return 130
    finally:
        if test is not None:
            test.close()
            test.rclpy.try_shutdown()
        if server is not None:
            server.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
