"""
[노트북 터미널에서 실행] 창 없는 Isaac(4_background_run.py)과 함께 누출 대응 전체를 자동으로 한 번 돌린다.

    source ~/a2_merge/install/setup.bash
    python3 5_laptop_full_run.py          # 그다음 VS Code 에서 4_background_run.py 를 Run Remotely

    python3 5_laptop_full_run.py --window   # 쓰던 Isaac 창으로 할 때. 2_run_remotely.py 를 Run Remotely

코드 내주기 → Isaac 기다리기 → launch → 작업 시작 → 누출 만들기 → 끝까지 지켜보기 → 영상 저장(~/leak_clean_videos)
쓰고 있는 Isaac(108) 과 섞이지 않게 ROS_DOMAIN_ID=78 을 쓴다 (--window 는 108, 영상은 안 찍는다). 끝낼 때는 Ctrl+C.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time

WINDOW = '--window' in sys.argv
# 창은 쓰던 Isaac 의 도메인, 창 없는 시험은 4_background_run.py 와 같게. rclpy 를 켜기 전에 정한다
os.environ['ROS_DOMAIN_ID'] = '108' if WINDOW else '78'

from http.server import ThreadingHTTPServer  # noqa: E402

import cv2  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import Image, JointState  # noqa: E402
from solvent_interfaces.msg import SafetyStatus  # noqa: E402
from solvent_interfaces.srv import InjectLeak  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = Path.home() / 'leak_clean_videos'
ISAAC_WAIT_SEC = 3600.0         # Run Remotely 를 누르고 Isaac 이 켜질 때까지
START_WAIT_SEC = 240.0          # 매니저·CCTV 가 준비될 때까지
RESPONSE_LIMIT_SEC = 3000.0
SPEED_CHECK_SEC = 10.0
SLOW_MARGIN, SLOW_MAX = 1.5, 20.0   # 카메라·청소로 더 느려질 여유, slow_sim 이 받는 최댓값
VIDEO_WAIT_SEC = 180.0
# CCTV 화면이 안정됐는지: 시뮬레이션 2초 간격의 두 화면에서 크게 달라진 곳이 이 비율보다 적은 것이 연속 3번
BASE_JOINTS = ('dummy_base_prismatic_x_joint', 'dummy_base_prismatic_y_joint',
               'dummy_base_revolute_z_joint')      # ridgeback_drive.yaml joint_names
START_POSE_TOLERANCE = 0.05                        # m, rad
RUN_STATE_RUNNING = 'RUNNING'
CAMERAS = ('nw', 'ne', 'sw', 'se')
SETTLE_GAP_SEC, SETTLE_COUNT, SETTLE_WAIT_SEC = 2.0, 3, 300.0
SETTLE_COLOR_DIFF, SETTLE_MAX_RATIO = 15.0, 0.002      # leak_detector 는 색 차이 25~28 부터 누출로 본다
CAMERA_LINE = re.compile(r'누출=\d \| (.*)')


def load_server():
    """1_laptop_serve_code.py 를 불러온다 (이름이 숫자로 시작해 import 로는 못 부른다)."""
    spec = importlib.util.spec_from_file_location('serve_code', HERE / '1_laptop_serve_code.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def say(text: str) -> None:
    """시각과 함께 출력."""
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


def to_lab(image: Image) -> np.ndarray:
    """ROS 영상을 잡음을 줄인 Lab 화면으로 (절반 크기)."""
    order = {'rgb8': cv2.COLOR_RGB2LAB, 'bgr8': cv2.COLOR_BGR2LAB}[image.encoding]
    rows = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
    pixels = rows[:, :image.width * 3].reshape(image.height, image.width, 3)
    small = cv2.resize(pixels, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(small, order).astype(np.float32)


def changed_ratio(before: np.ndarray, now: np.ndarray) -> float:
    """색이 크게 달라진 화소의 비율 (0~1)."""
    return float((np.linalg.norm(before - now, axis=2) > SETTLE_COLOR_DIFF).mean())


class Run:
    """한 번의 전체 시험."""

    def __init__(self, tank_id: str, diameter_m: float):
        """ROS 통신을 연다."""
        self.tank_id, self.diameter_m = tank_id, diameter_m
        self.launch, self.log = None, OUT / time.strftime('launch_%m%d_%H%M%S.log')
        self.node = rclpy.create_node('laptop_full_run')
        self.odom, self.stages, self.status = [], [], None
        self.node.create_subscription(Odometry, '/odom', lambda m: self.odom.append(m)
                                      if not self.odom else None, qos_profile_sensor_data)
        self.node.create_subscription(String, '/leak_event', self._on_event, 20)
        self.node.create_subscription(SafetyStatus, '/task_manager/safety_status',
                                      self._on_status, 10)
        self.sim_ready, self.clock = [], None
        self.node.create_subscription(String, '/sim/clean_state', lambda m: self.sim_ready.append(1)
                                      if not self.sim_ready else None, 10)
        self.node.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.joints = {}
        self.node.create_subscription(
            JointState, '/m0609/joint_states',
            lambda m: self.joints.update(zip(m.name, m.position)), qos_profile_sensor_data)
        self.images = {}
        for name in CAMERAS:
            self.node.create_subscription(
                Image, f'/cctv/{name}/image_raw',
                lambda m, key=name: self.images.__setitem__(key, m), qos_profile_sensor_data)
        self.finish_pub = self.node.create_publisher(String, '/sim/headless_finish', 10)

    def _on_clock(self, msg: Clock) -> None:
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _wait_cameras_settled(self) -> None:
        """켜진 직후의 흐린 화면을 감지기가 정상 배경으로 외우면 온 화면이 누출로 보인다. 안정될 때까지 기다린다."""
        say('CCTV 화면이 안정되기를 기다립니다')
        end, before, good, worst = time.monotonic() + SETTLE_WAIT_SEC, {}, 0, 1.0
        while good < SETTLE_COUNT:
            if time.monotonic() > end:
                raise RuntimeError(f'CCTV 화면이 안정되지 않음 (달라진 곳 {worst * 100:.1f}%)')
            self.images.clear()
            self.wait(lambda: len(self.images) == len(CAMERAS), 60.0, 'CCTV 영상이 오지 않습니다')
            now = {name: to_lab(image) for name, image in self.images.items()}
            if before:
                worst = max(changed_ratio(before[name], now[name]) for name in CAMERAS)
                good = good + 1 if worst < SETTLE_MAX_RATIO else 0
            before, start = now, self.clock
            self.wait(lambda: self.clock - start >= SETTLE_GAP_SEC, 120.0, '시뮬레이션 시간이 멈춤')
        say(f'CCTV 화면 안정됨 (달라진 곳 {worst * 100:.2f}%)')

    def _check_start_pose(self) -> None:
        """로봇이 씬 시작 자리에 있는지 본다. 아니면 지도 위 위치가 틀린 채로 주행하게 된다."""
        self.wait(lambda: self.joints, 30.0, '/m0609/joint_states 가 오지 않습니다')
        moved = [abs(self.joints.get(name, 0.0)) for name in BASE_JOINTS]
        if max(moved) > START_POSE_TOLERANCE:
            raise RuntimeError('로봇이 시작 자리에 있지 않습니다 (x, y, 방향 차이 '
                               f'{", ".join(f"{value:.2f}" for value in moved)}). 다시 실행하세요')

    def _slow_sim(self) -> float:
        """시뮬레이션이 실제보다 몇 배 느린지 재서 launch 의 slow_sim 값으로 (여유 포함, 1~20)."""
        self.wait(lambda: self.clock is not None, 30.0, '/clock 이 오지 않습니다')
        sim, wall = self.clock, time.monotonic()
        self.pause(SPEED_CHECK_SEC)
        speed = (self.clock - sim) / (time.monotonic() - wall)
        if speed <= 0.0:
            raise RuntimeError('시뮬레이션 시간이 흐르지 않습니다 (Isaac 이 재생 중인지 확인)')
        if WINDOW:                        # Isaac 하나만 쓰는 평소 실행은 원래 시간 제한 그대로
            say(f'시뮬레이션 속도 {speed * 100:.0f}%, 시간 제한은 원래 값')
            return 1.0
        slow = min(SLOW_MAX, max(1.0, SLOW_MARGIN / speed))
        say(f'시뮬레이션 속도 {speed * 100:.0f}%, 실제 시간 제한을 {slow:.1f}배로')
        return slow

    def _on_event(self, msg: String) -> None:
        event = json.loads(msg.data)
        stage = event.get('stage')
        if not self.stages or self.stages[-1] != stage:
            self.stages.append(stage)
            say(f'단계: {stage}  {event.get("message", "")}')

    def _on_status(self, msg: SafetyStatus) -> None:
        now = (msg.run_state, msg.mode, msg.leak_phase, msg.reason)
        if now != self.status:
            self.status = now
            say(f'매니저: {msg.run_state} {msg.leak_phase} {msg.reason}')

    def wait(self, ready, seconds: float, problem: str) -> None:
        """ready() 가 참이 될 때까지 기다린다. launch 가 꺼지거나 시간이 넘으면 RuntimeError."""
        end = time.monotonic() + seconds
        while not ready():
            if time.monotonic() > end:
                raise RuntimeError(problem)
            if self.launch is not None and self.launch.poll() is not None:
                raise RuntimeError(f'launch 가 꺼졌습니다: {self.log}')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def pause(self, seconds: float) -> None:
        """통신을 계속 받으면서 쉰다."""
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() > end, seconds + 5.0, '')

    def call(self, service_type, name: str, request, seconds: float = 15.0):
        """서비스를 부르고 답을 돌려준다."""
        client = self.node.create_client(service_type, name)
        self.wait(client.service_is_ready, START_WAIT_SEC, f'{name} 서비스가 없습니다')
        future = client.call_async(request)
        self.wait(future.done, seconds, f'{name} 이 답하지 않습니다')
        return future.result()

    def prepare(self, leak_cause: str = 'IBC_VALVE', forklift: bool = False,
                sequence: str = 'demo', auto_start: bool = True) -> None:
        """
        Isaac 을 기다렸다가 ROS 노드를 켜고, 누출을 만들어도 되는 상태까지 만든다.

        forklift: 팀 지게차 모드로 켠다 (leak_response_isaac.launch.py forklift:=isaac). 시작하면 바로 N_1 → A 이송.
        sequence: 지게차 순서. demo 는 demo_sequence (로봇끼리 통로를 나눠 쓴다), normal 은 매니저 자체 배정.
        auto_start: False 면 /task_manager/start 를 자동으로 부르지 않고 웹 UI 의 '작업 시작' 버튼을 기다린다.
        """
        # 청소 연결은 Run Remotely 가 마지막에 켠다. 이게 오면 나머지도 켜져 있다
        self.wait(lambda: self.sim_ready and self.odom, ISAAC_WAIT_SEC,
                  'Isaac 의 /odom 또는 /sim/clean_state 가 오지 않습니다')
        self.wait(lambda: self.clock is not None, 30.0, '/clock 이 오지 않습니다')
        self._check_start_pose()
        slow = self._slow_sim()
        self._wait_cameras_settled()
        say('Isaac 연결됨. ROS 노드를 켭니다')
        with self.log.open('wb') as log:
            self.launch = subprocess.Popen(
                ['ros2', 'launch', 'solvent', 'leak_response_isaac.launch.py', 'rviz:=false',
                 'odom_timeout_sec:=60.0', f'slow_sim:={slow:.2f}', f'leak_cause:={leak_cause}',
                 *(['forklift:=isaac', f'sequence:={sequence}'] if forklift else [])],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        if not auto_start:
            client = self.node.create_client(Trigger, '/task_manager/start')
            self.wait(client.service_is_ready, START_WAIT_SEC, '/task_manager/start 서비스가 없습니다')
            say('CCTV 4대가 배경을 배우기를 기다립니다')
            self.wait(self._cameras_ready, START_WAIT_SEC, 'CCTV 가 배경을 다 배우지 못함')
            return
        if forklift:
            # 지게차가 움직이기 전에 CCTV 가 배경을 배워야 빈자리를 누출로 보지 않는다
            say('CCTV 4대가 배경을 배우기를 기다립니다')
            self.wait(self._cameras_ready, START_WAIT_SEC, 'CCTV 가 배경을 다 배우지 못함')
        end = time.monotonic() + START_WAIT_SEC
        while True:
            reply = self.call(Trigger, '/task_manager/start', Trigger.Request())
            # 화면에서 먼저 시작 버튼을 눌렀으면 이미 도는 중이라 거절된다
            if reply.success or (self.status and self.status[0] == RUN_STATE_RUNNING):
                break
            if time.monotonic() > end:
                raise RuntimeError(f'작업을 시작하지 못함: {reply.message}')
            self.pause(5.0)
        say('작업 시작됨. CCTV 4대가 배경을 배우기를 기다립니다')
        self.wait(self._cameras_ready, START_WAIT_SEC, 'CCTV 가 배경을 다 배우지 못함')

    def run(self) -> str:
        """시험하고 결과 문장을 돌려준다."""
        self.prepare()
        reply = self.call(InjectLeak, '/leak_scenario/inject', InjectLeak.Request(
            tank_id=self.tank_id, diameter_m=self.diameter_m))
        if not reply.success:
            raise RuntimeError(f'누출을 만들지 못함: {reply.message}')
        say(f'누출 만듦: {self.tank_id}, 지름 {self.diameter_m:.2f} m')
        self.wait(lambda: {'done', 'failed'} & set(self.stages)
                  or (self.status and self.status[1] in (SafetyStatus.MODE_HOLD,
                                                         SafetyStatus.MODE_ESTOP)),
                  RESPONSE_LIMIT_SEC, '시간 안에 끝나지 않음')
        self.pause(3.0)
        return f'{"성공" if "done" in self.stages else "실패"}, 단계 {" → ".join(self.stages)}'

    def _cameras_ready(self) -> bool:
        """leak_detector 요약('누출=0 | nw=0 ne=0 ...')의 최근 줄에 학습 중(-)인 카메라가 없으면 참."""
        lines = CAMERA_LINE.findall(self.log.read_text(errors='replace'))
        return bool(lines) and lines[-1].count('=') >= 4 and '=-' not in lines[-1]

    def close(self, text: str, got_video: threading.Event) -> None:
        """Isaac 에 끝났다고 알려 영상을 받고, 켠 것을 끈다."""
        if self.odom and not WINDOW:
            end = time.monotonic() + VIDEO_WAIT_SEC
            say('영상을 기다립니다')
            while not got_video.is_set() and time.monotonic() < end:
                self.finish_pub.publish(String(data=text))
                got_video.wait(1.0)
        if self.launch is not None and self.launch.poll() is None:
            self.launch.send_signal(signal.SIGINT)
            try:
                self.launch.wait(timeout=20.0)
            except subprocess.TimeoutExpired:
                os.killpg(self.launch.pid, signal.SIGKILL)


def main() -> None:
    """서버를 켜고 한 번 시험한다."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--window', action='store_true', help='쓰던 Isaac 창으로 시험')
    parser.add_argument('--tank', default='N_2', help='leak_scenario.yaml 의 탱크 이름')
    parser.add_argument('--diameter', type=float, default=0.30, help='누출 지름 (m)')
    parser.add_argument('--host', default='10.10.0.7', help='이 PC 주소 (Isaac PC 가 코드를 받으러 온다)')
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    server_module, got_video = load_server(), threading.Event()
    bundle = server_module.make_bundle(Path.home() / 'a2_merge')
    server = ThreadingHTTPServer((args.host, 8765),
                                 server_module.make_handler(bundle, got_video))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    run, text = Run(args.tank, args.diameter), '중단됨'
    say(f'준비됨. VS Code 에서 {"2_run_remotely.py" if WINDOW else "4_background_run.py"} 를 Run Remotely 하세요')
    try:
        text = run.run()
    except RuntimeError as error:
        text = f'실패: {error}, 단계 {" → ".join(map(str, run.stages))}'
    except KeyboardInterrupt:
        pass
    finally:
        say(f'===== {text} =====')
        run.close(text, got_video)
        server.shutdown()
        run.node.destroy_node()
        rclpy.try_shutdown()
        say(f'끝. 로그 {run.log}')


if __name__ == '__main__':
    main()
