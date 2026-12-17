"""GPU PC 2에서 SSH Isaac + 로컬 ROS 누출 대응을 한 명령으로 시작한다."""
import argparse
import os
from pathlib import Path
import shlex
import signal
import sys
from tempfile import TemporaryDirectory
import threading
import time
import webbrowser

from isaac_split import SshIsaac, configure_local_dds
from start_all import (
    FRONTEND_URL, LAPTOP, MIN_SPEED_TEXT, REPO, SETUP_WAIT_SEC,
    IsaacSetup, busy_ports, code_for_isaac, load,
)

ENV_READY = 'ROKEY_SPLIT_ENV_READY'
CODE_ADDRESS = ('127.0.0.1', LAPTOP[1])
DDS_CONNECT_TIMEOUT = 90.0
CLOCK_STALL_SEC = 30.0


def source_workspace() -> None:
    """이 실행기의 ROS Jazzy와 현재 저장소 overlay를 사전 로드한다."""
    if os.environ.get(ENV_READY):
        return
    setup = REPO / 'install/setup.bash'
    if not setup.is_file():
        sys.exit(f'{setup} 파일이 없습니다. 먼저 colcon build --symlink-install을 실행하세요')
    env = os.environ.copy()
    for key in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH',
                'LD_LIBRARY_PATH'):
        env.pop(key, None)
    env[ENV_READY] = '1'
    command = (f'source /opt/ros/jazzy/setup.bash && source {shlex.quote(str(setup))} && exec '
               + shlex.join(['/usr/bin/python3', str(Path(__file__).resolve()), *sys.argv[1:]]))
    os.execvpe('bash', ['bash', '-c', command], env)


def wait_for_setup(setup: IsaacSetup, remote: SshIsaac, domain: int) -> None:
    """씬 설정 보고를 기다리고 원격 Isaac 종료 및 도메인 불일치를 전파한다."""
    deadline = time.monotonic() + SETUP_WAIT_SEC
    while not setup.done.wait(0.25):
        remote.check()
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Isaac 준비 보고가 오지 않습니다. 로그 {remote.log}')
    remote.check()
    if '준비 완료' not in setup.text or setup.domain != str(domain):
        raise RuntimeError(f'Isaac 씬 준비 또는 ROS 도메인 설정에 실패했습니다. 로그 {remote.log}')


def watch(run, rclpy, remote: SshIsaac) -> None:
    """시나리오를 감시하고 ROS, SSH 또는 /clock이 끊기면 종료한다."""
    last, last_progress = run.clock, time.monotonic()
    while True:
        rclpy.spin_once(run.node, timeout_sec=0.1)
        remote.check()
        if run.launch.poll() is not None:
            raise RuntimeError(f'ROS 노드가 꺼졌습니다. 로그 {run.log}')
        if run.clock < last - 1.0:
            raise RuntimeError('Isaac 시간이 되돌아갔습니다. 다시 실행하세요')
        if run.clock > last:
            last_progress = time.monotonic()
        if time.monotonic() - last_progress > CLOCK_STALL_SEC:
            raise RuntimeError(f'{CLOCK_STALL_SEC:.0f}초 동안 Isaac /clock이 진행되지 않았습니다')
        last = run.clock


def run_all(args: argparse.Namespace) -> int:
    """GPU PC 1과 GPU PC 2의 시작과 종료 순서를 관리한다."""
    busy = busy_ports()
    if busy:
        sys.exit(f'이미 쓰는 포트가 있습니다. 이전 실행 종료 후 다시 시작하세요. {", ".join(busy)}')
    full = load('5_laptop_full_run.py')
    full.WINDOW = True   # 기존 UI 실행처럼 녹화를 요청하지 않고 종료한다.
    full.OUT.mkdir(exist_ok=True)
    # 공용 실행기의 모듈 초기화에서 지정한 기본값을 ROS를 시작하기 전에 교체한다.
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)

    class SplitRun(full.Run):
        def wait(self, ready, seconds: float, problem: str) -> None:
            def remote_ready():
                remote.check()
                return ready()

            timeout = DDS_CONNECT_TIMEOUT if seconds == full.ISAAC_WAIT_SEC else seconds
            super().wait(remote_ready, timeout, problem)

    def interrupt(*_args) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    serve, setup, unused = full.load_server(), IsaacSetup(), threading.Event()
    server = full.ThreadingHTTPServer(
        CODE_ADDRESS, setup.handler(serve.make_handler(serve.make_bundle(REPO), unused)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    run, remote, ros_started, text, exit_code = None, None, False, '끝', 0
    try:
        log = full.OUT / time.strftime('isaac_ssh_%m%d_%H%M%S.log')
        full.say(f'GPU PC 1 Isaac을 SSH로 시작합니다 ({args.isaac_ssh}). 로그 {log}')
        remote = SshIsaac(args.isaac_ssh, args.isaac_python, args.domain_id,
                          CODE_ADDRESS, code_for_isaac(CODE_ADDRESS), log)
        wait_for_setup(setup, remote, args.domain_id)
        full.rclpy.init(signal_handler_options=full.SignalHandlerOptions.NO)
        ros_started = True
        run = SplitRun('', 0.0)
        run.prepare(args.leak_cause)
        full.say(f'===== 준비 끝. {FRONTEND_URL} 에서 누출을 만드세요 ({MIN_SPEED_TEXT}) =====')
        if not args.no_browser:
            webbrowser.open(FRONTEND_URL)
        watch(run, full.rclpy, remote)
    except (OSError, RuntimeError) as error:
        text, exit_code = f'멈춤. {error}', 1
    except KeyboardInterrupt:
        text = '사용자가 끝냄'
    finally:
        try:
            full.say(f'===== {text} =====')
            if run is not None:
                run.close(text, unused)
                run.node.destroy_node()
                full.say(f'로그 {run.log}')
            if ros_started:
                full.rclpy.try_shutdown()
        finally:
            server.shutdown()
            server.server_close()
            if remote is not None:
                remote.close()
    return exit_code


def main() -> int:
    """실행 인자와 DDS 설정을 고른다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--isaac-ssh', required=True, help='GPU PC 1 SSH 호스트 별칭 또는 user@host')
    parser.add_argument('--isaac-python', type=Path, required=True,
                        help='GPU PC 1 Isaac Sim python.sh 절대 경로')
    parser.add_argument('--domain-id', type=int, default=88, help='두 PC의 ROS_DOMAIN_ID (기본 88)')
    parser.add_argument('--no-browser', action='store_true', help='브라우저를 열지 않는다')
    parser.add_argument('--leak-cause', default='IBC_VALVE',
                        choices=['UNKNOWN', 'IBC_VALVE', 'SUPPLY_LINE', 'TRANSPORT'])
    args = parser.parse_args()
    if not args.isaac_python.is_absolute() or args.isaac_python.name != 'python.sh':
        parser.error('--isaac-python은 GPU PC 1에 설치된 python.sh의 절대 경로여야 합니다')
    if not 0 <= args.domain_id <= 232:
        parser.error('--domain-id는 0~232여야 합니다')
    source_workspace()
    with TemporaryDirectory(prefix='rokey-dds-') as directory:
        configure_local_dds(Path(directory), args.domain_id)
        return run_all(args)


if __name__ == '__main__':
    sys.exit(main())
