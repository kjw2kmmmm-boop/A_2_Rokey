"""
누출 대응 전체를 한 번에 켠다. PC 2 에 Isaac Sim 만 켜져 있으면 된다.

    python3 ~/project3/A_2_Rokey/isaac_sim/tetete/start_all.py

PC 2 의 Isaac 에 2_run_remotely.py 보내기 (Run Remotely 와 같은 통로) → 씬·로봇팔·CCTV·누출·청소 연결
→ ROS 노드·Nav2·프론트엔드 켜기 → 작업 시작 → 브라우저 열기. 누출은 프론트엔드에서 만든다.
--remote 를 붙이면 자동으로 보내지 않고, VS Code 에서 2_run_remotely.py 를 Run Remotely 할 때까지 기다린다.
끝낼 때는 Ctrl+C. 다시 할 때도 이 파일만 다시 실행한다 (로봇과 씬이 처음 상태로 돌아간다).
source 는 안 해도 된다. ROS_DOMAIN_ID 는 Isaac 이 쓰는 값을 따라간다.
"""
import argparse
import importlib.util
import os
from pathlib import Path
import re
import shlex
import signal
import socket
import sys
import threading
import time
import webbrowser

HERE = Path(__file__).resolve().parent
REPO = Path.home() / 'a2_merge'
READY_MARK = 'A2_START_ALL_ENV'
ISAAC_PORT, LAPTOP = 8226, ('10.10.0.7', 8765)
PORTS = {9090: 'rosbridge', 8080: '영상 서버', 8000: '프론트엔드', LAPTOP[1]: '코드 서버'}
ISAAC_WAIT_SEC, SETUP_WAIT_SEC, CONNECT_SEC = 3600.0, 600.0, 3.0
FRONTEND_URL = 'http://localhost:8000/#control'
MIN_SPEED_TEXT = '33% 보다 낮으면 팔 동작이 시간 초과될 수 있음'


def use_clean_environment() -> None:
    """터미널에 다른 저장소가 source 돼 있어도 통합 코드(a2_merge)만 쓰도록 다시 시작한다."""
    if os.environ.get(READY_MARK):
        return
    setup = REPO / 'install' / 'setup.bash'
    if not setup.is_file():
        sys.exit(f'{setup} 가 없습니다. {REPO} 에서 colcon build --symlink-install 을 먼저 하세요')
    env = {key: value for key, value in os.environ.items() if key not in (
        'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH',
        'LD_LIBRARY_PATH')}
    env[READY_MARK] = '1'
    command = (f'source /opt/ros/jazzy/setup.bash && source {shlex.quote(str(setup))} && exec '
               + shlex.join(['/usr/bin/python3', *map(str, (Path(__file__).resolve(), *sys.argv[1:]))]))
    os.execvpe('bash', ['bash', '-c', command], env)


def load(name: str):
    """이름이 숫자로 시작하는 옆 파일을 불러온다."""
    spec = importlib.util.spec_from_file_location(f'tetete_{name[0]}', HERE / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def busy_ports() -> list:
    """이미 쓰이고 있는 포트 설명."""
    busy = []
    for port, name in PORTS.items():
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(('0.0.0.0', port))
            except OSError:
                busy.append(f'{name}({port})')
    return busy


class IsaacSetup:
    """Isaac 에 준비 코드를 보내고 결과 보고를 기다린다."""

    def __init__(self):
        """보고가 오면 domain, text 가 채워진다."""
        self.done, self.domain, self.text = threading.Event(), '0', ''

    def handler(self, base: type) -> type:
        """코드 서버 처리기에 보고 받기를 더한다."""
        setup = self

        class Handler(base):
            def do_POST(self) -> None:  # noqa: N802
                size = int(self.headers.get('Content-Length', 0))
                if self.path != '/report' or not 0 < size <= 100_000:
                    self._reply(400)
                    return
                setup.text = self.rfile.read(size).decode(errors='replace')
                self._reply(200)
                found = re.search(r'ROS_DOMAIN_ID=(\d+)', setup.text)
                setup.domain = found.group(1) if found else '0'
                print(setup.text, flush=True)
                setup.done.set()

            def log_message(self, *_args) -> None:
                """요청마다 찍히는 줄은 끈다."""

        return Handler

    def wait_for_remote(self, say) -> None:
        """VS Code 에서 2_run_remotely.py 를 Run Remotely 할 때까지 기다린다. 실패하면 다시 눌러도 된다."""
        say('VS Code 에서 2_run_remotely.py 하나만 Run Remotely 하세요')
        end = time.monotonic() + ISAAC_WAIT_SEC
        while not self.done.wait(1.0) or '준비 완료' not in self.text:
            if time.monotonic() > end:
                raise RuntimeError('Run Remotely 결과가 오지 않았습니다')
            if self.done.is_set():
                self.done.clear()
                say('Isaac 준비 실패 (위 내용). 고친 뒤 Run Remotely 를 다시 누르세요')

    def run(self, address: str, say) -> None:
        """Isaac 이 켜질 때까지 기다렸다가 보낸다. 실패하면 RuntimeError."""
        end, told = time.monotonic() + ISAAC_WAIT_SEC, False
        while True:
            try:
                link = socket.create_connection((address, ISAAC_PORT), CONNECT_SEC)
                break
            except OSError:
                if time.monotonic() > end:
                    raise RuntimeError('PC 2 의 Isaac 에 연결하지 못했습니다') from None
                if not told:
                    say(f'PC 2 의 Isaac Sim 을 켜 주세요. 켜질 때까지 기다립니다 ({address}:{ISAAC_PORT})')
                    told = True
                time.sleep(2.0)
        with link:
            say('Isaac 에 씬·로봇·CCTV·누출·청소를 준비시킵니다 (처음에는 몇 분 걸림)')
            link.sendall((HERE / '2_run_remotely.py').read_bytes())
            link.shutdown(socket.SHUT_WR)
            # 답을 받기 전에 끊지 않는다. 결과는 코드 서버의 /report 로 온다
            if not self.done.wait(SETUP_WAIT_SEC):
                raise RuntimeError('Isaac 이 준비 결과를 보내지 않습니다. Isaac 콘솔을 확인하세요')
        if '준비 완료' not in self.text:
            raise RuntimeError('Isaac 준비 실패 (위 내용)')


def watch(run, rclpy) -> None:
    """Ctrl+C 까지 단계를 보여준다. 시뮬레이션이 되감기면 멈춘다 (매니저가 고장 잠금에 들어간다)."""
    last = run.clock
    while True:
        rclpy.spin_once(run.node, timeout_sec=0.1)
        if run.launch.poll() is not None:
            raise RuntimeError(f'ROS 노드가 꺼졌습니다: {run.log}')
        if run.clock < last - 1.0:
            raise RuntimeError('Isaac 에서 Stop/Play 를 눌러 시간이 되돌아갔습니다. 이 파일을 다시 실행하세요')
        last = run.clock


def main() -> None:
    """전부 켜고 Ctrl+C 까지 지켜본다."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--isaac', default='10.10.0.1', help='PC 2 주소 (VS Code extensionIP 와 같다)')
    parser.add_argument('--remote', action='store_true',
                        help='자동으로 보내지 않고 Run Remotely 를 직접 누른다')
    parser.add_argument('--no-browser', action='store_true', help='브라우저를 열지 않는다')
    args = parser.parse_args()
    use_clean_environment()
    busy = busy_ports()
    if busy:
        sys.exit(f'이미 켜져 있습니다: {", ".join(busy)}\n'
                 '전에 켠 ros2 launch 나 실행기를 Ctrl+C 로 끈 뒤 다시 실행하세요')

    full = load('5_laptop_full_run.py')
    full.WINDOW = True                    # 열려 있는 Isaac 창, 원래 시간 제한
    full.OUT.mkdir(exist_ok=True)
    serve, setup, unused = full.load_server(), IsaacSetup(), threading.Event()
    server = full.ThreadingHTTPServer(
        LAPTOP, setup.handler(serve.make_handler(serve.make_bundle(REPO), unused)))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def interrupt(*_args) -> None:
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    run, text = None, '끝'
    try:
        if args.remote:
            setup.wait_for_remote(full.say)
        else:
            setup.run(args.isaac, full.say)
        os.environ['ROS_DOMAIN_ID'] = setup.domain    # Isaac 과 같게. rclpy 를 켜기 전에 정한다
        full.rclpy.init(signal_handler_options=full.SignalHandlerOptions.NO)
        run = full.Run('', 0.0)
        run.prepare()
        full.say(f'===== 준비 끝. {FRONTEND_URL} 에서 누출을 만드세요 ({MIN_SPEED_TEXT}) =====')
        if not args.no_browser:
            webbrowser.open(FRONTEND_URL)
        watch(run, full.rclpy)
    except RuntimeError as error:
        text = f'멈춤: {error}'
    except KeyboardInterrupt:
        text = '사용자가 끝냄'
    finally:
        full.say(f'===== {text} =====')
        if run is not None:
            run.close(text, unused)
            run.node.destroy_node()
            full.rclpy.try_shutdown()
            full.say(f'로그: {run.log}')
        server.shutdown()


if __name__ == '__main__':
    main()
