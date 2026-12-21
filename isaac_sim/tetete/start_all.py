"""
누출 대응 전체를 한 번에 켠다. PC 2 에 Isaac Sim 만 켜져 있으면 된다.

    python3 ~/a2_merge/isaac_sim/tetete/start_all.py              # 두 대: 이 노트북 + PC 2 Isaac
    python3 ~/a2_merge/isaac_sim/tetete/start_all.py --host <이 PC IP> --no-browser
        # 세 대: GPU1 Isaac, 이 PC(GPU2) ROS·비전·Nav2, 노트북은 브라우저로 http://<이 PC IP>:8000/#control
        # (--remote 는 2_run_remotely.py 에 적힌 10.10.0.7 로만 된다)
    python3 ~/A_2_Rokey/isaac_sim/tetete/start_all.py --isaac 127.0.0.1   # 한 대: Isaac 노트북에서
    (한 대일 때는 start_local.py 를 실행해도 같다)
    python3 ~/a2_merge/isaac_sim/tetete/start_all.py --forklift   # 팀 지게차 + N 쪽 주입 사이클 (S 는 채운 것으로 봄)
        # 지게차가 N_1~N_3 을 A/B 로 옮김 → 로봇이 위 밸브 열기 → 주입(가짜 20 s) → 위 밸브 잠그고 복귀 → 지게차가 제자리로.
        # 누출이 나면 지게차가 서고, 청소 뒤 로봇이 시작 자리로 돌아간다.
        # 화면의 '복구 승인'을 누르면 지게차가 이어 간다. (--remote 와 같이 쓰면 Isaac 쪽 지게차는 안 켜진다)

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
REPO = HERE.parents[1]          # 이 파일이 있는 저장소 (클론한 폴더)
READY_MARK = 'A2_START_ALL_ENV'
ISAAC_PORT, LAPTOP = 8226, ('10.10.0.7', 8765)
LOCAL_HOSTS = ('127.0.0.1', 'localhost')
BAKED_URL = 'http://10.10.0.7:8765'      # 2_run_remotely.py 에 적힌 두 대 구성 주소
PORTS = {9090: 'rosbridge', 8080: '영상 서버', 8000: '프론트엔드', LAPTOP[1]: '코드 서버'}
ISAAC_WAIT_SEC, SETUP_WAIT_SEC, CONNECT_SEC = 3600.0, 600.0, 3.0
FRONTEND_URL = 'http://localhost:8000/#control'
MIN_SPEED_TEXT = '33% 보다 낮으면 팔 동작이 시간 초과될 수 있음'


def use_clean_environment() -> None:
    """터미널에 다른 저장소가 source 돼 있어도 이 저장소만 쓰도록 다시 시작한다."""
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


def code_server_address(isaac: str, host: str = LAPTOP[0]) -> tuple:
    """
    Isaac 이 코드를 받으러 올 주소. Isaac 이 같은 PC 에 있으면 이 PC 안에서만 연다.

    host: ROS·프론트를 켜는 이 PC 의 주소 (Isaac PC 에서 닿는 주소). 3대 구성(GPU1 Isaac, GPU2 ROS·비전·Nav2,
    노트북 브라우저)에서 GPU2 주소가 10.10.0.7 이 아니면 --host 로 준다.
    """
    return ('127.0.0.1', LAPTOP[1]) if isaac in LOCAL_HOSTS else (host, LAPTOP[1])


def code_for_isaac(address: tuple, clean_tool: str = 'two_tool', forklift: bool = False) -> bytes:
    """Isaac 에 보낼 2_run_remotely.py. 코드 서버 주소를 실제로 켠 주소로, 청소 방식을 고른 것으로 바꾼다."""
    text = (HERE / '2_run_remotely.py').read_text(encoding='utf-8')
    if BAKED_URL not in text:
        raise RuntimeError(f'2_run_remotely.py 에 {BAKED_URL} 가 없어 주소를 바꾸지 못했습니다')
    url = f'http://{address[0]}:{address[1]}'
    text = text.replace(BAKED_URL, url).replace('10.10.0.7:8765', url[7:])
    if clean_tool != 'two_tool':
        marker = "clean_tool = 'two_tool'"
        if marker not in text:
            raise RuntimeError(f'2_run_remotely.py 에 {marker} 가 없어 청소 방식을 바꾸지 못했습니다')
        text = text.replace(marker, f"clean_tool = '{clean_tool}'")
    if forklift:
        marker = 'forklift = False'
        if marker not in text:
            raise RuntimeError(f'2_run_remotely.py 에 {marker} 가 없어 지게차를 켜지 못했습니다')
        text = text.replace(marker, 'forklift = True', 1)
    return text.encode('utf-8')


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

    def run(self, address: str, code: bytes, say) -> None:
        """Isaac 이 켜질 때까지 기다렸다가 보낸다. 실패하면 RuntimeError."""
        end, told = time.monotonic() + ISAAC_WAIT_SEC, False
        while True:
            try:
                link = socket.create_connection((address, ISAAC_PORT), CONNECT_SEC)
                break
            except OSError:
                if time.monotonic() > end:
                    raise RuntimeError(f'Isaac({address}:{ISAAC_PORT}) 에 연결하지 못했습니다') from None
                if not told:
                    say(f'Isaac Sim 을 켜 주세요 (VS Code 연동 확장, 포트 {ISAAC_PORT}). '
                        f'켜질 때까지 기다립니다 ({address}:{ISAAC_PORT})')
                    told = True
                time.sleep(2.0)
        with link:
            say('Isaac 에 씬·로봇·CCTV·누출·청소를 준비시킵니다 (처음에는 몇 분 걸림)')
            link.sendall(code)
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
    parser.add_argument('--isaac', default='10.10.0.1',
                        help='Isaac PC 주소 (VS Code extensionIP 와 같다). 같은 PC 면 127.0.0.1')
    parser.add_argument('--host', default=LAPTOP[0],
                        help='이 PC(ROS·Nav2·비전·프론트) 주소. Isaac PC 가 이 주소로 코드를 받으러 온다')
    parser.add_argument('--clean-tool', default='two_tool', choices=['two_tool', 'vertical'],
                        help='two_tool: 지금 두 도구 청소 (기본). vertical: main(1차 통합)의 세로 청소')
    parser.add_argument('--forklift', action='store_true',
                        help='팀 지게차를 붙여 N_1 → A 이송 중에 누출 대응 (Isaac PC 인터넷 필요)')
    parser.add_argument('--sequence', default='demo', choices=['demo', 'normal'],
                        help='--forklift 순서. demo: 지게차와 마스터가 번갈아 움직임 (기본). normal: 매니저 자체 배정')
    parser.add_argument('--remote', action='store_true',
                        help='자동으로 보내지 않고 Run Remotely 를 직접 누른다')
    parser.add_argument('--no-browser', action='store_true', help='브라우저를 열지 않는다')
    parser.add_argument('--leak-cause', default='IBC_VALVE',
                        choices=['UNKNOWN', 'IBC_VALVE', 'SUPPLY_LINE', 'TRANSPORT'],
                        help='누출 원인 기본값 (IBC_VALVE: 먼저 밸브 잠금 후 청소)')
    parser.add_argument('--auto-start', action='store_true',
                        help='준비 끝나자마자 /task_manager/start 를 자동으로 호출한다 (기본: 웹 UI 시작 버튼 대기)')
    args = parser.parse_args()
    use_clean_environment()
    busy = busy_ports()
    if busy:
        sys.exit(f'이미 켜져 있습니다: {", ".join(busy)}\n'
                 '전에 켠 ros2 launch 나 실행기를 Ctrl+C 로 끈 뒤 다시 실행하세요')

    full = load('5_laptop_full_run.py')
    full.WINDOW = True                    # 열려 있는 Isaac 창, 원래 시간 제한
    full.OUT.mkdir(exist_ok=True)
    address = code_server_address(args.isaac, args.host)
    if args.forklift and args.clean_tool != 'two_tool':
        sys.exit('--forklift 는 두 도구 청소(--clean-tool two_tool)로만 시험했습니다')
    code = code_for_isaac(address, args.clean_tool, args.forklift)
    serve, setup, unused = full.load_server(), IsaacSetup(), threading.Event()
    server = full.ThreadingHTTPServer(
        address, setup.handler(serve.make_handler(serve.make_bundle(REPO), unused)))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def interrupt(*_args) -> None:
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    run, text = None, '끝'
    try:
        if args.remote:
            setup.wait_for_remote(full.say)
        else:
            setup.run(args.isaac, code, full.say)
        os.environ['ROS_DOMAIN_ID'] = setup.domain    # Isaac 과 같게. rclpy 를 켜기 전에 정한다
        full.rclpy.init(signal_handler_options=full.SignalHandlerOptions.NO)
        run = full.Run('', 0.0)
        run.prepare(args.leak_cause, args.forklift, args.sequence, auto_start=args.auto_start)
        action_guide = ('누출을 만드세요' if args.auto_start
                        else "'작업 시작'을 누른 뒤 누출을 만드세요")
        full.say(f'===== 준비 끝. {FRONTEND_URL} 에서 {action_guide} ({MIN_SPEED_TEXT}) =====')
        full.say(f'다른 PC 브라우저에서는 http://{args.host}:8000/#control (포트 8000·9090·8080 이 열려 있어야 함)')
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
