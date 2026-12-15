"""공용 노트북에서 N_1 → A 지게차 시험을 여러 회 자동으로 돌린다.

ROS Jazzy 환경(시스템 Python)에서 실행한다. Isaac은 미리 켜 두고, Isaac VS Code 확장의
코드 실행 포트(기본 8226)로 씬 열기·Play·연결·기록을 지시한다. 회차마다 TM과 브리지를
새로 띄우고, 끝나면 끈다.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 isaac_sim/scripts/forklift_trial_runner.py --out /tmp/fd_runs

결과: <out>/<회차>/ (frames, meta.jsonl, summary.json, tm.log, bridge.log), <out>/results.jsonl
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from isaac_sim.scripts.forklift_trial import sample_trials, TrialSpec  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
SCENE = REPO / 'isaac_sim/scenes/forklift_navigation_review.usda'
RUN_ID = 'team-n1'
EXEC_PORT = 8226
# 대기 시간(벽시계, s). 정상 1회는 시뮬레이션 약 150 s, 벽시계 2~3분이다.
PHYSICS_WARMUP_SEC = 4.0
TM_READY_SEC = 12.0
RUN_TIMEOUT_SEC = 480.0
POLL_SEC = 5.0


def isaac(code: str, timeout_sec: float = 120.0) -> str:
    """Isaac에 코드를 보내 실행하고 출력을 돌려준다. 실패하면 RuntimeError."""
    with socket.create_connection(('127.0.0.1', EXEC_PORT), timeout=timeout_sec) as connection:
        connection.sendall(code.encode())
        data = b''
        while chunk := connection.recv(65536):
            data += chunk
    reply = json.loads(data.decode())
    if reply.get('status') != 'ok':
        raise RuntimeError(f"Isaac 실행 실패: {reply.get('traceback', reply)}")
    return reply.get('output', '')


def start_process(command: list[str], log_path: Path) -> subprocess.Popen:
    """백그라운드 프로세스를 새 세션으로 띄운다(끌 때 그룹 전체에 SIGTERM)."""
    log = log_path.open('w')
    return subprocess.Popen(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, start_new_session=True,
                            env={**os.environ, 'PYTHONUNBUFFERED': '1'})


def stop_process(process: subprocess.Popen | None) -> None:
    """프로세스 그룹을 SIGTERM으로 끄고, 안 꺼지면 SIGKILL한다."""
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)


def call_start() -> str:
    """TM Start 서비스를 호출하고 응답 문자열을 돌려준다."""
    result = subprocess.run(
        ['ros2', 'service', 'call', '/task_manager/start', 'std_srvs/srv/Trigger', '{}'],
        capture_output=True, text=True, timeout=30)
    return result.stdout.strip().splitlines()[-1] if result.stdout.strip() else result.stderr


ISAAC_PREPARE = """
import sys, importlib, builtins
REPO = {repo!r}
for path in (REPO + "/src/solvent", REPO):
    if path not in sys.path:
        sys.path.insert(0, path)
# 새로 동기화한 파일을 읽도록 import 캐시와 이전 모듈을 비운다.
importlib.invalidate_caches()
# 지게차 모듈(forklift_*)은 팀 경로에서 최상위 이름으로 import되므로 같이 비운다.
for name in ("isaac_sim.scripts.forklift_trial", "isaac_sim.scripts.forklift_final_drive",
             "isaac_sim.scripts.team_n1_transfer", "forklift_cycle", "forklift_isaac",
             "forklift_route", "forklift_lane"):
    sys.modules.pop(name, None)
    # 상위 패키지 속성도 지워야 from-import가 이전 모듈을 다시 주지 않는다.
    parent_name, _, child = name.rpartition(".")
    parent = sys.modules.get(parent_name) if parent_name else None
    if parent is not None and hasattr(parent, child):
        delattr(parent, child)
recorder = getattr(builtins, "_trial_recorder", None)
if recorder is not None:
    # 이전 버전 객체에는 close()가 없을 수 있어 카메라를 직접 놓는다.
    recorder._subscription = None
    for camera in getattr(recorder, "_cameras", {{}}).values():
        try:
            camera.destroy()
        except Exception as error:
            print("camera destroy:", error)
    recorder._cameras = {{}}
    builtins._trial_recorder = None
old = getattr(builtins, "_final_drive", None)
if old is not None:
    try:
        old.close()
    except Exception as error:
        print("이전 연결 해제 실패:", error)
    builtins._final_drive = None
from isaac_sim.scripts import forklift_trial as ft
print(ft.reset_scene({scene!r}, ft.TrialSpec(**{spec!r})))
"""

ISAAC_PLAY = """
import omni.timeline
from isaac_sim.scripts import forklift_final_drive as fd
timeline = omni.timeline.get_timeline_interface()
# 씬을 다시 열면 타임라인 끝이 1프레임으로 돌아가므로 Play 전에 늘린다.
fd._keep_timeline_running(timeline)
timeline.play()
print("play")
"""

ISAAC_ATTACH = """
import builtins, sys
from isaac_sim.scripts import forklift_final_drive as fd, forklift_trial as ft
builtins._final_drive = fd.start({repo!r}, monitor_cameras=False)
builtins._trial_recorder = ft.attach_recorder(builtins._final_drive, {run_dir!r},
                                             ft.TrialSpec(**{spec!r}))
# 회전 속도 측정용: 이번 회차에만 값을 바꾼다(코드 기본값은 그대로).
cycle_module = sys.modules["forklift_cycle"]
for name, value in {overrides!r}.items():
    setattr(cycle_module, name, value)
print("attached", builtins._final_drive.step(), "overrides", {overrides!r})
"""

ISAAC_STATUS = """
import builtins, omni.timeline
drive = builtins._final_drive
forklift = drive.trial.endpoint._forklift
now = omni.timeline.get_timeline_interface().get_current_time()
print(json.dumps({"step": drive.step(), "halted": forklift._halted,
                  "sim_time_s": round(now, 1)}))
"""

ISAAC_FINISH = """
import builtins, json, shutil, omni.timeline
summary = builtins._trial_recorder.finish({status!r})
# 회전·도킹 판정용 지게차 단계 로그를 회차 폴더에 같이 둔다.
try:
    cycle_log = builtins._final_drive.trial.endpoint._forklift.cycle.log_path
    shutil.copy(cycle_log, {run_dir!r} + "/cycle.jsonl")
except (AttributeError, OSError) as error:
    summary["cycle_log_error"] = str(error)
summary["overrides"] = {overrides!r}
builtins._final_drive.close()
builtins._final_drive = None
omni.timeline.get_timeline_interface().stop()
print(json.dumps(summary, ensure_ascii=False))
"""


def run_one(spec: TrialSpec, out_dir: Path, overrides: Optional[dict] = None) -> dict:
    """한 회차: 씬 초기화 → Play → 연결 → TM 시작 → 완료 대기 → 결과 수집.

    overrides: 이번 회차에만 바꿀 forklift_cycle 상수 (예: {'TURN_SPEED_FAR': 0.1}).
    """
    overrides = dict(overrides or {})
    run_dir = out_dir / spec.name
    run_dir.mkdir(parents=True, exist_ok=True)
    spec_dict = asdict(spec)
    print(isaac(ISAAC_PREPARE.format(repo=str(REPO), scene=str(SCENE), spec=spec_dict)).strip())
    isaac(ISAAC_PLAY)
    time.sleep(PHYSICS_WARMUP_SEC)
    attach = ISAAC_ATTACH.format(repo=str(REPO), run_dir=str(run_dir), spec=spec_dict,
                                 overrides=overrides)
    print(isaac(attach).strip())
    bridge = start_process([sys.executable, '-m', 'solvent.facility.isaac_bridge_node',
                            '--ros-args', '-p', 'use_sim_time:=true',
                            '-p', 'n1_delivery_trial:=true'], run_dir / 'bridge.log')
    task = start_process(['ros2', 'run', 'solvent', 'task_manager', '--ros-args',
                          '-p', 'use_sim_time:=true', '-p', 'n1_delivery_trial:=true',
                          '-p', f'run_id:={RUN_ID}'], run_dir / 'tm.log')
    status, started = 'timeout', time.monotonic()
    state = {'sim_time_s': None, 'step': 'not_started'}
    try:
        time.sleep(TM_READY_SEC)
        print('start:', call_start())
        while time.monotonic() - started < RUN_TIMEOUT_SEC:
            time.sleep(POLL_SEC)
            state = json.loads(isaac('import json\n' + ISAAC_STATUS).strip().splitlines()[-1])
            log = (run_dir / 'tm.log').read_text(errors='replace')
            if 'COMPLETED' in log or state['step'].endswith('done'):
                status = 'completed'
                break
            if state['halted'] or 'HOLD' in log or '실패' in log:
                status = 'failed'
                break
        print(f'[{spec.name}] {status} at sim {state["sim_time_s"]} s, step {state["step"]}')
    finally:
        stop_process(task)
        stop_process(bridge)
    finish = ISAAC_FINISH.format(status=status, run_dir=str(run_dir), overrides=overrides)
    summary = json.loads(isaac(finish).strip().splitlines()[-1])
    summary['wall_sec'] = round(time.monotonic() - started, 1)
    return summary


def main() -> None:
    """명령행 인자를 읽어 기준·랜덤 회차를 차례로 실행한다."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='/tmp/fd_runs')
    parser.add_argument('--baseline', type=int, default=2)
    parser.add_argument('--randomized', type=int, default=8)
    parser.add_argument('--only', default='', help='쉼표로 구분한 회차 이름만 실행')
    parser.add_argument('--turn-speed-far', type=float, default=None,
                        help='회전 속도 측정용: 오차 15° 초과 구간 속도(코드 기본 0.075)')
    args = parser.parse_args()
    overrides = {}
    if args.turn_speed_far is not None:
        if not 0.0 < args.turn_speed_far <= 0.14:
            parser.error('--turn-speed-far는 0보다 크고 0.14 이하여야 합니다.')
        overrides['TURN_SPEED_FAR'] = args.turn_speed_far
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    trials = sample_trials(baseline=args.baseline, randomized=args.randomized)
    if args.only:
        trials = [trial for trial in trials if trial.name in args.only.split(',')]
    for spec in trials:
        try:
            summary = run_one(spec, out_dir, overrides)
        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as error:
            summary = {'spec': asdict(spec), 'status': 'error', 'error': str(error)}
        print(json.dumps(summary, ensure_ascii=False))
        with (out_dir / 'results.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(summary, ensure_ascii=False) + '\n')


if __name__ == '__main__':
    main()
