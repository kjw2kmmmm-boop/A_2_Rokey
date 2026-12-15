"""1차 통합 지게차 주행: Task Manager 지시로 N_1 → A 단건 이송을 Isaac에서 실행한다.

주행은 검증된 고정 경로 추종(isaac_sim/robot/forklift/forklift_cycle.py)이 하고,
Task Manager가 `/lift/step` 단계(drive, align_pickup, insert_forks, lift, drive,
align_dropoff, lower, withdraw_forks)를 하나씩 보낸다. 장착 카메라는 노란 중심선
관측을 기록만 한다(forklift_camera_monitor.py).

Isaac Script Editor 실행 (packages 브랜치 기준, 씬을 연 뒤 Play):

    import sys
    REPO = "/저장소/경로/A_2_Rokey"
    sys.path[:0] = [REPO, REPO + "/src/solvent"]
    from isaac_sim.scripts.forklift_final_drive import start
    drive = start(REPO)          # 종료: drive.close()

자세한 절차는 docs/forklift-final-drive.md를 본다.
"""

from __future__ import annotations

from pathlib import Path
from tempfile import NamedTemporaryFile
from types import SimpleNamespace

from .forklift_camera_monitor import (
    CameraLineMonitor, create_isaac_cameras, MonitorConfig, yaw_from_quaternion,
)
from .team_n1_transfer import _STEPS, attach_team_n1_trial

DEFAULT_RUN_ID = 'team-n1'
# 한 번의 시험이 이 시간 안에 끝난다고 보고 타임라인을 충분히 길게 잡는다(s).
MIN_TIMELINE_SPAN_SEC = 3600.0
TIMELINE_END_SEC = 1.0e6


def _current_step(forklift) -> str:
    """진행 중인 Task 단계 이름. 대기 중이면 'idle:<다음 단계>'."""
    label = getattr(forklift, 'step_label', None)
    if label is not None:
        return label()
    index = forklift._index
    name = 'done' if index >= len(_STEPS) else '{}:{}'.format(*_STEPS[index])
    return name if forklift._task is not None else f'idle:{name}'


def _keep_timeline_running(timeline, *, min_span_sec: float = MIN_TIMELINE_SPAN_SEC) -> bool:
    """타임라인 끝 시각이 너무 짧으면 세션에서만 늘린다. 늘렸으면 True.

    팀 씬에는 끝 시각이 없어 Isaac 기본값(1프레임, 반복)으로 열린다. 그러면 Play 중에도
    타임라인 시각이 0 근처를 맴돌아, 이 시각을 쓰는 /clock과 관측 시각이 멈춘 것으로 보인다.
    """
    start_sec = timeline.get_start_time()
    if timeline.get_end_time() - start_sec >= min_span_sec:
        return False
    timeline.set_end_time(start_sec + TIMELINE_END_SEC)
    timeline.set_looping(False)
    print(f'[final_drive] 타임라인 끝 시각을 {TIMELINE_END_SEC:.0f} s로 늘렸습니다(저장 안 함).')
    return True


def start(repo: str, *, run_id: str = DEFAULT_RUN_ID, monitor_cameras: bool = True,
          monitor_config: MonitorConfig | None = None):
    """재생 중인 팀 씬에 Task 연결과 카메라 기록을 붙이고 핸들을 돌려준다."""
    import omni.timeline
    import rclpy

    _keep_timeline_running(omni.timeline.get_timeline_interface())
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node('forklift_final_drive')
    try:
        trial = attach_team_n1_trial(node, Path(repo), run_id=run_id)
    except Exception:
        node.destroy_node()
        raise
    monitor = None
    if monitor_cameras:
        config = monitor_config or MonitorConfig()
        try:
            cameras = create_isaac_cameras(config)
        except (RuntimeError, ValueError) as error:
            # 카메라는 확인용이라 없어도 주행 연결은 유지한다.
            print(f'[final_drive] 카메라 기록 비활성: {error}')
        else:
            body = trial.cycle.driver.body
            timeline = omni.timeline.get_timeline_interface()

            def read_pose():
                position, quaternion = body.get_world_pose()
                return float(position[0]), float(position[1]), yaw_from_quaternion(quaternion)

            with NamedTemporaryFile(prefix='forklift-camera-', suffix='.jsonl',
                                    delete=False) as log:
                log_path = Path(log.name)
            monitor = CameraLineMonitor(
                cameras, read_pose, lambda: _current_step(trial.endpoint._forklift),
                timeline.get_current_time, log_path, config)
            monitor.attach()
            print(f'[final_drive] 카메라 기록: {log_path}')
    print(f'[final_drive] Task 연결 완료(run_id={run_id}). '
          'ROS 쪽에서 /task_manager/start를 호출하세요.')

    def close() -> None:
        try:
            if monitor is not None:
                monitor.close()
            trial.close()
        finally:
            node.destroy_node()

    return SimpleNamespace(trial=trial, monitor=monitor, node=node, close=close,
                           step=lambda: _current_step(trial.endpoint._forklift))
