"""노드마다 /clock 을 받는 때가 조금 달라도 매니저가 멈추지 않고, 진짜 끊김에는 멈추는지 시험한다."""
import pytest

pytest.importorskip('solvent_interfaces')
pytest.importorskip('rclpy')

from solvent.task_manager.safety_supervisor import (  # noqa: E402
    RobotObservation, SafetyMode, SafetySupervisor, StationObservation)
from solvent.task_manager.task_manager_node import clamp_future_stamp  # noqa: E402

RUN, ROBOT, STATION, TOLERANCE_SEC, MAX_AGE_SEC = 'run', 'forklift', 'A', 0.5, 2.0


def _mode_after(robot_stamp_sec: float, now_sec: float) -> SafetyMode:
    supervisor = SafetySupervisor(RUN, (STATION,), (ROBOT,), ROBOT, 0.0, MAX_AGE_SEC, 1.0, 1, 1.0)
    stamp = clamp_future_stamp(robot_stamp_sec, now_sec, TOLERANCE_SEC)
    supervisor.observe_station(RUN, now_sec, StationObservation(STATION, False, False, 0.0))
    supervisor.observe_robot(RUN, stamp, RobotObservation(ROBOT, True, False))
    supervisor.tick(now_sec)
    return supervisor.mode


@pytest.mark.parametrize('stamp_sec, expected', [
    (10.0, SafetyMode.CLEAR),
    (10.017, SafetyMode.CLEAR),        # 한 프레임 앞섬
    (10.5, SafetyMode.CLEAR),          # 허용 범위 끝
    (10.6, SafetyMode.HOLD),           # 너무 앞선 값은 믿지 않는다
    (7.9, SafetyMode.HOLD),            # 2초 넘게 끊김
])
def test_small_clock_skew_is_not_a_lost_signal(stamp_sec: float, expected: SafetyMode) -> None:
    """조금 앞선 시각은 정상, 크게 앞서거나 오래된 시각은 정지."""
    assert _mode_after(stamp_sec, 10.0) == expected


def test_old_stamp_is_unchanged() -> None:
    """지난 시각은 새것처럼 바꾸지 않는다."""
    assert clamp_future_stamp(7.9, 10.0, TOLERANCE_SEC) == 7.9
