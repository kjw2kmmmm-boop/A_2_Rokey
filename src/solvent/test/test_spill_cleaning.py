"""PKG-06 유출 사건 추적, 진입 판정, 청소 목표와 안전 감독기 연동을 검증한다."""

from dataclasses import replace

import numpy as np
import pytest

from solvent.task_manager.cleaning_plan import (
    apply_clean_verdict,
    approve_recovery_with_tracker,
    cleaning_targets,
    to_clean_result,
)
from solvent.task_manager.post_clean_inspection import (
    inspect_after_cleaning,
    request_post_clean,
    WristRgbdFrame,
)
from solvent.task_manager.safety_supervisor import (
    CleanResult,
    LeakCause,
    LeakPhase,
    RobotObservation,
    SafetyMode,
    SafetySupervisor,
    StationObservation,
)
from solvent.vision.spill_tracker import (
    AreaVerdict,
    Box,
    Detection,
    Entry,
    SimSpillTruth,
    SpillTracker,
)

RUN = 'run-1'
FRAME = 'map'
MAX_AGE = 2.0
SPILL = Box(5.0, 3.0, 5.4, 3.3)
OTHER = Box(9.0, 1.0, 9.2, 1.2)


def make_tracker() -> SpillTracker:
    return SpillTracker(RUN, FRAME, region_max_age_sec=MAX_AGE)


def detection(event_id: str, stamp: float, *boxes: Box, camera: str = 'cam1') -> Detection:
    return Detection(event_id, camera, 'zone-A', FRAME, stamp, tuple(boxes) or (SPILL,))


def report(tracker: SpillTracker, event_id: str, stamp: float, *boxes: Box,
           camera: str = 'cam1'):
    return tracker.report_detection(detection(event_id, stamp, *boxes, camera=camera), stamp)


# ---- 사건 묶기 ---------------------------------------------------------------

def test_multiple_cameras_on_same_spill_make_one_incident() -> None:
    """겹치는 영역을 보고한 다른 카메라는 같은 사건이고, 같은 카메라·event_id는 중복이다."""
    tracker = make_tracker()
    first = report(tracker, 'e1', 1.0)
    assert first.is_new and first.incident_id == 'run-1-spill-1'
    assert report(tracker, 'e1', 1.1).reason == '중복 event_id'
    other = report(tracker, 'e2', 1.5, Box(5.45, 3.0, 5.6, 3.2), camera='cam2')
    assert other.incident_id == first.incident_id and not other.is_new


def test_c1_partial_view_does_not_shrink_region() -> None:
    """부분 시야 카메라의 감지는 영역을 누적하고 기존 오염 위 진입을 허용하지 않는다."""
    tracker = make_tracker()
    report(tracker, 'e1', 1.0)
    report(tracker, 'e2', 1.5, Box(5.45, 3.0, 5.6, 3.2), camera='cam2')
    assert tracker.entry(1.6, Box(5.0, 3.0, 5.2, 3.3)) == Entry.BLOCKED
    assert tracker.entry(1.6, Box(5.5, 3.0, 5.6, 3.3)) == Entry.BLOCKED


def test_c2_additional_spill_is_in_exclusion_and_survives_close() -> None:
    """추가 유출 영역도 진입 금지이고, 첫 사건을 닫으면 활성 사건으로 올라간다."""
    tracker = make_tracker()
    first = report(tracker, 'e1', 1.0).incident_id
    second = report(tracker, 'e2', 1.2, OTHER)
    assert second.is_new and second.reason == '활성 사건과 다른 추가 유출'
    assert tracker.entry(1.3, Box(9.0, 1.0, 9.1, 1.1)) == Entry.BLOCKED
    assert tracker.verify_area(first, FRAME, 1.4, AreaVerdict.CLEAN, 1.4)
    assert tracker.close_incident(first)
    assert tracker.active_incident == second.incident_id
    assert tracker.entry(1.5, Box(9.0, 1.0, 9.1, 1.1)) == Entry.BLOCKED


def test_m1_additional_spill_redetections_stay_one_incident() -> None:
    """추가 유출을 여러 카메라가 다시 보고해도 그 사건 하나로 묶인다."""
    tracker = make_tracker()
    report(tracker, 'e1', 1.0)
    second = report(tracker, 'e2', 1.1, OTHER).incident_id
    for index, camera in enumerate(('cam2', 'cam3')):
        result = report(tracker, f'x{index}', 1.2 + index * 0.1, OTHER, camera=camera)
        assert result.incident_id == second and not result.is_new
    assert len(tracker.open_incidents) == 2


def test_m4_event_id_reuse_after_close_is_new_spill() -> None:
    """닫힌 사건의 event_id가 다른 곳에서 다시 오면 새 유출로 받는다."""
    tracker = make_tracker()
    first = report(tracker, 'e1', 1.0).incident_id
    tracker.verify_area(first, FRAME, 1.2, AreaVerdict.CLEAN, 1.2)
    tracker.close_incident(first)
    again = report(tracker, 'e1', 1.5, OTHER)
    assert again.is_new and again.incident_id != first
    assert tracker.entry(1.6, Box(9.0, 1.0, 9.1, 1.1)) == Entry.BLOCKED


def test_m5_late_detection_taken_before_close_is_rejected() -> None:
    """종료 전에 찍혀 늦게 도착한 같은 위치 감지는 사건을 다시 열지 않는다."""
    tracker = make_tracker()
    first = report(tracker, 'e1', 1.0).incident_id
    tracker.verify_area(first, FRAME, 2.0, AreaVerdict.CLEAN, 2.0)
    tracker.close_incident(first)
    late = tracker.report_detection(detection('e9', 1.5, camera='cam2'), 2.2)
    assert not late.accepted and '지연 감지' in late.reason
    assert tracker.active_incident is None
    fresh = report(tracker, 'e10', 2.5)
    assert fresh.is_new


def test_m6_stale_and_future_reports_are_rejected() -> None:
    """유효기간보다 오래되거나 미래 시각인 감지·판정은 받지 않는다."""
    tracker = make_tracker()
    assert not tracker.report_detection(detection('e1', 1.0), 5.0).accepted
    assert not tracker.report_detection(detection('e2', 9.0), 5.0).accepted
    incident = report(tracker, 'e3', 5.0).incident_id
    assert not tracker.verify_area(incident, FRAME, 1e9, AreaVerdict.CLEAN, 5.1)
    assert tracker.update_region(incident, FRAME, 5.2, (SPILL,), 5.2)


def test_m7_long_cleaning_does_not_split_same_spill() -> None:
    """감지가 오래 끊겼다가 같은 웅덩이를 다시 보고해도 같은 사건이다."""
    tracker = make_tracker()
    first = report(tracker, 'e1', 1.0).incident_id
    for stamp in (2.5, 4.0, 5.5, 7.0):
        assert tracker.update_region(first, FRAME, stamp, (SPILL,), stamp)
    again = report(tracker, 'e2', 7.5, camera='cam2')
    assert again.incident_id == first and not again.is_new


@pytest.mark.parametrize('bad', [
    Detection('e1', 'cam1', 'zone-A', 'odom', 1.0, (SPILL,)),
    Detection('e1', 'cam1', 'zone-A', FRAME, float('nan'), (SPILL,)),
    Detection('', 'cam1', 'zone-A', FRAME, 1.0, (SPILL,)),
    Detection(['e1'], 'cam1', 'zone-A', FRAME, 1.0, (SPILL,)),
    Detection('e1', 'cam1', 'zone-A', FRAME, 1.0, ()),
    Detection('e1', 'cam1', 'zone-A', FRAME, 1.0, ((5.0, 3.0, 5.4, 3.3),)),
    None,
])
def test_invalid_detection_is_rejected(bad) -> None:
    """프레임·시각·ID·영역 형식이 틀린 감지는 예외 없이 거부한다."""
    tracker = make_tracker()
    result = tracker.report_detection(bad, 1.0)
    assert not result.accepted and tracker.active_incident is None


# ---- 영역·진입 ---------------------------------------------------------------

def test_entry_keeps_100mm_clearance() -> None:
    """차체가 오염 경계에서 0.1 m 안으로 들어오면 진입 금지다."""
    tracker = make_tracker()
    report(tracker, 'e1', 1.0)
    assert tracker.entry(1.5, Box(5.45, 3.0, 6.0, 3.3)) == Entry.BLOCKED
    assert tracker.entry(1.5, Box(5.55, 3.0, 6.0, 3.3)) == Entry.ALLOWED
    assert tracker.entry(1.5, (5.55, 3.0, 6.0, 3.3)) == Entry.UNKNOWN


def test_m2_clearance_below_safety_minimum_is_rejected() -> None:
    """A06 100 mm보다 작은 여유는 설정할 수 없다."""
    with pytest.raises(ValueError):
        SpillTracker(RUN, FRAME, MAX_AGE, clearance_m=0.0)


def test_stale_region_means_unknown_entry() -> None:
    """영역 보고가 오래되면 판단 불가(UNKNOWN)로 진입하지 않는다."""
    tracker = make_tracker()
    incident = report(tracker, 'e1', 1.0).incident_id
    assert tracker.entry(3.5, Box(8.0, 8.0, 8.5, 8.5)) == Entry.UNKNOWN
    assert tracker.update_region(incident, FRAME, 3.4, (SPILL,), 3.5)
    assert tracker.entry(3.5, Box(8.0, 8.0, 8.5, 8.5)) == Entry.ALLOWED


def test_m3_unknown_verdict_cancels_clean_and_does_not_refresh() -> None:
    """UNKNOWN은 CLEAN 확인을 취소하고, 오래된 영역을 신선하게 만들지 않는다."""
    tracker = make_tracker()
    incident = report(tracker, 'e1', 1.0).incident_id
    assert tracker.verify_area(incident, FRAME, 1.5, AreaVerdict.CLEAN, 1.5)
    assert tracker.verify_area(incident, FRAME, 1.6, AreaVerdict.UNKNOWN, 1.6)
    assert not tracker.is_clean(incident)
    assert not tracker.close_incident(incident)
    other = SpillTracker(RUN, FRAME, MAX_AGE)
    second = report(other, 'e1', 1.0).incident_id
    assert other.verify_area(second, FRAME, 3.0, AreaVerdict.UNKNOWN, 3.0)
    assert other.entry(3.5, Box(8.0, 8.0, 8.5, 8.5)) == Entry.UNKNOWN


def test_region_is_cleared_only_by_cv_clean() -> None:
    """REMAIN은 남은 영역으로 줄이고, CLEAN 확인 뒤에만 사건을 닫는다."""
    tracker = make_tracker()
    incident = report(tracker, 'e1', 1.0).incident_id
    assert not tracker.close_incident(incident)
    remaining = Box(5.1, 3.1, 5.2, 3.2)
    assert tracker.verify_area(incident, FRAME, 1.5, AreaVerdict.REMAIN, 1.5, (remaining,))
    assert tracker.contamination(1.6) == (remaining.inflated(0.1),)
    assert not tracker.verify_area(incident, FRAME, 1.6, AreaVerdict.REMAIN, 1.6,
                                   ((5.1, 3.1, 5.2, 3.2),))
    assert tracker.verify_area(incident, FRAME, 1.9, AreaVerdict.CLEAN, 1.9)
    assert tracker.close_incident(incident)
    assert tracker.contamination(5.0) == ()


def test_clean_incident_awaiting_close_does_not_block_everything() -> None:
    """CLEAN 확인 후 닫기 전 시간이 지나도 전역 UNKNOWN이 되지 않는다."""
    tracker = make_tracker()
    incident = report(tracker, 'e1', 1.0).incident_id
    tracker.verify_area(incident, FRAME, 1.5, AreaVerdict.CLEAN, 1.5)
    assert tracker.entry(6.0, Box(5.0, 3.0, 5.2, 3.2)) == Entry.ALLOWED


def test_updates_to_closed_incident_or_wrong_frame_are_rejected() -> None:
    """닫힌 사건이나 다른 프레임의 영역 보고는 받지 않는다."""
    tracker = make_tracker()
    incident = report(tracker, 'e1', 1.0).incident_id
    assert not tracker.update_region(incident, 'odom', 1.2, (SPILL,), 1.2)
    tracker.verify_area(incident, FRAME, 1.3, AreaVerdict.CLEAN, 1.3)
    tracker.close_incident(incident)
    assert not tracker.update_region(incident, FRAME, 1.5, (SPILL,), 1.5)


def test_sim_truth_is_recorded_but_not_used_for_decisions() -> None:
    """참값 기록은 사건·진입 판단을 바꾸지 않는다. 강도 값은 A06 기준이다."""
    tracker = make_tracker()
    tracker.record_sim_truth(SimSpillTruth('Strong', (5.2, 3.1), 0.5, 'N_1'))
    assert tracker.sim_truth.drops_per_sec == 50.0
    assert tracker.active_incident is None
    assert tracker.contamination(1.0) == ()
    with pytest.raises(ValueError):
        SimSpillTruth('Huge', (0.0, 0.0), 0.0)


def test_box_validation() -> None:
    """뒤집힌 사각형이나 NaN 좌표는 거부한다."""
    with pytest.raises(ValueError):
        Box(1.0, 0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        Box(float('nan'), 0.0, 1.0, 1.0)


# ---- 청소 계획 ---------------------------------------------------------------

def test_cleaning_targets_go_from_outside_in() -> None:
    """정사각형 영역은 9점을 외곽 링부터 덮고 중심이 마지막이다."""
    targets = cleaning_targets((Box(0.0, 0.0, 0.3, 0.3),), 0.1)
    assert len(targets) == 9
    assert targets[-1] == (0.15, 0.15)
    assert cleaning_targets((), 0.1) == ()
    with pytest.raises(ValueError):
        cleaning_targets((Box(0.0, 0.0, 10.0, 10.0),), 0.001)
    with pytest.raises(ValueError):
        cleaning_targets((Box(0.0, 0.0, 1.0, 1.0),), 0.0)


def test_m9_rectangle_boundary_points_come_before_interior() -> None:
    """직사각형에서도 경계 링의 점이 모두 내부 점보다 먼저 온다."""
    region = Box(0.0, 0.0, 2.0, 1.0)
    targets = cleaning_targets((region,), 0.1)
    ring = [point for point in targets if min(
        point[0], 2.0 - point[0], point[1], 1.0 - point[1]) < 0.1]
    assert targets[:len(ring)] == tuple(ring)


def test_m9_disjoint_regions_are_cleaned_one_after_another() -> None:
    """떨어진 두 영역은 번갈아 오가지 않고 한 영역씩 끝낸다."""
    left, right = Box(0.0, 0.0, 0.3, 0.3), Box(2.0, 0.0, 2.3, 0.3)
    targets = cleaning_targets((right, left), 0.1)
    sides = [point[0] < 1.0 for point in targets]
    assert sides == [True] * 9 + [False] * 9


def test_float_grid_and_overlap_duplicates() -> None:
    """반경과 같은 폭은 한 열이고, 겹친 영역의 거의 같은 점은 한 번만 청소한다."""
    assert len(cleaning_targets((Box(0.0, 0.0, 0.1, 0.1),), 0.1)) == 1
    overlapped = cleaning_targets((Box(0.0, 0.0, 0.2, 0.2), Box(0.0, 0.0, 0.2, 0.2)), 0.1)
    assert len(overlapped) == 4


def test_cv_verdicts_map_to_supervisor_results() -> None:
    """REMAIN과 UNKNOWN은 CLEAN이 아니다."""
    assert to_clean_result(AreaVerdict.CLEAN) == CleanResult.CLEAN
    assert to_clean_result(AreaVerdict.REMAIN) == CleanResult.DIRTY
    assert to_clean_result(AreaVerdict.UNKNOWN) == CleanResult.UNKNOWN


# ---- 감독기 연동 ---------------------------------------------------------------

def _observe(supervisor: SafetySupervisor, now: float, flowing: bool, pipe: bool,
             stopped: bool) -> None:
    for station_id in ('A', 'B'):
        supervisor.observe_station(RUN, now, StationObservation(
            station_id, flowing and station_id == 'A', pipe and station_id == 'A',
            300.0 if station_id == 'A' else 0.0))
    supervisor.observe_robot(RUN, now, RobotObservation('master', stopped))
    supervisor.observe_robot(RUN, now, RobotObservation('forklift', stopped, False))


def _to_cleaning(tracker: SpillTracker,
                 cleaning_timeout_sec: float | None = None) -> tuple[SafetySupervisor, str]:
    supervisor = SafetySupervisor(RUN, ('A', 'B'), ('master', 'forklift'), 'forklift', 0.0,
                                  MAX_AGE, 1.0, 2, 5.0,
                                  cleaning_timeout_sec=cleaning_timeout_sec)
    _observe(supervisor, 0.5, flowing=True, pipe=True, stopped=False)
    incident = report(tracker, 'e1', 1.0).incident_id
    supervisor.detect_leak(1.0, incident, LeakCause.SUPPLY_LINE)
    _observe(supervisor, 1.2, flowing=False, pipe=True, stopped=True)
    supervisor.tick(1.2)
    _observe(supervisor, 1.4, flowing=False, pipe=False, stopped=True)
    supervisor.tick(1.4)
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    supervisor.report_source(1.5, incident, True)
    first = supervisor.report_tool_ready(1.5, incident)
    assert first[0].action_id.endswith('/a1')
    return supervisor, incident


def test_detection_to_recovery_flow_through_supervisor() -> None:
    """CV 감지 → 격리 → 누출원 해결 → 청소(REMAIN 후 CLEAN) → 복구·사건 종료를 잇는다."""
    tracker = make_tracker()
    supervisor, incident = _to_cleaning(tracker)
    assert cleaning_targets(tracker.contamination(1.6), 0.1)
    remaining = (Box(5.1, 3.1, 5.2, 3.2),)
    second = apply_clean_verdict(tracker, supervisor, 1.7, incident, 1, FRAME, 1.7,
                                 AreaVerdict.REMAIN, remaining)
    assert second[0].action_id.endswith('/a2')
    _observe(supervisor, 1.9, flowing=False, pipe=False, stopped=True)
    assert apply_clean_verdict(tracker, supervisor, 1.9, incident, 2, FRAME, 1.9,
                               AreaVerdict.CLEAN) == ()
    assert supervisor.mode == SafetyMode.RECOVERING
    plans = approve_recovery_with_tracker(tracker, supervisor, 1.9, True)
    assert [(plan.station_id, plan.remaining_l) for plan in plans] == [('A', 600.0)]
    assert tracker.open_incidents == () and supervisor.mode == SafetyMode.CLEAR


def test_m8_verdict_is_applied_to_both_or_neither() -> None:
    """감독기가 받지 않는 늦은 시도 결과나 추적기가 거부한 오래된 판정은 양쪽 모두 바꾸지 않는다."""
    tracker = make_tracker()
    supervisor, incident = _to_cleaning(tracker)
    apply_clean_verdict(tracker, supervisor, 1.7, incident, 1, FRAME, 1.7,
                        AreaVerdict.REMAIN, (Box(5.1, 3.1, 5.2, 3.2),))
    assert apply_clean_verdict(tracker, supervisor, 1.8, incident, 1, FRAME, 1.8,
                               AreaVerdict.CLEAN) is None
    assert not tracker.is_clean(incident)
    assert apply_clean_verdict(tracker, supervisor, 1.8, incident, 2, FRAME, 1.6,
                               AreaVerdict.CLEAN) is None
    assert supervisor.leak_phase == LeakPhase.CLEANING


def test_m8_recovery_requires_tracker_clean() -> None:
    """추적기가 CLEAN을 확인하지 않으면 감독기만으로 복구하지 않는다."""
    tracker = make_tracker()
    supervisor, incident = _to_cleaning(tracker)
    supervisor.report_clean_result(1.7, incident, 1, CleanResult.CLEAN)
    assert supervisor.mode == SafetyMode.RECOVERING
    _observe(supervisor, 1.8, flowing=False, pipe=False, stopped=True)
    assert approve_recovery_with_tracker(tracker, supervisor, 1.8, True) is None
    assert supervisor.mode == SafetyMode.RECOVERING


def test_wrist_rgbd_delivers_remaining_and_clean_to_current_task() -> None:
    """Do not clear on a blocked view, then pass REMAIN and CLEAN to Task."""
    tracker = make_tracker()
    supervisor, incident = _to_cleaning(tracker)
    request = request_post_clean(tracker, supervisor, incident, 1, 1.6)
    assert request is not None and request.regions == (SPILL,)
    k = np.array([[100, 0, 32], [0, 100, 32], [0, 0, 1]], dtype=float)
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [5.2, 3.15, 1.0]
    rgb = np.full((64, 64, 3), 170, dtype=np.uint8)
    depth = np.ones((64, 64))
    frame = WristRgbdFrame(FRAME, 1.7, rgb, depth, k, pose)

    def deliver(frame, request=request):
        return inspect_after_cleaning(
            tracker, supervisor, request, frame, 1.9,
            max_residual_m2=0.001, observation_max_age_sec=0.5,
        )

    assert deliver(replace(frame, stamp_sec=1.6)) is None
    assert deliver(replace(frame, frame_id='wrong_frame')) is None
    obscured = depth.copy()
    obscured[:32] = np.nan
    report = deliver(replace(frame, depth_m=obscured))
    assert report.measurement.verdict is AreaVerdict.UNKNOWN
    assert 0 < report.measurement.coverage < 1
    assert supervisor.accepts_clean_result(incident, 1)
    assert tracker.inspection_regions(incident) == (SPILL,)

    wet = rgb.copy()
    wet[28:36, 28:36] = 20
    report = deliver(replace(frame, rgb=wet))
    assert report.measurement.verdict is AreaVerdict.REMAIN
    assert report.measurement.residual_area_m2 > 0.001
    assert report.measurement.coverage == pytest.approx(1.0)
    assert report.actions[0].action_id.endswith('/a2')
    assert deliver(frame) is None

    again = request_post_clean(tracker, supervisor, incident, 2, 1.92)
    _observe(supervisor, 2.0, flowing=False, pipe=False, stopped=True)
    report = inspect_after_cleaning(
        tracker, supervisor, again, replace(frame, stamp_sec=2.0), 2.0,
        max_residual_m2=0.001, observation_max_age_sec=0.5,
    )
    assert report.measurement.verdict is AreaVerdict.CLEAN
    assert tracker.is_clean(incident)
    assert supervisor.mode is SafetyMode.RECOVERING


def test_post_clean_timeout_is_independent_of_other_safety_steps() -> None:
    """청소가 90초를 넘겨도 전용 기한 안에서는 재검사를 받을 수 있다."""
    tracker = make_tracker()
    supervisor, incident = _to_cleaning(tracker, cleaning_timeout_sec=120.0)
    _observe(supervisor, 100.0, flowing=False, pipe=False, stopped=True)
    assert supervisor.tick(100.0) == ()
    assert request_post_clean(tracker, supervisor, incident, 1, 100.0) is not None


def test_wrist_result_crosses_ros_topic_and_updates_task() -> None:
    """Send a valid and an old ROS result; only the active inspection proceeds."""
    from time import monotonic

    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.time import Time

    from solvent.task_manager.post_clean_ros import PostCleanRosPublisher, PostCleanRosReceiver

    tracker = make_tracker()
    supervisor, incident = _to_cleaning(tracker)
    request = request_post_clean(tracker, supervisor, incident, 1, 1.6)
    k = np.array([[100, 0, 32], [0, 100, 32], [0, 0, 1]], dtype=float)
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [5.2, 3.15, 1.0]
    rgb = np.full((64, 64, 3), 170, dtype=np.uint8)
    depth = np.ones((64, 64))
    frame = WristRgbdFrame(FRAME, 1.7, rgb, depth, k, pose)
    reports = []

    context = rclpy.Context()
    rclpy.init(context=context, domain_id=87)
    camera = rclpy.create_node('post_clean_camera_test', context=context)
    task = rclpy.create_node('post_clean_task_test', context=context, parameter_overrides=[
        Parameter('use_sim_time', value=True),
    ])
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(camera)
    executor.add_node(task)
    try:
        task.get_clock().set_ros_time_override(Time(seconds=1.9))
        sender = PostCleanRosPublisher(camera, max_residual_m2=0.001)
        receiver = PostCleanRosReceiver(task, tracker, supervisor, reports.append,
                                        max_residual_m2=0.001, observation_max_age_sec=0.5)
        receiver.expect(request)
        deadline = monotonic() + 5
        while not camera.count_subscribers('/vision/post_clean_result'):
            assert monotonic() < deadline
            executor.spin_once(timeout_sec=0.05)
        sender.publish_frame(replace(request, run_id='old-run'), frame)
        hidden = np.full_like(depth, np.nan)
        sender.publish_frame(request, replace(frame, depth_m=hidden))
        sender.publish_frame(request, replace(frame, stamp_sec=1.8))

        deadline = monotonic() + 5
        while len(reports) < 2:
            assert monotonic() < deadline
            executor.spin_once(timeout_sec=0.05)
        assert [report.measurement.verdict for report in reports] == [
            AreaVerdict.UNKNOWN, AreaVerdict.CLEAN,
        ]
        assert tracker.is_clean(incident)
        assert supervisor.mode is SafetyMode.RECOVERING
    finally:
        executor.shutdown()
        task.destroy_node()
        camera.destroy_node()
        rclpy.try_shutdown(context=context)


def test_additional_spill_from_tracker_makes_supervisor_hold() -> None:
    """추적기가 추가 유출로 보고한 사건은 감독기에서 HOLD로 이어진다."""
    tracker = make_tracker()
    supervisor = SafetySupervisor(RUN, ('A', 'B'), ('master', 'forklift'), 'forklift', 0.0,
                                  MAX_AGE, 1.0, 2, 5.0)
    _observe(supervisor, 0.5, flowing=True, pipe=True, stopped=False)
    first = report(tracker, 'e1', 1.0)
    supervisor.detect_leak(1.0, first.incident_id, LeakCause.SUPPLY_LINE)
    second = report(tracker, 'e2', 1.1, OTHER)
    supervisor.detect_leak(1.1, second.incident_id, LeakCause.UNKNOWN)
    assert supervisor.mode == SafetyMode.HOLD
