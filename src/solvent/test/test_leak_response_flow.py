"""누출 대응 순서(leak_response_flow) 시험. ROS 없이 돈다."""
import math

import pytest
from solvent.common.constants import NOTHING_TO_CLEAN
from solvent.task_manager.leak_response_flow import (
    cleanable, drop_specks, FlowConfig, LeakResponseFlow, Observation, Op, Report, spill_offset,
    State, Verdict, _Incident,
)
from solvent.vision.spill_tracker import Box

SPILL = (Box(2.95, 5.0, 3.25, 5.3),)          # 중심 (3.1, 5.15), 지름 0.3 m
NORTH = 1.5707963


def robot_at(distance_m):
    """누출 남쪽 distance_m 에서 북쪽을 보는 로봇."""
    return (3.1, 5.15 - distance_m, NORTH)


def seen(distance_m=0.8, regions=SPILL, area=0.07, verdict=Verdict.REMAIN, coverage=0.0):
    """비전 확인 결과."""
    return Observation(verdict, regions, area, robot_at(distance_m), 'stamp', coverage)


class Runner:
    """Flow 가 낸 명령에 답해 준다."""

    def __init__(self, **config):
        self.flow = LeakResponseFlow(FlowConfig(**config), lambda: 0.0)
        assert self.flow.start('run-spill-1', SPILL)

    def expect(self, op, success=True, message='', observation=None):
        """다음 명령이 op 인지 보고 결과를 준다."""
        command = self.flow.command
        assert command is not None, f'{op} 를 기다렸는데 명령 없음 ({self.flow.state})'
        assert command.op == op, f'{op} 를 기다렸는데 {command.op} ({self.flow.state})'
        self.flow.on_result(command.number, success, message, observation)
        return command

    def to_source_check(self):
        """접근해서 내려다보는 데까지."""
        self.flow.on_phase('INSPECT_SOURCE')
        for op in (Op.WAIT, Op.FOLD, Op.APPROACH, Op.LOOK):
            self.expect(op)

    def to_tool_phase(self, distance_m):
        """누출원 해결 보고까지. 측정 거리는 distance_m."""
        self.to_source_check()
        self.expect(Op.VERIFY, observation=seen(distance_m))
        self.expect(Op.WAIT)
        self.expect(Op.VERIFY, observation=seen(distance_m))
        assert self.expect(Op.REPORT).report == Report.SOURCE_RESOLVED
        self.flow.on_phase('AWAIT_TOOL')

    def to_cleaning(self):
        """1회차 청소 명령 직전까지 (거리는 이미 맞음)."""
        self.to_tool_phase(0.8)
        assert self.expect(Op.REPORT).report == Report.TOOL_READY
        self.flow.on_phase('CLEANING')
        self.flow.on_clean_order(1)


def test_moves_to_clean_distance_then_cleans():
    """0.95 m 에 섰으면 0.80 m 로 다시 이동한 뒤 청소하고, 깨끗하면 팔을 접고 끝낸다."""
    run = Runner()
    run.to_tool_phase(0.95)
    run.expect(Op.FOLD)
    assert run.expect(Op.ADJUST).distance_m == pytest.approx(0.80)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen(0.81))
    assert run.expect(Op.REPORT).report == Report.TOOL_READY
    run.flow.on_phase('CLEANING')
    assert run.flow.command is None            # 청소 지시가 와야 시작한다
    run.flow.on_clean_order(1)
    assert run.expect(Op.CLEAN).attempt == 1
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN, stamp='after'))
    report = run.expect(Op.REPORT)
    assert (report.report, report.verdict, report.stamp) == (
        Report.CLEAN_RESULT, Verdict.CLEAN, 'after')
    run.expect(Op.FOLD)
    assert run.flow.state == State.DONE
    assert run.flow.ui_stage == 'done'


def test_no_adjust_when_distance_already_right():
    """이미 0.80 m 면 네비를 다시 부르지 않는다."""
    run = Runner()
    run.to_tool_phase(0.82)
    assert run.flow.command.op == Op.REPORT


def test_remaining_spill_is_cleaned_again_only_where_left():
    """남았으면 다음 회차 지시를 기다리고 잔류 범위를 다시 관측한다."""
    left = (Box(3.0, 5.1, 3.1, 5.2),)
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen(regions=left, area=0.01))
    assert run.expect(Op.REPORT).regions == left
    assert run.flow.state == State.WAIT_CLEANING
    run.flow.on_clean_order(1)                 # 지난 회차 지시가 또 와도 무시
    assert run.flow.command is None
    run.flow.on_clean_order(2)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen(regions=left, area=0.01))
    command = run.expect(Op.CLEAN)
    assert (command.attempt, command.regions) == (2, left)


def test_valve_is_closed_before_approach():
    """밸브 잠금 지시가 있으면 먼저 잠그고, 실패하면 누출원 해결을 보고하지 않는다."""
    run = Runner()
    run.flow.on_phase('INSPECT_SOURCE')
    run.flow.on_valve_order('N_1')
    run.expect(Op.WAIT)
    assert run.expect(Op.CLOSE_VALVE, success=False, message='손잡이 놓침').tank_id == 'N_1'
    assert run.flow.state == State.FAILED
    assert run.flow.command is None


def test_late_valve_order_fails_instead_of_false_report():
    """출발한 뒤에 온 밸브 지시를 무시하고 '해결됨'이라고 보고하면 안 된다."""
    run = Runner()
    run.flow.on_phase('INSPECT_SOURCE')
    run.expect(Op.WAIT)
    run.flow.on_valve_order('N_1')
    assert run.flow.state == State.FAILED


def test_growing_puddle_is_reported_as_ongoing():
    """웅덩이가 커지면 누출 지속으로 보고하고 청소하지 않는다."""
    run = Runner()
    run.to_source_check()
    run.expect(Op.VERIFY, observation=seen(area=0.05))
    run.expect(Op.WAIT)
    run.expect(Op.VERIFY, observation=seen(area=0.10))
    assert run.expect(Op.REPORT).report == Report.SOURCE_ONGOING
    assert run.flow.state == State.FAILED


def test_unknown_is_never_treated_as_clean():
    """비전이 계속 '모름'이면 확인 단계는 실패, 재확인은 '모름'으로 보고한다."""
    run = Runner(max_checks=2)
    run.to_source_check()
    run.expect(Op.VERIFY, observation=Observation(Verdict.UNKNOWN))
    run.expect(Op.WAIT)
    run.expect(Op.VERIFY, success=False, message='영상 없음')
    assert run.flow.state == State.FAILED

    run = Runner(max_checks=2)
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, success=False)
    run.expect(Op.WAIT)
    run.expect(Op.VERIFY, success=False)
    assert run.expect(Op.REPORT).verdict == Verdict.UNKNOWN
    assert run.flow.state == State.WAIT_CLEANING


def test_nothing_found_calls_operator():
    """CCTV 자리에 누출이 안 보이면 마음대로 끝내지 않고 사람을 부른다."""
    run = Runner(max_checks=2)
    run.to_source_check()
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN))
    run.expect(Op.WAIT)
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN))
    assert run.flow.state == State.FAILED


def test_cleans_anyway_when_distance_stays_off():
    """거리를 정해진 횟수 안에 못 맞춰도 멈추지 않고 그 자리에서 청소 준비를 보고한다."""
    run = Runner(max_adjustments=1)
    run.to_tool_phase(0.95)
    for op in (Op.FOLD, Op.ADJUST, Op.LOOK):
        run.expect(op)
    run.expect(Op.VERIFY, observation=seen(0.90))
    assert run.expect(Op.REPORT).report == Report.TOOL_READY


def test_large_spill_is_cleaned_in_strips_from_the_robot_side():
    """80 cm 누출은 로봇 쪽 절반, 안쪽 절반 두 번에 닦는다. 이미 닦은 가운데를 다시 고르지 않는다."""
    north = (4.8, 3.8, math.pi / 2)
    first, = cleanable((Box(4.4, 4.6, 5.2, 5.42),), 0.4, 0.9, north)
    assert (first.x_min_m, first.x_max_m, first.y_min_m) == (4.4, 5.2, 4.6)
    assert math.isclose(first.y_max_m, 5.01)
    rest = (Box(4.4, 5.01, 5.2, 5.42),)
    assert cleanable(rest, 0.4, 0.9, north) == rest
    south, = cleanable((Box(4.4, 1.6, 5.2, 2.4),), 0.4, 0.9, (4.8, 3.2, -math.pi / 2))
    assert math.isclose(south.y_min_m, 2.0) and south.y_max_m == 2.4
    small = (Box(4.65, 4.85, 4.95, 5.15),)
    assert cleanable(small, 0.4, 0.9, north) == small


# 2026-12-14 Isaac 에서 손목 카메라가 준 값. 첫 번째만 진짜 누출이다
MEASURED = tuple(Box(*values) for values in (
    (2.934, 1.737, 3.227, 2.049), (2.700, 2.146, 2.759, 2.166), (2.973, 2.185, 3.012, 2.263),
    (3.012, 2.263, 3.032, 2.283), (3.129, 2.341, 3.149, 2.361)))


def test_specks_do_not_make_the_spill_look_bigger():
    """잡티는 빼고 진짜 누출만 남긴다."""
    assert drop_specks(seen(regions=MEASURED), 0.006, 0.9).regions == MEASURED[:1]


@pytest.mark.parametrize('coverage, expected', [(0.95, Verdict.CLEAN), (0.5, Verdict.UNKNOWN)])
def test_only_specks_left_needs_enough_view(coverage, expected):
    """잡티뿐이어도 구역을 충분히 못 봤으면 깨끗하다고 하지 않는다."""
    result = Observation(Verdict.REMAIN, MEASURED[1:], 0.003, coverage=coverage)
    assert drop_specks(result, 0.006, 0.9).verdict == expected
    unseen = Observation(Verdict.UNKNOWN, coverage=coverage)
    assert drop_specks(unseen, 0.006, 0.9).verdict == expected


def test_failed_motion_is_tried_once_more_then_fails():
    """이동이 실패하면 한 번 더 하고, 또 실패하면 멈춘다."""
    run = Runner()
    run.flow.on_phase('INSPECT_SOURCE')
    run.expect(Op.WAIT)
    run.expect(Op.FOLD)
    first = run.expect(Op.APPROACH, success=False, message='막힘')
    again = run.expect(Op.APPROACH, success=False, message='막힘')
    assert again.number != first.number and again.regions == first.regions
    assert run.flow.state == State.FAILED


def test_failed_cleaning_is_not_repeated():
    """청소는 도구 상태를 모르므로 다시 하지 않는다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN, success=False, message='놓침')
    assert run.flow.state == State.FAILED


def test_report_is_retried_then_fails():
    """보고를 거절하면 다시 보내고, 계속 거절하면 실패."""
    run = Runner(max_reports=2)
    run.to_source_check()
    run.expect(Op.VERIFY, observation=seen())
    run.expect(Op.WAIT)
    run.expect(Op.VERIFY, observation=seen())
    run.expect(Op.REPORT, success=False, message='아직')
    run.expect(Op.WAIT)
    run.expect(Op.REPORT, success=False, message='아직')
    assert run.flow.state == State.FAILED


@pytest.mark.parametrize('steps', [0, 1, 2, 3])
def test_abort_cancels_and_ignores_late_results(steps):
    """정지하면 명령이 사라지고, 늦게 온 결과와 같은 사건은 무시한다."""
    run = Runner()
    run.flow.on_phase('INSPECT_SOURCE')
    for op in (Op.WAIT, Op.FOLD, Op.APPROACH)[:steps]:
        run.expect(op)
    old = run.flow.command
    run.flow.abort('HOLD')
    assert run.flow.state == State.IDLE and run.flow.command is None
    run.flow.on_result(old.number, True)
    run.flow.on_phase('INSPECT_SOURCE')
    run.flow.on_clean_order(1)
    assert run.flow.state == State.IDLE
    assert not run.flow.start('run-spill-1', SPILL)
    assert run.flow.start('run-spill-2', SPILL)


def test_does_not_move_before_supply_is_isolated():
    """공급 차단 확인(ISOLATING) 전에는 아무 명령도 내지 않는다."""
    run = Runner()
    run.flow.on_phase('ISOLATING')
    run.flow.on_clean_order(1)
    assert run.flow.command is None and not run.flow.active


def test_spill_offset_uses_robot_heading():
    """로봇이 보는 방향 기준으로 앞·왼쪽 거리를 낸다."""
    forward, left = spill_offset((3.0, 4.35, NORTH), SPILL)
    assert forward == pytest.approx(0.80)
    assert left == pytest.approx(-0.10)


def test_bad_config_is_rejected():
    """잘못된 설정이면 시작하지 않는다."""
    with pytest.raises(ValueError):
        FlowConfig(clean_distance_m=0.0)
    with pytest.raises(ValueError):
        FlowConfig(max_checks=0)


def test_robot_body_is_not_a_remaining_spill():
    """2026-12-14 Isaac: 로봇 중심 앞 0.43 m 의 차체 앞단을 남은 누출로 봤다. 차체 밖 얼룩은 그대로 남는다."""
    front = Box(2.95, 4.75, 3.25, 4.81)           # 로봇 (3.1, 4.35) 에서 앞으로 0.43 m
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    command = run.flow.command
    run.expect(Op.VERIFY, observation=Observation(
        Verdict.REMAIN, (front,), 0.013, robot_at(0.8), 'after', 1.0))
    assert command.op == Op.VERIFY and run.flow.command.verdict == Verdict.CLEAN

    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen(regions=(front, *SPILL)))
    assert run.flow.command.verdict == Verdict.REMAIN and run.flow.command.regions == SPILL


def test_body_only_view_needs_enough_coverage():
    """차체 앞단을 빼고 남은 것이 없어도 바닥을 덜 봤으면 깨끗하다고 하지 않는다."""
    run = Runner(max_checks=1)
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=Observation(
        Verdict.REMAIN, (Box(2.95, 4.75, 3.25, 4.81),), 0.013, robot_at(0.8), 'after', 0.5))
    assert run.flow.command.verdict == Verdict.UNKNOWN


def test_nothing_to_clean_does_not_override_remaining_vision():
    """도구가 닦을 것이 없다고 해도 실제 비전 판정 REMAIN을 유지한다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN, message=NOTHING_TO_CLEAN)
    run.expect(Op.VERIFY, observation=seen())
    assert run.expect(Op.REPORT).verdict == Verdict.REMAIN
    run.flow.on_clean_order(2)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen())
    run.expect(Op.CLEAN, message=NOTHING_TO_CLEAN)
    run.expect(Op.VERIFY, observation=seen())
    assert run.expect(Op.REPORT).verdict == Verdict.REMAIN
    assert run.flow.state == State.WAIT_CLEANING


def test_rework_adjusts_to_remaining_spill_then_checks_and_cleans():
    """잔류 위치 기준으로 팔 접기, 정밀 이동, 재관측 후에만 2회차 청소."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen(1.0))
    assert run.expect(Op.REPORT).attempt == 1
    assert run.flow.command is None
    run.flow.on_clean_order(2)
    run.expect(Op.FOLD)
    assert run.expect(Op.ADJUST).distance_m == pytest.approx(0.8)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen(0.8))
    assert run.expect(Op.CLEAN).attempt == 2
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN, stamp='after'))
    assert run.expect(Op.REPORT).attempt == 2
    run.expect(Op.FOLD)
    assert run.flow.state == State.DONE


def test_early_next_order_does_not_renumber_report_retry():
    """다음 회차 지시가 보고 응답보다 먼저 와도 이전 보고 번호를 유지한다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen(1.0))
    run.flow.on_clean_order(2)
    assert run.expect(Op.REPORT, success=False).attempt == 1
    run.expect(Op.WAIT)
    assert run.expect(Op.REPORT).attempt == 1
    run.expect(Op.FOLD)
    run.expect(Op.ADJUST)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen())
    run.flow.on_clean_order(2)
    assert run.expect(Op.CLEAN).attempt == 2


def test_rework_unknown_reobserves_without_blind_cleaning():
    """UNKNOWN에는 위치를 가정하지 않고 재관측하며 불명확하면 다시 UNKNOWN 보고."""
    run = Runner(max_checks=1)
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, success=False)
    assert run.expect(Op.REPORT).verdict == Verdict.UNKNOWN
    run.flow.on_clean_order(2)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN, coverage=0.5))
    report = run.expect(Op.REPORT)
    assert (report.attempt, report.verdict) == (2, Verdict.UNKNOWN)
    assert run.flow.command is None


def test_rework_can_finish_after_fresh_clean_observation():
    """잔류 구역 전체의 청결이 재관측에서 확인되면 불필요한 흡입을 생략한다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen())
    run.expect(Op.REPORT)
    run.flow.on_clean_order(2)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN, stamp='fresh', coverage=1.0))
    report = run.expect(Op.REPORT)
    assert (report.attempt, report.verdict, report.stamp) == (2, Verdict.CLEAN, 'fresh')
    run.expect(Op.FOLD)
    assert run.flow.state == State.DONE


def test_rework_adjust_limit_stops_instead_of_cleaning_out_of_range():
    """재작업 거리 조정 한도에 도달하면 청소를 강행하지 않는다."""
    run = Runner(max_adjustments=1)
    run.to_tool_phase(0.95)
    for op in (Op.FOLD, Op.ADJUST, Op.LOOK):
        run.expect(op)
    run.expect(Op.VERIFY, observation=seen())
    run.expect(Op.REPORT)
    run.flow.on_phase('CLEANING')
    run.flow.on_clean_order(1)
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen(1.0))
    run.expect(Op.REPORT)
    run.flow.on_clean_order(2)
    for op in (Op.FOLD, Op.ADJUST, Op.LOOK):
        run.expect(op)
    run.expect(Op.VERIFY, observation=seen(1.0))
    assert run.flow.state == State.FAILED
    assert run.flow.command is None


def test_rework_navigation_failure_and_abort_do_not_start_cleaning():
    """정밀 이동 실패 및 HOLD 전환 이후 재청소를 발행하지 않는다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=seen(1.0))
    run.expect(Op.REPORT)
    run.flow.on_clean_order(2)
    run.expect(Op.FOLD)
    run.expect(Op.ADJUST, success=False)
    old = run.expect(Op.ADJUST, success=False)
    assert run.flow.state == State.FAILED
    run.flow.abort('HOLD')
    run.flow.on_result(old.number, True)
    assert run.flow.state == State.IDLE and run.flow.command is None


def test_rework_inspection_keeps_all_reported_residue():
    """청소 목표가 바뀌어도 검사 범위는 보고된 잔류 영역 전체를 포함한다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    left = (Box(2.95, 5.0, 3.25, 5.3), Box(3.5, 5.0, 3.7, 5.2))
    run.expect(Op.VERIFY, observation=seen(regions=left, coverage=1.0))
    run.expect(Op.REPORT)
    run.flow.on_clean_order(2)
    run.expect(Op.FOLD)          # 두 덩어리를 한 번에 닦으려고 가운데로 옮긴다
    run.expect(Op.ADJUST)
    run.expect(Op.LOOK)
    verify = run.expect(Op.VERIFY, observation=Observation(Verdict.UNKNOWN))
    assert verify.regions[0].x_max_m >= 3.7
    assert run.flow.command.op == Op.WAIT


def test_boundary_rework_uses_new_residue_extent_and_keeps_main_distance():
    """잔류 크기가 바뀌면 경계 목표도 갱신하되 액션의 0.80 m 계약을 유지."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN)
    residue = (Box(3.05, 5.10, 3.15, 5.20),)
    run.expect(Op.VERIFY, observation=seen(1.0, regions=residue, area=0.01))
    run.expect(Op.REPORT)
    run.flow.on_clean_order(2)
    run.expect(Op.FOLD)
    adjust = run.expect(Op.ADJUST)
    assert adjust.regions == residue and adjust.distance_m == pytest.approx(0.80)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen(0.8, regions=residue, area=0.01))
    assert run.expect(Op.CLEAN).attempt == 2


def test_spill_that_grew_while_closing_the_valve_is_used_for_the_approach():
    """2026-12-17 Isaac: 잠그는 동안 커졌는데 처음 크기로 다가가 차체가 누출에 너무 붙었다."""
    flow = Runner().flow
    flow._incident = _Incident('leak', (Box(3.0, 4.9, 3.2, 5.1),))
    flow._machine = type('M', (), {'state': State.CLOSE_VALVE})()
    flow.update_regions((Box(2.7, 4.6, 3.5, 5.4),))
    flow.update_regions((Box(3.0, 5.0, 3.1, 5.1),))          # 로봇이 가려 작게 보임
    assert flow._incident.regions == (Box(2.7, 4.6, 3.5, 5.4),)


TOO_CLOSE = 'Initial footprint clearance unavailable: 차체와 누출 간격 0.023 m < 0.050 m'


def test_too_close_to_adjust_backs_off_and_looks_again():
    """누출에 붙어 이동이 거절되면 물러나 다시 찍고 자리를 맞춘다."""
    run = Runner()
    run.to_tool_phase(1.2)
    run.expect(Op.FOLD)
    run.expect(Op.ADJUST, success=False, message=TOO_CLOSE)
    assert run.flow.state == State.BACK_OFF
    assert run.expect(Op.BACK_OFF).distance_m == FlowConfig().back_off_m
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen(1.2))
    run.expect(Op.FOLD)
    run.expect(Op.ADJUST)
    run.expect(Op.LOOK)
    run.expect(Op.VERIFY, observation=seen(0.8))
    assert run.expect(Op.REPORT).report == Report.TOOL_READY


def test_too_close_to_approach_backs_off_and_approaches_again():
    """처음 접근에서 거절돼도 물러나 다시 접근한다."""
    run = Runner()
    run.flow.on_phase('INSPECT_SOURCE')
    run.expect(Op.WAIT)
    run.expect(Op.FOLD)
    run.expect(Op.APPROACH, success=False, message=TOO_CLOSE)
    run.expect(Op.BACK_OFF)
    run.expect(Op.APPROACH)
    run.expect(Op.LOOK)


def test_back_off_is_limited():
    """물러나기를 다 쓰거나 물러나지 못하면 실패로 끝난다."""
    run = Runner(max_back_offs=1, motion_retries=0)
    run.flow.on_phase('INSPECT_SOURCE')
    run.expect(Op.WAIT)
    run.expect(Op.FOLD)
    run.expect(Op.APPROACH, success=False, message=TOO_CLOSE)
    run.expect(Op.BACK_OFF)
    run.expect(Op.APPROACH, success=False, message=TOO_CLOSE)
    assert run.flow.state == State.FAILED

    run = Runner()
    run.flow.on_phase('INSPECT_SOURCE')
    run.expect(Op.WAIT)
    run.expect(Op.FOLD)
    run.expect(Op.APPROACH, success=False, message=TOO_CLOSE)
    run.expect(Op.BACK_OFF, success=False, message='막힘')
    assert run.flow.state == State.FAILED


def test_strip_ignores_spills_outside_it():
    """여러 덩어리 중 이번 띠에 걸치지 않는 것은 빼고 자른다 (2026-12-17 Isaac 에서 노드가 죽은 경우)."""
    near, far = Box(4.4, 5.0, 5.2, 5.4), Box(4.6, 4.55, 5.0, 4.7)
    strip, = cleanable((near, far), 0.4, 0.9, (4.8, 6.2, -math.pi / 2))
    assert strip == Box(4.4, 5.0, 5.2, 5.4)


LONG = (Box(2.95, 4.9, 3.25, 5.9),)          # 앞뒤 1 m: 반씩 두 번 (2026-12-17 새 IBC 누출)


@pytest.mark.parametrize('passes, far_edge_m', [(2, 5.9), (1, 5.4)])
def test_recheck_after_first_half_looks_at_whole_spill_unless_one_pass(passes, far_edge_m):
    """반만 닦은 뒤 그 반만 다시 보면 나머지가 남아도 '깨끗'이 된다. 2번 모드는 전체를, 1번 모드는 닦은 반만 본다."""
    run = Runner(clean_depth_m=0.5, clean_passes=passes)
    run.to_source_check()
    run.expect(Op.VERIFY, observation=seen(0.8, regions=LONG))
    run.expect(Op.WAIT)
    run.expect(Op.VERIFY, observation=seen(0.8, regions=LONG))
    run.expect(Op.REPORT)
    run.flow.on_phase('AWAIT_TOOL')
    assert run.expect(Op.REPORT).report == Report.TOOL_READY
    run.flow.on_phase('CLEANING')
    run.flow.on_clean_order(1)
    strip, = run.expect(Op.CLEAN).regions
    assert math.isclose(strip.y_min_m, 4.9) and math.isclose(strip.y_max_m, 5.4)
    recheck = run.flow.command
    assert recheck.op == Op.VERIFY
    far = max(region.y_max_m for region in recheck.regions)
    assert far == pytest.approx(far_edge_m + FlowConfig().verify_margin_m)


def test_clean_passes_must_be_one_or_two():
    """화면에서 이상한 값이 와도 받지 않는다."""
    with pytest.raises(ValueError):
        FlowConfig(clean_passes=3)


def _finish_clean(run):
    """1회차 청소부터 '깨끗함' 보고 뒤 팔 접기까지."""
    run.to_cleaning()
    run.expect(Op.CLEAN)
    run.expect(Op.VERIFY, observation=Observation(Verdict.CLEAN, stamp='after'))
    run.expect(Op.REPORT)
    run.expect(Op.FOLD)


@pytest.mark.parametrize('success', [True, False])
def test_returns_home_after_cleaning_when_enabled(success):
    """지게차 통합 실행: 팔을 접은 뒤 시작 자리로 돌아간다. 못 돌아가도 청소는 끝났으니 사건은 끝낸다."""
    run = Runner(home_return_enabled=True, home_x_m=1.0, home_y_m=6.0)
    _finish_clean(run)
    assert run.flow.state == State.RETURN_HOME
    run.expect(Op.GO_HOME, success=success, message='Nav2 실패')
    assert run.flow.state == State.DONE and run.flow.ui_stage == 'done'
    assert ('못 돌아감' in run.flow.detail) is not success


def test_does_not_return_home_by_default():
    """기본값은 예전처럼 그 자리에서 끝낸다."""
    run = Runner()
    _finish_clean(run)
    assert run.flow.state == State.DONE and run.flow.command is None


# amr_control_node._verify 가 낸 실제 문구 (2026-12-21 Isaac)
NOT_CLOSED = '[VALVE_FAILED] 잠김 아님: 밸브 각도 23° (목표 0°)'


def _valve_run(**config):
    run = Runner(**config)
    run.flow.on_phase('INSPECT_SOURCE')
    run.flow.on_valve_order('N_2')
    run.expect(Op.WAIT)
    return run


def test_half_closed_valve_is_closed_again():
    """손을 놓은 뒤 덜 잠긴 것으로 나오면 같은 밸브를 다시 잠그게 하고, 되면 그대로 다음 단계로 간다."""
    run = _valve_run()
    first = run.expect(Op.CLOSE_VALVE, success=False, message=NOT_CLOSED)
    again = run.flow.command
    assert (again.op, again.tank_id, again.attempt) == (Op.CLOSE_VALVE, 'N_2', 1)
    assert again.number != first.number
    assert run.flow.state == State.CLOSE_VALVE
    run.expect(Op.CLOSE_VALVE)
    assert run.flow.state == State.FOLD_APPROACH


def test_valve_retries_are_limited():
    """valve_retries 번 다시 해도 안 잠기면 실패로 끝내 운영자를 부른다."""
    run = _valve_run(valve_retries=2)
    for _ in range(3):
        run.expect(Op.CLOSE_VALVE, success=False, message=NOT_CLOSED)
    assert run.flow.state == State.FAILED
    assert run.flow.command is None


def test_valve_is_not_retried_when_stopped_holding_the_handle():
    """팔이 도중에 멈춘 실패(손잡이를 쥐고 있을 수 있음)나 0 회 설정은 다시 하지 않는다."""
    run = _valve_run()
    run.expect(Op.CLOSE_VALVE, success=False, message='[TIMEOUT] 팔이 목표 자세에 도착하지 못함 (최대 오차 3.5°)')
    assert run.flow.state == State.FAILED
    run = _valve_run(valve_retries=0)
    run.expect(Op.CLOSE_VALVE, success=False, message=NOT_CLOSED)
    assert run.flow.state == State.FAILED


def test_negative_valve_retries_is_refused():
    """음수 재시도 횟수는 설정 단계에서 막는다."""
    with pytest.raises(ValueError):
        FlowConfig(valve_retries=-1)


@pytest.mark.parametrize('robot, right_side', [
    ((-1.6, 0.0, 0.0), ('y_min_m', -0.5)),             # +x 를 보면 오른쪽은 -y
    ((1.6, 0.0, math.pi), ('y_max_m', 0.5)),           # -x 를 보면 오른쪽은 +y (예전에는 이쪽이 잘렸다)
    ((0.0, -1.6, math.pi / 2), ('x_max_m', 0.5)),      # +y 를 보면 오른쪽은 +x (예전에는 잘렸다)
    ((0.0, 1.6, -math.pi / 2), ('x_min_m', -0.5)),     # -y 를 보면 오른쪽은 -x
])
def test_wide_spill_keeps_the_robot_right_edge(robot, right_side):
    """폭이 clean_width_m 보다 넓으면 습식 청소기가 시작하는 로봇 오른쪽 끝을 남기고 폭만큼 자른다."""
    strip, = cleanable((Box(-0.5, -0.5, 0.5, 0.5),), 0.5, 0.9, robot)
    name, value = right_side
    assert math.isclose(getattr(strip, name), value)
    side = ('x_min_m', 'x_max_m') if name.startswith('x') else ('y_min_m', 'y_max_m')
    assert math.isclose(getattr(strip, side[1]) - getattr(strip, side[0]), 0.9)
