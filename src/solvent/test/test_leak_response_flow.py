"""누출 대응 순서(leak_response_flow) 시험. ROS 없이 돈다."""
import pytest
from solvent.common.constants import NOTHING_TO_CLEAN
from solvent.task_manager.leak_response_flow import (
    cleanable, drop_specks, FlowConfig, LeakResponseFlow, Observation, Op, Report, spill_offset,
    State, Verdict,
)
from solvent.vision.spill_tracker import Box

SPILL = (Box(2.95, 5.0, 3.25, 5.3),)          # 중심 (3.1, 5.15), 지름 0.3 m
NORTH = 1.5707963


def robot_at(distance_m):
    """누출 남쪽 distance_m 에서 북쪽을 보는 로봇."""
    return (3.1, 5.15 - distance_m, NORTH)


def seen(distance_m=0.8, regions=SPILL, area=0.07, verdict=Verdict.REMAIN):
    """비전 확인 결과."""
    return Observation(verdict, regions, area, robot_at(distance_m), 'stamp')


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
    """남았으면 다음 회차 지시를 기다렸다가 남은 범위만 닦는다."""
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


def test_too_big_spill_is_cleaned_at_its_center():
    """한 자리에서 다 못 닦는 크기면 가운데만 닦는다."""
    box = cleanable((Box(2.8, 4.85, 3.4, 5.45),), 0.5)[0]
    assert (box.x_min_m, box.y_min_m, box.x_max_m, box.y_max_m) == pytest.approx(
        (2.85, 4.9, 3.35, 5.4))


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


def test_second_pass_with_nothing_to_clean_is_done():
    """2회차에 닦을 것이 없으면 비전이 남았다고 해도 완료한다. 1회차에는 비전 판정을 따른다."""
    run = Runner()
    run.to_cleaning()
    run.expect(Op.CLEAN, message=NOTHING_TO_CLEAN)
    run.expect(Op.VERIFY, observation=seen())
    assert run.expect(Op.REPORT).verdict == Verdict.REMAIN
    run.flow.on_clean_order(2)
    run.expect(Op.CLEAN, message=f'{NOTHING_TO_CLEAN} (이미 다 닦임), 확인 자세 도착')
    run.expect(Op.VERIFY, observation=seen())
    assert run.expect(Op.REPORT).verdict == Verdict.CLEAN
    run.expect(Op.FOLD)
    assert run.flow.state == State.DONE
