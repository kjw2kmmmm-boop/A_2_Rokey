"""phase1_judge (1차 모션 완료 판정) 시험."""
from solvent.task_manager.phase1_judge import (
    MotionJudge, STATUS_ABORTED, STATUS_SUCCEEDED,
)

NAV, ARM, CLEAN = '/spill_approach/navigate', '/arm_control/move_arm', '/arm_control/clean_area'


def _all_steps_succeeded(judge: MotionJudge) -> None:
    for index, action in enumerate((NAV, ARM, CLEAN)):
        judge.record_goal(action, f'g{index}', STATUS_SUCCEEDED, float(index))


def test_all_motions_done_and_flow_done_passes():
    """모든 단계 목표가 성공하고 흐름이 done 이면 합격."""
    judge = MotionJudge()
    _all_steps_succeeded(judge)
    for stage in ('detected', 'approaching', 'cleaning', 'done'):
        judge.record_stage(stage, 0.0)
    assert judge.passed()
    assert '합격' in judge.table()


def test_last_goal_aborted_is_not_done():
    """재시도 끝에 마지막 목표가 중단이면 그 단계는 미완료."""
    judge = MotionJudge()
    _all_steps_succeeded(judge)
    judge.record_goal(CLEAN, 'g9', STATUS_ABORTED, 10.0)
    judge.record_stage('done', 11.0)
    clean = [r for r in judge.results() if r.action == CLEAN][0]
    assert not clean.done and clean.last_status == 'ABORTED'
    assert not judge.passed()


def test_flow_failed_or_running_does_not_pass():
    """흐름이 failed 이거나 아직 끝나지 않았으면 불합격."""
    judge = MotionJudge()
    _all_steps_succeeded(judge)
    assert judge.flow_state is None and not judge.passed()
    judge.record_stage('failed', 1.0)
    assert judge.flow_state == 'failed' and not judge.passed()


def test_status_and_stage_are_recorded_once():
    """같은 목표의 끝 상태와 같은 단계 반복은 한 번만 남긴다."""
    judge = MotionJudge()
    judge.record_goal(NAV, 'g1', 2, 0.0)                 # 실행 중(2)은 무시
    judge.record_goal(NAV, 'g1', STATUS_SUCCEEDED, 1.0)
    judge.record_goal(NAV, 'g1', STATUS_SUCCEEDED, 2.0)
    judge.record_stage('approaching', 0.0)
    judge.record_stage('approaching', 1.0)
    assert judge.results()[0].goals == 1
    assert len(judge.stages) == 1
