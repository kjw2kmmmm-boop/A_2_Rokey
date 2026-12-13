"""
1차 통합 모션 완료 판정 (ROS 없음).

1차는 분기 이벤트(오염 탐지·청소 결과)를 합격으로 두고 '각 단계의 모션이 끝났나' 만 본다.
단계 = 액션 하나. 그 액션의 목표가 하나 이상 성공했고, 마지막 목표도 성공으로 끝났으면 완료다.
흐름 전체는 /leak_event 가 done 에 도달하면 완료, failed 면 실패다.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

STATUS_SUCCEEDED = 4     # action_msgs/GoalStatus 와 같은 값
STATUS_CANCELED = 5
STATUS_ABORTED = 6
FINAL_STATUSES = (STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED)
STATUS_NAMES = {STATUS_SUCCEEDED: 'SUCCEEDED', STATUS_CANCELED: 'CANCELED',
                STATUS_ABORTED: 'ABORTED'}

# (표에 쓰는 이름, 액션 이름). 순서대로 표에 나온다
DEFAULT_STEPS: Tuple[Tuple[str, str], ...] = (
    ('이동(접근·거리 맞추기)', '/spill_approach/navigate'),
    ('팔 자세(접기·확인 자세)', '/arm_control/move_arm'),
    ('흡입(하강·상승·접기)', '/arm_control/clean_area'),
)


@dataclass
class StepResult:
    """단계 하나의 판정."""

    label: str
    action: str
    goals: int
    succeeded: int
    last_status: str
    done: bool


@dataclass
class MotionJudge:
    """액션 목표의 끝 상태와 누출 단계를 모아 판정한다."""

    steps: Sequence[Tuple[str, str]] = DEFAULT_STEPS
    _goals: Dict[str, Dict[str, Tuple[float, int]]] = field(default_factory=dict)
    stages: List[Tuple[float, str]] = field(default_factory=list)

    def record_goal(self, action: str, goal_id: str, status: int, time_sec: float) -> None:
        """목표가 끝난 상태(성공·취소·중단)만 기록한다. 같은 목표는 처음 본 끝 상태를 쓴다."""
        if status not in FINAL_STATUSES:
            return
        self._goals.setdefault(action, {}).setdefault(goal_id, (time_sec, status))

    def record_stage(self, stage: str, time_sec: float) -> None:
        """/leak_event 의 단계를 바뀔 때만 기록한다."""
        if not self.stages or self.stages[-1][1] != stage:
            self.stages.append((time_sec, stage))

    @property
    def flow_state(self) -> Optional[str]:
        """'done' | 'failed' | None (아직 진행 중)."""
        for _, stage in reversed(self.stages):
            if stage in ('done', 'failed'):
                return stage
        return None

    def results(self) -> List[StepResult]:
        """단계별 판정 목록."""
        out = []
        for label, action in self.steps:
            goals = sorted(self._goals.get(action, {}).values())
            succeeded = sum(1 for _, status in goals if status == STATUS_SUCCEEDED)
            last = STATUS_NAMES[goals[-1][1]] if goals else '-'
            out.append(StepResult(label, action, len(goals), succeeded, last,
                                  succeeded > 0 and last == 'SUCCEEDED'))
        return out

    def passed(self) -> bool:
        """모든 단계 완료 + 흐름 done."""
        return self.flow_state == 'done' and all(r.done for r in self.results())

    def table(self) -> str:
        """사람이 읽는 판정 표."""
        lines = ['단계 | 목표 수 | 성공 | 마지막 | 판정']
        for r in self.results():
            lines.append(f'{r.label} | {r.goals} | {r.succeeded} | {r.last_status} | '
                         f'{"완료" if r.done else "미완료"}')
        lines.append(f'흐름: {" → ".join(s for _, s in self.stages) or "-"}')
        lines.append(f'전체: {"합격" if self.passed() else "불합격"}')
        return '\n'.join(lines)
