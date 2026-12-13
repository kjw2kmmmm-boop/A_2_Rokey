"""
phase1_judge: 1차 통합 시험 중 각 단계의 모션이 끝났는지 모아 판정표를 남기는 관찰 노드. 로봇을 움직이지 않는다.

구독
  /leak_event (std_msgs/String, JSON): 누출 대응 단계 (stage)
  <액션>/_action/status (action_msgs/GoalStatusArray): 목표의 끝 상태
    (/spill_approach/navigate, /arm_control/move_arm, /arm_control/clean_area)
파라미터
  output_dir (str, 기본 ~/phase1_judge): 판정 결과 JSON 을 남길 폴더
결과
  흐름이 done/failed 가 되거나 노드가 끝날 때 판정표를 로그로 찍고 JSON 으로 저장한다.
"""
import json
from pathlib import Path

from action_msgs.msg import GoalStatusArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from solvent.common.constants import LEAK_EVENT_TOPIC
from solvent.common.node_runner import run_node
from solvent.task_manager.phase1_judge import DEFAULT_STEPS, MotionJudge
from std_msgs.msg import String

# 액션 상태 토픽은 transient_local 로 발행된다 (늦게 켜도 마지막 상태를 받는다)
STATUS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Phase1JudgeNode(Node):
    """액션 상태와 누출 단계를 모아 판정표를 남긴다."""

    def __init__(self) -> None:
        """구독을 열고 출력 폴더를 만든다."""
        super().__init__('phase1_judge')
        self.output_dir = Path(str(self.declare_parameter(
            'output_dir', '~/phase1_judge').value)).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.judge = MotionJudge()
        self._written = False
        self.started = self.get_clock().now()
        self.create_subscription(String, LEAK_EVENT_TOPIC, self._on_leak_event, 10)
        for _, action in DEFAULT_STEPS:
            self.create_subscription(GoalStatusArray, f'{action}/_action/status',
                                     lambda msg, name=action: self._on_status(name, msg),
                                     STATUS_QOS)
        self.get_logger().info(f'1차 판정 시작, 결과 폴더 {self.output_dir}')

    def _now_sec(self) -> float:
        return (self.get_clock().now() - self.started).nanoseconds * 1e-9

    def _on_status(self, action: str, msg: GoalStatusArray) -> None:
        for item in msg.status_list:
            goal_id = bytes(item.goal_info.goal_id.uuid).hex()
            self.judge.record_goal(action, goal_id, item.status, self._now_sec())

    def _on_leak_event(self, msg: String) -> None:
        try:
            stage = json.loads(msg.data).get('stage', '')
        except (ValueError, AttributeError) as error:
            self.get_logger().warn(f'/leak_event 를 읽지 못함: {error}')
            return
        self.judge.record_stage(stage, self._now_sec())
        self.get_logger().info(f'누출 단계: {stage}')
        if self.judge.flow_state and not self._written:
            self._write()

    def _write(self) -> None:
        self._written = True
        stamp = self.get_clock().now().nanoseconds // 1_000_000_000
        path = self.output_dir / f'phase1_judge_{stamp}.json'
        data = {'passed': self.judge.passed(), 'flow': self.judge.flow_state,
                'stages': self.judge.stages,
                'steps': [vars(r) for r in self.judge.results()]}
        path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        (self.get_logger().info if self.judge.passed() else self.get_logger().error)(
            f'1차 판정\n{self.judge.table()}\n저장: {path}')

    def stop_safely(self) -> None:
        """끝날 때 아직 저장하지 않았으면 지금까지 모은 것으로 저장한다 (로봇은 움직이지 않는다)."""
        if not self._written:
            self._write()


def main(args=None) -> int:
    """노드를 실행한다."""
    return run_node(Phase1JudgeNode, args=args)


if __name__ == '__main__':
    raise SystemExit(main())
