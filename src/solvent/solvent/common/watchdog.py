"""
데이터·명령이 끊겼는지 판단하는 순수 로직 (ROS 없이 테스트 가능).

AGENTS.md 8번: 이동·팔 명령을 받는 노드는 명령이 일정 시간 안 오면 스스로 멈춰야 하고,
센서 값이 오래되면 그 값으로 판단하지 않는다. 노드마다 '마지막 수신 시각 + 비교'를 따로 짜지 않게 모았다.

시간(now_sec)은 호출하는 쪽이 넘긴다: 노드는 self.get_clock().now().nanoseconds * 1e-9 (use_sim_time 대응),
시뮬레이션 시계가 멈춰도 지켜야 하는 안전 감시는 time.monotonic().
"""
from typing import Optional

# 노드 안에서 쓰는 모양
# self.cmd_watch = FreshnessWatch(timeout_sec=0.5)
# def on_cmd(self, msg):  self.cmd_watch.mark(self.now_sec())
# def control(self):
#     if not self.cmd_watch.is_fresh(self.now_sec()):
#         self.publish_stop()
#         return


class FreshnessWatch:
    """마지막으로 받은 시각을 기억하고, timeout_sec 안에 다시 받았는지 알려 준다."""

    def __init__(self, timeout_sec: float):
        """timeout_sec: 이 시간(초)을 넘기면 끊긴 것으로 본다. 0 보다 커야 한다."""
        if not timeout_sec > 0.0:
            raise ValueError(f'timeout_sec 는 0 보다 커야 합니다: {timeout_sec}')
        self.timeout_sec = float(timeout_sec)
        self.last_sec: Optional[float] = None

    def mark(self, now_sec: float) -> None:
        """방금 받았다고 기록한다."""
        self.last_sec = float(now_sec)

    def reset(self) -> None:
        """받은 적 없는 상태로 되돌린다 (재시작·모드 전환 때)."""
        self.last_sec = None

    @property
    def ever_received(self) -> bool:
        """한 번이라도 받았는지."""
        return self.last_sec is not None

    def age_sec(self, now_sec: float) -> Optional[float]:
        """마지막으로 받은 뒤 지난 시간 (초). 한 번도 안 받았으면 None."""
        return None if self.last_sec is None else now_sec - self.last_sec

    def is_fresh(self, now_sec: float) -> bool:
        """
        timeout_sec 안에 받았으면 True.

        한 번도 안 받았거나, 시계가 거꾸로 갔으면 (시뮬레이션 리셋 등) False 로 본다: 애매하면 안전한 쪽.
        """
        age = self.age_sec(now_sec)
        return age is not None and 0.0 <= age <= self.timeout_sec
