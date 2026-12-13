"""
콜백을 막지 않는 서비스·액션 호출 대기 (AGENTS.md 7·8번: 콜백 안에서 블로킹 금지, 모든 호출에 타임아웃).

call_async() 가 돌려준 future 와 마감 시각을 같이 들고 있다가, 타이머 콜백에서 poll() 로 결과를 확인한다.
ROS 에 의존하지 않아(future 는 done/result/exception/cancel 만 쓰면 됨) 가짜 future 로 테스트할 수 있다.

    self.pending = PendingCall(client.call_async(request), now_sec,
                               timeout_sec=3.0, label='valve_close')
    ...
    def on_timer(self):
        status = self.pending.poll(self.now_sec())
        if status == PendingCall.DONE:      response = self.pending.result
        elif status in (PendingCall.TIMEOUT, PendingCall.FAILED):
            안전 처리 + error 로그 (self.pending.error)
"""
from typing import Any, Optional


class PendingCall:
    """진행 중인 비동기 호출 하나."""

    PENDING = 'pending'
    DONE = 'done'
    TIMEOUT = 'timeout'
    FAILED = 'failed'

    def __init__(self, future, now_sec: float, timeout_sec: float, label: str = ''):
        """
        호출 future 와 마감 시각을 기억한다.

        future: client.call_async(...) / action_client.send_goal_async(...) 반환값
        timeout_sec: 이 시간 안에 안 끝나면 TIMEOUT (0 보다 커야 함)
        label: 로그용 이름 (예: 'valve_close tank=A')
        """
        if not timeout_sec > 0.0:
            raise ValueError(f'timeout_sec 는 0 보다 커야 합니다: {timeout_sec}')
        self.future = future
        self.deadline_sec = float(now_sec) + float(timeout_sec)
        self.label = label
        self.status = self.PENDING
        self.result: Any = None
        self.error: Optional[str] = None

    def poll(self, now_sec: float) -> str:
        """
        상태를 갱신하고 돌려준다: PENDING, DONE, TIMEOUT, FAILED.

        한 번 끝난 상태(DONE/TIMEOUT/FAILED)는 바뀌지 않는다. TIMEOUT 이면 future 를 취소한다.
        응답이 None 이면(서비스 쪽 오류) FAILED 로 본다.
        """
        if self.status != self.PENDING:
            return self.status
        if self.future.done():
            exception = self.future.exception()
            if exception is not None:
                self.status, self.error = self.FAILED, f'{self.label}: {exception}'
            else:
                self.result = self.future.result()
                if self.result is None:
                    self.status, self.error = self.FAILED, f'{self.label}: 응답이 없습니다 (None)'
                else:
                    self.status = self.DONE
        elif now_sec > self.deadline_sec:
            self.future.cancel()
            self.status, self.error = self.TIMEOUT, f'{self.label}: 시간 초과'
        return self.status

    @property
    def finished(self) -> bool:
        """끝났는지 (성공·실패·시간 초과 모두)."""
        return self.status != self.PENDING
