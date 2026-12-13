"""
task_manager_node가 쓰는 입력 검사와 시계 감시 (순수 Python, ROS 비의존).

2차 코드 평가에서 나온 노드 쪽 구멍을 ROS 없이 시험할 수 있게 분리했다.
  - parse_leak_event: /leak_event JSON 형식 검사. 형식이 틀리면 ValueError (노드는 경고 후 무시)
  - ClockWatch: use_sim_time일 때 /clock 정지·되감기 감지
  - RepeatLimiter: 고장 잠금 중 대체 정지 요청을 일정 주기로만 다시 보낸다
"""

from dataclasses import dataclass
from enum import auto, Enum
import json
from math import isfinite
from typing import Optional

LEAK_STAGE_DETECTED = 'detected'


@dataclass(frozen=True)
class LeakEventInput:
    """검사를 통과한 유출 이벤트. 좌표는 map 기준 m."""

    event_id: str
    source: str
    zone: str
    x_m: float
    y_m: float


def parse_leak_event(text: str) -> Optional[LeakEventInput]:
    """
    /leak_event JSON을 검사한다.

    stage가 detected가 아니면 None(다른 단계는 Task Manager가 쓰지 않음).
    객체가 아니거나, event_id가 없거나, x/y가 유한한 숫자가 아니면 ValueError.
    x/y가 없는(null) 이벤트도 1차 범위에서는 ValueError로 거절한다(위치 없는 유출은 보류 결정).
    """
    data = json.loads(text)
    if not isinstance(data, dict):
        raise ValueError(f'JSON 객체가 아닙니다: {type(data).__name__}')
    if data.get('stage') != LEAK_STAGE_DETECTED:
        return None
    event_id = data.get('event_id')
    if not isinstance(event_id, str) or not event_id:
        raise ValueError('event_id가 없습니다.')
    coordinates = []
    for name in ('x', 'y'):
        value = data.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{name} 좌표가 숫자가 아닙니다: {value!r}')
        try:
            # 아주 큰 정수(1e400 크기의 int)는 float 변환에서 OverflowError가 난다.
            number = float(value)
        except OverflowError as error:
            raise ValueError(f'{name} 좌표가 너무 큽니다.') from error
        if not isfinite(number):
            raise ValueError(f'{name} 좌표가 유한한 숫자가 아닙니다: {value!r}')
        coordinates.append(number)
    return LeakEventInput(event_id, str(data.get('source', 'cctv')), str(data.get('zone', '')),
                          coordinates[0], coordinates[1])


class ClockEvent(Enum):
    """시계 감시 결과."""

    OK = auto()
    WAITING = auto()   # 아직 /clock을 못 받음(시각 0)
    STALLED = auto()   # 시뮬레이션 시각이 멈춤
    REWOUND = auto()   # 시뮬레이션 시각이 되돌아감


class ClockWatch:
    """
    ROS 시각(sim)과 단조 시각(steady)을 비교해 /clock 정지와 되감기를 감지한다.

    tick 타이머는 단조 시계로 돌리므로 /clock이 멈춰도 이 감시는 계속 돈다.
    """

    def __init__(self, stall_timeout_sec: float, rewind_tolerance_sec: float) -> None:
        """정지 판단 시간과 되감기 허용 오차(s)를 받는다."""
        for name, value in (('stall_timeout_sec', stall_timeout_sec),
                            ('rewind_tolerance_sec', rewind_tolerance_sec)):
            if not isfinite(value) or value <= 0:
                raise ValueError(f'{name}은 양의 유한값이어야 합니다: {value!r}')
        self._stall_timeout_sec = stall_timeout_sec
        self._rewind_tolerance_sec = rewind_tolerance_sec
        self._last_sim_sec: Optional[float] = None
        self._last_change_steady_sec: Optional[float] = None

    def update(self, sim_sec: float, steady_sec: float) -> ClockEvent:
        """현재 두 시각을 넣고 상태를 받는다. 되감기를 알린 뒤에는 새 시각을 기준으로 다시 잰다."""
        if sim_sec <= 0:
            return ClockEvent.WAITING
        last = self._last_sim_sec
        if last is None or sim_sec > last:
            self._last_sim_sec, self._last_change_steady_sec = sim_sec, steady_sec
            return ClockEvent.OK
        if sim_sec < last - self._rewind_tolerance_sec:
            self._last_sim_sec, self._last_change_steady_sec = sim_sec, steady_sec
            return ClockEvent.REWOUND
        if steady_sec - self._last_change_steady_sec >= self._stall_timeout_sec:
            return ClockEvent.STALLED
        return ClockEvent.OK


class RepeatLimiter:
    """같은 동작을 period_sec보다 자주 하지 않게 한다(단조 시각 기준)."""

    def __init__(self, period_sec: float) -> None:
        """반복 최소 간격(s)을 받는다."""
        if not isfinite(period_sec) or period_sec <= 0:
            raise ValueError(f'period_sec은 양의 유한값이어야 합니다: {period_sec!r}')
        self._period_sec = period_sec
        self._last_sec: Optional[float] = None

    def ready(self, now_sec: float) -> bool:
        """지금 해도 되면 True를 돌려주고 시각을 기록한다."""
        if self._last_sec is not None and now_sec - self._last_sec < self._period_sec:
            return False
        self._last_sec = now_sec
        return True
