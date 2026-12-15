"""
실제 도구로 닦기: Isaac 의 leak_clean_bridge.py 와 주고받는 JSON 과 진행 판단 (ROS 없음).

집기·닦기·반납은 Isaac 쪽이 하고, 이쪽은 닦을 범위를 정해 보내고 끝났는지·끊겼는지 본다.
시간은 호출하는 쪽이 time.monotonic() 으로 넘긴다 (시뮬레이션이 잠깐 멈추는 동안에도 감시해야 한다).
"""
import json
import math
from typing import Optional, Sequence

import numpy as np

STATE_DONE, STATE_FAILED = 'DONE', 'FAILED'
MIN_HALF_M = 0.01                 # 범위가 헤드보다 작을 때 헤드 가운데가 움직이는 최소 반 폭


def head_center_area(boxes: Sequence[Sequence[float]], base_in_map: np.ndarray,
                     head_length_m: float, head_width_m: float, margin_m: float) -> list:
    """
    누출 사각형들(map, m)을 다 덮으려면 헤드 가운데가 지나가야 하는 범위 (base_link, m).

    반환: [x_min, y_min, x_max, y_max]. 헤드는 긴 쪽(head_length_m)이 로봇 앞뒤 방향이고 옆으로 훑는다.
    margin_m: 누출보다 더 닦는 여유.
    """
    values = np.asarray([list(box) for box in boxes], float)
    if values.ndim != 2 or values.shape[1:] != (4,) or not np.isfinite(values).all():
        raise ValueError('[BAD_REQUEST] 누출 구역(regions)이 비었거나 숫자가 아닙니다')
    corners = np.array([(box[i], box[j], 0.0, 1.0)
                        for box in values for i in (0, 2) for j in (1, 3)])
    local = (np.linalg.inv(base_in_map) @ corners.T).T[:, :2]
    low, high = local.min(axis=0), local.max(axis=0)
    center = (low + high) / 2.0
    head_half = np.array([head_length_m, head_width_m]) / 2.0
    half = np.maximum((high - low) / 2.0 + margin_m - head_half, MIN_HALF_M)
    return [float(v) for v in (*(center - half), *(center + half))]


def parse_state(text: str) -> dict:
    """Isaac 상태 JSON. 필요한 값이 없으면 ValueError."""
    data = json.loads(text)
    if not isinstance(data, dict) or not isinstance(data.get('safe_to_move'), bool):
        raise ValueError('safe_to_move 가 없습니다')
    return {'id': data.get('id'), 'stage': str(data.get('stage', '')),
            'progress': float(data.get('progress', 0.0)), 'message': str(data.get('message', '')),
            'safe_to_move': data['safe_to_move']}


class PhysicalCleanJob:
    """청소 요청 한 건의 진행."""

    def __init__(self, job_id: str, area: Sequence[float], start_q: Sequence[float], now_sec: float,
                 accept_timeout_sec: float, state_timeout_sec: float, timeout_sec: float,
                 waypoints: Optional[Sequence[Sequence[float]]] = None):
        """accept: 받았다는 답, state: 상태가 끊긴 것으로 볼 시간, timeout: 전체 (모두 실제 시간 s)."""
        if not all(math.isfinite(float(v)) for v in (*area, *start_q)):
            raise ValueError('[BAD_REQUEST] 범위나 관절값이 숫자가 아닙니다')
        self.job_id = job_id
        self._start = {'id': job_id, 'action': 'start', 'area': [float(v) for v in area],
                       'start_q': [float(v) for v in start_q]}
        if waypoints is not None:
            self._start['waypoints'] = [[float(v) for v in p] for p in waypoints]
        self._began_sec = now_sec
        self._limits = accept_timeout_sec, state_timeout_sec, timeout_sec
        self._heard_sec: Optional[float] = None
        self.state: Optional[dict] = None

    def start_command(self) -> str:
        """시작 명령. 작업 중 계속 보내서 이쪽이 살아 있음을 알린다."""
        return json.dumps(self._start)

    def cancel_command(self) -> str:
        """멈춤 명령."""
        return json.dumps({'id': self.job_id, 'action': 'cancel'})

    def on_state(self, state: dict, now_sec: float) -> None:
        """parse_state 결과를 받는다. 다른 요청의 상태는 무시한다."""
        if state['id'] == self.job_id:
            self.state, self._heard_sec = state, now_sec

    @property
    def finished(self) -> bool:
        """Isaac 이 성공이나 실패로 끝냈는지 (더 움직이지 않는지)."""
        return self.state is not None and self.state['stage'] in (STATE_DONE, STATE_FAILED)

    def problem(self, now_sec: float) -> Optional[str]:
        """계속할 수 없는 이유. 없으면 None."""
        accept_sec, state_sec, total_sec = self._limits
        if self.state is not None and self.state['stage'] == STATE_FAILED:
            return f"[ROBOT_ERROR] {self.state['message']}"
        if self.finished:
            return None
        if self._heard_sec is None:
            if now_sec - self._began_sec > accept_sec:
                return ('[ROBOT_ERROR] Isaac 청소 연결이 답하지 않음 '
                        '(leak_clean_bridge.py 를 실행했는지 확인)')
        elif now_sec - self._heard_sec > state_sec:
            return f'[ROBOT_ERROR] Isaac 청소 상태가 {state_sec:.0f}초 끊김'
        if now_sec - self._began_sec > total_sec:
            return f'[TIMEOUT] 청소가 {total_sec:.0f}초 안에 끝나지 않음'
        return None
