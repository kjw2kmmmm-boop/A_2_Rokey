"""
1차 통합용 손목 확인 대역 (ROS 없음).

1차는 '분기 이벤트(오염 탐지·청소 결과)는 합격' 으로 판정하므로 손목 카메라 대신 정해진 답을 준다:
청소 전에는 '남음(REMAIN)', 그 사건의 흡입이 끝난 뒤에는 '깨끗함(CLEAN)'.

leak_response 는 확인할 때 누출 범위에 verify_margin_m 를 더해 보낸다. 대역은 그만큼 빼서 돌려줘야
누출 크기가 부풀지 않는다 (부풀면 '누출이 너무 큼' 으로 멈춘다).
메인 통합에서는 쓰지 않는다 (wrist_inspector 를 쓴다).
"""
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Box = Tuple[float, float, float, float]      # (x_min, y_min, x_max, y_max) m

VERDICT_CLEAN = 1    # VerifyArea.CLEAN 과 같은 값
VERDICT_REMAIN = 2   # VerifyArea.REMAIN 과 같은 값


@dataclass
class StubAnswer:
    """VerifyArea 응답에 넣을 값."""

    verdict: int
    remaining: List[Box]
    residual_area_m2: float
    message: str


class Phase1VerifyStub:
    """사건별로 흡입이 끝났는지 기억하고 정해진 판정을 돌려준다."""

    def __init__(self, verify_margin_m: float, min_half_m: float = 0.02):
        """verify_margin_m: leak_response.yaml 의 값과 같게 (m). min_half_m: 줄인 뒤 최소 반 폭 (m)."""
        if verify_margin_m < 0.0 or min_half_m <= 0.0:
            raise ValueError('verify_margin_m 은 0 이상, min_half_m 은 0 보다 커야 합니다')
        self.verify_margin_m = verify_margin_m
        self.min_half_m = min_half_m
        self._cleaned: set = set()
        self._last_incident: Optional[str] = None

    def mark_cleaned(self, incident_id: str) -> None:
        """그 사건의 흡입 동작이 끝났다고 기록한다."""
        self._cleaned.add(incident_id or self._last_incident or '')

    def answer(self, incident_id: str, regions: Sequence[Box]) -> StubAnswer:
        """요청 구역(여유 포함)을 받아 판정을 돌려준다. 구역이 없으면 ValueError."""
        if not regions:
            raise ValueError('확인할 구역이 없습니다')
        self._last_incident = incident_id
        if incident_id in self._cleaned:
            return StubAnswer(VERDICT_CLEAN, [], 0.0, '[1차 대역] 흡입 완료 → 깨끗함')
        x_min = min(r[0] for r in regions)
        y_min = min(r[1] for r in regions)
        x_max = max(r[2] for r in regions)
        y_max = max(r[3] for r in regions)
        box = _shrink((x_min, y_min, x_max, y_max), self.verify_margin_m, self.min_half_m)
        area = (box[2] - box[0]) * (box[3] - box[1])
        return StubAnswer(VERDICT_REMAIN, [box], area, '[1차 대역] 청소 전 → 남음')


def _shrink(box: Box, margin_m: float, min_half_m: float) -> Box:
    cx, cy = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
    half_x = max((box[2] - box[0]) / 2.0 - margin_m, min_half_m)
    half_y = max((box[3] - box[1]) / 2.0 - margin_m, min_half_m)
    return (cx - half_x, cy - half_y, cx + half_x, cy + half_y)
