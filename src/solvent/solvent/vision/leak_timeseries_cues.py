"""
누출 마스크가 시간에 따라 변하는 모양을 보고 '액체가 번지는 것 같은지' 점수(0~1)를 매기는 모듈.

면적만 보면 다가오는 물체나 서서히 변하는 조명도 '커지는 누출'로 보인다. 그래서 YOLO-seg 마스크에서 여섯 가지를 더 본다.
- onset   : 조금씩 커졌는가 (놓고 간 물체는 한 번에 제 크기로 나타난다)
- border  : 화면 안에서 시작했는가 (들어오는 물체·그림자는 화면 가장자리에 걸친 채 커진다)
- keep    : 조금 전에 젖은 곳이 지금도 젖어 있는가 (액체는 넓어지기만 하고, 움직이는 물체는 지나간 자리가 빈다)
- center  : 마스크 크기에 비해 중심이 얼마나 움직였는가
- shape   : 속이 찬 한 덩어리인가 (잡음·조명 얼룩은 조각나거나 들쭉날쭉하다)
- color   : 바닥과의 색 차이가 일정한가, 마스크 바깥 바닥 색은 그대로인가 (조명 변화는 둘 다 변한다)

점수는 단서들의 곱이다. 하나라도 분명히 어긋나면 낮아지고, reason 에 가장 어긋난 단서 이름이 남는다.
점수가 낮아도 '누출 아님'이 아니다. TankLeakTimeSeries 는 확정만 미루고 needs_check 로 알린다.

ROS 와 YOLO 없이 동작한다. 입력은 바닥 감시 구역의 마스크(uint8)와 BGR 사진, 정상 바닥 사진이다.
"""
from collections import deque
from dataclasses import dataclass, field
import math
from typing import Deque, Dict, Optional, Tuple

import cv2
import numpy as np

CUE_NAMES = ('onset', 'border', 'keep', 'center', 'shape', 'color')


@dataclass
class CueParams:
    """단서별 (점수 0 이 되는 값, 점수 1 이 되는 값)과 시간 창. 사이는 직선으로 잇는다."""

    window_sec: float = 8.0                                 # 최근 이 시간의 변화를 본다
    keep_lag_sec: float = 3.0                               # 이 시간 전 마스크와 겹침을 비교한다
    min_area_px: int = 12                                   # 이보다 작은 마스크는 모양을 믿지 않는다
    onset_range: Tuple[float, float] = (0.7, 0.4)           # 한 번에 나타난 넓이 / 지금 넓이
    border_range: Tuple[float, float] = (0.6, 0.3)          # 최근 프레임 중 화면 가장자리에 닿은 비율
    keep_range: Tuple[float, float] = (0.65, 0.88)          # 전에 젖은 곳 중 지금도 젖은 비율
    center_range: Tuple[float, float] = (1.3, 0.6)          # 중심 이동 거리 / 현재 반지름
    shape_range: Tuple[float, float] = (0.45, 0.75)         # 마스크 넓이 / 볼록 껍질 넓이
    contrast_range: Tuple[float, float] = (0.7, 0.3)        # 색 차이 변화량 / 평균 색 차이
    background_range: Tuple[float, float] = (0.6, 0.25)     # 바깥 바닥 색 변화 / 마스크 색 차이
    background_margin_px: int = 5                           # 마스크 경계 번짐을 바깥 바닥에서 뺀다
    min_samples: int = 4                                    # 이보다 적으면 onset·border 만 본다
    early_score_limit: float = 0.5                          # 자료가 찰 때까지 점수 상한 (빠른 확정 금지)


@dataclass
class CueScore:
    """한 시점의 판단. score 가 None 이면 마스크가 없어 판단할 것이 없다."""

    score: Optional[float] = None
    reason: str = ''
    cues: Dict[str, float] = field(default_factory=dict)


@dataclass
class _Sample:
    time_sec: float
    mask: np.ndarray
    center_px: np.ndarray
    radius_px: float
    solidity: float
    touches_border: bool
    contrast: Optional[float]
    background: Optional[float]


def _ramp(value: float, limits: Tuple[float, float]) -> float:
    """값을 점수로 바꾼다 (limits[0] 에서 0, limits[1] 에서 1 이 되는 직선)."""
    return float(np.clip((value - limits[0]) / (limits[1] - limits[0]), 0.0, 1.0))


def _main_blob(mask: np.ndarray) -> Tuple[float, bool]:
    """(가장 큰 덩어리가 속이 찬 정도 x 전체에서 차지하는 비율, 그 덩어리가 화면 가장자리에 닿는지)."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    largest = max(contours, key=cv2.contourArea)
    area = float(np.count_nonzero(mask))
    filled = np.zeros_like(mask)
    cv2.drawContours(filled, [largest], -1, 255, thickness=-1)
    hull = np.zeros_like(mask)
    cv2.fillConvexPoly(hull, cv2.convexHull(largest), 255)
    main = float(np.count_nonzero((filled > 0) & (mask > 0)))
    x, y, width, height = cv2.boundingRect(largest)
    touches = x <= 1 or y <= 1 or x + width >= mask.shape[1] - 1 or y + height >= mask.shape[0] - 1
    return main / max(1.0, float(np.count_nonzero(hull))) * main / area, touches


class LeakCueTracker:
    """탱크 하나의 마스크 흐름에서 단서 점수를 계산한다."""

    def __init__(self, params: Optional[CueParams] = None,
                 enabled: Tuple[str, ...] = CUE_NAMES) -> None:
        """enabled: 점수에 쓸 단서 (어느 단서가 효과가 있는지 비교할 때 줄인다)."""
        unknown = set(enabled) - set(CUE_NAMES)
        if unknown:
            raise ValueError(f'모르는 단서: {sorted(unknown)}')
        self.params = params or CueParams()
        self.enabled = enabled
        self._samples: Deque[_Sample] = deque()
        self._jump_px = 0.0                     # 한 번에 나타난 가장 큰 넓이
        self._last_call_sec: Optional[float] = None
        self._was_occluded = False

    def reset(self) -> None:
        """방제 완료 또는 탱크 교체 후 기록을 지운다."""
        self._samples.clear()
        self._jump_px = 0.0
        self._last_call_sec = None
        self._was_occluded = False

    def update(self, time_sec: float, mask: np.ndarray, image_bgr: Optional[np.ndarray] = None,
               reference_bgr: Optional[np.ndarray] = None, occluded: bool = False) -> CueScore:
        """
        마스크 한 장을 더하고 지금까지의 점수를 준다.

        image_bgr·reference_bgr: 마스크와 같은 크기의 현재 사진과 정상 바닥 사진. 없으면 color 단서는 빼고 판단한다.
        occluded: 로봇이 가린 프레임은 기록하지 않는다 (가린 마스크로 '줄었다'고 판단하지 않게).
        """
        mask = (np.asarray(mask) > 0).astype(np.uint8) * 255
        if occluded:
            # 가린 시간은 없던 것으로 친다. 창에서 밀려나면 다시 보일 때 '한 번에 나타난 물체'로 착각한다
            hidden_sec = 0.0 if self._last_call_sec is None else time_sec - self._last_call_sec
            for sample in self._samples:
                sample.time_sec += hidden_sec
            self._last_call_sec, self._was_occluded = time_sec, True
            return self._score()
        self._last_call_sec = time_sec
        while self._samples and time_sec - self._samples[0].time_sec > self.params.window_sec:
            self._samples.popleft()
        area = int(np.count_nonzero(mask))
        if area >= self.params.min_area_px:
            largest = max((np.count_nonzero(s.mask) for s in self._samples), default=0)
            if not self._samples:
                self._jump_px = 0.0
            if not self._was_occluded:          # 가려진 동안 커진 것은 한 번에 나타난 것이 아니다
                self._jump_px = max(self._jump_px, float(area - largest))
            self._was_occluded = False
            rows, cols = np.nonzero(mask)
            contrast, background = self._colors(mask, image_bgr, reference_bgr)
            self._samples.append(_Sample(
                time_sec, mask, np.array([cols.mean(), rows.mean()]), math.sqrt(area / math.pi),
                *_main_blob(mask), contrast, background))
        return self._score()

    def _colors(self, mask: np.ndarray, image: Optional[np.ndarray],
                reference: Optional[np.ndarray]) -> Tuple[Optional[float], Optional[float]]:
        """(마스크 안의 색 차이, 바깥 바닥의 색 변화). Lab 색 거리의 중앙값이다."""
        if image is None or reference is None:
            return None, None
        if image.shape[:2] != mask.shape or reference.shape[:2] != mask.shape:
            raise ValueError('마스크, 사진, 정상 바닥 사진의 크기가 같아야 합니다')
        smooth = [cv2.cvtColor(cv2.GaussianBlur(i, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
                  for i in (image, reference)]
        change = smooth[0] - smooth[1]
        size = 2 * self.params.background_margin_px + 1
        outside = cv2.dilate(mask, np.ones((size, size), np.uint8)) == 0
        inside_shift = float(np.linalg.norm(np.median(change[mask > 0], axis=0)))
        if not outside.any():
            return inside_shift, None
        return inside_shift, float(np.linalg.norm(np.median(change[outside], axis=0)))

    def _score(self) -> CueScore:
        params, samples = self.params, list(self._samples)
        if not samples:
            return CueScore()
        area = float(np.median([np.count_nonzero(s.mask) for s in samples[-3:]]))
        cues: Dict[str, float] = {
            'onset': _ramp(self._jump_px / area, params.onset_range),
            'border': _ramp(float(np.mean([s.touches_border for s in samples])),
                            params.border_range)}
        if len(samples) < params.min_samples:
            return self._combine(cues, early=True)
        kept = []
        for i, now in enumerate(samples):
            past = [s for s in samples[:i] if now.time_sec - s.time_sec >= params.keep_lag_sec]
            if past:
                before = past[-1].mask > 0
                kept.append(np.count_nonzero(before & (now.mask > 0)) / np.count_nonzero(before))
        if not kept:
            return self._combine(cues, early=True)
        cues['keep'] = _ramp(float(np.median(kept)), params.keep_range)

        # 양 끝은 몇 장의 중앙값을 써 마스크 한 장의 잡음에 흔들리지 않게 한다
        edge = max(1, len(samples) // 4)
        first, last = samples[:edge], samples[-edge:]
        moved = np.linalg.norm(np.median([s.center_px for s in last], axis=0)
                               - np.median([s.center_px for s in first], axis=0))
        radius = float(np.median([s.radius_px for s in last]))
        cues['center'] = _ramp(float(moved) / radius, params.center_range)
        cues['shape'] = _ramp(float(np.median([s.solidity for s in samples])), params.shape_range)

        contrasts = [s.contrast for s in samples if s.contrast is not None]
        if len(contrasts) == len(samples):
            average = max(1e-6, float(np.mean(contrasts)))
            change = abs(np.median([s.contrast for s in last])
                         - np.median([s.contrast for s in first])) / average
            cues['color'] = _ramp(change, params.contrast_range)
            outside = [s.background for s in samples if s.background is not None]
            if outside:
                cues['color'] *= _ramp(float(np.median(outside)) / average, params.background_range)

        return self._combine(cues, early=False)

    def _combine(self, cues: Dict[str, float], early: bool) -> CueScore:
        """켜 둔 단서만 곱한다. early: 시간 흐름 단서가 아직 없어 '누출 같다'고 밀어주지 않는다."""
        cues = {name: value for name, value in cues.items() if name in self.enabled}
        score = float(np.prod(list(cues.values()))) if cues else 1.0
        if early:
            score = min(score, self.params.early_score_limit)
        reason = min(cues, key=cues.get) if cues else ''
        return CueScore(score, reason if cues and cues[reason] < 1.0 else '', cues)
