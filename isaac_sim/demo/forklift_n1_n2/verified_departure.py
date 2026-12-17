"""PhysX를 통과한 빈 지게차 출발 궤적의 실측 외곽을 사용한다."""
import json
from math import atan2, cos, radians, sin

import numpy as np

from forklift_cycle import DOCK_GATE_MARGIN_M, TURN_TOLERANCE_DEG

PARTS = ('body', 'fork')
PHASES = ('turn_one', 'forward', 'turn_two')


def angle(forward):
    """전륜축의 방향(rad)을 계산한다."""
    return atan2(forward[1], forward[0])


class VerifiedDeparture:
    """출발 자세를 맞추고 단계별 실측 범위와 충돌 검사용 외곽을 제공한다."""

    def __init__(self, path, body_clearance_m):
        reference = json.loads(path.read_text())
        self.site = reference['site']
        self.reference = np.asarray(reference['frames'][0]['axle'])
        self.reference_heading = angle(reference['frames'][0]['forward'])
        self.first_heading_deg = 195. if self.site == 'A' else 175.
        self.forward_heading_deg = None if self.site == 'A' else 170.
        self.max_forward_distance_m = 1.2 if self.site == 'A' else 1.8
        self.target_y_m = reference['phases'][2]['target'][1]
        fixed_target = reference.get('forward_target')
        self.fixed_forward_target = np.asarray(fixed_target) if fixed_target is not None else None
        self.phases = {}
        for phase in PHASES:
            frames = [frame for frame in reference['frames'] if frame['phase'] == phase]
            self.phases[phase] = (
                np.asarray([frame['axle'] for frame in frames]),
                np.asarray([angle(frame['forward']) for frame in frames]),
                np.asarray([[frame[part] for part in PARTS] for frame in frames]),
                np.tile([body_clearance_m, .20], len(frames)),
            )
        self.active = {}

    def aligned(self, axle, forward):
        """시작 위치 50 mm, 방향 1° 이내인지 확인한다."""
        return (np.linalg.norm(axle - self.reference) <= DOCK_GATE_MARGIN_M
                and abs(angle(forward) - self.reference_heading) <= radians(TURN_TOLERANCE_DEG))

    def transform(self, axle, forward):
        """녹화된 전륜축 원점을 현재 자세로 맞춘 단계별 외곽을 만든다."""
        delta = angle(forward) - self.reference_heading
        rotation = np.asarray([[cos(delta), -sin(delta)], [sin(delta), cos(delta)]])
        translation = axle - rotation @ self.reference
        result = {}
        for phase, (positions, headings, boxes, margins) in self.phases.items():
            low, high = boxes[:, :, 0], boxes[:, :, 1]
            corners = np.stack((low[..., :2], high[..., :2],
                                np.stack((low[..., 0], high[..., 1]), axis=-1),
                                np.stack((high[..., 0], low[..., 1]), axis=-1)), axis=2)
            corners = corners @ rotation.T + translation
            lows, highs = low.copy(), high.copy()
            lows[..., :2] = corners.min(axis=2) - DOCK_GATE_MARGIN_M
            highs[..., :2] = corners.max(axis=2) + DOCK_GATE_MARGIN_M
            result[phase] = (positions @ rotation.T + translation, headings + delta,
                             lows, highs, margins)
        return result

    def forward_target(self, axle, forward):
        """검증된 방위로 기존 통로 중심선에 합류할 목표점을 계산한다."""
        if self.forward_heading_deg is not None:
            bearing = radians(self.forward_heading_deg)
            forward = np.array([cos(bearing), sin(bearing)])
        if self.fixed_forward_target is not None:
            target = self.fixed_forward_target.copy()
            distance = float(np.dot(target - axle, forward))
        else:
            if abs(float(forward[1])) < 1e-6:
                raise ValueError("전진 방위로 통로 중심선 합류 불가")
            distance = (self.target_y_m - float(axle[1])) / float(forward[1])
            target = axle + distance * forward
        if not .1 <= distance <= self.max_forward_distance_m or forward[0] >= 0.:
            raise ValueError("실측 전진 합류 거리 이탈")
        return target, forward

    def sweep(self, phase, active=None):
        """기존 충돌 검사에 사용할 차체·포크 외곽을 반환한다."""
        _, _, lows, highs, margins = (self.active if active is None else active)[phase]
        return lows.reshape(-1, 3), highs.reshape(-1, 3), margins

    def contains(self, phase, axle, forward, boxes):
        """현재 전륜축과 차체·포크가 동일 단계의 실측 외곽 안인지 확인한다."""
        positions, headings, lows, highs, _ = self.active[phase]
        difference = headings - angle(forward)
        heading_error = np.abs(np.arctan2(np.sin(difference), np.cos(difference)))
        remaining = np.linalg.norm(positions - axle, axis=1)
        matched = (heading_error <= radians(2 * TURN_TOLERANCE_DEG)) & (
            remaining <= DOCK_GATE_MARGIN_M)
        if not np.any(matched):
            return False
        lower, upper = lows[matched].min(axis=0), highs[matched].max(axis=0)
        lower[:, 2] -= DOCK_GATE_MARGIN_M
        upper[:, 2] += DOCK_GATE_MARGIN_M
        return np.all(boxes[:, 0] >= lower) and np.all(boxes[:, 1] <= upper)
