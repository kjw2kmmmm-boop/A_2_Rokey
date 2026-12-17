"""빈 지게차의 A 출발 회전을 이전 실측과 현재 강체 외곽으로 확인한다."""
import json
from math import atan2, cos, radians, sin

import numpy as np

from forklift_cycle import DOCK_GATE_MARGIN_M, TURN_TOLERANCE_DEG


def yaw(forward):
    """전륜축 기준 현재 방향(rad)."""
    return atan2(forward[1], forward[0])


class MeasuredDeparture:
    """북쪽 정지 자세에서 서쪽으로 도는 빈 차의 실측 회전."""

    def __init__(self, samples, body_clearance_m):
        frames = [json.loads(line) for line in samples.read_text().splitlines()]
        self.reference = np.asarray(frames[0]['axle'])
        self.yaw_ref = yaw(frames[0]['forward'])
        self.yaws = np.unwrap([yaw(frame['forward']) for frame in frames])
        self.axles = np.asarray([frame['axle'] for frame in frames])
        self.boxes = np.asarray([[frame[part] for part in ('body', 'fork')] for frame in frames])
        self.margins = np.tile([body_clearance_m, .20], len(frames))
        self.start = None

    def aligned(self, axle, forward):
        """실측 당시 전륜축 위치와 정렬 범위에 들어왔는지 확인한다."""
        return (np.linalg.norm(axle - self.reference) <= DOCK_GATE_MARGIN_M
                and abs(yaw(forward) - self.yaw_ref) <= radians(TURN_TOLERANCE_DEG))

    def sweep(self, axle, forward):
        """실측 외곽을 시작 자세에 정렬하고 감시 여유까지 포함한다."""
        delta = yaw(forward) - self.yaw_ref
        rotation = np.array([[cos(delta), -sin(delta)], [sin(delta), cos(delta)]])
        translation = np.asarray(axle) - rotation @ self.reference
        xy = self.boxes[..., :2]
        low, high = xy[:, :, 0, :], xy[:, :, 1, :]
        corners = np.stack((low, high,
                            np.stack((low[..., 0], high[..., 1]), axis=-1),
                            np.stack((high[..., 0], low[..., 1]), axis=-1)), axis=2)
        corners = corners @ rotation.T + translation
        lows = self.boxes[:, :, 0, :].copy()
        highs = self.boxes[:, :, 1, :].copy()
        lows[..., :2] = corners.min(axis=2) - DOCK_GATE_MARGIN_M
        highs[..., :2] = corners.max(axis=2) + DOCK_GATE_MARGIN_M
        return lows.reshape(-1, 3), highs.reshape(-1, 3), self.margins

    def set_start(self, axle, forward):
        """예약된 회전의 시작 자세에서 예측 범위를 고정한다."""
        self.start = np.asarray(axle).copy(), yaw(forward)
        self.live_sweep = self.sweep(axle, forward)

    def contains(self, axle, forward, boxes):
        """현재 방향 근처의 실측 축과 외곽을 벗어나면 실패한다."""
        origin, start_yaw = self.start
        delta = start_yaw - self.yaw_ref
        rotation = np.array([[cos(delta), -sin(delta)], [sin(delta), cos(delta)]])
        measured_yaw = yaw(forward)
        errors = np.abs(np.arctan2(np.sin(self.yaws + delta - measured_yaw),
                                  np.cos(self.yaws + delta - measured_yaw)))
        matched = np.flatnonzero(errors <= radians(2 * TURN_TOLERANCE_DEG))
        if not len(matched):
            return False
        expected = (self.axles[matched] - self.reference) @ rotation.T + origin
        lows, highs, _ = self.live_sweep
        lows = lows.reshape(-1, 2, 3)[matched]
        highs = highs.reshape(-1, 2, 3)[matched]
        volume_low = lows.min(axis=0)
        volume_high = highs.max(axis=0)
        volume_low[:, 2] -= DOCK_GATE_MARGIN_M
        volume_high[:, 2] += DOCK_GATE_MARGIN_M
        return (np.min(np.linalg.norm(expected - axle, axis=1)) <= DOCK_GATE_MARGIN_M
                and np.all(boxes[:, 0] >= volume_low) and np.all(boxes[:, 1] <= volume_high))
