"""격자 모서리의 보수적 외접원. 사각형 중심을 보존하여 기존 NAV 기준과 호환한다."""
import math

import numpy as np


def enclosing_circle(points) -> tuple:
    """모든 점을 포함하는 원(cx, cy, r). 중심은 AABB 중심, 단위 m."""
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 2 or not len(pts) or not np.isfinite(pts).all():
        raise ValueError('invalid spill circle points')
    center = (pts.min(axis=0) + pts.max(axis=0)) / 2
    radius = float(np.linalg.norm(pts - center, axis=1).max())
    return float(center[0]), float(center[1]), math.nextafter(radius, math.inf)


def wet_circles(wet, x_edges, y_edges, label_components) -> tuple:
    """연결 성분별 원. 중심점뿐 아니라 실제 셀의 네 모서리를 포함."""
    labels, count = label_components(wet)
    circles = []
    for label in range(1, count + 1):
        rows, cols = np.nonzero(labels == label)
        corners = np.concatenate([
            np.column_stack((x_edges[cols + dx], y_edges[rows + dy]))
            for dx, dy in ((0, 0), (0, 1), (1, 0), (1, 1))
        ])
        circles.append(enclosing_circle(corners))
    return tuple(circles)
