"""손목 RGB-D 프레임에서 검사 구역의 잔류 오염과 관측 범위를 측정한다."""

from dataclasses import dataclass
from math import ceil, isfinite

import numpy as np

from .floor_leak_check import FloorLeakParams, label_components, leak_pixel_mask
from .spill_tracker import AreaVerdict, Box
from .spill_circle import wet_circles

_MAX_GRID_CELLS = 250_000


@dataclass(frozen=True)
class PostCleanMeasurement:
    """잔류 면적(m²), 관측 비율(0~1), 월드 좌표의 잔류 영역."""

    verdict: AreaVerdict
    residual_area_m2: float
    coverage: float
    remaining: tuple[Box, ...]
    circles: tuple = ()
    grid: tuple = ()


def measure_post_clean(
    rgb: np.ndarray, depth_m: np.ndarray, intrinsics: np.ndarray,
    camera_to_frame: np.ndarray, regions: tuple[Box, ...], *,
    max_residual_m2: float, grid_step_m: float = 0.02,
    floor_z_m: float = 0.0, detector: FloorLeakParams | None = None,
) -> PostCleanMeasurement:
    """
    바닥 격자를 RGB-D에 투영해 검사 영역 내 잔류량을 추정한다.

    RGB/depth는 정합된 동일 시각 영상이며 깊이는 광학축 z(m)이다. 자세는 광학
    프레임에서 검사 영역 프레임으로의 강체 변환이다. 가림·결측이 있는 결과는 UNKNOWN이다.
    """
    if (not isfinite(max_residual_m2) or max_residual_m2 < 0
            or not isfinite(grid_step_m) or grid_step_m <= 0 or not isfinite(floor_z_m)):
        raise ValueError('잔류 면적 상한, 격자 간격 또는 바닥 높이가 잘못됐습니다.')
    if (rgb.ndim != 3 or rgb.shape[2] not in (3, 4) or rgb.dtype != np.uint8
            or depth_m.ndim != 2 or rgb.shape[:2] != depth_m.shape or not depth_m.size):
        raise ValueError('정합된 uint8 RGB와 미터 단위 깊이 영상이 필요합니다.')
    k = np.asarray(intrinsics, dtype=float)
    pose = np.asarray(camera_to_frame, dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or pose.shape != (4, 4) or not np.isfinite(pose).all()):
        raise ValueError('카메라 내부 파라미터 또는 자세가 잘못됐습니다.')
    rotation = pose[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3))
            or not np.isclose(np.linalg.det(rotation), 1.0)
            or not np.allclose(pose[3], [0, 0, 0, 1])):
        raise ValueError('카메라 자세는 강체 변환이어야 합니다.')

    params = detector or FloorLeakParams()
    params.validate()
    x_edges, y_edges, points, scope, area = _floor_grid(regions, grid_step_m, floor_z_m)
    camera = (points - pose[:3, 3]) @ rotation
    seen, dark = _sample_frame(rgb, depth_m, k, camera, scope, params)
    wet = seen & dark
    coverage = float(area[seen].sum() / area[scope].sum())
    residual = float(area[wet].sum())
    remaining = _wet_regions(wet, x_edges, y_edges)
    if not seen[scope].all():
        verdict = AreaVerdict.UNKNOWN
    elif residual > max_residual_m2:
        verdict = AreaVerdict.REMAIN
    else:
        verdict = AreaVerdict.CLEAN
    circles = wet_circles(wet, x_edges, y_edges, label_components)
    # OUTSIDE와 UNKNOWN을 구별한다. 원본 가변 격자 경계 보존.
    states = np.where(scope, np.where(seen, np.where(wet, 1, 0), -1), -2)
    grid = (tuple(x_edges), tuple(y_edges), tuple(int(v) for v in states.ravel()))
    return PostCleanMeasurement(verdict, residual, coverage, remaining, circles, grid)


def _floor_grid(regions: tuple[Box, ...], step: float, z_m: float):
    if not regions or any(box.x_min_m >= box.x_max_m or box.y_min_m >= box.y_max_m
                          for box in regions):
        raise ValueError('면적이 있는 검사 영역이 필요합니다.')
    xmin, xmax = min(box.x_min_m for box in regions), max(box.x_max_m for box in regions)
    ymin, ymax = min(box.y_min_m for box in regions), max(box.y_max_m for box in regions)
    cols, rows = ceil((xmax - xmin) / step), ceil((ymax - ymin) / step)
    if (cols + 2 * len(regions)) * (rows + 2 * len(regions)) > _MAX_GRID_CELLS:
        raise ValueError('검사 영역 또는 격자 해상도가 상한을 넘었습니다.')
    x_edges = np.unique(np.concatenate((np.linspace(xmin, xmax, cols + 1),
                                       [x for b in regions for x in (b.x_min_m, b.x_max_m)])))
    y_edges = np.unique(np.concatenate((np.linspace(ymin, ymax, rows + 1),
                                       [y for b in regions for y in (b.y_min_m, b.y_max_m)])))
    x, y = np.meshgrid((x_edges[1:] + x_edges[:-1]) / 2,
                       (y_edges[1:] + y_edges[:-1]) / 2)
    scope = np.zeros(x.shape, dtype=bool)
    for box in regions:
        scope |= (x >= box.x_min_m) & (x <= box.x_max_m) & (y >= box.y_min_m) & (y <= box.y_max_m)
    area = np.diff(y_edges)[:, None] * np.diff(x_edges)[None, :]
    return x_edges, y_edges, np.stack((x, y, np.full_like(x, z_m)), axis=-1), scope, area


def _sample_frame(rgb, depth_m, k, camera, scope, params):
    z = camera[..., 2]
    in_depth = scope & (z > 0) & (z < params.max_depth_m)
    px = camera @ k.T
    safe_z = np.where(in_depth, z, 1.0)
    u = np.rint(px[..., 0] / safe_z)
    v = np.rint(px[..., 1] / safe_z)
    rows, cols = depth_m.shape
    in_view = in_depth & (u >= 0) & (u < cols) & (v >= 0) & (v < rows)
    index = np.nonzero(in_view)
    uv = v[index].astype(int), u[index].astype(int)
    sample = depth_m[uv]
    seen = np.zeros(scope.shape, dtype=bool)
    seen[index] = (np.isfinite(sample) & (sample > 0) & (sample < params.max_depth_m)
                   & (np.abs(sample - z[index]) <= params.floor_height_tol_m))
    dark = np.zeros(scope.shape, dtype=bool)
    dark[index] = leak_pixel_mask(rgb, params)[uv]
    return seen, dark


def _wet_regions(wet, x_edges, y_edges) -> tuple[Box, ...]:
    labels, count = label_components(wet)
    row, col = np.nonzero(wet)
    numbers = labels[row, col]
    left = np.full(count + 1, wet.shape[1])
    bottom = np.full(count + 1, wet.shape[0])
    right = np.zeros(count + 1, dtype=int)
    top = np.zeros(count + 1, dtype=int)
    np.minimum.at(left, numbers, col)
    np.minimum.at(bottom, numbers, row)
    np.maximum.at(right, numbers, col + 1)
    np.maximum.at(top, numbers, row + 1)
    return tuple(Box(float(x_edges[left[i]]), float(y_edges[bottom[i]]),
                     float(x_edges[right[i]]), float(y_edges[top[i]]))
                 for i in range(1, count + 1))
