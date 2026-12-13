"""
로봇 손목 RGB-D 카메라로 바닥 누출을 확인한다 (ROS·OpenCV 없음, numpy 만: Isaac Python 에서도 돈다).

CCTV 는 넓게 보고 대략의 중심만 준다. 로봇이 가까이 가서 바닥을 내려다본 영상으로
  1. 바닥(연한 회색)보다 훨씬 어두운 픽셀 = 액체 후보 (밝은 노란 바닥선은 뺀다)
  2. 깊이로 각 픽셀의 바닥 위치를 계산해 바닥 높이에 있는 것만 남긴다 (어두운 로봇 부품·팔레트 빼기)
  3. 이어진 덩어리 중 CCTV 중심에 가장 가까운 것을 누출로 보고, 중심 위치(map)와 넓이(m²)를 잰다

카메라 프레임은 광학 규약: z = 보는 방향, x = 영상 오른쪽, y = 영상 아래 (ROS camera_optical_frame 과 같다).
Isaac(USD) 카메라 자세는 usd_camera_to_optical() 로 바꿔서 넘긴다.
"""
from collections import deque
from dataclasses import dataclass, field
import math
from typing import Optional, Sequence

import numpy as np


@dataclass
class FloorLeakParams:
    """감지 기준 (config/leak_inspect.yaml detector.* 와 같은 이름)."""

    dark_value_max: int = 90             # HSV 밝기(0~255) 이하 = 어두운 액체. 바닥은 150 안팎
    saturation_min: int = 256            # 이 채도 이상도 후보 (256 = 끔: 파랑·청록 바닥선과 헷갈려서)
    exclude_hue_ranges: list = field(default_factory=lambda: [[15, 35]])   # 무시할 색상 (H 0~180)
    exclude_value_min: int = 150         # 위 색상이라도 이보다 밝을 때만 무시 (노란 선은 무시, 갈색 액체는 잡음)
    floor_height_tol_m: float = 0.03     # 바닥에서 이 높이 안의 픽셀만 (깊이로 계산)
    max_depth_m: float = 6.0             # 이보다 먼 깊이는 버린다 (깊이 잡음)
    min_area_m2: float = 0.002           # 이보다 작은 덩어리는 잡음 (폭 5 cm 원 정도)
    working_width_px: int = 320          # 이 폭으로 줄여서 계산
    merge_gap_m: float = 0.08            # 바닥에서 이보다 가까운 덩어리는 한 웅덩이 (바닥 표시선이 가르는 경우)

    def validate(self) -> None:
        """범위를 벗어나면 ValueError."""
        if not 0 <= self.dark_value_max <= 255:
            raise ValueError('dark_value_max 는 0~255')
        if self.floor_height_tol_m <= 0 or self.max_depth_m <= 0 or self.min_area_m2 < 0:
            raise ValueError('floor_height_tol_m, max_depth_m 는 0 보다 크고 min_area_m2 는 0 이상')
        if self.working_width_px < 32:
            raise ValueError('working_width_px 는 32 이상')
        if self.merge_gap_m < 0:
            raise ValueError('merge_gap_m 는 0 이상')


@dataclass
class FloorLeakResult:
    """확인 결과. 좌표는 map(m), bbox 는 원본 영상 비율 (x, y, w, h)."""

    found: bool
    center_xy_m: Optional[tuple] = None
    area_m2: float = 0.0
    pixel_count: int = 0
    bbox: Optional[tuple] = None
    offset_from_expected_m: Optional[float] = None
    candidates: int = 0
    mask: Optional[np.ndarray] = None    # 줄인 크기의 누출 픽셀 (bool), 확인 그림용
    message: str = ''
    touches_edge: bool = False           # 영상 끝이나 바닥이 아닌 것(그리퍼·물체)에 닿음 → 잘렸을 수 있어 넓이는 최소값


def usd_camera_to_optical(camera_world: np.ndarray) -> np.ndarray:
    """USD 카메라 자세(-Z 를 보고 +Y 가 위) → 광학 프레임 자세 (z 앞, y 아래)."""
    return np.asarray(camera_world, float) @ np.diag([1.0, -1.0, -1.0, 1.0])


def intrinsics_from_aperture(width_px: int, height_px: int, focal_length_mm: float,
                             horizontal_aperture_mm: float) -> np.ndarray:
    """USD 카메라 값으로 3x3 K (정사각 픽셀, 주점 = 영상 가운데)."""
    fx = width_px * focal_length_mm / horizontal_aperture_mm
    return np.array([[fx, 0.0, width_px / 2.0], [0.0, fx, height_px / 2.0], [0.0, 0.0, 1.0]])


def hsv_255(rgb: np.ndarray) -> tuple:
    """RGB(uint8) → (H 0~180, S 0~255, V 0~255) float 배열 (OpenCV 와 같은 범위)."""
    c = rgb[..., :3].astype(np.float32)
    v = c.max(axis=-1)
    mn = c.min(axis=-1)
    delta = v - mn
    s = np.where(v > 0, delta / np.maximum(v, 1e-6) * 255.0, 0.0)
    r, g, b = c[..., 0], c[..., 1], c[..., 2]
    safe = np.maximum(delta, 1e-6)
    h = np.where(v == r, (g - b) / safe % 6.0,
                 np.where(v == g, (b - r) / safe + 2.0, (r - g) / safe + 4.0))
    h = np.where(delta > 0, h * 30.0, 0.0)                  # 60° 단위 → 0~180
    return h, s, v


def leak_pixel_mask(rgb: np.ndarray, params: FloorLeakParams) -> np.ndarray:
    """색만 보고 고른 누출 후보 픽셀 (bool)."""
    h, s, v = hsv_255(rgb)
    mask = v <= params.dark_value_max
    if params.saturation_min <= 255:
        mask |= s >= params.saturation_min
    for lo, hi in params.exclude_hue_ranges:
        mask &= ~((h >= lo) & (h <= hi) & (v >= params.exclude_value_min))
    return mask


def back_project(depth_m: np.ndarray, k: np.ndarray, camera_to_map: np.ndarray) -> np.ndarray:
    """깊이(z, m) 영상 → 픽셀마다 map 좌표 (H, W, 3). camera_to_map 은 광학 프레임 4x4."""
    rows, cols = depth_m.shape
    u, v = np.meshgrid(np.arange(cols, dtype=np.float64), np.arange(rows, dtype=np.float64))
    x = (u - k[0, 2]) / k[0, 0] * depth_m
    y = (v - k[1, 2]) / k[1, 1] * depth_m
    pts = np.stack([x, y, depth_m, np.ones_like(depth_m)], axis=-1)
    return (pts @ np.asarray(camera_to_map, float).T)[..., :3]


def pixel_floor_area(depth_m: np.ndarray, k: np.ndarray, camera_to_map: np.ndarray) -> np.ndarray:
    """
    픽셀 하나가 덮는 바닥 넓이 (m², H x W).

    광학축에서 α 만큼 떨어진 픽셀의 입체각 ≈ cos³α/(fx·fy), 거리 r = z/cosα, 바닥에 비스듬히 닿는 각 θ 로
    넓이 = 입체각 · r² / cosθ = z²·cosα / (fx·fy·cosθ).
    """
    rows, cols = depth_m.shape
    u, v = np.meshgrid(np.arange(cols, dtype=np.float64), np.arange(rows, dtype=np.float64))
    rays = np.stack([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones_like(u)], axis=-1)
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    cos_alpha = rays[..., 2]
    world_rays = rays @ np.asarray(camera_to_map, float)[:3, :3].T
    cos_theta = np.maximum(np.abs(world_rays[..., 2]), 0.05)     # 바닥 법선 = map z
    return depth_m ** 2 * cos_alpha / (k[0, 0] * k[1, 1] * cos_theta)


def label_components(mask: np.ndarray) -> tuple:
    """4-이웃 연결 덩어리 번호 (0 = 배경). 반환: (labels int32, 개수). 줄인 영상에서만 쓴다."""
    labels = np.zeros(mask.shape, np.int32)
    count = 0
    rows, cols = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if labels[r0, c0]:
            continue
        count += 1
        labels[r0, c0] = count
        queue = deque([(r0, c0)])
        while queue:
            r, c = queue.popleft()
            for rr, cc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                if 0 <= rr < rows and 0 <= cc < cols and mask[rr, cc] and not labels[rr, cc]:
                    labels[rr, cc] = count
                    queue.append((rr, cc))
    return labels, count


MERGE_SAMPLE_POINTS = 400               # 덩어리 사이 거리를 잴 때 덩어리마다 쓰는 점 수 (계산량 제한)


def merge_close_components(labels: np.ndarray, count: int, floor_xy: np.ndarray,
                           gap_m: float) -> tuple:
    """
    바닥 위 거리가 gap_m 보다 가까운 덩어리를 한 번호로 합친다 → (새 labels, 새 개수).

    floor_xy: 픽셀마다 바닥 (x, y) (H x W x 2). 표시선·작은 물체가 웅덩이를 가르면 조각이 여럿 나오기 때문이다.
    """
    if count < 2 or gap_m <= 0:
        return labels, count
    rng = np.random.default_rng(0)
    samples = []
    for label in range(1, count + 1):
        pts = floor_xy[labels == label]
        if len(pts) > MERGE_SAMPLE_POINTS:
            pts = pts[rng.choice(len(pts), MERGE_SAMPLE_POINTS, replace=False)]
        samples.append(pts)
    parent = list(range(count + 1))

    def root(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a in range(1, count + 1):
        for b in range(a + 1, count + 1):
            gaps = samples[a - 1][:, None, :] - samples[b - 1][None, :, :]
            d = np.linalg.norm(gaps, axis=-1).min()
            if d <= gap_m:
                parent[root(b)] = root(a)
    roots = sorted({root(i) for i in range(1, count + 1)})
    remap = np.zeros(count + 1, int)
    for i in range(1, count + 1):
        remap[i] = roots.index(root(i)) + 1
    return remap[labels], len(roots)


def touches_edge(pick: np.ndarray, on_floor: np.ndarray) -> bool:
    """덩어리가 영상 끝에 닿거나, 바로 옆 픽셀이 바닥이 아니면(가림·깊이 없음) True."""
    if pick[0].any() or pick[-1].any() or pick[:, 0].any() or pick[:, -1].any():
        return True
    grown = pick.copy()
    grown[1:] |= pick[:-1]
    grown[:-1] |= pick[1:]
    grown[:, 1:] |= pick[:, :-1]
    grown[:, :-1] |= pick[:, 1:]
    return bool((grown & ~pick & ~on_floor).any())


def check_floor_leak(rgb: np.ndarray, depth_m: np.ndarray, k: np.ndarray,
                     camera_to_map: np.ndarray,
                     params: Optional[FloorLeakParams] = None,
                     expected_xy: Optional[Sequence[float]] = None,
                     floor_z_m: float = 0.0) -> FloorLeakResult:
    """
    RGB(uint8, H x W x 3·4) + 깊이(m, H x W, 광학 z) 로 바닥 누출을 찾는다.

    k: 3x3 카메라 행렬, camera_to_map: 광학 프레임 → map 4x4, expected_xy: CCTV 가 준 중심 (있으면 그 근처 덩어리 우선).
    영상과 깊이 크기가 다르면 ValueError.
    """
    params = params or FloorLeakParams()
    params.validate()
    if rgb.shape[:2] != depth_m.shape[:2]:
        raise ValueError(f'RGB {rgb.shape[:2]} 와 깊이 {depth_m.shape[:2]} 크기가 다릅니다')
    rows, cols = depth_m.shape[:2]
    step = max(1, math.ceil(cols / params.working_width_px))
    small_rgb = rgb[::step, ::step]
    depth = np.asarray(depth_m, np.float64)[::step, ::step]
    k_small = np.array(k, float)
    k_small[:2] /= step        # 줄인 영상의 (u, v) = 원본 (u·step, v·step) 이라 fx, cx 모두 step 으로 나눈다
    valid = np.isfinite(depth) & (depth > 0.0) & (depth < params.max_depth_m)
    depth = np.where(valid, depth, 0.0)
    points = back_project(depth, k_small, camera_to_map)
    on_floor = valid & (np.abs(points[..., 2] - floor_z_m) <= params.floor_height_tol_m)
    mask = leak_pixel_mask(small_rgb, params) & on_floor
    labels, count = label_components(mask)
    labels, count = merge_close_components(labels, count, points[..., :2], params.merge_gap_m)
    if count == 0:
        return FloorLeakResult(False, mask=mask, message='바닥 높이에 어두운 액체 픽셀이 없습니다')
    area = pixel_floor_area(depth, k_small, camera_to_map)
    best, best_key, kept = None, None, 0
    for label in range(1, count + 1):
        pick = labels == label
        region_area = float(area[pick].sum())
        if region_area < params.min_area_m2:
            continue
        kept += 1
        weights = area[pick]
        center = (points[..., :2][pick] * weights[:, None]).sum(axis=0) / weights.sum()
        # CCTV 중심이 있으면 가까운 덩어리, 없으면 큰 덩어리
        key = (float(np.linalg.norm(center - np.asarray(expected_xy, float)[:2]))
               if expected_xy is not None else -region_area)
        if best_key is None or key < best_key:
            best, best_key = (pick, center, region_area), key
    if best is None:
        return FloorLeakResult(False, mask=mask, candidates=count,
                               message=f'후보 {count}개 모두 {params.min_area_m2} m² 보다 작습니다')
    pick, center, region_area = best
    rr, cc = np.nonzero(pick)
    bbox = (cc.min() * step / cols, rr.min() * step / rows,
            (cc.max() - cc.min() + 1) * step / cols, (rr.max() - rr.min() + 1) * step / rows)
    offset = (float(np.linalg.norm(center - np.asarray(expected_xy, float)[:2]))
              if expected_xy is not None else None)
    cut = touches_edge(pick, on_floor)
    return FloorLeakResult(True, (float(center[0]), float(center[1])), region_area,
                           int(pick.sum()) * step * step, bbox, offset, kept, pick,
                           '누출 확인 (잘림: 넓이는 최소값)' if cut else '누출 확인', cut)
