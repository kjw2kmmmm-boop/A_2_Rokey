"""밸브 시험용 가짜 탱크: 상자로 만든 탱크와 빨간 손잡이를 손목 카메라 영상(RGB, 깊이)으로 그린다."""
import math

import numpy as np
from solvent.arm.m0609_kinematics import axis_angle_matrix

WIDTH_PX, HEIGHT_PX, HFOV_DEG = 320, 240, 90.5
RED, GREY = (204, 20, 15), (150, 155, 160)
FOCAL_PX = WIDTH_PX / 2 / math.tan(math.radians(HFOV_DEG) / 2)
INTRINSICS = np.array([[FOCAL_PX, 0, WIDTH_PX / 2], [0, FOCAL_PX, HEIGHT_PX / 2], [0, 0, 1.0]])


def _hit(origin: np.ndarray, rays: np.ndarray, low: np.ndarray, high: np.ndarray) -> np.ndarray:
    """상자에 닿는 거리 (안 닿으면 inf)."""
    with np.errstate(divide='ignore', invalid='ignore'):
        a, b = (low - origin) / rays, (high - origin) / rays
    near, far = np.minimum(a, b).max(axis=-1), np.maximum(a, b).min(axis=-1)
    return np.where((near <= far) & (near > 0.0), near, np.inf)


def render(spec, angle_rad: float, camera_to_map: np.ndarray) -> tuple:
    """(rgb, 깊이 m). spec: 탱크가 실제로 있는 자리의 OperateSpec, angle_rad: 손잡이 각도."""
    u, v = np.meshgrid(np.arange(WIDTH_PX), np.arange(HEIGHT_PX))
    rays = np.stack([(u - INTRINSICS[0, 2]) / FOCAL_PX, (v - INTRINSICS[1, 2]) / FOCAL_PX, np.ones(u.shape)], -1)
    rays, origin = rays @ camera_to_map[:3, :3].T, camera_to_map[:3, 3]        # 깊이 = 광선 매개변수 (z = 1)
    depth = np.min([_hit(origin, rays, low, high) for low, high in spec.boxes_m], axis=0)
    rgb = np.where(np.isfinite(depth)[..., None], GREY, (90, 90, 90)).astype(np.uint8)
    # 손잡이는 잠긴 자세의 상자를 광선 쪽을 거꾸로 돌려서 본다
    back = axis_angle_matrix(spec.axis, -angle_rad)
    length, width, height = spec.lever_size_m
    half = np.where(np.abs(spec.axis) > 0.5, height, np.where(np.abs([1, 0, 0]) > 0, length, width)) / 2
    lever = _hit(spec.pivot_m + back @ (origin - spec.pivot_m), rays @ back.T,
                 spec.lever_center_m - half, spec.lever_center_m + half)
    rgb[lever < depth] = RED
    return rgb, np.minimum(depth, lever).astype(np.float32)
