"""
손목 카메라의 색·깊이 영상에서 빨간 밸브 손잡이의 중심과 방향을 잰다 (ROS 없이 numpy/cv2 만).

이동이 몇 cm 어긋나거나 지도 위 위치가 틀려도 손잡이의 실제 자리를 알 수 있다. 빨간 물체가 여럿이면
예상 자리 근처에 있고 손잡이만 한 크기인 덩어리만 본다. 색이 일부만 빨갛게 보이면 (Isaac 의 아래 밸브는
축 쪽 절반이 배경색으로 나온다) 같은 높이로 이어진 깊이까지 손잡이로 본다.
"""
from dataclasses import dataclass
import math
from typing import Optional

import cv2
import numpy as np


@dataclass
class HandleDetectorParams:
    """빨간색 범위와 손잡이로 볼 조건. 색은 OpenCV HSV (hue 0~180)."""

    red_hue_margin: int = 10            # hue 가 0 이나 180 에서 이 안쪽이면 빨강
    min_saturation: int = 120
    min_value: int = 40
    min_pixels: int = 40
    search_radius_m: float = 0.25       # 예상 중심에서 이 안의 빨간 점만 본다
    length_tolerance: float = 0.35      # 잰 길이가 실제 길이와 이 비율까지 달라도 손잡이로 본다
    face_tolerance_m: float = 0.004     # 깊이로 이을 때 윗면에서 이만큼 높이가 달라도 같은 면
    depth_step_m: float = 0.008         # 이웃 픽셀의 깊이가 이보다 크게 바뀌면 다른 물체


@dataclass
class HandleMeasurement:
    """잰 손잡이. 좌표는 camera_to_map 의 목적지 프레임 (m)."""

    center_m: np.ndarray                # 손잡이(레버) 가운데
    direction: np.ndarray               # 긴 쪽 방향 단위 벡터 (앞뒤는 구분하지 못한다)
    length_m: float
    pixels: int


def red_mask(rgb: np.ndarray, params: HandleDetectorParams) -> np.ndarray:
    """빨간 픽셀 (bool HxW)."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    hue, saturation, value = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    return (((hue <= params.red_hue_margin) | (hue >= 180 - params.red_hue_margin))
            & (saturation >= params.min_saturation) & (value >= params.min_value))


def _spread(values: np.ndarray) -> tuple:
    """가장자리 잡티를 뺀 (최소, 최대)."""
    return tuple(float(v) for v in np.percentile(values, (1.0, 99.0)))


def find_handle(rgb: np.ndarray, depth_m: np.ndarray, intrinsics: np.ndarray, camera_to_map: np.ndarray,
                expected_m: np.ndarray, axis: np.ndarray, lever_size_m: tuple,
                params: Optional[HandleDetectorParams] = None) -> HandleMeasurement:
    """
    손잡이 하나를 찾아 잰다. 없거나 모양이 다르면 ValueError (이유 포함).

    expected_m: 예상 중심, axis: 회전축 방향, lever_size_m: (길이, 폭, 회전축 방향 두께).
    """
    params = params or HandleDetectorParams()
    if rgb.shape[:2] != depth_m.shape[:2]:
        raise ValueError(f'색과 깊이 영상 크기가 다릅니다: {rgb.shape[:2]} / {depth_m.shape[:2]}')
    mask = red_mask(rgb, params) & np.isfinite(depth_m) & (depth_m > 0.0)
    rows, cols = np.nonzero(mask)
    if not len(rows):
        raise ValueError('빨간 손잡이가 보이지 않습니다')
    points = _points(rows, cols, depth_m, intrinsics, camera_to_map)
    near = np.linalg.norm(points - expected_m, axis=1) <= params.search_radius_m
    region = np.zeros(mask.shape, np.uint8)
    region[rows[near], cols[near]] = 1
    count, labels = cv2.connectedComponents(region, connectivity=8)
    label_of = labels[rows, cols]
    found, reason = [], '빨간 손잡이가 예상 자리 근처에 없습니다'
    for label in range(1, count):
        part = points[label_of == label]
        if len(part) < params.min_pixels:
            continue
        measured = _measure(part, np.asarray(axis, float), camera_to_map[:3, 3], lever_size_m)
        if measured.length_m < lever_size_m[0] * (1.0 - params.length_tolerance):
            grown = _grow_by_depth(labels == label, depth_m, intrinsics, camera_to_map, np.asarray(axis, float),
                                   measured, lever_size_m, params)
            measured = _measure(grown, np.asarray(axis, float), camera_to_map[:3, 3], lever_size_m)
        if abs(measured.length_m / lever_size_m[0] - 1.0) > params.length_tolerance:
            reason = f'빨간 물체의 길이({measured.length_m * 100:.1f} cm)가 손잡이({lever_size_m[0] * 100:.1f} cm)와 다릅니다'
            continue
        found.append(measured)
    if not found:
        raise ValueError(reason)
    return min(found, key=lambda m: float(np.linalg.norm(m.center_m - expected_m)))


def _points(rows: np.ndarray, cols: np.ndarray, depth_m: np.ndarray, intrinsics: np.ndarray,
            camera_to_map: np.ndarray) -> np.ndarray:
    """픽셀들 → map 좌표 점 (Nx3)."""
    depth = depth_m[rows, cols].astype(float)
    points = np.column_stack([(cols - intrinsics[0, 2]) / intrinsics[0, 0] * depth,
                              (rows - intrinsics[1, 2]) / intrinsics[1, 1] * depth, depth])
    return points @ camera_to_map[:3, :3].T + camera_to_map[:3, 3]


def _grow_by_depth(seed: np.ndarray, depth_m: np.ndarray, intrinsics: np.ndarray, camera_to_map: np.ndarray,
                   axis: np.ndarray, part: HandleMeasurement, lever_size_m: tuple,
                   params: HandleDetectorParams) -> np.ndarray:
    """
    빨간 부분(seed)에서 깊이가 이어지고 카메라 쪽 면과 높이가 같은 점까지 넓힌 손잡이 윗면 점들 (Nx3, map).

    색은 안 보므로 손잡이가 닿을 수 있는 거리 밖과 다른 높이의 면으로는 넘어가지 않게 한다.
    """
    axis = axis / np.linalg.norm(axis)
    towards_camera = 1.0 if float((camera_to_map[:3, 3] - part.center_m) @ axis) > 0.0 else -1.0
    face_m = float(part.center_m @ axis) + towards_camera * lever_size_m[2] / 2
    rows, cols = np.nonzero(np.isfinite(depth_m) & (depth_m > 0.0))
    points = _points(rows, cols, depth_m, intrinsics, camera_to_map)
    same_face = ((np.abs(points @ axis - face_m) <= params.face_tolerance_m)
                 & (np.linalg.norm(points - part.center_m, axis=1) <= lever_size_m[0]))
    allowed = np.zeros(seed.shape, bool)
    allowed[rows[same_face], cols[same_face]] = True
    grown = seed & allowed
    kept = np.where(np.isfinite(depth_m), depth_m, 0.0)
    while True:
        before = int(grown.sum())
        for shift, along in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
            near = np.roll(grown, shift, along) & (np.abs(np.roll(kept, shift, along) - kept) <= params.depth_step_m)
            grown |= near & allowed
        if int(grown.sum()) == before:
            break
    rows, cols = np.nonzero(grown if grown.any() else seed)
    return _points(rows, cols, depth_m, intrinsics, camera_to_map)


def _measure(points: np.ndarray, axis: np.ndarray, camera_m: np.ndarray, lever_size_m: tuple) -> HandleMeasurement:
    """
    회전축에 수직인 평면에서 긴 방향과 가운데를 잰다.

    픽셀 평균은 카메라 쪽으로 치우치므로 양 끝의 가운데를 쓴다. 축 방향은 카메라 쪽 면만 보여서 두께의 반을 더한다.
    """
    axis = axis / np.linalg.norm(axis)
    side = np.cross(axis, (0.0, 0.0, 1.0) if abs(axis[2]) < 0.9 else (1.0, 0.0, 0.0))
    side /= np.linalg.norm(side)
    other = np.cross(axis, side)
    flat = np.column_stack([points @ side, points @ other])
    (_, _), (width, height), degrees = cv2.minAreaRect(flat.astype(np.float32) * 1000.0)
    angle = math.radians(degrees if width >= height else degrees + 90.0)
    long_axis = np.array([math.cos(angle), math.sin(angle)])
    short_axis = np.array([-long_axis[1], long_axis[0]])
    long_low, long_high = _spread(flat @ long_axis)
    short_low, short_high = _spread(flat @ short_axis)
    middle = long_axis * (long_low + long_high) / 2 + short_axis * (short_low + short_high) / 2
    along = points @ axis
    if float(camera_m @ axis) > float(np.median(along)):
        height_m = _spread(along)[1] - lever_size_m[2] / 2
    else:
        height_m = _spread(along)[0] + lever_size_m[2] / 2
    return HandleMeasurement(side * middle[0] + other * middle[1] + axis * height_m,
                             side * long_axis[0] + other * long_axis[1], long_high - long_low, len(points))
