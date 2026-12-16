"""
CCTV 시점 IBC 불량 합성의 계산 부분: 모양 만들기, 무작위 배치, 라벨, 탱크별 자르기 (Isaac 없이 테스트 가능).

불량 3종 (클래스 번호는 ibc_defect_math 와 같다)
    0 yellowing  노후 황변: 면의 일부가 약하게 누래짐
    1 stain      주입 중 튄 검은 액체: 윗면 주입구 둘레가 많고, 벽은 흘러내린 줄기까지
    2 dent       가벼운 파손: 벽이 찌그러지고 부딪힌 긁힘 자국이 남음
                 (천장 조명이 부드러워 찌그러짐 음영만으로는 CCTV 에 보이지 않는다)

좌표는 통(InnerBottle) 좌표 m. 뒷면(+y)은 CCTV 4대 어디서도 보이지 않아 만들지 않는다.
"""
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import zipfile

import cv2
import numpy as np

from .ibc_defect_math import (
    _yellow_face,
    BOTTLE_HALF_X_M,
    BOTTLE_HALF_Y_M,
    CLASS_DENT,
    CLASS_STAIN,
    CLASS_YELLOWING,
    DEFECT_CLASS_NAMES,
    generate_yellow_patch_layers,
    project_points_usd_camera,
    sample_yellow_spec,
    sample_yellowing_material,
    STAIN_SURFACE_OFFSET_M,
    YELLOW_LAYERS,
    YELLOW_SPOKES,
)

WALLS: Tuple[str, ...] = ('-y', '+x', '-x')
LIQUID_RGB = (0.008, 0.034, 0.014)      # Viscous_Spill.usda 와 같은 거의 검은 액체
# 바닥에 고인 액체: 이름 → (나올 비율, 색 범위 낮은 값, 높은 값, 불투명도 범위, 거칠기 범위)
FLOOR_LIQUIDS = {
    'black': (0.25, (0.005, 0.020, 0.008), (0.018, 0.075, 0.031), (1.0, 1.0), (0.12, 0.45)),
    'brown_oil': (0.15, (0.10, 0.05, 0.02), (0.25, 0.14, 0.06), (0.75, 1.0), (0.08, 0.35)),
    'amber': (0.15, (0.45, 0.25, 0.04), (0.75, 0.48, 0.14), (0.45, 0.85), (0.05, 0.25)),
    'clear': (0.15, (0.70, 0.74, 0.76), (0.92, 0.95, 0.97), (0.10, 0.30), (0.01, 0.08)),
    # 물처럼 색이 전혀 없는 액체. 표면의 반사로만 보인다
    'colorless': (0.15, (0.98, 0.98, 0.98), (1.0, 1.0, 1.0), (0.0, 0.05), (0.0, 0.03)),
    'milky': (0.05, (0.70, 0.68, 0.62), (0.90, 0.88, 0.84), (0.70, 1.0), (0.15, 0.45)),
    'blue_green': (0.10, (0.03, 0.20, 0.22), (0.15, 0.50, 0.55), (0.40, 0.90), (0.05, 0.30)),
}
FILL_NECK_RADIUS_M = 0.10               # 주입구·뚜껑 자리. 얼룩 중심은 이 밖에 둔다
FLOOR_Z_M = -0.146                      # 통 좌표에서 본 바닥 바로 위 (통은 바닥에서 0.15 m 위)

WALL_Z_RANGE_M = (0.12, 0.72)           # 벽 사각형 한 장의 실제 높이 범위 (ibc_tank.usda)
WALL_HALF_U_M = {'+x': 0.284, '-x': 0.284, '-y': 0.432}
DENT_GRID_M = 0.015
DENT_EDGE_FADE_M = 0.05                 # 벽 가장자리에서 변형을 0 으로 줄여 옆면과 틈이 안 생기게 한다
DENT_LABEL_RATIO = 0.25                 # 가장 깊은 곳의 이 비율 이상 들어간 곳만 라벨

CROP_SIZE_PX = 640
CROP_MARGIN = 1.15
MIN_LABEL_AREA_PX = 40                  # CCTV 원본 화면에서 이보다 작게 보이면 라벨로 쓰지 않는다
IGNORE_AREA_PX = 10                     # 이보다도 작으면 안 보이는 것으로 친다
MIN_CONTRAST = 4.0                      # 깨끗한 화면과의 평균 밝기 차이(0~255). 이보다 작으면 사람 눈에도 안 보인다
CAGE_CLOSE_PX = 5                       # 철망 살(화면에서 1~3 px)로 갈라진 라벨을 다시 잇는 크기
OCCLUSION_TOLERANCE_M = 0.02
TANK_CORNERS_M = np.array([[x, y, z] for x in (-0.6, 0.6) for y in (-0.5, 0.5)
                           for z in (-0.15, 0.98)])


@dataclass
class MeshPart:
    """화면에 그릴 메쉬 하나. rgb 가 None 이면 통 재질을 그대로 쓴다."""

    points: np.ndarray
    counts: List[int]
    indices: List[int]
    rgb: Optional[Tuple[float, float, float]] = None
    roughness: float = 0.4
    opacity: float = 1.0
    normals: Optional[np.ndarray] = None


@dataclass
class Defect:
    """불량 하나. label_polygons 는 라벨 영역을 이루는 다각형들 (통 좌표 m, 벽이 눌리기 전 평면 위)."""

    class_id: int
    face: str
    parts: List[MeshPart]
    label_polygons: List[np.ndarray] = field(default_factory=list)


def _on_face(face: str, u: np.ndarray, v: np.ndarray, offset_m: float) -> np.ndarray:
    """면 위의 (u, v) 를 통 좌표로. 평평한 범위 밖은 가장자리로 자른다."""
    normal, u_axis, v_axis, origin, (u_min, u_max, v_min, v_max) = _yellow_face(face)
    return (origin + normal * offset_m + np.clip(u, u_min, u_max)[:, None] * u_axis
            + np.clip(v, v_min, v_max)[:, None] * v_axis)


def _blob(u: float, v: float, radius: float, rng: np.random.Generator) -> tuple:
    """가장자리가 들쭉날쭉한 얼룩 테두리 (u 배열, v 배열)."""
    angles = np.linspace(0.0, 2.0 * math.pi, 28, endpoint=False)
    phase = rng.uniform(0.0, 2.0 * math.pi, 3)
    reach = radius * (1.0 + 0.20 * np.sin(2 * angles + phase[0])
                      + 0.16 * np.sin(3 * angles + phase[1])
                      + 0.10 * np.sin(7 * angles + phase[2]))
    return u + reach * np.cos(angles), v + reach * np.sin(angles)


def _fan_mesh(outlines: List[np.ndarray], rgb: tuple, roughness: float) -> MeshPart:
    """별 모양 테두리들을 각각 가운데에서 펼친 삼각형으로 채워 메쉬 하나로 만든다."""
    points, counts, indices = [], [], []
    for outline in outlines:
        base, size = len(points), len(outline)
        points.append(outline.mean(axis=0))
        points.extend(outline)
        for i in range(size):
            counts.append(3)
            indices.extend([base, base + 1 + i, base + 1 + (i + 1) % size])
    return MeshPart(np.asarray(points, np.float32), counts, indices, rgb, roughness)


def _liquid_look(rng: np.random.Generator) -> tuple:
    """검은 액체의 (색, 거칠기). 젖은 정도와 묻은 두께 차이를 조금 준다."""
    scale = float(rng.uniform(0.6, 2.2))
    return tuple(round(c * scale, 4) for c in LIQUID_RGB), float(rng.uniform(0.12, 0.45))


def make_splash(face: str, rng: np.random.Generator) -> Defect:
    """주입 중 튄 검은 액체. 윗면은 주입구 둘레, 벽은 윗부분에 맞고 흘러내린 모양."""
    u_min, u_max, v_min, v_max = _yellow_face(face)[4]
    radius = float(rng.uniform(0.04, 0.13))
    if face == '+z':
        angle, reach = rng.uniform(0.0, 2.0 * math.pi), FILL_NECK_RADIUS_M + rng.uniform(0.0, 0.16)
        u, v = reach * math.cos(angle), reach * math.sin(angle)
    else:
        u, v = rng.uniform(u_min + 0.05, u_max - 0.05), rng.uniform(0.40, v_max - 0.03)
    shapes = [_blob(u, v, radius, rng)]
    for _ in range(int(rng.integers(4, 16))):           # 둘레에 튄 방울
        angle, reach = rng.uniform(0.0, 2.0 * math.pi), radius * rng.uniform(1.1, 2.6)
        shapes.append(_blob(u + reach * math.cos(angle), v + reach * math.sin(angle),
                            float(rng.uniform(0.005, 0.022)), rng))
    if face != '+z':
        for _ in range(int(rng.integers(1, 5))):        # 흘러내린 줄기. 아래쪽 끝이 둥글고 굵다
            x, width = u + radius * rng.uniform(-0.6, 0.6), rng.uniform(0.006, 0.016)
            bottom = max(v_min, v - radius - rng.uniform(0.05, 0.35))
            shapes.append((np.array([x - width * 0.6, x + width * 0.6, x + width, x, x - width]),
                           np.array([v, v, bottom + width, bottom, bottom + width])))
    outlines = [_on_face(face, su, sv, STAIN_SURFACE_OFFSET_M) for su, sv in shapes
                if su.max() > u_min and su.min() < u_max and sv.max() > v_min and sv.min() < v_max]
    return Defect(CLASS_STAIN, face, [_fan_mesh(outlines, *_liquid_look(rng))], outlines)


def make_yellowing(face: str, rng: np.random.Generator) -> Defect:
    """노후로 면의 일부가 약하게 누래진 얼룩. 가운데로 갈수록 조금 더 진하다."""
    spec = sample_yellow_spec(face, rng)
    spec.severity = float(rng.uniform(0.6, 1.0))        # 이보다 약하면 Isaac CCTV 화면에서 안 보인다
    layers, counts, indices = generate_yellow_patch_layers(spec, rng)
    parts = []
    for points, (_, strength, _) in zip(layers, YELLOW_LAYERS):
        rgb, roughness = sample_yellowing_material(spec.severity * strength, rng)
        parts.append(MeshPart(points, counts, indices, rgb, roughness))
    outline = layers[0][-YELLOW_SPOKES:]
    return Defect(CLASS_YELLOWING, face, parts, [outline])


def _scuff_mesh(center: np.ndarray, sigma: float, stretch: float, tilt: float, limits: tuple,
                on_surface, rng: np.random.Generator) -> MeshPart:
    """찌그러진 곳 안의 긁힘 자국 여러 줄. on_surface(u, v) 가 눌린 벽 위의 점을 준다."""
    half_u, z_min, z_max = limits
    points, counts, indices = [], [], []
    heading = tilt + rng.uniform(-0.3, 0.3)
    steps = np.linspace(-1.0, 1.0, 17)
    for _ in range(int(rng.integers(3, 8))):
        angle = heading + rng.uniform(-0.2, 0.2)
        length = sigma * stretch * rng.uniform(0.5, 1.2)
        middle = center + rng.uniform(-0.7, 0.7, 2) * sigma
        width = rng.uniform(0.004, 0.014) * np.sqrt(np.clip(1.0 - steps ** 2, 0.02, None))
        bend = 0.12 * length * np.sin(2.0 * steps + rng.uniform(0.0, 6.3))
        base = len(points)
        for side in (-1.0, 1.0):
            across = bend + side * width
            u = middle[0] + steps * length * math.cos(angle) - across * math.sin(angle)
            v = middle[1] + steps * length * math.sin(angle) + across * math.cos(angle)
            points.extend(on_surface(np.clip(u, -half_u, half_u), np.clip(v, z_min, z_max)))
        for i in range(len(steps) - 1):
            counts.append(4)
            low, high = base + i, base + len(steps) + i
            indices.extend([low, low + 1, high + 1, high])
    gray = float(rng.uniform(0.10, 0.35))               # 지게차 포크·고무에 쓸린 회색~녹슨 색
    rgb = tuple(round(float(gray * v), 4)
                for v in (rng.uniform(1.0, 1.35), 1.0, rng.uniform(0.7, 1.0)))
    return MeshPart(np.asarray(points, np.float32), counts, indices, rgb,
                    float(rng.uniform(0.5, 0.8)))


def make_dent(face: str, rng: np.random.Generator) -> Defect:
    """
    벽 한 장을 촘촘한 격자로 다시 만들고 얕게 찌그러뜨린다.

    통 메쉬의 벽은 큰 사각형 한 장이라 그대로는 찌그러뜨릴 수 없다. 나머지 통은 bottle_without_wall 로 그린다.
    """
    normal, u_axis, v_axis, origin, _ = _yellow_face(face)
    half_u, (z_min, z_max) = WALL_HALF_U_M[face], WALL_Z_RANGE_M
    us = np.linspace(-half_u, half_u, int(round(2 * half_u / DENT_GRID_M)) + 1)
    vs = np.linspace(z_min, z_max, int(round((z_max - z_min) / DENT_GRID_M)) + 1)
    grid_u, grid_v = np.meshgrid(us, vs)

    depth = float(rng.uniform(0.04, 0.10))
    sigma = float(rng.uniform(0.05, 0.095))
    stretch, tilt = float(rng.uniform(1.0, 2.0)), float(rng.uniform(0.0, math.pi))
    center = np.array([rng.uniform(-half_u + 0.14, half_u - 0.14),
                       rng.uniform(z_min + 0.14, z_max - 0.14)])

    def push_at(u: np.ndarray, v: np.ndarray) -> np.ndarray:
        """(u, v) 에서 안쪽으로 들어간 깊이 (m). 바닥은 평평하고 둘레가 가파르다."""
        du, dv = u - center[0], v - center[1]
        along = (du * math.cos(tilt) + dv * math.sin(tilt)) / (sigma * stretch)
        across = (dv * math.cos(tilt) - du * math.sin(tilt)) / sigma
        border = np.minimum(half_u - np.abs(u), np.minimum(v - z_min, z_max - v))
        fade = np.clip(border / DENT_EDGE_FADE_M, 0.0, 1.0)
        shape = np.exp(-0.5 * (along ** 2 + across ** 2) ** 1.5)
        return depth * shape * fade * fade * (3.0 - 2.0 * fade)

    push = push_at(grid_u, grid_v)

    flat = origin + grid_u[..., None] * u_axis + grid_v[..., None] * v_axis
    slope_v, slope_u = np.gradient(push, vs, us)
    normals = normal + slope_u[..., None] * u_axis + slope_v[..., None] * v_axis
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)

    rows, cols = push.shape
    corner = (np.arange(rows - 1)[:, None] * cols + np.arange(cols - 1)).reshape(-1)
    quads = np.stack([corner, corner + 1, corner + cols + 1, corner + cols], axis=1)
    flat_points = flat.reshape(-1, 3)
    dented = push.reshape(-1)[quads].mean(axis=1) >= DENT_LABEL_RATIO * push.max()
    part = MeshPart((flat - push[..., None] * normal).reshape(-1, 3).astype(np.float32),
                    [4] * len(quads), quads.reshape(-1).tolist(),
                    normals=normals.reshape(-1, 3).astype(np.float32))

    def on_surface(u: np.ndarray, v: np.ndarray) -> np.ndarray:
        depth_m = push_at(u, v) - STAIN_SURFACE_OFFSET_M
        return origin + u[:, None] * u_axis + v[:, None] * v_axis - depth_m[:, None] * normal

    scuffs = _scuff_mesh(center, sigma, stretch, tilt, (half_u, z_min, z_max), on_surface, rng)
    # 긁힘은 찌그러진 곳 밖으로도 뻗는다. 빼면 눈에 띄는 자국이 라벨 밖에 남아 '정상'으로 학습된다
    scuff_quads = scuffs.points[np.asarray(scuffs.indices).reshape(-1, 4)]
    return Defect(CLASS_DENT, face, [part, scuffs],
                  list(flat_points[quads[dented]]) + list(scuff_quads))


def wall_face_index(points: np.ndarray, counts: List[int], indices: List[int], face: str) -> int:
    """통 메쉬에서 그 벽을 이루는 큰 사각형 한 장의 번호. 에셋이 바뀌어 못 찾으면 RuntimeError."""
    axis, limit = (0, BOTTLE_HALF_X_M) if face in ('+x', '-x') else (1, BOTTLE_HALF_Y_M)
    side = limit if face[0] == '+' else -limit
    start = 0
    for number, count in enumerate(counts):
        corners = np.asarray(points)[indices[start:start + count]]
        start += count
        if (count == 4 and np.allclose(corners[:, axis], side, atol=0.002)
                and np.allclose([corners[:, 2].min(), corners[:, 2].max()], WALL_Z_RANGE_M,
                                atol=0.005)
                and np.ptp(corners[:, 1 - axis]) > 0.4):
            return number
    raise RuntimeError(f'통 메쉬에서 {face} 벽을 찾지 못했습니다 (ibc_tank.usda 가 바뀌었는지 확인)')


def remove_face(counts: List[int], indices: List[int], number: int) -> Tuple[List[int], List[int]]:
    """면 하나를 뺀 (counts, indices)."""
    start = sum(counts[:number])
    return (list(counts[:number]) + list(counts[number + 1:]),
            list(indices[:start]) + list(indices[start + counts[number]:]))


def bottle_without_wall(points: np.ndarray, counts: List[int], indices: List[int],
                        face: str) -> MeshPart:
    """
    찌그러진 벽을 끼울 자리를 비운 새 통. 원래 InnerBottle 은 숨기고 이것을 대신 그린다.

    InnerBottle 의 면을 직접 빼면 Isaac 5.1 화면(Fabric)에 반영되지 않아 원래 벽이 파손을 가린다.
    """
    number = wall_face_index(points, counts, indices, face)
    return MeshPart(np.asarray(points, np.float32), *remove_face(counts, indices, number))


def sample_tank_defects(rng: np.random.Generator) -> List[Defect]:
    """탱크 하나에 넣을 불량 0~3개. 종류마다 하나씩, 서로 다른 면에 둔다 (겹치면 라벨이 어긋난다)."""
    if rng.random() < 0.25:
        return []
    chosen = [c for c in (CLASS_DENT, CLASS_STAIN, CLASS_YELLOWING) if rng.random() < 0.5]
    chosen = chosen or [int(rng.integers(0, 3))]
    # 앞면은 모든 탱크에서 보이고 옆면은 자리에 따라 가려진다 → 앞면을 더 자주
    free: Dict[str, float] = {'-y': 0.5, '+x': 0.25, '-x': 0.25, '+z': 0.0}
    defects = []
    for class_id in chosen:
        weights = dict(free)
        if class_id != CLASS_DENT and '+z' in free:
            weights['+z'] = 1.0 if class_id == CLASS_STAIN else 0.4
        faces = list(weights)
        chance = np.array([weights[f] for f in faces])
        face = str(rng.choice(faces, p=chance / chance.sum()))
        free.pop(face)
        make = {CLASS_DENT: make_dent, CLASS_STAIN: make_splash, CLASS_YELLOWING: make_yellowing}
        defects.append(make[class_id](face, rng))
    return defects


def make_floor_puddle(rng: np.random.Generator) -> MeshPart:
    """
    탱크 앞 바닥에 고인 액체. 색과 투명도는 FLOOR_LIQUIDS 에서 무작위로 고른다.

    라벨 없이 넣어, 바닥 누출(과 젖은 바닥)을 탱크 얼룩·황변으로 착각하지 않게 가르친다.
    """
    u, v = _blob(float(rng.uniform(-0.4, 0.4)), float(rng.uniform(-1.0, -0.75)),
                 float(rng.uniform(0.08, 0.22)), rng)
    kinds = list(FLOOR_LIQUIDS)
    chance = np.array([FLOOR_LIQUIDS[kind][0] for kind in kinds])
    kind = str(rng.choice(kinds, p=chance / chance.sum()))
    _, low, high, opacity, roughness = FLOOR_LIQUIDS[kind]
    mix = float(rng.uniform())                          # 세 색을 같이 움직여 색조가 유지되게 한다
    rgb = tuple(round(a + (b - a) * mix, 4) for a, b in zip(low, high))
    part = _fan_mesh([np.stack([u, v, np.full(len(u), FLOOR_Z_M)], axis=1)],
                     rgb, float(rng.uniform(*roughness)))
    part.opacity = float(rng.uniform(*opacity))
    return part


def sample_tank_tint(rng: np.random.Generator) -> Tuple[float, float, float]:
    """
    탱크 원래 색에 곱할 값. 새것·때 탄 것·제조사 차이 정도의 흰색 변화다.

    통 전체가 고르게 조금 누런 것은 황변(면의 일부)이 아니라는 것도 여기서 배운다.
    """
    gray, warm = float(rng.uniform(0.82, 1.04)), float(rng.uniform(-0.05, 0.05))
    return tuple(round(gray * v, 4) for v in (1.0 + warm * 0.5, 1.0, 1.0 - warm))


def sample_light_tint(rng: np.random.Generator) -> Tuple[float, float, float]:
    """조명 색. 노란 전구색부터 푸른 주광색까지."""
    warm = float(rng.uniform(-0.15, 0.25))
    return tuple(round(min(v, 1.0), 4) for v in (1.0 + warm, 1.0 - abs(warm) * 0.2, 1.0 - warm))


def jitter_camera(cam_to_world: np.ndarray, rng: np.random.Generator,
                  max_angle_deg: float = 1.5, max_shift_m: float = 0.02) -> np.ndarray:
    """CCTV 가 조금 틀어진 자세 (축마다 ±max_angle_deg, ±max_shift_m)."""
    rotation, _ = cv2.Rodrigues(np.radians(rng.uniform(-max_angle_deg, max_angle_deg, 3)))
    pose = np.array(cam_to_world, float)
    pose[:3, :3] = pose[:3, :3] @ rotation
    pose[:3, 3] += rng.uniform(-max_shift_m, max_shift_m, 3)
    return pose


def add_camera_effects(image: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """CCTV 화질: 초점 흐림, 센서 잡음, 영상 압축."""
    result = cv2.GaussianBlur(image, (0, 0), float(rng.uniform(0.1, 0.9))).astype(np.float32)
    result += rng.normal(0.0, float(rng.uniform(0.0, 6.0)), image.shape)
    result = np.clip(result, 0, 255).astype(np.uint8)
    quality = int(rng.integers(45, 96))
    ok, data = cv2.imencode('.jpg', result, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError('사진을 압축하지 못했습니다')
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def transform(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    """4x4 자세(열 벡터 규약)로 점 Nx3 을 옮긴다."""
    return np.asarray(points, float) @ matrix[:3, :3].T + matrix[:3, 3]


def visible_mask(defect: Defect, tank_to_world: np.ndarray, camera: dict,
                 clean_depth_m: np.ndarray) -> np.ndarray:
    """
    불량이 화면에서 실제로 보이는 영역 (uint8 0/255).

    camera: {'cam_to_world': 4x4, 'focal_length_mm', 'horizontal_aperture_mm'}
    clean_depth_m: 불량이 없는 같은 화면의 깊이 (카메라 정면 방향 m). 면보다 앞에 다른 물체가 있으면 가린 것이다.
    """
    height, width = clean_depth_m.shape
    mask = np.zeros((height, width), np.uint8)
    normal, _, _, origin, _ = _yellow_face(defect.face)
    world_normal = tank_to_world[:3, :3] @ normal
    on_plane = transform(tank_to_world, defect.label_polygons[0][:1])[0]
    pose = camera['cam_to_world']
    if (pose[:3, 3] - on_plane) @ world_normal <= 0.0:
        return mask                                     # 면의 뒤쪽에서 보고 있다
    for polygon in defect.label_polygons:
        uv, valid = project_points_usd_camera(
            transform(tank_to_world, polygon), pose, camera['focal_length_mm'],
            camera['horizontal_aperture_mm'], width, height)
        if valid.all():
            cv2.fillPoly(mask, [np.round(np.clip(uv, -1e4, 1e4)).astype(np.int32)], 255)
    rows, cols = np.nonzero(mask)
    if not len(rows):
        return mask
    # 픽셀마다 '면이 있어야 할 깊이'를 평면과의 교점으로 구해 실제 깊이와 비교한다
    focal_px = camera['focal_length_mm'] / camera['horizontal_aperture_mm'] * width
    rays = np.stack([(cols + 0.5 - width / 2) / focal_px, -(rows + 0.5 - height / 2) / focal_px,
                     -np.ones(len(rows))], axis=1) @ pose[:3, :3].T
    toward = rays @ world_normal
    toward = np.where(np.abs(toward) < 1e-9, -1e-9, toward)
    expected = ((on_plane - pose[:3, 3]) @ world_normal) / toward
    hidden = clean_depth_m[rows, cols] < expected - OCCLUSION_TOLERANCE_M
    mask[rows[hidden], cols[hidden]] = 0
    kernel = np.ones((CAGE_CLOSE_PX, CAGE_CLOSE_PX), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def is_clear(mask: np.ndarray, image: np.ndarray, clean_image: np.ndarray) -> Optional[bool]:
    """라벨로 쓸 만큼 보이면 True, 아예 안 보이면 None, 애매하면 False (그 사진은 버린다)."""
    area = int(np.count_nonzero(mask))
    if area < IGNORE_AREA_PX:
        return None
    changed = cv2.absdiff(image, clean_image).max(axis=2)[mask > 0].mean()
    return bool(area >= MIN_LABEL_AREA_PX and changed >= MIN_CONTRAST)


def tank_crop_box(tank_to_world: np.ndarray, camera: dict, width: int, height: int,
                  rng: Optional[np.random.Generator] = None) -> Optional[Tuple[int, int, int]]:
    """탱크를 담는 정사각형 (왼쪽 x, 위 y, 한 변 px). 화면에 60% 넘게 안 들어오면 None. 실제 감지 때도 쓴다."""
    uv, valid = project_points_usd_camera(
        transform(tank_to_world, TANK_CORNERS_M), camera['cam_to_world'],
        camera['focal_length_mm'], camera['horizontal_aperture_mm'], width, height)
    if not valid.all():
        return None
    low, high = uv.min(axis=0), uv.max(axis=0)
    inside = np.clip(np.minimum(high, [width, height]) - np.maximum(low, 0.0), 0.0, None)
    if inside.prod() < 0.6 * (high - low).prod():
        return None
    side = float((high - low).max()) * CROP_MARGIN
    center = (low + high) / 2.0
    if rng is not None:                                 # 학습 때만 조금 흔든다
        side *= float(rng.uniform(0.95, 1.2))
        center = center + rng.uniform(-0.06, 0.06, 2) * side
    size = int(min(side, width, height))
    x = int(np.clip(center[0] - size / 2, 0, width - size))
    y = int(np.clip(center[1] - size / 2, 0, height - size))
    return x, y, size


def mask_to_yolo_lines(mask: np.ndarray, class_id: int, box: Tuple[int, int, int]) -> List[str]:
    """원본 화면 마스크를 자른 사진 기준 YOLO-seg 줄들로. 떨어져 있는 조각은 줄을 나눈다."""
    x, y, size = box
    crop = cv2.resize(mask[y:y + size, x:x + size], (CROP_SIZE_PX, CROP_SIZE_PX),
                      interpolation=cv2.INTER_LINEAR)
    contours, _ = cv2.findContours((crop > 127).astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    smallest = IGNORE_AREA_PX * (CROP_SIZE_PX / size) ** 2
    lines = []
    for contour in contours:
        shape = cv2.approxPolyDP(contour, 1.5, True).reshape(-1, 2)
        if len(shape) >= 3 and cv2.contourArea(contour) >= smallest:
            values = ' '.join(f'{v / CROP_SIZE_PX:.6f}' for v in shape.reshape(-1))
            lines.append(f'{class_id} {values}')
    return lines


def label_view(image: np.ndarray, clean_image: np.ndarray, clean_depth_m: np.ndarray, camera: dict,
               tanks: Dict[str, np.ndarray], defects: Dict[str, List[Defect]],
               rng: np.random.Generator, camera_effects: bool = False) -> List[tuple]:
    """
    CCTV 한 대의 사진을 탱크별로 잘라 [(탱크 이름, 640 사진, YOLO 줄들)]. 애매한 불량이 든 사진은 뺀다.

    camera_effects: 라벨을 정한 뒤에 화질을 떨어뜨린다 (라벨 판정은 깨끗한 화면으로 한다).
    """
    labeled, unclear = [], np.zeros(image.shape[:2], bool)
    for name, matrix in tanks.items():
        for defect in defects.get(name, []):
            mask = visible_mask(defect, matrix, camera, clean_depth_m)
            clear = is_clear(mask, image, clean_image)
            if clear:
                labeled.append((mask, defect.class_id))
            elif clear is False:
                unclear |= mask > 0
    if camera_effects:
        image = add_camera_effects(image, rng)
    height, width = image.shape[:2]
    result = []
    for name, matrix in tanks.items():
        box = tank_crop_box(matrix, camera, width, height, rng)
        if box is None:
            continue
        x, y, size = box
        if unclear[y:y + size, x:x + size].any():
            continue
        crop = cv2.resize(image[y:y + size, x:x + size], (CROP_SIZE_PX, CROP_SIZE_PX),
                          interpolation=cv2.INTER_CUBIC)
        lines = [line for mask, class_id in labeled
                 for line in mask_to_yolo_lines(mask, class_id, box)]
        result.append((name, crop, lines))
    return result


def draw_labels(image: np.ndarray, lines: List[str]) -> np.ndarray:
    """눈으로 검사할 그림. 노랑=황변, 초록=검은 얼룩, 빨강=파손."""
    colors = {CLASS_YELLOWING: (0, 215, 255), CLASS_STAIN: (40, 200, 40),
              CLASS_DENT: (50, 60, 245)}
    preview = image.copy()
    for line in lines:
        class_id, *values = line.split()
        shape = np.array(values, float).reshape(-1, 2) * [image.shape[1], image.shape[0]]
        cv2.polylines(preview, [np.round(shape).astype(np.int32)], True, colors[int(class_id)], 2)
    return preview


def write_dataset_zip(root: Path) -> Path:
    """root/dataset 에 dataset.yaml 을 쓰고 Colab 에 올릴 root/ibc_cctv_dataset.zip 을 만든다."""
    names = ''.join(f'  {i}: {name}\n' for i, name in DEFECT_CLASS_NAMES.items())
    (root / 'dataset' / 'dataset.yaml').write_text(
        f'path: /content/ibc_cctv_dataset\ntrain: images/train\nval: images/val\nnames:\n{names}',
        encoding='utf-8')
    target = root / 'ibc_cctv_dataset.zip'
    with zipfile.ZipFile(target, 'w', zipfile.ZIP_DEFLATED) as archive:
        for path in sorted((root / 'dataset').rglob('*')):
            if path.is_file():
                archive.write(path, path.relative_to(root / 'dataset'))
    return target
