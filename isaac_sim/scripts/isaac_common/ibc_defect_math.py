"""
IBC 탱크 외관 불량 3종(황변·표면 오염·찌그러짐) 3D 합성 및 YOLO-seg 자동 라벨링 순수 수학 모듈.

Isaac Sim(omni/pxr) 의존성이 전혀 없어 오프라인에서도 단위 테스트와 3D 투영 프리뷰가 가능하다.

불량 클래스 번호 (YOLO11-seg 다중 클래스 학습 기준):
  0: yellowing  (자외선·화학 노후화로 인한 황변/변색. 통 전체가 아니라 면마다 일부만 누래진다)
  1: stain      (탱크 벽면에 묻거나 흘러내린 액체·오염 얼룩)
  2: dent       (충격으로 내부 플라스틱 통 벽면이 움푹 들어간 찌그러짐)
"""
from dataclasses import dataclass
import math
from pathlib import Path
import re
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

CLASS_YELLOWING = 0
CLASS_STAIN = 1
CLASS_DENT = 2
DEFECT_CLASS_NAMES: Dict[int, str] = {
    CLASS_YELLOWING: 'yellowing',
    CLASS_STAIN: 'stain',
    CLASS_DENT: 'dent',
}

# ibc_tank.usda InnerBottle 실제 치수 (extent: x=±0.558, y=±0.410, 몸통 직선 구간 z=0.12~0.72)
BOTTLE_HALF_X_M = 0.558
BOTTLE_HALF_Y_M = 0.410
WALL_Z_MIN_M = 0.14
WALL_Z_MAX_M = 0.70
STAIN_SURFACE_OFFSET_M = 0.003   # 통 벽면에서 3mm 바깥 (철망 Cage 까지는 24~67mm 여유가 있어 철망 안쪽에 위치)

# 누래질 수 있는 면: 앞(-y, 통로 쪽), 양옆(±x), 위(+z). 뒤(+y)는 창고 벽 쪽이라 로봇 카메라로 볼 수 없다
YELLOW_FACES: Tuple[str, ...] = ('-y', '+x', '-x', '+z')
BOTTLE_TOP_Z_M = 0.905                  # 윗면 높이 (통 좌표)
# 얼룩 가장자리를 흐리게 보이게 겹치는 층: (크기 비율, 심한 정도 비율, 통 표면에서 띄우는 거리 m)
# 오염 패치(3 mm)보다 안쪽이라야 오염이 황변 위에 보인다
YELLOW_LAYERS: Tuple[Tuple[float, float, float], ...] = (
    (1.0, 0.45, 0.0010), (0.74, 0.72, 0.0017), (0.46, 1.0, 0.0024))
YELLOW_RINGS = 10
YELLOW_SPOKES = 40


@dataclass
class YellowSpec:
    """부분 황변 파라미터. u, v 는 면 위의 가로·세로 위치 (옆면 v = 높이 z, 윗면 v = y)."""

    face: str               # YELLOW_FACES 중 하나
    u_m: float
    v_m: float
    radius_u_m: float
    radius_v_m: float
    severity: float         # 0.15 ~ 1.0


@dataclass
class DentSpec:
    """찌그러짐(Dent) 변형 파라미터."""

    wall_side: str          # '+x' | '-x' | '+y' | '-y'
    u_offset_m: float       # 벽면 가로 중심 오프셋 (m)
    z_height_m: float       # 바닥 기준 높이 (m, 0.22 ~ 0.62 권장)
    depth_m: float          # 안쪽으로 들어가는 최대 깊이 (m, 0.04 ~ 0.095 권장)
    radius_m: float         # 찌그러짐 영향 반경 (m, 0.11 ~ 0.22 권장)


@dataclass
class StainSpec:
    """표면 오염(Stain) 패치 파라미터."""

    wall_side: str
    u_offset_m: float
    z_height_m: float
    radius_m: float
    drip_length_m: float
    num_drips: int
    rgb_color: Tuple[float, float, float]
    roughness: float = 0.22


def parse_usda_inner_bottle(usda_path: str) -> Tuple[np.ndarray, List[int], List[int]]:
    """
    텍스트 형식의 `ibc_tank.usda`에서 `InnerBottle` 메쉬의 정점과 면 인덱스를 파싱한다.

    Returns:
        (points_nx3_float32, face_vertex_counts, face_vertex_indices)
    """
    text = Path(usda_path).read_text(encoding='utf-8')
    match_block = re.search(r'def Mesh "InnerBottle".*?\{(.*?)\n    \}', text, re.DOTALL)
    if not match_block:
        raise ValueError(f'InnerBottle Mesh 블록을 찾을 수 없습니다: {usda_path}')
    body = match_block.group(1)

    counts_match = re.search(r'int\[\]\s+faceVertexCounts\s*=\s*\[([^\]]+)\]', body)
    indices_match = re.search(r'int\[\]\s+faceVertexIndices\s*=\s*\[([^\]]+)\]', body)
    points_match = re.search(r'point3f\[\]\s+points\s*=\s*\[([^\]]+)\]', body)
    if not (counts_match and indices_match and points_match):
        raise ValueError('InnerBottle 의 counts/indices/points 속성이 누락되었습니다.')

    counts = [int(x.strip()) for x in counts_match.group(1).split(',') if x.strip()]
    indices = [int(x.strip()) for x in indices_match.group(1).split(',') if x.strip()]
    pt_tuples = re.findall(r'\(([^)]+)\)', points_match.group(1))
    points = np.array(
        [[float(v) for v in tup.split(',')] for tup in pt_tuples], dtype=np.float32
    )
    return points, counts, indices


def subdivide_quad_mesh(
    points: np.ndarray,
    face_counts: List[int],
    face_indices: List[int],
    levels: int = 3,
) -> Tuple[np.ndarray, List[int], List[int]]:
    """
    사각형 면(count==4)을 양선형 중점 분할(Bilinear Quad Subdivision)해 정점 밀도를 높인다.

    원본 InnerBottle 옆면은 z=0.12~0.72 구간이 큰 사각형 한 칸으로 되어 있어,
    2~3단계 분할하면 벽면 중앙에도 촘촘한 정점이 생겨 매끄러운 오목 찌그러짐이 만들어진다.
    상하 뚜껑(36각형 등 count!=4)은 변형하지 않고 그대로 유지한다.
    """
    cur_pts = points.astype(np.float32).copy()
    cur_counts = list(face_counts)
    cur_indices = list(face_indices)

    for _ in range(max(0, levels)):
        pts_list = cur_pts.tolist()
        edge_mid_cache: Dict[Tuple[int, int], int] = {}
        new_counts: List[int] = []
        new_indices: List[int] = []

        def get_edge_mid(i0: int, i1: int) -> int:
            key = (i0, i1) if i0 < i1 else (i1, i0)
            if key in edge_mid_cache:
                return edge_mid_cache[key]
            p0 = pts_list[i0]
            p1 = pts_list[i1]
            mid_idx = len(pts_list)
            pts_list.append(
                [(p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5, (p0[2] + p1[2]) * 0.5]
            )
            edge_mid_cache[key] = mid_idx
            return mid_idx

        cursor = 0
        for cnt in cur_counts:
            face = cur_indices[cursor:cursor + cnt]
            cursor += cnt
            if cnt != 4:
                new_counts.append(cnt)
                new_indices.extend(face)
                continue

            v0, v1, v2, v3 = face
            m01 = get_edge_mid(v0, v1)
            m12 = get_edge_mid(v1, v2)
            m23 = get_edge_mid(v2, v3)
            m30 = get_edge_mid(v3, v0)

            c_idx = len(pts_list)
            p0, p1, p2, p3 = pts_list[v0], pts_list[v1], pts_list[v2], pts_list[v3]
            pts_list.append(
                [
                    (p0[0] + p1[0] + p2[0] + p3[0]) * 0.25,
                    (p0[1] + p1[1] + p2[1] + p3[1]) * 0.25,
                    (p0[2] + p1[2] + p2[2] + p3[2]) * 0.25,
                ]
            )

            new_counts.extend([4, 4, 4, 4])
            new_indices.extend([
                v0, m01, c_idx, m30,
                m01, v1, m12, c_idx,
                c_idx, m12, v2, m23,
                m30, c_idx, m23, v3,
            ])

        cur_pts = np.asarray(pts_list, dtype=np.float32)
        cur_counts = new_counts
        cur_indices = new_indices

    return cur_pts, cur_counts, cur_indices


def _wall_frame(wall_side: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    지정한 벽면('+x', '-x', '+y', '-y')의 (바깥 법선, 가로 접선 u_axis, 벽면 중심 기준점)을 반환한다.
    """
    if wall_side == '+x':
        return (
            np.array([1.0, 0.0, 0.0], dtype=np.float32),
            np.array([0.0, 1.0, 0.0], dtype=np.float32),
            np.array([BOTTLE_HALF_X_M, 0.0, 0.0], dtype=np.float32),
        )
    if wall_side == '-x':
        return (
            np.array([-1.0, 0.0, 0.0], dtype=np.float32),
            np.array([0.0, -1.0, 0.0], dtype=np.float32),
            np.array([-BOTTLE_HALF_X_M, 0.0, 0.0], dtype=np.float32),
        )
    if wall_side == '+y':
        return (
            np.array([0.0, 1.0, 0.0], dtype=np.float32),
            np.array([-1.0, 0.0, 0.0], dtype=np.float32),
            np.array([0.0, BOTTLE_HALF_Y_M, 0.0], dtype=np.float32),
        )
    if wall_side == '-y':
        return (
            np.array([0.0, -1.0, 0.0], dtype=np.float32),
            np.array([1.0, 0.0, 0.0], dtype=np.float32),
            np.array([0.0, -BOTTLE_HALF_Y_M, 0.0], dtype=np.float32),
        )
    raise ValueError(f'지원하지 않는 wall_side 입니다: {wall_side}')


def apply_gaussian_dent(
    points: np.ndarray,
    spec: DentSpec,
    min_label_disp_m: float = 0.008,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    탱크 메쉬 정점 배열에 가우시안 오목 찌그러짐(Dent)을 적용한다.

    Returns:
        (deformed_points_nx3, affected_defect_points_mx3)
        affected_defect_points_mx3 는 실제로 min_label_disp_m 이상 움푹 들어간 정점들로,
        카메라 투영 시 100% 정확한 찌그러짐 정답 라벨 영역이 된다.
    """
    outward_normal, u_axis, wall_origin = _wall_frame(spec.wall_side)
    z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    dent_center = wall_origin + u_axis * spec.u_offset_m + z_axis * spec.z_height_m

    deformed = points.astype(np.float32).copy()
    diffs = deformed - dent_center[None, :]

    # 반대쪽 벽면이 함께 끌려오지 않도록 선택한 벽면 쪽에 위치한 정점만 변형
    normal_dist = np.abs(diffs @ outward_normal)
    on_same_side = ((deformed @ outward_normal) > 0.15) & (normal_dist < 0.18)

    du = diffs @ u_axis
    dz = diffs[:, 2]
    # 가로·세로 비대칭 타원형 충격 자국 표현
    sigma = max(0.03, spec.radius_m * 0.52)
    dist_sq = du * du + (dz * dz) * 0.85
    disp = spec.depth_m * np.exp(-dist_sq / (2.0 * sigma * sigma))

    # 바닥과 상단 어깨 경계 근처는 딱딱하므로 변형을 자연스럽게 감쇠
    z_vals = deformed[:, 2]
    height_mask = np.clip((z_vals - 0.08) / 0.08, 0.0, 1.0) * np.clip(
        (0.84 - z_vals) / 0.08, 0.0, 1.0
    )
    effective_disp = np.where(on_same_side, disp * height_mask, 0.0).astype(np.float32)

    # 바깥 법선의 반대 방향(-outward_normal = 통 안쪽)으로 정점 이동
    deformed -= effective_disp[:, None] * outward_normal[None, :]
    affected_mask = effective_disp >= min_label_disp_m
    return deformed, deformed[affected_mask]


def _yellow_face(face: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray,
                                     Tuple[float, float, float, float]]:
    """면의 (바깥 법선, u 축, v 축, 원점, 평평한 범위 (u 최소, u 최대, v 최소, v 최대) m)."""
    if face == '+z':
        return (np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]),
                np.array([0.0, 0.0, BOTTLE_TOP_Z_M]), (-0.43, 0.43, -0.30, 0.30))
    if face not in YELLOW_FACES:
        raise ValueError(f'황변을 넣을 수 없는 면입니다: {face}')
    normal, u_axis, origin = _wall_frame(face)
    half_u = 0.28 if face in ('+x', '-x') else 0.43
    return (normal.astype(float), u_axis.astype(float), np.array([0.0, 0.0, 1.0]),
            origin.astype(float), (-half_u, half_u, WALL_Z_MIN_M, WALL_Z_MAX_M))


def face_is_visible(face: str, camera_bottle_m: Tuple[float, float, float],
                    max_angle_deg: float = 70.0) -> bool:
    """카메라(통 좌표 m)에서 면 가운데를 볼 때, 면을 max_angle_deg 보다 비스듬히 보지 않는지."""
    normal, _, v_axis, origin, (_, _, v_min, v_max) = _yellow_face(face)
    ray = np.asarray(camera_bottle_m, float) - (origin + v_axis * (v_min + v_max) / 2.0)
    return float(ray @ normal) > math.cos(math.radians(max_angle_deg)) * np.linalg.norm(ray)


def sample_yellow_spec(face: str, rng: np.random.Generator) -> YellowSpec:
    """면 위의 위치·크기·심한 정도를 무작위로 고른다. 작은 얼룩부터 면 대부분까지 나온다."""
    u_min, u_max, v_min, v_max = _yellow_face(face)[4]
    half_u, half_v = (u_max - u_min) / 2.0, (v_max - v_min) / 2.0
    size = float(rng.uniform(0.25, 1.1))        # 면 반 크기 대비. 1 을 넘으면 면 끝에서 잘린다
    return YellowSpec(
        face=face,
        u_m=float(rng.uniform(u_min + 0.25 * half_u, u_max - 0.25 * half_u)),
        v_m=float(rng.uniform(v_min + 0.25 * half_v, v_max - 0.25 * half_v)),
        radius_u_m=max(0.06, half_u * size * float(rng.uniform(0.75, 1.25))),
        radius_v_m=max(0.06, half_v * size * float(rng.uniform(0.75, 1.25))),
        severity=float(rng.uniform(0.35, 0.95)),
    )


def generate_yellow_patch_layers(
    spec: YellowSpec, rng: np.random.Generator,
) -> Tuple[List[np.ndarray], List[int], List[int]]:
    """
    불규칙한 황변 얼룩을 크기가 다른 층 여러 장으로 만든다 (가운데로 갈수록 진하다).

    Returns:
        (층마다 점 Nx3 (통 좌표 m, YELLOW_LAYERS 순서), face_vertex_counts, face_vertex_indices)
        면 구성은 모든 층이 같다. 각 층의 마지막 YELLOW_SPOKES 개 점이 바깥 테두리다.
    """
    normal, u_axis, v_axis, origin, (u_min, u_max, v_min, v_max) = _yellow_face(spec.face)
    angles = np.linspace(0.0, 2.0 * math.pi, YELLOW_SPOKES, endpoint=False)
    phase = rng.uniform(0.0, 2.0 * math.pi, 3)
    wobble = (1.0 + 0.16 * np.sin(2.0 * angles + phase[0]) + 0.11 * np.sin(3.0 * angles + phase[1])
              + 0.07 * np.sin(5.0 * angles + phase[2]))
    layers: List[np.ndarray] = []
    for scale, _, offset_m in YELLOW_LAYERS:
        u, v = [np.array([spec.u_m])], [np.array([spec.v_m])]
        for ring in range(1, YELLOW_RINGS + 1):
            reach = scale * ring / YELLOW_RINGS * wobble
            u.append(spec.u_m + spec.radius_u_m * reach * np.cos(angles))
            v.append(spec.v_m + spec.radius_v_m * reach * np.sin(angles))
        flat_u = np.clip(np.concatenate(u), u_min, u_max)
        flat_v = np.clip(np.concatenate(v), v_min, v_max)
        layers.append((origin + normal * offset_m + flat_u[:, None] * u_axis
                       + flat_v[:, None] * v_axis).astype(np.float32))

    counts: List[int] = []
    indices: List[int] = []
    for spoke in range(YELLOW_SPOKES):
        after = (spoke + 1) % YELLOW_SPOKES
        counts.append(3)
        indices.extend([0, 1 + spoke, 1 + after])
        for ring in range(YELLOW_RINGS - 1):
            inner, outer = 1 + ring * YELLOW_SPOKES, 1 + (ring + 1) * YELLOW_SPOKES
            counts.append(4)
            indices.extend([inner + spoke, outer + spoke, outer + after, inner + after])
    return layers, counts, indices


def generate_stain_patch_mesh(
    spec: StainSpec,
    rng: Optional[np.random.Generator] = None,
) -> Tuple[np.ndarray, List[int], List[int]]:
    """
    탱크 벽면 바로 바깥(+3mm, 철망 안쪽)에 중력 방향(-Z)으로 흘러내리는 액체 오염 패치 메쉬를 생성한다.

    Returns:
        (stain_points_nx3, face_vertex_counts, face_vertex_indices)
    """
    gen = rng or np.random.default_rng(0)
    outward_normal, u_axis, wall_origin = _wall_frame(spec.wall_side)
    z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float32)

    max_u = (BOTTLE_HALF_Y_M - 0.14) if spec.wall_side in ('+x', '-x') else (BOTTLE_HALF_X_M - 0.16)
    center_3d = (
        wall_origin
        + outward_normal * STAIN_SURFACE_OFFSET_M
        + u_axis * float(np.clip(spec.u_offset_m, -max_u, max_u))
        + z_axis * float(np.clip(spec.z_height_m, WALL_Z_MIN_M + 0.12, WALL_Z_MAX_M - 0.05))
    )

    # 1) 메인 불규칙 얼룩 팬(Triangle Fan) 생성
    num_ring = 24
    pts: List[np.ndarray] = [center_3d]
    counts: List[int] = []
    indices: List[int] = []

    angles = np.linspace(0.0, 2.0 * math.pi, num_ring, endpoint=False)
    harmonic_1 = float(gen.uniform(0.0, 2.0 * math.pi))
    harmonic_2 = float(gen.uniform(0.0, 2.0 * math.pi))

    for ang in angles:
        wobble = (
            1.0
            + 0.22 * math.sin(3.0 * ang + harmonic_1)
            + 0.15 * math.cos(5.0 * ang + harmonic_2)
        )
        r = spec.radius_m * wobble
        u_local = r * math.cos(ang)
        z_local = r * math.sin(ang) * 0.85
        pt = center_3d + u_axis * u_local + z_axis * z_local
        pt[2] = float(np.clip(pt[2], WALL_Z_MIN_M, WALL_Z_MAX_M))
        pts.append(pt)

    for i in range(num_ring):
        i_next = 1 + ((i + 1) % num_ring)
        counts.append(3)
        indices.extend([0, 1 + i, i_next])

    # 2) 아래쪽(-Z)으로 흘러내리는 방울 줄기(Drip Streaks) 추가
    for d_idx in range(max(0, spec.num_drips)):
        u_drip = float(gen.uniform(-spec.radius_m * 0.65, spec.radius_m * 0.65))
        half_w = float(gen.uniform(0.008, 0.018))
        drip_len = spec.drip_length_m * float(gen.uniform(0.65, 1.15))
        z_top = center_3d[2] - spec.radius_m * 0.35
        z_bot = max(WALL_Z_MIN_M, z_top - drip_len)
        if z_top - z_bot < 0.02:
            continue

        base_idx = len(pts)
        p_tl = wall_origin + outward_normal * STAIN_SURFACE_OFFSET_M + u_axis * (
            spec.u_offset_m + u_drip - half_w
        ) + z_axis * z_top
        p_tr = wall_origin + outward_normal * STAIN_SURFACE_OFFSET_M + u_axis * (
            spec.u_offset_m + u_drip + half_w
        ) + z_axis * z_top
        p_br = wall_origin + outward_normal * STAIN_SURFACE_OFFSET_M + u_axis * (
            spec.u_offset_m + u_drip + half_w * 0.6
        ) + z_axis * z_bot
        p_bl = wall_origin + outward_normal * STAIN_SURFACE_OFFSET_M + u_axis * (
            spec.u_offset_m + u_drip - half_w * 0.6
        ) + z_axis * z_bot
        pts.extend([p_tl, p_tr, p_br, p_bl])
        counts.append(4)
        indices.extend([base_idx, base_idx + 1, base_idx + 2, base_idx + 3])

    return np.asarray(pts, dtype=np.float32), counts, indices


def sample_yellowing_material(
    severity: float = 0.7,
    rng: Optional[np.random.Generator] = None,
) -> Tuple[Tuple[float, float, float], float]:
    """
    노후 황변 정도(severity: 0.2~1.0)에 따른 InnerBottle의 RGB diffuseColor와 roughness를 반환한다.

    기본 깨끗한 색상 (0.92, 0.92, 0.88)에서 파란 채널(B)이 크게 떨어지고 녹색(G)이 약간 감소해
    실제 HDPE 플라스틱 IBC 탱크의 자외선·화학물질 황변 색조를 재현한다.
    """
    gen = rng or np.random.default_rng(0)
    sev = float(np.clip(severity, 0.15, 1.0))
    jitter = float(gen.uniform(-0.025, 0.025))
    r = float(np.clip(0.92 - 0.05 * sev + jitter, 0.78, 0.95))
    g = float(np.clip(0.91 - 0.19 * sev + jitter, 0.64, 0.90))
    b = float(np.clip(0.88 - 0.48 * sev + jitter, 0.32, 0.78))
    roughness = float(np.clip(0.40 + 0.30 * sev, 0.40, 0.78))
    return (round(r, 4), round(g, 4), round(b, 4)), round(roughness, 4)


def look_at_camera_world(
    cam_pos_m: Tuple[float, float, float],
    target_pos_m: Tuple[float, float, float],
    up_world: Tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> np.ndarray:
    """
    USD 카메라 규약(-Z가 시선 앞, +Y가 화면 위, +X가 화면 오른쪽)에 맞는 4x4 cam_to_world 행렬을 계산한다.
    """
    eye = np.asarray(cam_pos_m, dtype=np.float64)
    target = np.asarray(target_pos_m, dtype=np.float64)
    up = np.asarray(up_world, dtype=np.float64)

    forward = target - eye
    forward /= np.linalg.norm(forward)

    right = np.cross(forward, up)
    right_norm = np.linalg.norm(right)
    if right_norm < 1e-6:
        right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        right /= right_norm

    cam_up = np.cross(right, forward)
    cam_up /= np.linalg.norm(cam_up)

    mat = np.eye(4, dtype=np.float64)
    mat[:3, 0] = right
    mat[:3, 1] = cam_up
    mat[:3, 2] = -forward   # USD 카메라는 로컬 -Z 축을 바라본다
    mat[:3, 3] = eye
    return mat


def project_points_usd_camera(
    points_world: np.ndarray,
    cam_to_world: np.ndarray,
    focal_length_mm: float = 18.0,
    horizontal_aperture_mm: float = 36.0,
    width_px: int = 1280,
    height_px: int = 720,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    3D 월드 점군(Nx3)을 USD 핀홀 카메라의 2D 이미지 좌표(Nx2, 픽셀)와 전방 유효 마스크(N,)로 투영한다.
    """
    pts = np.asarray(points_world, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or len(pts) == 0:
        return np.zeros((0, 2), dtype=np.float64), np.zeros((0,), dtype=bool)

    world_to_cam = np.linalg.inv(cam_to_world)
    ones = np.ones((len(pts), 1), dtype=np.float64)
    pts_h = np.hstack([pts, ones])
    cam_pts = (world_to_cam @ pts_h.T).T[:, :3]

    # USD 카메라 로컬 좌표: x 오른쪽, y 위, -z 앞 (depth = -cam_z > 0 이어야 카메라 앞)
    depth = -cam_pts[:, 2]
    valid = depth > 0.05

    fx = (focal_length_mm / horizontal_aperture_mm) * float(width_px)
    fy = fx
    cx = float(width_px) * 0.5
    cy = float(height_px) * 0.5

    safe_depth = np.where(valid, depth, 1.0)
    u = cx + fx * (cam_pts[:, 0] / safe_depth)
    v = cy - fy * (cam_pts[:, 1] / safe_depth)
    uv = np.stack([u, v], axis=1)
    return uv, valid


def outline_3d_to_yolo_polygon(
    outline_world: np.ndarray,
    class_id: int,
    cam_to_world: np.ndarray,
    focal_length_mm: float = 18.0,
    horizontal_aperture_mm: float = 36.0,
    width_px: int = 1280,
    height_px: int = 720,
    min_area_px: float = 200.0,
) -> Optional[str]:
    """
    테두리 점(순서대로, Nx3 m)을 화면에 그려 YOLO-seg 폴리곤 한 줄로 바꾼다. 화면 밖은 잘라낸다.

    점마다 원을 찍는 points_3d_to_yolo_polygon 과 달리 라벨이 실제보다 부풀지 않는다.
    """
    uv, valid = project_points_usd_camera(
        outline_world, cam_to_world, focal_length_mm, horizontal_aperture_mm, width_px, height_px)
    if len(uv) < 3 or not valid.all():
        return None
    mask = np.zeros((height_px, width_px), dtype=np.uint8)
    cv2.fillPoly(mask, [np.round(np.clip(uv, -1e4, 1e4)).astype(np.int32)], 255)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < min_area_px:
        return None
    shape = cv2.approxPolyDP(largest, 0.004 * cv2.arcLength(largest, True), True).reshape(-1, 2)
    if len(shape) < 3:
        return None
    return f'{class_id} ' + ' '.join(
        f'{px / width_px:.6f} {py / height_px:.6f}' for px, py in shape)


def points_3d_to_yolo_polygon(
    points_world: np.ndarray,
    class_id: int,
    cam_to_world: np.ndarray,
    focal_length_mm: float = 18.0,
    horizontal_aperture_mm: float = 36.0,
    width_px: int = 1280,
    height_px: int = 720,
    splat_radius_px: int = 8,
    min_area_px: float = 60.0,
) -> Optional[str]:
    """
    불량 영역의 3D 점군을 화면으로 투영해 오목한 형태(흘러내린 줄기 등)까지 보존된 YOLO-seg 폴리곤 한 줄을 반환한다.
    """
    uv, valid = project_points_usd_camera(
        points_world,
        cam_to_world,
        focal_length_mm=focal_length_mm,
        horizontal_aperture_mm=horizontal_aperture_mm,
        width_px=width_px,
        height_px=height_px,
    )
    uv = uv[valid]
    if len(uv) < 3:
        return None

    mask = np.zeros((height_px, width_px), dtype=np.uint8)
    int_pts = np.round(uv).astype(np.int32)
    for px, py in int_pts:
        if -splat_radius_px <= px < width_px + splat_radius_px and (
            -splat_radius_px <= py < height_px + splat_radius_px
        ):
            cv2.circle(mask, (int(px), int(py)), splat_radius_px, 255, thickness=-1)

    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (splat_radius_px * 2 + 1, splat_radius_px * 2 + 1)
    )
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < min_area_px:
        return None

    peri = cv2.arcLength(largest, closed=True)
    approx = cv2.approxPolyDP(largest, 0.008 * peri, closed=True).reshape(-1, 2)
    if len(approx) < 3:
        return None

    coords: List[str] = []
    for px, py in approx:
        nx = min(1.0, max(0.0, float(px) / float(width_px)))
        ny = min(1.0, max(0.0, float(py) / float(height_px)))
        coords.append(f'{nx:.6f} {ny:.6f}')
    return f'{class_id} ' + ' '.join(coords)
