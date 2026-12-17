"""
팔 자기충돌 검사 (numpy + PyYAML): ridgeback_m0609_robot_description.yaml 의 collision_spheres 를
읽어 각 링크를 구(sphere) 집합으로 보고 부딪힐 수 있는 쌍 사이 가장 좁은 틈을 잰다.

IK 는 손끝 위치만 맞추므로 손목이 완전히 뒤로 접혀 그리퍼가 앞팔에 박히는 해도 '풀림'으로 나온다.
"""
from pathlib import Path
from typing import Sequence

import numpy as np
import yaml

from solvent.arm.m0609_kinematics import ArmModel

BASE, LINK_1, LINK_2, LINK_3, LINK_4, LINK_5, LINK_6, TOOL = range(8)  # LINK_6 까지 link_frames() 순서
_FRAME_OF = (0, 1, 2, 3, 4, 5, 6, 6)                  # TOOL(브라켓·D455·그리퍼 본체)은 link_6 에 붙어 있다

# YAML 링크 이름 → (논리 링크 번호, link_frames 인덱스)
_YAML_LINK_MAP = {
    'm0609_rg2_d455/base_link': BASE,
    'm0609_rg2_d455/link_1': LINK_1,
    'm0609_rg2_d455/link_2': LINK_2,
    'm0609_rg2_d455/link_3': LINK_3,
    'm0609_rg2_d455/link_4': LINK_4,
    'm0609_rg2_d455/link_5': LINK_5,
    'm0609_rg2_d455/link_6': LINK_6,
    'm0609_rg2_d455/angle_bracket': TOOL,
    'm0609_rg2_d455/gripper_body': TOOL,
}

# 이웃한 링크는 관절에서 늘 맞닿아 있으므로 빼고, 실제로 부딪힐 수 있는 쌍만 본다
LINK_PAIRS = (
    (BASE, LINK_4), (BASE, LINK_5), (BASE, LINK_6), (BASE, TOOL),
    (LINK_1, LINK_4), (LINK_1, LINK_5), (LINK_1, LINK_6), (LINK_1, TOOL),
    (LINK_2, LINK_5), (LINK_2, LINK_6), (LINK_2, TOOL),
    (LINK_3, TOOL), (LINK_4, TOOL),
)


def _find_description_yaml() -> Path:
    """ridgeback_m0609_robot_description.yaml 경로를 찾는다."""
    name = 'ridgeback_m0609_robot_description.yaml'
    here = Path(__file__).resolve()
    for candidate in (
        here.parents[2] / 'config' / name,
        here.parents[4] / 'isaac_sim' / 'scenes' / name,
    ):
        if candidate.is_file():
            return candidate
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('solvent')) / 'config' / name
        if installed.is_file():
            return installed
    except Exception:
        pass
    raise FileNotFoundError(f'{name} 을 찾지 못했습니다')


def _load_spheres(yaml_path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """YAML 의 collision_spheres 를 읽어 (링크, 프레임, 중심, 반지름) 배열을 반환한다."""
    data = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    links, centers, radii = [], [], []
    for entry in data.get('collision_spheres', []):
        for link_name, spheres in entry.items():
            logical_link = _YAML_LINK_MAP.get(link_name)
            if logical_link is None:
                continue
            for sphere in spheres:
                links.append(logical_link)
                centers.append(sphere['center'])
                radii.append(float(sphere['radius']))
    if not links:
        raise ValueError(f'{yaml_path} 에서 사용할 수 있는 collision_spheres 를 찾지 못했습니다')
    link_arr = np.array(links, dtype=int)
    frame_arr = np.array(_FRAME_OF, dtype=int)[link_arr]
    return link_arr, frame_arr, np.array(centers, dtype=float), np.array(radii, dtype=float)


_LINKS, _FRAMES, _CENTERS, _RADII = _load_spheres(_find_description_yaml())
_STARTS = _CENTERS
_ENDS = _CENTERS
LINK_CAPSULES = tuple(
    (int(link), tuple(float(v) for v in center), tuple(float(v) for v in center), float(radius))
    for link, center, radius in zip(_LINKS, _CENTERS, _RADII)
)
_FIRST, _SECOND = np.array([
    (i, j) for i, a in enumerate(_LINKS) for j, b in enumerate(_LINKS) if (a, b) in LINK_PAIRS]).T


def segment_distances(a0: np.ndarray, a1: np.ndarray,
                      b0: np.ndarray, b1: np.ndarray) -> np.ndarray:
    """선분 a0-a1 과 b0-b1 사이 최단 거리 (m). 길이 0 선분(점/구)도 안전하게 처리."""
    u, v, w = a1 - a0, b1 - b0, a0 - b0
    uu, vv, uv = (u * u).sum(1), (v * v).sum(1), (u * v).sum(1)
    uw, vw = (u * w).sum(1), (v * w).sum(1)
    determinant = uu * vv - uv * uv
    parallel = determinant < 1e-12
    s = np.where(parallel, 0.0,
                 np.clip((uv * vw - vv * uw) / np.where(parallel, 1.0, determinant), 0.0, 1.0))
    t = np.where(vv > 1e-12, np.clip((uv * s + vw) / np.where(vv > 1e-12, vv, 1.0), 0.0, 1.0), 0.0)
    s = np.where(uu > 1e-12, np.clip((uv * t - uw) / np.where(uu > 1e-12, uu, 1.0), 0.0, 1.0), 0.0)
    return np.linalg.norm(w + s[:, None] * u - t[:, None] * v, axis=1)


def self_clearance_m(model: ArmModel, q: Sequence[float]) -> float:
    """관절값 q (rad) 에서 YAML collision_spheres 쌍 사이 가장 좁은 틈 (m). 0 이하면 겹침."""
    frames = np.array(model.link_frames(q))[_FRAMES]
    rotation, origin = frames[:, :3, :3], frames[:, :3, 3]
    centers = np.einsum('nij,nj->ni', rotation, _CENTERS) + origin
    dist = np.linalg.norm(centers[_FIRST] - centers[_SECOND], axis=1)
    gaps = dist - _RADII[_FIRST] - _RADII[_SECOND]
    return float(gaps.min())
