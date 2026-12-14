"""
팔 자기충돌 검사 (numpy 만 쓰는 순수 계산): 링크를 캡슐(선분 + 반지름)로 보고 서로 얼마나 떨어졌는지 잰다.

IK 는 손끝 위치만 맞추므로 손목이 완전히 뒤로 접혀 그리퍼가 앞팔에 박히는 해도 '풀림'으로 나온다.
(joint_5 가 약 ±145° 를 넘으면 RG2·D455 가 앞팔에 닿는다)

캡슐은 isaac_sim/assets/robot 의 충돌 메시(m0609_collision, rg2)를 모두 감싸게 맞춘 값이다. 손끝은 벌린 상태 기준이고,
들고 있는 청소 도구는 넣지 않았다. 그리퍼나 카메라를 바꾸면 LINK_CAPSULES 의 TOOL 을 다시 맞춘다.
"""
from typing import Sequence

import numpy as np

from solvent.arm.m0609_kinematics import ArmModel

BASE, LINK_1, LINK_2, LINK_3, LINK_4, LINK_5, LINK_6, TOOL = range(8)  # LINK_6 까지 link_frames() 순서
_FRAME_OF = (0, 1, 2, 3, 4, 5, 6, 6)                  # TOOL(RG2·D455)은 link_6 에 붙어 있다

# (링크, 시작점 m, 끝점 m, 반지름 m). 점은 그 링크 프레임 기준
LINK_CAPSULES = (
    (BASE, (-0.029, -0.301, 0.001), (0.005, 0.058, 0.022), 0.101),
    (LINK_1, (0.0, 0.013, -0.020), (0.0, 0.014, 0.018), 0.100),
    (LINK_2, (0.020, 0.0, 0.143), (0.020, 0.0, 0.181), 0.106),    # 어깨 쪽 관절통
    (LINK_2, (0.127, -0.003, 0.159), (0.286, -0.003, 0.159), 0.055),
    (LINK_2, (0.391, 0.0, 0.145), (0.391, 0.0, 0.183), 0.106),    # 팔꿈치 쪽 관절통
    (LINK_3, (0.0, -0.022, 0.017), (0.0, 0.009, 0.017), 0.091),
    (LINK_4, (0.0, 0.007, -0.279), (0.0, 0.104, 0.0), 0.060),     # 앞팔
    (LINK_4, (0.0, 0.118, -0.125), (0.0, 0.160, -0.002), 0.088),  # 손목 관절통
    (LINK_5, (0.0, -0.010, 0.016), (0.0, 0.036, 0.014), 0.082),
    (LINK_6, (-0.002, 0.006, -0.035), (0.0, 0.0, -0.032), 0.052),
    (TOOL, (0.0, 0.001, 0.042), (0.0, 0.001, 0.190), 0.063),      # RG2
    (TOOL, (-0.059, 0.045, 0.040), (0.059, 0.045, 0.040), 0.022),  # D455
)
# 이웃한 링크는 관절에서 늘 맞닿아 있으므로 빼고, 실제로 부딪힐 수 있는 쌍만 본다
LINK_PAIRS = (
    (BASE, LINK_4), (BASE, LINK_5), (BASE, LINK_6), (BASE, TOOL),
    (LINK_1, LINK_4), (LINK_1, LINK_5), (LINK_1, LINK_6), (LINK_1, TOOL),
    (LINK_2, LINK_5), (LINK_2, LINK_6), (LINK_2, TOOL),
    (LINK_3, TOOL), (LINK_4, TOOL),
)

_LINKS = np.array([capsule[0] for capsule in LINK_CAPSULES])
_FRAMES = np.array(_FRAME_OF)[_LINKS]
_STARTS = np.array([capsule[1] for capsule in LINK_CAPSULES])
_ENDS = np.array([capsule[2] for capsule in LINK_CAPSULES])
_RADII = np.array([capsule[3] for capsule in LINK_CAPSULES])
_FIRST, _SECOND = np.array([
    (i, j) for i, a in enumerate(_LINKS) for j, b in enumerate(_LINKS) if (a, b) in LINK_PAIRS]).T


def segment_distances(a0: np.ndarray, a1: np.ndarray,
                      b0: np.ndarray, b1: np.ndarray) -> np.ndarray:
    """선분 a0-a1 과 b0-b1 사이 최단 거리 (m). 입력은 (N, 3), 길이 0 이 아닌 선분 N 쌍."""
    u, v, w = a1 - a0, b1 - b0, a0 - b0
    uu, vv, uv = (u * u).sum(1), (v * v).sum(1), (u * v).sum(1)
    uw, vw = (u * w).sum(1), (v * w).sum(1)
    determinant = uu * vv - uv * uv
    parallel = determinant < 1e-12
    s = np.where(parallel, 0.0,
                 np.clip((uv * vw - vv * uw) / np.where(parallel, 1.0, determinant), 0.0, 1.0))
    t = np.clip((uv * s + vw) / vv, 0.0, 1.0)
    s = np.clip((uv * t - uw) / uu, 0.0, 1.0)      # t 가 끝에서 잘렸을 때 s 를 다시 맞춘다
    return np.linalg.norm(w + s[:, None] * u - t[:, None] * v, axis=1)


def self_clearance_m(model: ArmModel, q: Sequence[float]) -> float:
    """관절값 q (rad) 에서 부딪힐 수 있는 링크 쌍 사이 가장 좁은 틈 (m). 0 이하면 겹침."""
    frames = np.array(model.link_frames(q))[_FRAMES]
    rotation, origin = frames[:, :3, :3], frames[:, :3, 3]
    starts = np.einsum('nij,nj->ni', rotation, _STARTS) + origin
    ends = np.einsum('nij,nj->ni', rotation, _ENDS) + origin
    gaps = (segment_distances(starts[_FIRST], ends[_FIRST], starts[_SECOND], ends[_SECOND])
            - _RADII[_FIRST] - _RADII[_SECOND])
    return float(gaps.min())
