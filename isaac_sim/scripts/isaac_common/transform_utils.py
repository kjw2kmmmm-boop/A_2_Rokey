"""
자세(4x4 행렬)·쿼터니언·회전 계산 (numpy 만 사용, Isaac 없이도 동작).

쿼터니언 순서는 USD·Isaac 과 같은 (w, x, y, z). ROS 메시지 (x, y, z, w) 와 다르니 주의.
행렬은 열 벡터 규약: p_parent = T @ p_child. USD Gf 행렬과는 usd_utils 의 변환 함수로 오간다.
"""
import math

import numpy as np


def quat_wxyz_to_rot(q) -> np.ndarray:
    """(w, x, y, z) 쿼터니언 → 3x3 회전 행렬. 길이가 1 이 아니어도 정규화한다."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot_to_quat_wxyz(r: np.ndarray) -> tuple:
    """3x3 회전 행렬 → (w, x, y, z)."""
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return (0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s)
    i = int(np.argmax(np.diag(r)))
    if i == 0:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        return ((r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s)
    if i == 1:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        return ((r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s)
    s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
    return ((r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s)


def make_pose(pos, quat_wxyz=(1.0, 0.0, 0.0, 0.0)) -> np.ndarray:
    """위치 (m) + 쿼터니언 (w, x, y, z) → 4x4 자세."""
    t = np.eye(4)
    t[:3, :3] = quat_wxyz_to_rot(quat_wxyz)
    t[:3, 3] = [float(v) for v in pos]
    return t


def axis_rotation(axis: str, angle_rad: float) -> np.ndarray:
    """축('X'|'Y'|'Z') 기준 회전 4x4. USD 관절 axis 토큰을 그대로 넘긴다."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    t = np.eye(4)
    if axis == 'X':
        t[1:3, 1:3] = [[c, -s], [s, c]]
    elif axis == 'Y':
        t[0, 0], t[0, 2], t[2, 0], t[2, 2] = c, s, -s, c
    else:
        t[:2, :2] = [[c, -s], [s, c]]
    return t


def rotation_vector(r: np.ndarray) -> np.ndarray:
    """
    회전 행렬 → 회전 벡터 (축 × 각도 rad). 두 자세의 방향 오차를 잴 때 쓴다.

    외적 합 방식은 180° 뒤집힘을 오차 0 으로 보므로 쓰지 않는다.
    """
    cos_a = min(max((np.trace(r) - 1) / 2, -1.0), 1.0)
    angle = math.acos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    if angle > math.pi - 1e-4:
        # 180° 근처: 대각 성분에서 축을 구한다
        axis = np.sqrt(np.maximum((np.diag(r) + 1) / 2, 0.0))
        i = int(np.argmax(axis))
        for j in range(3):
            if j != i and r[i, j] + r[j, i] < 0:
                axis[j] = -axis[j]
        return axis / np.linalg.norm(axis) * angle
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / (2 * math.sin(angle))
    return axis * angle


def relative_pose(parent_world: np.ndarray, child_world: np.ndarray) -> np.ndarray:
    """두 월드 자세에서 parent 프레임으로 본 child 자세 (고정 관절 localPos/Rot 계산용)."""
    return np.linalg.inv(parent_world) @ child_world
