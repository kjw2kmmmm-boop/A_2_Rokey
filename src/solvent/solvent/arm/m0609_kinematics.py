"""
M0609 팔 정·역기구학 (numpy 만 쓰는 순수 계산, ROS 없이 테스트 가능).

관절 값은 main_robot.usd (m0609_rg2_physics.usd) 의 PhysicsRevoluteJoint 에서 읽은 것이다.
isaac_sim/scripts/clean_floor_plan.py 의 ArmModel 과 같은 계산이다 (AGENTS.md 11번: solvent 는 isaac_sim 코드를
import 하지 않으므로 필요한 부분만 옮겼다). 한쪽 관절 값을 바꾸면 다른 쪽도 같이 바꾼다.

좌표: 모든 자세는 base_link 기준 4x4 행렬 (m, 열 벡터 규약).
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

IK_MAX_STEP_RAD = 0.3        # 한 번 반복에서 관절이 움직이는 최대 크기 (수렴이 튀지 않게)
IK_DAMPING = 0.05            # 감쇠 최소제곱 계수 (특이 자세 근처에서 값이 폭주하지 않게)
IK_JACOBIAN_STEP_RAD = 1e-5  # 수치 미분 간격


def quat_wxyz_to_rot(q: Sequence[float]) -> np.ndarray:
    """(w, x, y, z) 쿼터니언 → 3x3 회전 행렬 (정규화한다)."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def make_pose(pos: Sequence[float],
              quat_wxyz: Sequence[float] = (1.0, 0.0, 0.0, 0.0)) -> np.ndarray:
    """위치 (m) + 쿼터니언 (w, x, y, z) → 4x4 자세."""
    t = np.eye(4)
    t[:3, :3] = quat_wxyz_to_rot(quat_wxyz)
    t[:3, 3] = [float(v) for v in pos]
    return t


def z_rotation(angle_rad: float) -> np.ndarray:
    """Z 축 기준 회전 4x4."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    t = np.eye(4)
    t[:2, :2] = [[c, -s], [s, c]]
    return t


def axis_angle_matrix(axis: Sequence[float], angle_rad: float) -> np.ndarray:
    """임의 축(단위로 정규화) 기준 회전 3x3 (로드리게스 공식)."""
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle_rad) * cross + (1.0 - math.cos(angle_rad)) * cross @ cross


def rotation_vector(r: np.ndarray) -> np.ndarray:
    """회전 행렬 → 회전 벡터 (축 × 각도 rad). 180° 근처도 축을 바르게 구한다."""
    cos_a = min(max((np.trace(r) - 1) / 2, -1.0), 1.0)
    angle = math.acos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    if angle > math.pi - 1e-4:
        axis = np.sqrt(np.maximum((np.diag(r) + 1) / 2, 0.0))
        i = int(np.argmax(axis))
        for j in range(3):
            if j != i and r[i, j] + r[j, i] < 0:
                axis[j] = -axis[j]
        return axis / np.linalg.norm(axis) * angle
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return axis / (2 * math.sin(angle)) * angle


@dataclass
class JointFrame:
    """회전 관절 하나: 부모 링크 기준 위치·자세(pos, rot_wxyz), 회전축은 그 프레임의 z, 한계는 deg."""

    name: str
    pos: tuple
    rot_wxyz: tuple
    lower_deg: float = -360.0
    upper_deg: float = 360.0

    def transform(self, q_rad: float) -> np.ndarray:
        """부모 링크 → 자식 링크 4x4."""
        return make_pose(self.pos, self.rot_wxyz) @ z_rotation(q_rad)


def default_m0609_joints() -> list:
    """M0609 관절 6개 (main_robot.usd 에서 읽은 값, clean_floor_plan.default_m0609_joints 와 같다)."""
    return [
        JointFrame('joint_1', (0, 0, 0.1345), (1, 0, 0, 0)),
        JointFrame('joint_2', (0, 0.0062, 0), (0.4999, -0.5001, -0.5, -0.5)),
        JointFrame('joint_3', (0.411, 0, 0), (0.707, 0, 0, 0.7072), lower_deg=-150, upper_deg=150),
        JointFrame('joint_4', (0, -0.368, 0), (0.707, 0.7072, 0, 0)),
        JointFrame('joint_5', (0, 0, 0), (0.707, -0.7072, 0, 0)),
        JointFrame('joint_6', (0, -0.121, 0), (0.707, 0.7072, 0, 0)),
    ]


class ArmModel:
    """
    base_link 에 고정된 6축 팔.

    mount: base_link → 팔 받침 4x4, tcp_offset_m: link_6 원점에서 z 로 손가락 사이 잡는 점까지 (m).
    """

    def __init__(self, mount: np.ndarray, joints: Optional[list] = None,
                 tcp_offset_m: float = 0.19):
        """팔 받침 자세, 관절 표(없으면 M0609 기본값), TCP 거리를 받는다."""
        self.joints = joints if joints is not None else default_m0609_joints()
        if len(self.joints) != 6:
            raise ValueError(f'관절 6개가 필요합니다 (받은 수: {len(self.joints)})')
        self.mount = np.array(mount, float)
        self.tcp = make_pose((0.0, 0.0, tcp_offset_m))
        self.lower = np.radians([j.lower_deg for j in self.joints])
        self.upper = np.radians([j.upper_deg for j in self.joints])

    @property
    def joint_names(self) -> list:
        """관절 이름 (joint_1 .. joint_6)."""
        return [j.name for j in self.joints]

    def link_frames(self, q: Sequence[float]) -> list:
        """[팔 받침, link_1 .. link_6, TCP] 의 base_link 기준 4x4."""
        t = self.mount.copy()
        frames = [t]
        for joint, angle in zip(self.joints, q):
            t = t @ joint.transform(angle)
            frames.append(t)
        frames.append(t @ self.tcp)
        return frames

    def fk(self, q: Sequence[float]) -> np.ndarray:
        """TCP 4x4 (base_link 기준)."""
        return self.link_frames(q)[-1]

    def ik(self, target: np.ndarray, seed: Sequence[float], iterations: int = 300,
           pos_tol_m: float = 5e-4, rot_tol_rad: float = 2e-3) -> tuple:
        """
        감쇠 최소제곱 수치 IK. seed 근처 해를 찾는다 (경로를 따라 이어 풀면 자세가 튀지 않는다).

        반환: (q rad 6개, 위치 오차 m, 자세 오차 rad). 오차가 크면 닿지 않는 자세다.
        """
        q = np.array(seed, float)
        for _ in range(iterations):
            err = self._error(target, q)
            if np.linalg.norm(err[:3]) < pos_tol_m and np.linalg.norm(err[3:]) < rot_tol_rad:
                break
            jac = np.zeros((6, 6))
            for i in range(6):
                dq = np.zeros(6)
                dq[i] = IK_JACOBIAN_STEP_RAD
                jac[:, i] = (err - self._error(target, q + dq)) / IK_JACOBIAN_STEP_RAD
            step = jac.T @ np.linalg.solve(jac @ jac.T + IK_DAMPING ** 2 * np.eye(6), err)
            norm = np.linalg.norm(step)
            if norm > IK_MAX_STEP_RAD:
                step *= IK_MAX_STEP_RAD / norm
            q = np.clip(q + step, self.lower, self.upper)
        err = self._error(target, q)
        return q, float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:]))

    def centerline_points(self, q: Sequence[float], per_link: int = 8) -> list:
        """팔 링크 중심선 위 점들 (base_link 기준). 몸체·바닥 간섭 확인용."""
        origins = [f[:3, 3] for f in self.link_frames(q)]
        points = []
        for a, b in zip(origins[:-1], origins[1:]):
            for s in np.linspace(0.0, 1.0, per_link, endpoint=False):
                points.append(a + (b - a) * s)
        points.append(origins[-1])
        return points

    def _error(self, target: np.ndarray, q: Sequence[float]) -> np.ndarray:
        cur = self.fk(q)
        dp = target[:3, 3] - cur[:3, 3]
        return np.concatenate([dp, rotation_vector(target[:3, :3] @ cur[:3, :3].T)])
