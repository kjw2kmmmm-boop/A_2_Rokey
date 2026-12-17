"""
M0609 역기구학을 식으로 푼다: 한 손 자세를 만드는 팔 자세 (어깨·팔꿈치·손목 뒤집기, 최대 8개) 전부 (순수 numpy).

ArmModel.ik 는 시작 자세 근처의 해 하나를 반복 계산으로 찾는다. 여기서는 서로 다른 자세를 빠짐없이 얻어
부딪히지 않는 것을 고를 때 쓴다. 관절 4·5·6 축이 한 점에서 만나고, 2·3 축이 평행한 팔에만 맞는다.
"""
import math

import numpy as np

from solvent.arm.m0609_kinematics import ArmModel, z_rotation

POLISH_ITERATIONS = 5          # 에셋의 쿼터니언이 반올림돼 있어 생기는 작은 오차를 없앤다
MAX_POSITION_ERROR_M, MAX_ROTATION_ERROR_RAD = 1e-3, 5e-3


def all_arm_poses(model: ArmModel, target: np.ndarray) -> list:
    """TCP 를 target (base_link 기준 4x4) 에 두는 관절값 (rad, -π~π) 목록. 닿지 않으면 빈 목록."""
    fixed = [joint.transform(0.0) for joint in model.joints]
    flange = np.linalg.inv(model.mount) @ target @ np.linalg.inv(model.tcp)
    upper = float(np.linalg.norm(fixed[2][:3, 3]))
    fore = float(np.linalg.norm(fixed[3][:3, 3]))
    wrist = flange[:3, 3] - flange[:3, 2] * float(np.linalg.norm(fixed[5][:3, 3]))
    radius, side = math.hypot(wrist[0], wrist[1]), float(fixed[1][1, 3])
    if radius <= abs(side):
        return []
    heading, skew = math.atan2(wrist[1], wrist[0]), math.asin(side / radius)
    found = []
    for q1 in (heading - skew, heading + skew + math.pi):
        shoulder = fixed[0] @ z_rotation(q1) @ fixed[1]
        reach = shoulder[:3, :3].T @ (wrist - shoulder[:3, 3])
        cosine = (reach[0] ** 2 + reach[1] ** 2 - upper ** 2 - fore ** 2) / (2.0 * upper * fore)
        if abs(cosine) > 1.0:
            continue
        for q3 in (math.acos(cosine), -math.acos(cosine)):
            q2 = math.atan2(reach[1], reach[0]) - math.atan2(fore * math.sin(q3), upper + fore * math.cos(q3))
            before_wrist = (shoulder @ z_rotation(q2) @ fixed[2] @ z_rotation(q3) @ fixed[3])[:3, :3]
            axis = before_wrist.T @ flange[:3, 2]
            for sign in (1.0, -1.0):
                q5 = sign * math.acos(min(max(float(axis[2]), -1.0), 1.0))
                q4 = math.atan2(sign * axis[1], sign * axis[0])
                hand = before_wrist @ (z_rotation(q4) @ fixed[4] @ z_rotation(q5) @ fixed[5])[:3, :3]
                last = hand.T @ flange[:3, :3]
                found.append([q1, q2, q3, q4, q5, math.atan2(last[1, 0], last[0, 0])])
    poses = []
    for q in found:
        q = (np.array(q) + math.pi) % (2.0 * math.pi) - math.pi
        if np.any(q < model.lower) or np.any(q > model.upper):
            continue
        q, position_error, rotation_error = model.ik(target, q, iterations=POLISH_ITERATIONS)
        if position_error < MAX_POSITION_ERROR_M and rotation_error < MAX_ROTATION_ERROR_RAD:
            poses.append(q)
    return poses
