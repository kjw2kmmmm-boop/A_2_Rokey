"""
물체 잡기·놓기 (그리퍼·툴 장착·지게차 포크 공통). Isaac Sim 5.x, 물리 고정 관절 방식.

손가락 마찰만으로 무거운 툴을 들면 미끄러지거나 튕기기 쉬워서, 잡는 순간 '손'과 물체를 고정 관절로 묶고
놓을 때 관절을 끈다. 손(그리퍼) 링크와 물체 사이 충돌은 꺼서 서로 밀어내지 않게 한다.
"""
from typing import Iterable

import numpy as np

from .physics_utils import create_fixed_joint, filter_collisions, set_joint_enabled
from .transform_utils import relative_pose


class GraspAttachment:
    """한 물체를 한 손에 붙였다 뗐다 한다. 상태는 attached 로 본다."""

    def __init__(self, stage, joint_path: str, hand_body_path: str, object_path: str):
        """
        잡기 대상과 관절 위치를 정한다 (아직 묶지 않는다).

        joint_path: 만들 고정 관절 경로 (데모 루트 아래 등, 로봇 에셋 밖)
        hand_body_path: 손 역할 강체 (예: link_6, gripper_body)
        object_path: 잡을 물체 강체 (RigidBodyAPI 가 붙은 prim)
        """
        self.stage = stage
        self.joint_path = joint_path
        self.hand_body_path = hand_body_path
        self.object_path = object_path
        self.attached = False

    def ignore_collisions_with(self, hand_link_paths: Iterable[str]) -> int:
        """물체와 손 링크(손가락·손목 등) 사이 충돌을 끈다. 반환: 끈 링크 수."""
        return filter_collisions(self.stage.GetPrimAtPath(self.object_path), hand_link_paths)

    def attach(self, hand_world: np.ndarray, object_world: np.ndarray) -> None:
        """
        지금 두 자세 그대로 묶는다.

        hand_world, object_world: 같은 기준 프레임의 4x4 자세 (실측값 또는 계획값).
        계획값을 쓰면 실제와 차이만큼 물체가 순간 이동한다 → 차이가 작을 때(잡기 직전) 부른다.
        """
        create_fixed_joint(self.stage, self.joint_path, self.hand_body_path, self.object_path,
                           relative_pose(hand_world, object_world))
        self.attached = True

    def release(self) -> bool:
        """고정 관절을 끈다 (그 뒤 물체는 중력·충돌을 따른다). 관절이 없었으면 False."""
        self.attached = False
        return set_joint_enabled(self.stage, self.joint_path, False)
