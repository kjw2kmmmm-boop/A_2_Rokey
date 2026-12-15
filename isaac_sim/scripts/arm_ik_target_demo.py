"""
Isaac Sim 뷰포트에서 목표점(/World/IKTarget)을 마우스로 드래그하면
M0609 그리퍼(TCP)가 실시간으로 따라가는 IK 테스트 스크립트.

기존 `solvent.arm.m0609_kinematics.ArmModel` 과 `isaac_common` 헬퍼를 재사용한다.

실행 방법 (저장소 루트에서):
    ~/isaacsim/python.sh isaac_sim/scripts/arm_ik_target_demo.py
    ~/isaacsim/python.sh isaac_sim/scripts/arm_ik_target_demo.py --usd isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
from typing import Optional

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPTS_DIR.parent.parent
SOLVENT_SRC = REPO_ROOT / 'src' / 'solvent'
DEFAULT_USD_PATH = REPO_ROOT / 'isaac_sim' / 'assets' / 'ridgeback_m0609' / 'ridgeback_m0609.usd'

for _path in (str(SCRIPTS_DIR), str(SOLVENT_SRC)):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from isaac_common import (  # noqa: E402
    app as app_utils,
    articulation_utils,
    physics_utils,
    usd_utils,
)
from solvent.arm.m0609_kinematics import ArmModel, make_pose  # noqa: E402

ROBOT_ROOT_PATH = '/ridgeback'
BASE_LINK_PATH = '/ridgeback/base_link'
ARM_BASE_PATH = '/ridgeback/m0609_rg2_d455/base_link'
IK_TARGET_PATH = '/World/IKTarget'

DEFAULT_TCP_OFFSET_M = 0.19
TARGET_SPHERE_RADIUS_M = 0.035
TARGET_COLOR_RGB = (0.1, 0.85, 0.4)
TARGET_MOVE_EPS_M = 1e-4
TARGET_ROT_EPS_RAD = 1e-3
UNREACHABLE_WARN_M = 0.02
INITIAL_SEED_DEG = (0.0, -25.0, 95.0, 0.0, 110.0, 0.0)


def read_mount_pose(stage, robot_root_path: str = ROBOT_ROOT_PATH,
                    arm_base_path: str = ARM_BASE_PATH) -> np.ndarray:
    """base_link 기준 팔 장착 자세(4x4)를 FixedJoint 에서 읽는다."""
    robot_prim = stage.GetPrimAtPath(robot_root_path)
    if not robot_prim or not robot_prim.IsValid():
        raise RuntimeError(f'로봇 Prim 을 찾을 수 없습니다: {robot_root_path}')
    fixed_joint = articulation_utils.find_fixed_joint_to(robot_prim, arm_base_path)
    if fixed_joint is None:
        raise RuntimeError(f'{arm_base_path} 에 연결된 FixedJoint 를 찾을 수 없습니다.')
    frames = articulation_utils.joint_frames(fixed_joint)
    return make_pose(frames['pos0'], frames['rot0_wxyz'])


def read_arm_joint_targets_rad(joint_prims: dict, joint_names: list[str]) -> np.ndarray:
    """각 회전 관절의 현재 Drive Target 각도(rad)를 읽는다."""
    from pxr import UsdPhysics
    angles = []
    for name in joint_names:
        drive = UsdPhysics.DriveAPI.Get(joint_prims[name], 'angular')
        deg = drive.GetTargetPositionAttr().Get() if drive else None
        angles.append(math.radians(float(deg)) if deg is not None else 0.0)
    return np.array(angles, dtype=float)


def create_ik_target(stage, initial_world_pose: np.ndarray,
                     target_path: str = IK_TARGET_PATH):
    """충돌 없는 구형 마커(/World/IKTarget)를 생성하고 초기 TCP 위치에 둔다."""
    usd_utils.remove_prim_if_exists(stage, target_path)
    prim = usd_utils.define_shape(
        stage,
        target_path,
        shape='Sphere',
        size=(TARGET_SPHERE_RADIUS_M,),
        color_rgb=TARGET_COLOR_RGB,
    )
    usd_utils.set_matrix_pose(prim, initial_world_pose)
    return prim


def world_to_base_pose(stage, target_world_pose: np.ndarray,
                       base_link_path: str = BASE_LINK_PATH) -> np.ndarray:
    """월드 좌표계 타겟 4x4 자세를 로봇 base_link 기준 4x4 자세로 변환한다."""
    base_world = usd_utils.world_transform(stage, base_link_path)
    return np.linalg.inv(base_world) @ target_world_pose


def pose_changed(prev: Optional[np.ndarray], cur: np.ndarray) -> bool:
    """이전 타겟 자세와 비교해 의미 있는 이동/회전이 있었는지 판정한다."""
    if prev is None:
        return True
    dp = float(np.linalg.norm(cur[:3, 3] - prev[:3, 3]))
    rot_diff = float(np.linalg.norm(cur[:3, :3] - prev[:3, :3]))
    return dp > TARGET_MOVE_EPS_M or rot_diff > TARGET_ROT_EPS_RAD


def run_demo(usd_path: Path, tcp_offset_m: float = DEFAULT_TCP_OFFSET_M) -> None:
    """Isaac Sim GUI 를 열고 /World/IKTarget 을 따라 M0609 팔을 실시간 제어한다."""
    if not usd_path.is_file():
        raise FileNotFoundError(f'USD 파일을 찾을 수 없습니다: {usd_path}')

    sim_app = app_utils.start_simulation_app(headless=False)
    try:
        import omni.timeline

        app_utils.open_stage(str(usd_path), app=sim_app)
        stage = usd_utils.get_stage()

        mount = read_mount_pose(stage)
        arm = ArmModel(mount=mount, tcp_offset_m=tcp_offset_m)
        robot_prim = stage.GetPrimAtPath(ROBOT_ROOT_PATH)
        joint_prims = articulation_utils.require_joints(robot_prim, arm.joint_names)

        seed_q = np.radians(INITIAL_SEED_DEG)
        for name, angle_rad in zip(arm.joint_names, seed_q):
            physics_utils.set_revolute_target_rad(joint_prims[name], float(angle_rad))

        base_world = usd_utils.world_transform(stage, BASE_LINK_PATH)
        initial_tcp_world = base_world @ arm.fk(seed_q)
        create_ik_target(stage, initial_tcp_world)

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()

        print('\n[IK Target Demo 시작]')
        print(f'  1. Stage 에서 {IK_TARGET_PATH} 를 선택하세요.')
        print('  2. 단축키 W(이동) / E(회전) 로 초록색 구를 움직이면 그리퍼가 따라옵니다.')
        print('  3. 종료하려면 창을 닫거나 터미널에서 Ctrl+C 를 누르세요.\n')

        current_q = seed_q.copy()
        last_target_in_base: Optional[np.ndarray] = None
        warned_unreachable = False

        while sim_app.is_running():
            sim_app.update()
            if not timeline.is_playing():
                continue

            target_world = usd_utils.world_transform(stage, IK_TARGET_PATH)
            target_in_base = world_to_base_pose(stage, target_world)
            if not pose_changed(last_target_in_base, target_in_base):
                continue

            last_target_in_base = target_in_base
            solved_q, pos_err, rot_err = arm.ik(target_in_base, seed=current_q)
            current_q = solved_q
            for name, angle_rad in zip(arm.joint_names, solved_q):
                physics_utils.set_revolute_target_rad(joint_prims[name], float(angle_rad))

            if pos_err > UNREACHABLE_WARN_M:
                if not warned_unreachable:
                    print(f'[경고] 목표점이 작업 반경을 벗어났거나 닿기 어렵습니다 (오차={pos_err:.3f}m, rot={rot_err:.3f}rad)')
                    warned_unreachable = True
            else:
                warned_unreachable = False
    except KeyboardInterrupt:
        pass
    finally:
        sim_app.close()


def main() -> None:
    """CLI 인자를 파싱해 IK 타겟 데모를 실행한다."""
    parser = argparse.ArgumentParser(description='M0609 그리퍼 IK 타겟 추종 데모')
    parser.add_argument('--usd', type=Path, default=DEFAULT_USD_PATH,
                        help='테스트할 로봇 USD 경로')
    parser.add_argument('--tcp-offset-m', type=float, default=DEFAULT_TCP_OFFSET_M,
                        help='link_6 원점 기준 TCP 까지 Z 오프셋 (m)')
    args = parser.parse_args()
    run_demo(args.usd, tcp_offset_m=args.tcp_offset_m)


if __name__ == '__main__':
    main()
