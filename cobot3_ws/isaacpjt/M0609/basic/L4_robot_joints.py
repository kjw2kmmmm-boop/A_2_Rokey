"""[L4 예제] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints.py
"""

from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# (가) 로봇 USD 참조: 파일의 기본 prim(로봇)을 /World/m0609_rg2_d455 에 넣는다
add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()  # reset 후에 관절 정보를 읽을 수 있다

# (나) 관절 정보
print("관절 개수:", robot.num_dof)
for index, name in enumerate(robot.dof_names):
    print(f"  {index:2d} {name}")
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")
print("arm (팔 관절 6개가 관절 배열의 몇 번째인지):", arm)
print("finger (그리퍼가 관절 배열의 몇 번째인지):", finger)

# (다) 홈 자세 설정
start = np.zeros(robot.num_dof)
start[arm] = np.radians([0, 0, 90, 0, 90, 0])
start[finger] = 0.0

robot.set_joint_positions(start)

# ============================================================
# 3. 메인 루프
# ============================================================

frame = 0
target_deg = -45
target_gripper = 0.9

# 도착 허용 오차
joint_tol = np.radians(1.0)
finger_tol = 0.03

# 제어할 관절: 팔 6개 + 그리퍼 1개
indices = np.array(arm + [finger])


# 모터 목표 전송 함수
def send_target():
    target = start.copy()
    target[arm[0]] = np.radians(target_deg)
    target[finger] = target_gripper

    robot.apply_action(
        ArticulationAction(
            joint_positions=target[indices],
            joint_indices=indices
        )
    )


# 첫 번째 목표 전송
send_target()

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 현재 관절값 읽기
    q = robot.get_joint_positions()

    # 목표 관절각과 현재 관절각의 오차
    joint_error = abs(
        q[arm[0]] - np.radians(target_deg)
    )

    # 그리퍼 목표값과 현재값의 오차
    finger_error = abs(
        q[finger] - target_gripper
    )

    # 관절과 그리퍼의 도착 여부 확인
    if joint_error <= joint_tol and finger_error <= finger_tol:

        print(
            f"{frame} 프레임 | "
            f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg | "
            f"그리퍼 {q[finger]:.2f} rad | "
            f"{target_deg} deg 도착"
        )

        # 반대 방향으로 변경
        target_deg *= -1

        # 왼쪽은 닫고 오른쪽은 열기
        if target_deg == -45:
            target_gripper = 0.9
        else:
            target_gripper = 0.0

        # 다음 모터 목표 전송
        send_target()

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()