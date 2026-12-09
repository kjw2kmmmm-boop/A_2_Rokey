"""[L4 연습] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints_quiz.py
"""

from pathlib import Path

# ============================================================
# 1. 앱 시작
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import
# ============================================================
import numpy as np
import omni.kit.commands

from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default"
)

# (가) 로봇 USD 참조
add_reference_to_stage(
    usd_path=str(ROBOT_USD),
    prim_path="/World/m0609_rg2_d455"
)

robot = world.scene.add(
    SingleArticulation(
        prim_path="/World/m0609_rg2_d455",
        name="m0609"
    )
)

world.reset()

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

joint_tol = np.radians(1.0)
finger_tol = 0.03

indices = np.array(arm + [finger])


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


send_target()

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    q = robot.get_joint_positions()

    joint_error = abs(
        q[arm[0]] - np.radians(target_deg)
    )

    finger_error = abs(
        q[finger] - target_gripper
    )

    if joint_error <= joint_tol and finger_error <= finger_tol:

        print(
            f"{frame} 프레임 | "
            f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg | "
            f"그리퍼 {q[finger]:.2f} rad | "
            f"{target_deg} deg 도착"
        )

        target_deg *= -1
        target_gripper = 0.9 if target_deg < 0 else 0.0

        send_target()

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
