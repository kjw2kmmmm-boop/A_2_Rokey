"""[L4 예제] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints.py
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

# (다) 순간이동
start = np.zeros(robot.num_dof)
start[arm] = np.radians([45, 0, 90, 0, 90, 0])
start[finger] = 0.0

print("순간이동 명령 start (관절 12개, rad):", np.round(start, 3).tolist())

robot.set_joint_positions(start)

q = robot.get_joint_positions()

print(
    f"순간이동 후 | joint_1 "
    f"{np.degrees(q[arm[0]]):6.1f} deg | "
    f"그리퍼 {abs(q[finger]):.2f} rad"
)

# ============================================================
# 3. 메인 루프
# ============================================================
MOVE_FRAME = 100
END_FRAME = 150

frame = 0

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if frame == MOVE_FRAME:
        target = start.copy()
        target[arm] = np.radians([-45, 0, 90, 0, 90, 0])
        target[finger] = 0.9

        print(
            "모터 목표 명령 target (관절 12개, rad):",
            np.round(target, 3).tolist()
        )

        robot.apply_action(
            ArticulationAction(joint_positions=target)
        )

    if MOVE_FRAME <= frame <= END_FRAME:
        q = robot.get_joint_positions()

        print(
            f"{frame} 프레임 | "
            f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg | "
            f"그리퍼 {abs(q[finger]):.2f} rad"
        )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
