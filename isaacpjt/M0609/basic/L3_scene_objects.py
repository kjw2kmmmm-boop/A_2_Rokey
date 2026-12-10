"""
[L3 연습 문제] 원뿔 생성, 물리 시뮬레이션, 위치 및 자세 복사

실행: isaac_python L3_cone_follow.py
"""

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
from isaacsim.core.api.objects import DynamicCone, VisualCone

from isaacsim.core.utils.rotations import (
    euler_angles_to_quat,
    quat_to_euler_angles
)


# ============================================================
# 3. World 생성 및 환경 설정
# ============================================================
world = World(stage_units_in_meters=1.0)

world.scene.add_default_ground_plane()

omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default"
)


# ============================================================
# 4. 원뿔 생성
# ============================================================

# 초기 자세: X축 기준 60도 기울이기
initial_orientation = euler_angles_to_quat(
    np.array([30, 0, 0]),
    degrees=True
)

# ① 빨간 원뿔: 물리적으로 움직이는 객체
red = world.scene.add(
    DynamicCone(
        prim_path="/World/Red",
        name="red",
        position=np.array([0.4, 0.0, 0.5]),
        orientation=initial_orientation,
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 0.0, 0.0]),
        mass=1.0
    )
)

# ② 노란 원뿔: 화면에 보이기만 하는 객체
yellow = world.scene.add(
    VisualCone(
        prim_path="/World/Yellow",
        name="yellow",
        position=np.array([0.4, 0.0, 0.8]),
        orientation=initial_orientation,
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 1.0, 0.0])
    )
)


# ============================================================
# 5. 시뮬레이션 초기화
# ============================================================
world.reset()


# ============================================================
# 6. 메인 루프
# ============================================================
frame = 0

while simulation_app.is_running():

    # 물리 시뮬레이션 한 프레임 진행
    world.step(render=True)

    frame += 1

    # --------------------------------------------------------
    # ① 빨간 원뿔의 현재 위치와 자세 가져오기
    # --------------------------------------------------------
    red_position, red_orientation = red.get_world_pose()

    # --------------------------------------------------------
    # ② 노란 원뿔이 빨간 원뿔을 따라가도록 설정
    # --------------------------------------------------------

    # 빨간 원뿔보다 Z축으로 0.3m 위에 위치
    yellow_position = red_position + np.array([0.0, 0.0, 0.3])

    # 빨간 원뿔과 동일한 자세 적용
    yellow_orientation = red_orientation

    yellow.set_world_pose(
        position=yellow_position,
        orientation=yellow_orientation
    )

    # --------------------------------------------------------
    # ③ 60 프레임마다 위치와 각도 출력
    # --------------------------------------------------------
    if frame % 60 == 0:

        # Quaternion → Euler Angle
        red_angles = quat_to_euler_angles(
            red_orientation,
            degrees=True
        )

        print(
            f"{frame} 프레임 | "
            f"red 위치 {np.round(red_position, 3)} | "
            f"각도(deg) {np.round(red_angles, 1)}"
        )


# ============================================================
# 7. 종료
# ============================================================
simulation_app.close()