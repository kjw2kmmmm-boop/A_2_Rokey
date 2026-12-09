"""[L2 예제] World 와 프레임 시간
실행: isaac_python L2_world_time.py
"""

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands

from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid

RENDERING_DT = 1.0 / 60.0

world = World(
    stage_units_in_meters=1.0,
    physics_dt=1.0 / 120.0,
    rendering_dt=RENDERING_DT
)

world.scene.add_default_ground_plane()

omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default"
)

cube = world.scene.add(
    DynamicCuboid(
        prim_path="/World/Cube",
        name="cube",
        position=np.array([0.0, 0.0, 1.0]),
        size=0.1
    )
)

world.reset()

frame = 0

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if frame % 30 == 0 and frame <= 180:
        height = cube.get_world_pose()[0][2]

        print(
            f"프레임 {frame:3d} | "
            f"시간 {frame * RENDERING_DT:.2f} 초 | "
            f"큐브 높이 {height:.3f} m"
        )

simulation_app.close()
