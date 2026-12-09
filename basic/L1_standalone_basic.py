"""[L1 실습] Standalone 기본 실행
실행: isaac_python L1_standalone_basic.py
실습 기록 기반 재구성본
"""

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from isaacsim.core.api import World

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
world.reset()

frame = 0

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if frame % 60 == 0:
        print(f"현재 프레임: {frame}")

    if frame >= 300:
        break

simulation_app.close()
