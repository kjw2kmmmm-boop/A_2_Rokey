"""Isaac Sim 5.1.0 Standalone test."""
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicSphere

try:
    world = World(stage_units_in_meters=1.0, physics_dt=1/120, rendering_dt=1/60)
    world.scene.add_default_ground_plane()
    world.reset()
    frame = 0
    spheres = []
    while simulation_app.is_running():
        if frame % 60 == 0 and len(spheres) < 3:
            index = len(spheres)
            name = f"sphere_{index + 1}"
            sphere = world.scene.add(DynamicSphere(
                prim_path=f"/World/{name}", name=name,
                position=np.array([index * 1.5, 0.0, 3.0]),
                radius=0.5, color=np.array([0.0, 0.5, 1.0])))
            sphere.initialize()
            spheres.append(name)
            print(f"[Frame {frame}] 스피어 {index + 1} 생성")
        world.step(render=True)
        frame += 1
        if frame >= 180:
            for name in spheres:
                world.scene.remove_object(name)
            spheres.clear()
            world.reset()
            frame = 0
            print("===== RESET =====")
finally:
    simulation_app.close()
