from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from isaacsim.core.version import get_version
from isaacsim.core.api import World

print("Isaac Sim 버전:", get_version()[0])

world = World()
print("World 생성 성공")
frame = 0

while simulation_app.is_running():
    simulation_app.update()

    frame += 1

    if frame % 60 == 0:
        print(f"{frame} 프레임")
    if frame >= 300:
        print("300프레임이 지나 종료합니다.")
        break
        
simulation_app.close()