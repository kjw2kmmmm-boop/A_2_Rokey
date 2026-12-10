# ============================================================
# 1. 앱 시작
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})


# ============================================================
# 2. Isaac 모듈 import
# ============================================================
from isaacsim.core.api import World
from isaacsim.core.version import get_version

print("Isaac Sim 버전:", get_version()[0])

frame = 0


# ============================================================
# 3. 메인 루프
# ============================================================
while simulation_app.is_running():

    simulation_app.update()

    if frame == 300:
        print('300 프레임이 지나 종료합니다')
        break

    if frame % 60 == 0:
        print(f'{frame} 프레임')

    frame += 1


# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()