"""
밸브 단독 시험용 씬 꾸미기 (Isaac Sim 5.x). tetete/8_valve_remotely.py 가 창고 씬을 연 뒤 부른다.

로봇을 밸브 앞에 세우고, 탱크를 시험 자리(보관 칸 또는 주입 작업장)로 옮기고, 시험할 밸브만 열림·잠김 상태로 시작시킨다.
열린 스테이지에만 덧붙인다. 에셋·씬 파일은 고치지 않으므로 Ctrl+S 로 저장하지 않는다.
"""
import copy
import math

import numpy as np
from valve_turn import turn_valves

ROBOT_PATH = '/ridgeback'
TANK_ROOT = '/World/IBC/Storage'


def moved_item(item: dict, old: tuple, new: tuple) -> dict:
    """탱크를 old 에서 new (x m, y m, 방향 °) 로 옮겼을 때의 valves.yaml 항목 (회전축 자리와 방향만 바뀐다)."""
    angle = math.radians(new[2] - old[2])
    cos, sin = math.cos(angle), math.sin(angle)
    turn = np.array([[cos, -sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]])
    out = copy.deepcopy(item)
    from_tank = np.array(item['pivot_m'], float) - (old[0], old[1], 0.0)
    out['pivot_m'] = [float(v) for v in turn @ from_tank + (new[0], new[1], 0.0)]
    out['axis'] = [float(v) for v in turn @ np.array(item['axis'], float)]
    return out


def place_robot(stage, x_m: float, y_m: float, yaw_deg: float) -> None:
    """로봇을 세운다 (재생 전)."""
    from pxr import Gf
    robot = stage.GetPrimAtPath(ROBOT_PATH)
    place = robot.GetAttribute('xformOp:translate')
    place.Set(Gf.Vec3d(x_m, y_m, place.Get()[2]))
    half = math.radians(yaw_deg) / 2.0
    robot.GetAttribute('xformOp:orient').Set(Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half)))


def move_tank(stage, name: str, pose: tuple) -> None:
    """보관 칸의 탱크 (North_2 등) 를 pose (x m, y m, 방향 °) 로 옮긴다 (재생 전)."""
    from pxr import Gf, UsdGeom
    tank = stage.GetPrimAtPath(f'{TANK_ROOT}/{name}')
    if not tank.IsValid():
        raise RuntimeError(f'{TANK_ROOT}/{name} 탱크가 씬에 없습니다')
    tank.GetAttribute('xformOp:translate').Set(Gf.Vec3d(pose[0], pose[1], 0.0))
    turn = tank.GetAttribute('xformOp:rotateZ')
    if turn.IsValid():
        turn.Set(float(pose[2]))
    else:
        UsdGeom.Xformable(tank).AddRotateZOp().Set(float(pose[2]))


def start_valves(tank_name: str, pose: tuple, start_deg: dict):
    """
    옮긴 탱크의 밸브 물리와 ROS 연결을 켜고 재생한다. 반환: valve_sim_setup.ValveSim.

    start_deg: {밸브 ID: 시작 각도 °} (0 = 잠김, 90 = 열림). 여기 없는 밸브는 만들지 않는다.
    """
    import valve_sim_setup as valves
    config = valves._load_config()
    items = {name: moved_item(config['valves'][name], tuple(config['valves'][name]['tank_xyyaw_deg']), pose)
             for name in start_deg}
    if any(f'/{tank_name}/' not in item['sim']['prim'] for item in items.values()):
        raise RuntimeError(f'{list(items)} 는 {tank_name} 탱크의 밸브가 아닙니다')

    valves._load_config = lambda: {**config, 'valves': items}
    sim = valves.start()
    turn_valves(sim, start_deg)
    return sim


def ensure_clock(stage) -> bool:
    """씬이 /clock 을 안 보내면 보내는 그래프를 만든다. 새로 만들었으면 True."""
    from isaac_common import ros2_bridge
    ros2_bridge.enable_extension()
    if ros2_bridge.clock_already_published(stage):
        return False
    edits = ros2_bridge.add_clock_publisher(ros2_bridge.base_edits())
    ros2_bridge.apply_graph_edits(stage, '/World/ValveTestClock', edits)
    return True
