"""
시뮬레이션 밸브를 로봇 없이 돌려 놓는다 (Isaac Sim 5.x). 누출 시험에서 아래 밸브를 열린 상태로 만들 때 쓴다.

sim 은 valve_sim_setup.start() 가 준 ValveSim 이다.
"""
import math

START_STIFFNESS, START_DAMPING = 1.0, 0.1      # 돌릴 때만 쓰는 힘 (N·m/deg, N·m·s/deg)
START_TOLERANCE_DEG = 1.0
OPEN_DEG = 90.0
LEAK_VALVE_RANGE_M = 1.5                       # 누출 중심에서 이 안의 아래 밸브만 그 누출의 밸브로 본다. 새 누출은 밸브 앞 1.21 m, 옆 탱크 밸브는 2.09 m


def outlet_near(pivots: dict, x_m: float, y_m: float):
    """{밸브 ID: 회전축 위치 m} 에서 누출 자리에 가장 가까운 아래 밸브 ID. 가까운 것이 없으면 None."""
    near = [(math.hypot(p[0] - x_m, p[1] - y_m), name) for name, p in pivots.items() if name.endswith('_Outlet')]
    distance_m, name = min(near, default=(math.inf, None))
    return name if distance_m <= LEAK_VALVE_RANGE_M else None


def open_leaking_valve(sim, x_m: float, y_m: float, *, tank_id: str = ""):
    """누출 자리 앞 탱크의 아래 밸브를 연다 (열린 밸브에서 새는 상황). 반환: 밸브 ID. 밸브가 없으면 알리고 None."""
    pivots = {v.valve_id: sim._body_world(v.handle_path)[:3, 3] for v in sim.valves} if sim is not None else {}
    name = outlet_near(pivots, x_m, y_m)
    if tank_id:
        side, separator, index = tank_id.partition('_')
        side_name = {'N': 'North', 'S': 'South'}.get(side)
        expected = f'IBC_{side_name}_{index}_Outlet' if separator and side_name and index.isdigit() else ''
        if name != expected:
            print(f'[밸브] 선택한 탱크({tank_id})와 주변 하부 밸브({name})가 일치하지 않음')
            return None
    if name is None:
        print(f'[밸브] ({x_m:.1f}, {y_m:.1f}) 근처에 아래 밸브가 없어 열지 않음')
        return None
    turn_valves(sim, {name: OPEN_DEG})
    return name


def turn_valves(sim, start_deg: dict, *, include_closed: bool = False) -> None:
    """
    재생 중에 관절 힘으로 {밸브 ID: 각도 °} 까지 돌리고 힘을 뺀다.
    include_closed를 켜면 0° 목표도 처리한다.

    재생 전에 손잡이 강체만 돌려 놓으면 재생할 때 0° 로 돌아간다 (Isaac 5.1 에서 확인).
    """
    from isaac_common import sim_loop
    from pxr import UsdPhysics
    waiting = {}
    for valve in sim.valves:
        target_deg = start_deg.get(valve.valve_id)
        if target_deg is not None and (target_deg != 0.0 or include_closed):
            joint = valve.handle_path.rsplit('/', 1)[0] + '/Joint'
            drive = UsdPhysics.DriveAPI(sim.stage.GetPrimAtPath(joint), 'angular')
            waiting[valve.valve_id] = (valve, drive, target_deg, drive.GetDampingAttr().Get())
            drive.CreateTargetPositionAttr().Set(float(target_deg))
            drive.GetDampingAttr().Set(START_DAMPING)
            drive.GetStiffnessAttr().Set(START_STIFFNESS)
    if not waiting:
        return

    def release_when_there(_dt: float) -> None:
        for name, (valve, drive, target_deg, damping) in list(waiting.items()):
            if drive.GetTargetPositionAttr().Get() != target_deg:
                del waiting[name]
                continue
            if abs(math.degrees(valve.angle_rad(sim._body_world)) - target_deg) > START_TOLERANCE_DEG:
                continue
            drive.GetStiffnessAttr().Set(0.0)
            drive.GetTargetPositionAttr().Set(0.0)
            drive.GetDampingAttr().Set(damping)
            del waiting[name]
            print(f'[밸브] {name} {target_deg:.0f}° 로 돌려 놓음')
        if not waiting:
            loop.stop()

    loop = sim_loop.UpdateLoop(release_when_there, 'valve_turn').start()
