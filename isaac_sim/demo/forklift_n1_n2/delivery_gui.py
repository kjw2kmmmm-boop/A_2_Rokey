from pathlib import Path
import sys
from time import monotonic
async def setup():
    import omni.timeline
    import omni.usd
    import omni.kit.app
    sys.path.insert(0, str(Path.home() / "isaacsim/exts/isaacsim.ros2.bridge/jazzy/rclpy"))
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
    import rclpy
    from pxr import Sdf, Usd, UsdPhysics
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleRigidPrim
    from rosgraph_msgs.msg import Clock

    demo = Path(__file__).resolve().parent
    repo = demo.parents[2]  # isaac_sim/demo/forklift_n1_n2 → 저장소 루트
    sys.path.insert(0, str(demo))
    sys.path[:0] = [str(repo), str(repo / 'src/solvent')]
    from isaac_sim.scripts.fill_scene_bridge import FillSceneBridge
    from isaac_sim.scripts.task_scene_binding import COUPLERS
    from isaac_sim.scripts.tank_scene_state import TankSceneState, initialize_empty_tank_volumes
    from isaac_sim.scripts.team_n1_transfer import attach_team_n1_trial
    from isaac_sim.scripts.task_ros_bridge import SceneStationPort
    from isaac_sim.scripts.transfer_gate import rigid_path
    from solvent.task_manager.forklift_adapter import load_facility_slots

    ctx = omni.usd.get_context()
    stage=ctx.get_stage()
    assert stage is not None and Path(stage.GetRootLayer().realPath).resolve() == (repo / "isaac_sim/scenes/forklift_navigation_review.usda").resolve()
    from isaac_sim.scripts.isaac_common import articulation_utils, ros2_bridge
    ros2_bridge.enable_extension()
    nav_layer = Sdf.Layer.FindOrOpen(str(repo / "isaac_sim/scenes/ridgeback_m0609_navigation.usda"))
    robot_layer = repo / "isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd"
    assert nav_layer and robot_layer.is_file()
    session = stage.GetSessionLayer()
    if str(robot_layer) not in session.subLayerPaths:
        session.subLayerPaths.append(str(robot_layer))
    with Usd.EditContext(stage, session):
        master = stage.GetPrimAtPath("/ridgeback")
        assert master.IsValid()
        for op in ("translate", "orient"):
            name = f"xformOp:{op}"
            assert master.GetAttribute(name).Set(nav_layer.GetAttributeAtPath(f"/ridgeback.{name}").default)
        for path in ("/FlatGrid", "/physicsScene", "/ROS2/ROS_Clock"):
            prim = stage.GetPrimAtPath(path)
            if prim:
                prim.SetActive(False)
        arm = next((str(p.GetPath()) for p in stage.Traverse()
                    if p.HasAPI(UsdPhysics.ArticulationRootAPI)
                    and str(p.GetPath()).startswith("/ridgeback")
                    and articulation_utils.find_joints(p, ["joint_1"])), None)
        assert arm, "Master arm articulation missing"
        ros2_bridge.apply_graph_edits(stage, "/RehearsalMasterJointState", {
            "create": [("OnTick", ros2_bridge.NODE_ON_TICK), ("Context", ros2_bridge.NODE_CONTEXT),
                       ("SimTime", ros2_bridge.NODE_READ_SIM_TIME),
                       ("Pub", "isaacsim.ros2.bridge.ROS2PublishJointState")],
            "connect": [("OnTick.outputs:tick", "Pub.inputs:execIn"),
                        ("Context.outputs:context", "Pub.inputs:context"),
                        ("SimTime.outputs:simulationTime", "Pub.inputs:timeStamp")],
            "values": [("Pub.inputs:topicName", "/m0609/joint_states"),
                       ("Pub.inputs:targetPrim", arm)],
        })
    from pxr import Gf, UsdGeom
    import math, json
    # Candidate pose in the existing main aisle. The source USD is never saved.
    with Usd.EditContext(stage, session):
        storage = stage.GetPrimAtPath("/World/IBC/Storage")
        for tank in storage.GetChildren():
            base = tank.GetChild("Base")
            if base and base.HasAPI(UsdPhysics.ArticulationRootAPI):
                # The handles and revolute joints are siblings of Base.
                base.RemoveAPI(UsdPhysics.ArticulationRootAPI)
                UsdPhysics.ArticulationRootAPI.Apply(tank)
        forklift_root = stage.GetPrimAtPath("/World/Forklift")
        assert forklift_root.GetAttribute("xformOp:translate").Set(Gf.Vec3d(3.1, 3.5, 0.03))
        assert forklift_root.GetAttribute("xformOp:rotateZ").Set(-90.0)
    print("MASTER_START",master.GetAttribute("xformOp:translate").Get(),arm,flush=True)
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_end_time(120.0)
    scene = next(str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
    World.clear_instance() if World.instance() is not None else None
    world = World(physics_prim_path=scene)
    await world.initialize_simulation_context_async()
    await world.reset_async()
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node('facility_observation_rehearsal')
    trial = attach_team_n1_trial(node, repo, run_id='facility-observation-132')
    # Keep the existing real forklift observer. The trial state sender is disabled.
    trial.endpoint._update_subscription = None
    node.destroy_subscription(trial.endpoint._subscription)
    forklift = trial.endpoint._forklift
    slots = load_facility_slots(repo / 'src/solvent/config/facility_slots_team_trial.yaml')
    tank_paths = {key: rigid_path(stage, slot.usd_prim_path, UsdPhysics.RigidBodyAPI)
                  for key, slot in slots.items() if key not in ('A', 'B')}
    initialize_empty_tank_volumes(stage, tank_paths)
    bodies = {path: SingleRigidPrim(prim_path=path, reset_xform_properties=False)
              for path in tank_paths.values()}
    for body in bodies.values():
        body.initialize()
    stations = SceneStationPort('facility-observation-132')
    from copy import copy
    from dataclasses import replace
    from isaac_sim.scripts.ibc_placement_observer import IbcPlacementObserver, PlacementLimits
    from isaac_sim.scripts.scene_pipe_observation import PipeObservation
    review = Usd.Stage.Open(str(repo / 'isaac_sim/scenes/solvent_swing_fill_review.usda'))

    binding_slots = {name: replace(slot, usd_prim_path=tank_paths[name])
                     if name in tank_paths else slot for name, slot in slots.items()}
    limits = PlacementLimits(.015, .015, .035, .025, .030, .035)
    placement = IbcPlacementObserver.from_isaac(stage, binding_slots, COUPLERS, limits)
    placement_a = copy(placement)
    placement_a.limits = replace(limits, xy_m=.025)

    alignment_tanks = {}

    def read_placement(site, tank_id):
        observer = placement_a if site in ('A', 'B') else placement  # B도 2.5 cm (12-17 N_2가 1.6 cm로 거부됨)
        result = observer(site, tank_id)
        if result is None:
            print('FACILITY_PLACEMENT_REJECTED', site, tank_id, observer.tank_xyz(tank_id), flush=True)
        elif facility.pipe_at(site, 'folded'):
            if result.coupling_blocked is None:
                alignment_tanks[site] = (tank_id, result.body_path)
            print('FACILITY_PLACEMENT_OBSERVED', site, tank_id, observer.tank_xyz(tank_id), flush=True)
        return result

    facility = FillSceneBridge(world, stage, stations, pipe_bodies=COUPLERS,
                               tank_paths=tuple(tank_paths.values()),
                               automate_pipe_motion=True, install_lever_valves=True,
                               pipe_sample_stage=review)
    from coupler_evidence import CouplerEvidence
    evidence = CouplerEvidence(stage, placement, COUPLERS, alignment_tanks, facility,
                               demo / "rehearsal.log")
    facility._pipe_motion.measure_seating = evidence.correction
    from tank_jet_rehearsal import TankJetRehearsal
    leak = TankJetRehearsal(stage, facility, tank_paths['N_1'], evidence, node, stations.run_id)
    world.add_physics_callback('rehearsal_test_jet', lambda dt: leak.step(world.current_time, dt))
    read_joint = facility._read_pipe
    def read_pipe(site):
        observed = read_joint(site)
        if observed.connected is not None:
            return observed
        binding = facility._couplers.bindings[site]
        if stage.GetPrimAtPath(binding.joint_path):
            return observed
        root = slots[site].usd_prim_path + '/SwingFill/'
        for prim in stage.Traverse():
            if not prim.IsA(UsdPhysics.Joint):
                continue
            joint = UsdPhysics.Joint(prim)
            if joint.GetJointEnabledAttr().Get() is False:
                continue
            targets = list(joint.GetBody0Rel().GetTargets()) + list(joint.GetBody1Rel().GetTargets())
            inside = sum(str(path).startswith(root) for path in targets)
            if inside and inside != len(targets):
                return observed
        return PipeObservation(False)

    facility._read_pipe = read_pipe
    trial.endpoint._scene.folded = lambda site: facility.pipe_at(site, 'folded')
    def read_xy(path):
        position, _ = bodies[path].get_world_pose()
        return tuple(position[:2]) if position is not None else None

    tanks = TankSceneState(facility, stage, tank_paths, slots, read_xy,
                           read_loaded_tank=forklift._load, position_tolerance_m=.16)
    from automatic_fill_valve import AutomaticFillEndpoint
    endpoint = AutomaticFillEndpoint(
        node, world, facility, stations, forklift, read_placement, tanks,
        {path: key for key, path in tank_paths.items()},
        frame_id=slots['A'].frame_id,
    )
    endpoint.install_valves(stage, evidence)
    import asyncio
    import numpy as np
    import types
    from delivery_geometry import JUNCTION_TURN_OFFSET_M, LOADED_TURN_Y_M, StagedGeometry
    from isaac_sim.scripts.transfer_gate import check_area
    from forklift_cycle import DOCK_AISLE_CENTER_Y_M, DOCK_MAX_SPEED, DOCK_ABORT_LATERAL_M, AISLE_APPROACH_DEG, AISLE_ABORT_HEADING_DEG
    geometry = StagedGeometry(stage, forklift, lambda: world.current_time, slots["N_1"].x_m)
    geometry.a_x, geometry.a_y = slots["A"].x_m, slots["A"].y_m
    report = demo / "rehearsal.log"
    def note(*args):
        with report.open("a", encoding="utf-8") as log:
            log.write(" ".join(map(str,args))+"\n")
    def clear():
        reason=check_area(trial.endpoint._scene,forklift._sequence,timeline.is_playing,
                          stations.run_id,geometry.proof,lambda:world.current_time,.25)
        if reason:
            note("HOLD",reason,geometry.blocker)
        forklift.last_gate_reason=reason
        return not reason
    forklift.clear=clear

    async def clear_retry():
        # 시연: 정지·정렬 검사가 실패하면 2초 뒤 한 번만 다시 확인한다. 기준값은 그대로다.
        if clear():
            return True
        note("RECHECK", forklift.last_gate_reason)
        await asyncio.sleep(2.0)
        return clear()

    from solvent.facility.fill_model import DEFAULT_TARGET_VOLUME_L
    rehearsal_straight_speed = 6 * DOCK_MAX_SPEED
    station_entry_speed = 3 * DOCK_MAX_SPEED

    def load_speed_factor():
        tank = forklift._load()
        if tank is None:
            return 1.0
        volume = tanks._read_volume(stage.GetPrimAtPath(tank_paths[tank]))
        return 0.8 if volume is not None and volume >= DEFAULT_TARGET_VOLUME_L else 1.0
    from forklift_isaac import IsaacForklift
    async def follow_straight(cycle, *args, **kwargs):
        driver = cycle.driver
        old_apply = driver._apply
        def apply_straight(speed, steer):
            IsaacForklift._apply(driver, 3.0 * load_speed_factor() * float(np.clip(
                speed, -rehearsal_straight_speed, rehearsal_straight_speed)), steer)
        driver._apply = apply_straight
        try:
            return await cycle._follow_lane(*args, **kwargs)
        finally:
            driver._apply = old_apply

    async def perform_with_speed(operation, factor):
        driver = forklift.cycle.driver
        old_apply = driver._apply

        def apply_scaled(speed, steer):
            if speed and geometry.phase == "n2_verified_departure" and not clear():
                raise RuntimeError("N_2 실측 회전 범위 또는 TM 예약 상실")
            IsaacForklift._apply(driver, 3.0 * factor * load_speed_factor() * float(
                np.clip(speed, -0.14, 0.14)), steer)

        driver._apply = apply_scaled
        try:
            return await operation()
        finally:
            driver._apply = old_apply

    async def pivot(cycle, heading):
        await perform_with_speed(lambda: cycle._pivot(heading), 4.0)

    team_perform = forklift._perform
    async def staged_drive(self, action, site):
        cycle=self.cycle
        if site in ("A", "B"):
            if action == "drive":
                if not await clear_retry():
                    raise ValueError("적재 후진의 점유 또는 예약 미확인")
                rear_target = np.array([geometry.target_x, LOADED_TURN_Y_M])
                result = await follow_straight(cycle,
                    rear_target, np.array([0., 1.]), 0.0, reverse=True,
                    max_speed=rehearsal_straight_speed)
                await cycle._wait_until_still("N_1 적재 후진 정지")
                axle, _, _ = cycle._snapshot()
                if result != "arrived" or abs(axle[1] - LOADED_TURN_Y_M) > 0.05:
                    raise ValueError("N_1 적재 회전 목표점 도달 미확인")
                note("LOADED_RETREAT_STOPPED",cycle._measurements())
                if not geometry.begin_loaded_turn(-90) or not await clear_retry():
                    raise ValueError("적재 회전 여유 미확인")
                await pivot(cycle, 0)
                geometry.phase="loaded_aisle"
                if not await clear_retry():
                    raise ValueError("A 방향 통로 분리 미확인")
                await follow_straight(cycle, np.array([slots[site].x_m + JUNCTION_TURN_OFFSET_M,DOCK_AISLE_CENTER_Y_M]),np.array([1.,0.]),0.0,
                                         max_speed=rehearsal_straight_speed,approach_deg=AISLE_APPROACH_DEG,
                                         abort_lateral_m=DOCK_ABORT_LATERAL_M,
                                         abort_heading_deg=AISLE_ABORT_HEADING_DEG)
                await cycle._wait_until_still("A·B 교차로 회전 전 정지")
                axle, _, _ = cycle._snapshot()
                if abs(axle[0] - slots[site].x_m - JUNCTION_TURN_OFFSET_M) > 0.05:
                    raise ValueError("교차로 중심 20cm 전 정지 위치 미확인")
                note("T_JUNCTION_STOPPED", site, list(axle))
                turn = 90 if site == "A" else -90
                if not geometry.begin_loaded_turn(turn) or not await clear_retry():
                    raise ValueError("A 쪽 회전 여유 미확인")
                await pivot(cycle, turn)
                note(f"{site}_APPROACH_COMPLETE",cycle._measurements())
                return
            if action not in ("align_dropoff","lower","withdraw_forks"):
                raise ValueError("A 하역 범위 밖 명령")
            if action == "align_dropoff":
                regular_follow = cycle._follow_lane

                async def station_follow(*args, **kwargs):
                    if kwargs.get("reverse"):
                        return await regular_follow(*args, **kwargs)
                    kwargs["max_speed"] = station_entry_speed
                    cycle._follow_lane = regular_follow
                    try:
                        return await follow_straight(cycle, *args, **kwargs)
                    finally:
                        cycle._follow_lane = station_follow

                cycle._follow_lane = station_follow
                try:
                    await team_perform(action, site)
                finally:
                    cycle._follow_lane = regular_follow
            elif action == "lower":
                if self._load() != geometry.tank or self._pickup is None:
                    raise ValueError("하강 시작 전 적재 미확인")
                relative = self._relative()
                geometry.lower_start = (relative[:2], relative[2],
                                        cycle._measurements()["lift_position_m"], self._pickup[2])
                try:
                    await team_perform(action, site)
                finally:
                    geometry.lower_start = None
            else:
                await perform_with_speed(lambda: team_perform(action, site), 1.0)
            axle,heading,pallet=cycle._snapshot()
            note("DELIVERY_STAGE_COMPLETE",action,list(axle),list(pallet))
            if action == "withdraw_forks":
                geometry.departure_station = site
                note(f"{site}_WITHDRAW_VERIFIED",list(axle),list(pallet))
            return
        if site == "N_2" and action == "drive":
            self._select_tank(site)
            await cycle._wait_until_still("A 포크 인출 뒤 정지")
            if not await clear_retry():
                raise ValueError("A 통로 회전 여유 또는 예약 미확인")
            axle, forward, _ = cycle._snapshot()
            departure = geometry.departures[geometry.departure_station]
            departure.active = departure.transform(axle, forward)
            geometry.phase = "n2_verified_departure"
            geometry.departure_phase = "turn_one"
            if not await clear_retry():
                raise ValueError("빈 차 실측 첫 회전 외곽 미확인")
            note("VERIFIED_DEPARTURE_START", geometry.departure_station, list(axle), list(forward))
            await pivot(cycle, departure.first_heading_deg)
            axle, forward, _ = cycle._snapshot()
            target, forward = departure.forward_target(axle, forward)
            geometry.departure_phase = "forward"
            if not await clear_retry():
                raise ValueError("빈 차 실측 전진 외곽 미확인")
            await follow_straight(cycle, target, forward, 0.,
                                  max_speed=rehearsal_straight_speed, approach_deg=AISLE_APPROACH_DEG,
                                  abort_lateral_m=DOCK_ABORT_LATERAL_M,
                                  abort_heading_deg=AISLE_ABORT_HEADING_DEG)
            geometry.departure_phase = "turn_two"
            if not await clear_retry():
                raise ValueError("빈 차 실측 최종 회전 외곽 미확인")
            await pivot(cycle, 180)
            note("VERIFIED_DEPARTURE_COMPLETE", geometry.departure_station, cycle._measurements())
            geometry.phase = "n2_aisle"
            if not await clear_retry():
                raise ValueError("N_2 통로 여유 미확인")
            await follow_straight(cycle,
                np.array([slots[site].x_m + 0.21, DOCK_AISLE_CENTER_Y_M]), np.array([-1.,0.]), 0.,
                max_speed=rehearsal_straight_speed, approach_deg=AISLE_APPROACH_DEG,
                abort_lateral_m=DOCK_ABORT_LATERAL_M, abort_heading_deg=AISLE_ABORT_HEADING_DEG)
            await cycle._wait_until_still("N_2 교차로 정지")
            geometry.stopped_turn(-90)
            if not await clear_retry():
                raise ValueError("N_2 회전 여유 미확인")
            await pivot(cycle, 90)
            geometry.phase = "centered_start"
            # 시연: 회전 직후 차체 잔여 움직임이 가라앉을 때까지 최대 5초 기다린다.
            for _ in range(50):
                if geometry.forklift.observe()["motion"] == 1:
                    break
                await asyncio.sleep(0.1)
            if not await clear_retry():
                raise ValueError("N_2 정렬 미확인")
            note("N2_APPROACH_VERIFIED", cycle._measurements())
            return
        if site not in ("N_1", "N_2") or action not in ("drive","align_pickup","insert_forks","lift"):
            raise ValueError("N_1 이송 범위 밖 명령")
        if action != "drive":
            if action == "insert_forks":
                await perform_with_speed(lambda: team_perform(action, site), 2.0)
            else:
                await team_perform(action, site)
            axle, heading, pallet = cycle._snapshot()
            note("PICKUP_STAGE_COMPLETE", action, list(axle), list(pallet))
            if action == "lift":
                rise=float(pallet[2]-self._pickup[2])
                if rise < .035 or self._load() != site:
                    raise RuntimeError(f"N_1 인양 미확인: {rise:.3f} m")
                note(f"{site}_LIFT_VERIFIED", rise, list(pallet))
            return
        self._select_tank("N_1")
        await cycle._wait_until_still("N_1 중심선 시작 자세 정지 확인")
        if not await clear_retry():
            raise ValueError("N_1 중심선 정지 또는 예약 미확인")
        note("CENTERLINE_STOPPED",cycle._measurements())
    forklift._perform=types.MethodType(staged_drive,forklift)

    original=endpoint._start_lift
    def receive(command):
        geometry.command=command["command"]
        if command["target"] in ("A", "B"):
            site = command["target"]
            geometry.a_x, geometry.a_y = slots[site].x_m, slots[site].y_m
            geometry.destination_sign = 1. if site == "A" else -1.
            geometry.phase={"drive":"loaded_retreat","align_dropoff":"a_dock",
                            "lower":"a_lower","withdraw_forks":"a_withdraw"}.get(command["action"],"invalid")
        elif command["action"] != "drive":
            geometry.phase=command["action"]
        note("FIRST_COMMAND",geometry.command)
        return original(command)
    endpoint._start_lift=receive
    send_result = endpoint._result

    def observe_result(request_id, ok, detail, **fields):
        if request_id is not None and not ok:
            note("ISAAC_REQUEST_FAILED", request_id, detail, fields)
        return send_result(request_id, ok, detail, **fields)

    endpoint._result = observe_result
    endpoint.attach()
    stream=omni.kit.app.get_app().get_update_event_stream()
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    published=0.
    checked=0.
    def state(event):
        nonlocal published,checked
        now=world.current_time
        evidence.record(now, endpoint._active)
        if now-published >= .05:
            tick=Clock()
            tick.clock.sec,tick.clock.nanosec=divmod(round(now*1e9),10**9)
            clock_pub.publish(tick)
            published=now
        if forklift._sequence.completed == 1 and geometry.tank == "N_1":
            geometry.command = None
            geometry.tank = "N_2"
            geometry.target_x = slots["N_2"].x_m
            geometry.phase = "n2_depart"
        if geometry.command is None and now-checked >= .1:
            geometry.publish()
            checked=now
    sub=stream.create_subscription_to_pop(state,name="Staged N1 clock and evidence")
    # Hold the runtime handles for the GUI session.
    import builtins
    builtins._staged_n1_runtime=(world,trial,endpoint,facility,node,sub,geometry)
    import runpy
    runpy.run_path(str(demo / 'live_rehearsal_inputs.py'))
    note("GUI_READY",world.current_time)

import asyncio
import traceback
async def run_guarded():
    try:
        await setup()
    except Exception:
        (Path(__file__).resolve().parent / "staged_gui_error.log").write_text(traceback.format_exc())
asyncio.ensure_future(run_guarded())
