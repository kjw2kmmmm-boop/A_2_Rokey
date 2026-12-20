"""Isaac GUI startup: prepare the test scene and signal the external supervisor."""
import asyncio
import builtins
import math
import os
import sys
import traceback
from pathlib import Path

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Sdf, Usd, UsdPhysics

REPO = Path(os.environ["ROKEY_PLAY_REPO"])
STATE = Path(os.environ["ROKEY_PLAY_STATE"])
DOMAIN = int(os.environ["ROS_DOMAIN_ID"])
PROFILE = os.environ.get("ROKEY_PLAY_PROFILE", "spill")
TOOLS = ("/World/wet_extractor", "/World/mop")


def state(value):
    temp = STATE.with_suffix(".tmp")
    temp.write_text(value)
    temp.replace(STATE)
    print(f"[{PROFILE} play] {value}", flush=True)


def prepare_tools(stage):
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for prim in list(stage.Traverse()):
            if prim.IsA(UsdPhysics.Joint):
                j = UsdPhysics.Joint(prim)
                targets = j.GetBody0Rel().GetTargets() + j.GetBody1Rel().GetTargets()
                if any(t.HasPrefix(Sdf.Path(p)) for t in targets for p in TOOLS):
                    j.CreateJointEnabledAttr(False)
        for path in TOOLS:
            prim = stage.GetPrimAtPath(path)
            if prim.IsValid():
                prim.SetActive(False)
                print(f"[{PROFILE} play] Disabled {path}")
        robot = stage.GetPrimAtPath("/ridgeback")
        if not robot.IsValid():
            raise RuntimeError("Missing /ridgeback")
        home = dict(zip((f"joint_{i}" for i in range(1, 7)),
                        (0.0, -1.571, 2.007, 0.0, 1.309, 0.0)))
        for prim in Usd.PrimRange(robot):
            if prim.GetName() in home and prim.IsA(UsdPhysics.RevoluteJoint):
                deg = math.degrees(home[prim.GetName()])
                drive = UsdPhysics.DriveAPI.Get(prim, "angular") or UsdPhysics.DriveAPI.Apply(prim, "angular")
                drive.CreateTargetPositionAttr().Set(deg)
                position = prim.GetAttribute("state:angular:physics:position")
                if position.IsValid():
                    position.Set(deg)


def configure_contexts(stage):
    """Use the same domain for existing AMR and new CCTV contexts."""
    import omni.graph.core as og
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if not stage.GetPrimAtPath("/ROS2").IsValid():
            raise RuntimeError("Missing embedded /ROS2 graph; check the robot USD and resources")
        graph_root = stage.GetPrimAtPath("/ROS2")
        if not graph_root.IsActive():
            graph_root.SetActive(True)
        count = 0
        for prim in stage.Traverse():
            node_type = prim.GetAttribute("node:type")
            if not node_type or "ROS2Context" not in str(node_type.Get()):
                continue
            for name, value in (("domain_id", DOMAIN), ("useDomainIDEnvVar", True)):
                attr = prim.GetAttribute("inputs:" + name)
                if attr.IsValid():
                    attr.Set(value)
                # Also change the live OmniGraph value while stopped.
                graph_attr = og.Controller.attribute(str(prim.GetPath()) + ".inputs:" + name)
                if graph_attr.is_valid():
                    og.Controller.set(graph_attr, value)
            count += 1
            print(f"[{PROFILE} play] ROS context {prim.GetPath()} domain={DOMAIN}")
        if not count:
            raise RuntimeError("No ROS2Context nodes found in the stage")


async def run():
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()
    context = omni.usd.get_context()
    runtime = None
    try:
        timeline.stop()
        manager = app.get_extension_manager()
        manager.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
        await app.next_update_async()
        physical = PROFILE == "patrol" and os.environ.get("ROKEY_FOUR_WHEEL") == "1"
        if physical:
            sys.path.insert(0, str(REPO / "patrol_capture_demo"))
            from fourwheel_isaac import check_asset, prepare, Runtime
            check_asset(REPO)
        scene = "ridgeback_m0609_patrol_4wheel.usda" if physical else "ridgeback_m0609_navigation.usda"
        result = await context.open_stage_async(str(REPO / "isaac_sim/scenes" / scene))
        if not result[0]:
            raise RuntimeError(f"Scene load failed: {result}")
        while context.get_stage_loading_status()[2] > 0:
            await app.next_update_async()
        stage = context.get_stage()
        if physical:
            prepare(stage)
        else:
            prepare_tools(stage)
        scripts = REPO / "isaac_sim/scripts"
        assets = REPO / "isaac_sim/assets/contamination"
        os.environ["ISAAC_SCRIPTS_DIR"] = str(scripts)
        sys.path[:0] = [str(scripts), str(assets)]
        configure_contexts(stage)
        # Do not save the source USD; runtime prims live in this test session.
        stage.SetEditTarget(stage.GetSessionLayer())
        if PROFILE == "spill":
            camera_topics = set()
            for prim in stage.Traverse():
                attr = prim.GetAttribute("inputs:topicName")
                if attr.IsValid():
                    camera_topics.add(str(attr.Get()).lstrip("/"))
            wanted = {f"cctv/{name}/image_raw" for name in ("nw", "ne", "sw", "se")}
            existing = camera_topics & wanted
            if not existing:
                import cctv_ros2_bridge
            elif existing != wanted:
                raise RuntimeError(f"Partial existing CCTV feeds: {existing}; refusing duplicate graph")
            import leak_scenario
            scenario = builtins._leak_scenario
            scenario.external_cleaner = True
            # Same instant, real rendered puddle in both comparison runs.
            scenario.instant = True
        elif PROFILE == "patrol":
            # No leak scenario, CCTV render products or cleaning workflow.
            from isaac_common.ros2_bridge import (
                clock_already_published, base_edits, add_clock_publisher, apply_graph_edits)
            if not clock_already_published(stage):
                apply_graph_edits(stage, "/World/PatrolCaptureClock",
                                  add_clock_publisher(base_edits()))
        else:
            raise RuntimeError(f"Unknown play profile: {PROFILE}")
        configure_contexts(stage)
        if physical:
            manager.set_extension_enabled_immediate("isaacsim.sensors.physics", True)
            await app.next_update_async()
            runtime = Runtime(stage)
        timeline.stop()
        state("ready")
        print(f"[{PROFILE} play] Press Play in Isaac Sim. Do not open another stage.")
        while not timeline.is_playing():
            await app.next_update_async()
        if physical:
            # At least one complete physics frame before initializing views.
            await app.next_update_async()
            await app.next_update_async()
            runtime.start()
            state("settling")
            while timeline.is_playing() and not runtime.ready:
                runtime.spin()
                await app.next_update_async()
            if not timeline.is_playing():
                raise RuntimeError("Playback stopped before four-wheel stationary gate")
        state("playing")
        while timeline.is_playing():
            if runtime is not None: runtime.spin()
            await app.next_update_async()
        state("stopped")
    except Exception as exc:
        timeline.stop()
        traceback.print_exc()
        state("failed: " + str(exc))
    finally:
        if runtime is not None: runtime.close()


builtins._rokey_spill_play_task = asyncio.ensure_future(run())

