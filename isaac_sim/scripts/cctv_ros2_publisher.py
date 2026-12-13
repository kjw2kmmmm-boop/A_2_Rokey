"""Isaac Sim에서 4개 CCTV(SW, SE, NW, NE) 영상을 ROS 2 Image 토픽으로 발행하는 스크립트."""

import argparse
from pathlib import Path

from isaacsim import SimulationApp


def parse_args():
    parser = argparse.ArgumentParser(description="Solvent Facility 4-CCTV ROS 2 Publisher")
    parser.add_argument("--gui", action="store_true", help="Isaac Sim GUI 창도 함께 띄우기")
    parser.add_argument("--width", type=int, default=640, help="개별 카메라 가로 해상도 (기본: 640)")
    parser.add_argument("--height", type=int, default=360, help="개별 카메라 세로 해상도 (기본: 360)")
    parser.add_argument(
        "--frame-skip",
        type=int,
        default=2,
        help="발행 프레임 간격 (0=매 프레임, 2=3프레임마다 1번 발행)",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    simulation_app = SimulationApp({"headless": not args.gui})

    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.extensions import enable_extension

    enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

    scene_path = (
        Path(__file__).resolve().parents[1]
        / "assets"
        / "solvent_facility"
        / "solvent_floor_scene.usda"
    )
    if not scene_path.exists():
        raise FileNotFoundError(f"USD 씬 파일을 찾을 수 없습니다: {scene_path}")

    omni.usd.get_context().open_stage(str(scene_path))
    simulation_app.update()

    world = World(stage_units_in_meters=1.0)

    cctvs = [
        ("sw", "/World/CCTV/CCTV_SW/Camera", "/cctv/sw/image_raw", "cctv_sw_frame"),
        ("se", "/World/CCTV/CCTV_SE/Camera", "/cctv/se/image_raw", "cctv_se_frame"),
        ("nw", "/World/CCTV/CCTV_NW/Camera", "/cctv/nw/image_raw", "cctv_nw_frame"),
        ("ne", "/World/CCTV/CCTV_NE/Camera", "/cctv/ne/image_raw", "cctv_ne_frame"),
    ]

    nodes = [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick")]
    connections = []
    values = []

    for key, prim_path, topic_name, frame_id in cctvs:
        rp = rep.create.render_product(prim_path, (args.width, args.height))
        helper_name = f"ROS2CameraHelper_{key}"
        nodes.append((helper_name, "isaacsim.ros2.bridge.ROS2CameraHelper"))
        connections.append(("OnPlaybackTick.outputs:tick", f"{helper_name}.inputs:execIn"))
        values.extend(
            [
                (f"{helper_name}.inputs:renderProductPath", rp.path),
                (f"{helper_name}.inputs:topicName", topic_name),
                (f"{helper_name}.inputs:type", "rgb"),
                (f"{helper_name}.inputs:frameId", frame_id),
                (f"{helper_name}.inputs:frameSkipCount", args.frame_skip),
                (f"{helper_name}.inputs:useSystemTime", True),
            ]
        )

    og.Controller.edit(
        {"graph_path": "/World/CCTV_ROS2_Graph", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: nodes,
            og.Controller.Keys.CONNECT: connections,
            og.Controller.Keys.SET_VALUES: values,
        },
    )

    world.reset()

    try:
        while simulation_app.is_running():
            world.step(render=True)
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()
