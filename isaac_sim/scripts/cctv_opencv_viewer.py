"""4개 CCTV(SW, SE, NW, NE) 영상을 Isaac Sim에서 직접 받아 OpenCV 2x2 그리드로 표시하는 스크립트."""

import argparse
from pathlib import Path

from isaacsim import SimulationApp


def parse_args():
    parser = argparse.ArgumentParser(description="Solvent Facility 4-CCTV OpenCV Viewer")
    parser.add_argument("--gui", action="store_true", help="Isaac Sim GUI 창도 함께 띄우기")
    parser.add_argument("--width", type=int, default=640, help="개별 카메라 가로 해상도 (기본: 640)")
    parser.add_argument("--height", type=int, default=360, help="개별 카메라 세로 해상도 (기본: 360)")
    return parser.parse_args()


def main():
    args = parse_args()
    simulation_app = SimulationApp({"headless": not args.gui})

    import cv2
    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.sensors.camera import Camera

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

    cctv_paths = {
        "CCTV_NW": "/World/CCTV/CCTV_NW/Camera",
        "CCTV_NE": "/World/CCTV/CCTV_NE/Camera",
        "CCTV_SW": "/World/CCTV/CCTV_SW/Camera",
        "CCTV_SE": "/World/CCTV/CCTV_SE/Camera",
    }

    cameras = {
        name: Camera(prim_path=prim_path, resolution=(args.width, args.height))
        for name, prim_path in cctv_paths.items()
    }

    world.reset()
    for cam in cameras.values():
        cam.initialize()

    # 렌더러 워밍업
    for _ in range(10):
        world.step(render=True)

    blank = np.zeros((args.height, args.width, 3), dtype=np.uint8)

    try:
        while simulation_app.is_running():
            world.step(render=True)

            frames = {}
            for name, cam in cameras.items():
                rgba = cam.get_rgba()
                if rgba is not None and rgba.size > 0:
                    bgr = cv2.cvtColor(rgba[:, :, :3].astype(np.uint8), cv2.COLOR_RGB2BGR)
                else:
                    bgr = blank.copy()

                cv2.putText(
                    bgr,
                    name,
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                frames[name] = bgr

            top_row = np.hstack([frames["CCTV_NW"], frames["CCTV_NE"]])
            bottom_row = np.hstack([frames["CCTV_SW"], frames["CCTV_SE"]])
            grid = np.vstack([top_row, bottom_row])

            cv2.imshow("Solvent Facility - 4x CCTV (Press 'q' to quit)", grid)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    finally:
        cv2.destroyAllWindows()
        simulation_app.close()


if __name__ == "__main__":
    main()
