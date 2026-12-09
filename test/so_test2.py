"""Isaac Sim 5.1.0 Standalone: 고정 STL 형상 표시 테스트."""
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

try:
    from pathlib import Path
    import struct
    import numpy as np
    import omni.usd
    from pxr import UsdGeom, Vt
    from isaacsim.core.api import World
    from isaacsim.core.utils.viewports import set_camera_view

    # 원본 STL은 변경하지 않는다. 설계 단위는 mm로 가정한다.
    stl_path = Path(__file__).resolve().parent / "assets" / "nozzle_lowpoly_1000.stl"
    scale = 0.001

    # ASCII 또는 바이너리 STL을 직접 읽어 USD Mesh로 구성한다.
    data = stl_path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else 0
    if count > 0 and len(data) == 84 + 50 * count:
        dtype = np.dtype([("normal", "<f4", (3,)),
                          ("vertices", "<f4", (3, 3)),
                          ("attribute", "<u2")])
        triangles = np.frombuffer(data, dtype=dtype, count=count, offset=84)
        vertices = triangles["vertices"].reshape(-1, 3)
    else:
        vertices = np.array([
            line.split()[1:4] for line in data.splitlines()
            if line.lstrip().startswith(b"vertex ")
        ], dtype=np.float32)
        if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) % 3:
            raise ValueError("STL 정점 데이터가 올바르지 않습니다.")
        count = len(vertices) // 3
    if count == 0 or not np.isfinite(vertices).all():
        raise ValueError("유효한 STL 메시가 없습니다.")
    points, indices = np.unique(vertices, axis=0, return_inverse=True)
    points = np.ascontiguousarray(points * scale, dtype=np.float32)
    indices = np.ascontiguousarray(indices, dtype=np.int32).reshape(-1)

    world = World(stage_units_in_meters=1.0,
                  physics_dt=1.0 / 120.0,
                  rendering_dt=1.0 / 60.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()

    mesh = UsdGeom.Mesh.Define(stage, "/World/Nozzle")
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(count, 3, dtype=np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.stack([points.min(axis=0), points.max(axis=0)])))
    # 재질, 강체, 충돌체 및 관절을 추가하지 않는다.
    world.reset()
    set_camera_view(eye=np.array([0.35, 0.35, 0.25]),
                    target=np.array([0.0, 0.0, 0.065]))
    print(f"STL 로드 완료: {stl_path.name}, 삼각형 {count:,}개")
    while simulation_app.is_running():
        world.step(render=True)
finally:
    simulation_app.close()
