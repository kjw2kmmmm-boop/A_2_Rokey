from pathlib import Path
import builtins
import json
import runpy
from isaacsim import SimulationApp

app = SimulationApp({'headless': False, 'width': 1280, 'height': 720, 'multi_gpu': False})
try:
    import omni.usd
    directory = Path(__file__).resolve().parent
    scene = directory.parents[2] / 'isaac_sim/scenes/forklift_navigation_review.usda'
    context = omni.usd.get_context()
    assert context.open_stage(str(scene))
    while context.get_stage_loading_status()[2]:
        app.update()
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Gf, Sdf, Usd, UsdGeom
    from isaacsim.core.utils.viewports import set_camera_view
    saved = json.loads((directory / "view-camera.json").read_text())
    stage = context.get_stage()
    runpy.run_path(str(directory / 'delivery_gui.py'))
    reapplied = False
    while app.is_running():
        app.update()
        if not reapplied and hasattr(builtins, "_staged_n1_runtime"):
            viewport = get_active_viewport()
            viewport.camera_path = saved["camera"]
            camera = UsdGeom.Camera.Get(stage, saved["camera"])
            m = Gf.Matrix4d(*[v for row in saved["matrix"] for v in row])
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                camera.GetPrim().CreateAttribute("omni:kit:cameraLock", Sdf.ValueTypeNames.Bool).Set(False)
                camera.GetFocalLengthAttr().Set(saved["focal"])
                camera.GetHorizontalApertureAttr().Set(saved["horizontal"])
                camera.GetVerticalApertureAttr().Set(saved["vertical"])
                set_camera_view(m.ExtractTranslation(), m.Transform(Gf.Vec3d(0,0,-10)),
                                saved["camera"], viewport)
            print("REHEARSAL_CAMERA_RESTORED", viewport.camera_path, flush=True)
            reapplied = True
finally:
    app.close()
