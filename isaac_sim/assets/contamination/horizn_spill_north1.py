"""Isaac Sim Script Editor runner for horizontal jet spill on IBC North_1."""
import sys
from pathlib import Path

CONTAMINATION_DIR = Path(__file__).resolve().parent
if str(CONTAMINATION_DIR) not in sys.path:
    sys.path.insert(0, str(CONTAMINATION_DIR))

import jet_spill_live  # noqa: E402

FLOOR_PATH = "/World/Floor/Slab"
NORTH1_PATH = "/World/IBC/Storage/North_1"
BOTTOM_HANDLE_PATH = f"{NORTH1_PATH}/BottomHandle"
JET_SPILL_PATH = "/World/JetSpill"
JET_ASSET_PATH = str(CONTAMINATION_DIR / "Jet_Spill.usda")

_ACTIVE_CTRL = None


def run(initial_angle_deg: float | None = None):
    """Verify North_1 scene prims, place Jet_Spill.usda in session layer, and start."""
    global _ACTIVE_CTRL
    from pxr import Gf, Usd, UsdGeom
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open ridgeback_m0609_navigation.usda first.")

    for path in (FLOOR_PATH, NORTH1_PATH, BOTTOM_HANDLE_PATH):
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"Required prim not found: {path}")

    if _ACTIVE_CTRL is not None:
        _ACTIVE_CTRL.detach()
        _ACTIVE_CTRL = None

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        jet_prim = stage.GetPrimAtPath(JET_SPILL_PATH)
        if not jet_prim:
            jet_prim = UsdGeom.Xform.Define(stage, JET_SPILL_PATH).GetPrim()
            jet_prim.GetReferences().AddReference(JET_ASSET_PATH)
        xf = UsdGeom.Xformable(jet_prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(3.1, 5.48, 0.30))
        xf.AddRotateZOp().Set(-90.0)

        if initial_angle_deg is not None:
            handle_prim = stage.GetPrimAtPath(BOTTOM_HANDLE_PATH)
            attr = handle_prim.GetAttribute("xformOp:rotateZ")
            if attr:
                attr.Set(float(initial_angle_deg))

    _ACTIVE_CTRL = jet_spill_live.install(
        JET_SPILL_PATH,
        floor_path=FLOOR_PATH,
        bottom_handle_path=BOTTOM_HANDLE_PATH,
    )
    _ACTIVE_CTRL.start()
    return _ACTIVE_CTRL


def run_demo(opening_deg: float = 30.0):
    """North_1 시연용 개방각을 실제 관절의 음수 방향으로 변환한다."""
    if not 30.0 <= opening_deg <= 45.0:
        raise ValueError("시연 개방각은 30~45도입니다.")
    return run(initial_angle_deg=-float(opening_deg))


def set_angle(deg: float) -> None:
    """Set North_1 BottomHandle xformOp:rotateZ (0 to -90 deg) for quick testing."""
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    handle_prim = stage.GetPrimAtPath(BOTTOM_HANDLE_PATH)
    if not handle_prim or not handle_prim.IsValid():
        raise RuntimeError(f"BottomHandle not found: {BOTTOM_HANDLE_PATH}")
    handle_prim.GetAttribute("xformOp:rotateZ").Set(float(deg))


def stop() -> None:
    """Stop emitting new droplets while keeping in-flight droplets finishing."""
    if _ACTIVE_CTRL is not None:
        _ACTIVE_CTRL.resolve()


def reset() -> None:
    """Clear droplets and floor meshes."""
    if _ACTIVE_CTRL is not None:
        _ACTIVE_CTRL.reset()


if __name__ == "__main__":
    run()
