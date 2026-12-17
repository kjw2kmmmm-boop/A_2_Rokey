"""Isaac Sim Script Editor runner for horizontal jet spill on IBC North_1."""
import builtins
import gc
import math
import sys
from pathlib import Path

import numpy as np

CONTAMINATION_DIR = Path(__file__).resolve().parent
if str(CONTAMINATION_DIR) not in sys.path:
    sys.path.insert(0, str(CONTAMINATION_DIR))

import jet_spill_live  # noqa: E402

FLOOR_PATH = "/World/Floor/Slab"
IBC_PATH = "/World/IBC/Storage/South_2"
NORTH1_PATH = IBC_PATH
BOTTOM_HANDLE_PATH = f"{IBC_PATH}/BottomHandle"
JET_SPILL_PATH = "/World/JetSpill"
JET_ASSET_PATH = str(CONTAMINATION_DIR / "Jet_Spill.usda")

# Valve & visual tuning for South_2
START_ANGLE_DEG = -33.0
SURFACE_Z_OFFSET = 0.0055  # Above FloorMarkings top (0.0045 m)
DROPLET_RADIUS_M = 0.009   # Larger droplet radius for clear visibility
EMISSION_RATE = 45

# Teammate spec for South_2: center (4.80, 2.70), X width <= 0.46 m (use 0.40 m), Y length 1.00 m
JET_EMITTER_POS = (4.8, 1.52, 0.462)
JET_ROTATE_Z_DEG = 90.0    # Local +X -> World +Y (toward aisle)
LEAK_CENTER_X = 4.80
LEAK_CENTER_Y = 2.70
MAX_HALF_WIDTH_X = 0.20    # 0.40 m total width (safe margin inside 0.46 m)
MAX_HALF_LENGTH_Y = 0.50   # 1.00 m total length (y: 2.20 ~ 3.20)

# 2D spreading grid parameters (center-outward organic growth, no edge flickering)
CELL = 0.015
THRESHOLD = 0.00005
DROP_DEPOSIT = 0.00045

_ACTIVE_CTRL = None


def _detach_controller(ctrl) -> None:
    if ctrl is None:
        return
    sub = getattr(ctrl, "subscription", None)
    if sub is not None and hasattr(sub, "unsubscribe"):
        sub.unsubscribe()
    if hasattr(ctrl, "detach"):
        ctrl.detach()


def _configure_north1_model(ctrl) -> None:
    """Configure parabolic jet with center-outward persistent puddle growth."""
    model = ctrl.model
    model.rate = EMISSION_RATE
    open_deg = jet_spill_live.LEVER_OPEN_DEG

    xs = np.arange(
        LEAK_CENTER_X - MAX_HALF_WIDTH_X - CELL,
        LEAK_CENTER_X + MAX_HALF_WIDTH_X + CELL * 1.5,
        CELL,
        dtype=np.float32,
    )
    ys = np.arange(
        LEAK_CENTER_Y - MAX_HALF_LENGTH_Y - CELL,
        LEAK_CENTER_Y + MAX_HALF_LENGTH_Y + CELL * 1.5,
        CELL,
        dtype=np.float32,
    )
    grid_x, grid_y = np.meshgrid(xs, ys)
    h = np.zeros_like(grid_x, dtype=np.float32)

    # Strictly bound wettable cells inside the 0.40 m x 1.00 m ellipse
    norm_r2 = ((grid_x - LEAK_CENTER_X) / MAX_HALF_WIDTH_X) ** 2 + (
        (grid_y - LEAK_CENTER_Y) / MAX_HALF_LENGTH_Y
    ) ** 2
    wettable = norm_r2 <= 1.0

    # Organic irregularity so the puddle spreads naturally without exceeding bounds
    noise = 1.0 + 0.18 * np.sin(grid_x * 37.0 + grid_y * 23.0) + 0.12 * np.cos(grid_y * 51.0 - grid_x * 19.0)
    mob_y = (0.16 * noise).astype(np.float32)
    mob_x = (0.045 * noise).astype(np.float32)

    def _deposit(hx: float, hy: float) -> None:
        i = int(round((hx - float(xs[0])) / CELL))
        j = int(round((hy - float(ys[0])) / CELL))
        if 0 <= j < h.shape[0] and 0 <= i < h.shape[1] and wettable[j, i]:
            h[j, i] += DROP_DEPOSIT
            model.splashes.append((0.0, hx, hy, 0.01))
            if len(model.splashes) > 1:
                model.splashes = model.splashes[-1:]

    def north1_step() -> None:
        model.tick += 1
        now = model.tick * jet_spill_live.STEP

        raw_deg = model.lever_angle_deg
        if model.leaking and model.rate > 0 and raw_deg <= START_ANGLE_DEG:
            span = open_deg - START_ANGLE_DEG
            opening = max(0.0, min(1.0, (raw_deg - START_ANGLE_DEG) / span)) if span != 0.0 else 1.0
            # Land near the center so the puddle grows outward smoothly
            rx = 0.03 + 0.04 * opening
            ry = 0.06 + 0.10 * opening

            model._amount += model.rate * jet_spill_live.STEP
            while model._amount >= 1.0:
                model._amount -= 1.0
                x0, y0, z0 = model.emitter
                fall_time = model._fall_time(z0)
                if fall_time > 0.0:
                    theta = float(model.rng.uniform(0.0, 2.0 * math.pi))
                    rho = math.sqrt(float(model.rng.uniform(0.0, 1.0)))
                    land_x = LEAK_CENTER_X + rx * rho * math.cos(theta)
                    land_y = LEAK_CENTER_Y + ry * rho * math.sin(theta)
                    vx = (land_x - x0) / fall_time
                    vy = (land_y - y0) / fall_time
                    model.born.append((now, x0, y0, z0, vx, vy, 0.01))
        else:
            model._amount = 0.0

        airborne = []
        for drop in model.born:
            born, x0, y0, z0, vx, vy, hit_r = drop
            age = now - born
            z = z0 - 0.5 * jet_spill_live.GRAVITY * age * age
            if z > model.floor.z + jet_spill_live.IMPACT_OFFSET:
                airborne.append(drop)
                continue
            fall_time = model._fall_time(z0)
            hit_x = x0 + vx * fall_time
            hit_y = y0 + vy * fall_time
            if model.floor.contains(hit_x, hit_y):
                _deposit(hit_x, hit_y)
        model.born = airborne

        # Spread outward monotonically without ever deleting wet cells
        if model.tick % 2 == 0 and np.any(h > THRESHOLD):
            for a, b, ca, cb, sup in (
                (h[:-1], h[1:], mob_y[:-1], mob_y[1:], wettable[:-1] & wettable[1:]),
                (h[:, :-1], h[:, 1:], mob_x[:, :-1], mob_x[:, 1:], wettable[:, :-1] & wettable[:, 1:]),
            ):
                delta = a - b
                grad = np.sign(delta) * np.maximum(np.abs(delta) - 0.00001, 0.0)
                flux = sup * grad * (ca + cb) * 0.5
                a -= flux
                b += flux

    def north1_mesh():
        n = h.shape[1]
        y, x = np.nonzero(
            np.maximum.reduce((h[:-1, :-1], h[:-1, 1:], h[1:, 1:], h[1:, :-1])) >= THRESHOLD
        )
        if len(x) == 0:
            return (
                np.zeros((0, 3), dtype=np.float32),
                np.zeros((0,), dtype=np.int32),
                np.zeros((0,), dtype=np.int32),
            )
        corners = np.stack((y * n + x, y * n + x + 1, (y + 1) * n + x + 1, (y + 1) * n + x), axis=1)
        unique, ix = np.unique(corners, return_inverse=True)
        z_vals = model.floor.z + SURFACE_Z_OFFSET + np.minimum(
            0.002, np.maximum(h.ravel()[unique] - THRESHOLD, 0.0) * 0.4
        )
        p = np.column_stack((grid_x.ravel()[unique], grid_y.ravel()[unique], z_vals)).astype(np.float32)

        quads = ix.reshape(-1, 4)
        edges = np.stack((quads, np.roll(quads, -1, axis=1)), axis=-1).reshape(-1, 2)
        edges, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
        seam = edges[counts == 1]
        if len(seam):
            src, dst = np.concatenate((seam, seam[:, ::-1])).T
            degree = np.bincount(src, minlength=len(p))
            rim = degree == 2
            for _ in range(3):
                sums = np.column_stack([np.bincount(src, p[dst, k], minlength=len(p)) for k in (0, 1)])
                p[rim, :2] = 0.48 * p[rim, :2] + 0.26 * sums[rim]

        indices = ix.ravel().astype(np.int32)
        face_counts = np.full(len(quads), 4, dtype=np.int32)
        return p, indices, face_counts

    model.step = north1_step
    model.mesh = north1_mesh


def run(initial_angle_deg: float | None = 0.0):
    """Verify IBC scene prims, place Jet_Spill.usda in session layer, and start."""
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

    _detach_controller(_ACTIVE_CTRL)
    _detach_controller(getattr(builtins, "_NORTH1_JET_CTRL", None))
    for obj in gc.get_objects():
        if type(obj).__name__ == "JetSpillController":
            obj.stage = None
            _detach_controller(obj)
    _ACTIVE_CTRL = None

    stage.GetSessionLayer().Clear()

    with Usd.EditContext(stage, stage.GetRootLayer()):
        old_puddle = stage.GetPrimAtPath(f"{JET_SPILL_PATH}/Puddle")
        if old_puddle:
            old_puddle.SetActive(True)

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        jet_prim = UsdGeom.Xform.Define(stage, JET_SPILL_PATH).GetPrim()
        jet_prim.GetReferences().AddReference(JET_ASSET_PATH)
        xf = UsdGeom.Xformable(jet_prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*JET_EMITTER_POS))
        xf.AddRotateZOp().Set(JET_ROTATE_Z_DEG)

        drop_prim = stage.GetPrimAtPath(f"{JET_SPILL_PATH}/Droplets/Prototypes/Drop")
        if drop_prim and drop_prim.IsValid():
            UsdGeom.Sphere(drop_prim).GetRadiusAttr().Set(DROPLET_RADIUS_M)
            UsdGeom.Sphere(drop_prim).GetExtentAttr().Set(
                [Gf.Vec3f(-DROPLET_RADIUS_M), Gf.Vec3f(DROPLET_RADIUS_M)]
            )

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
    puddle_prim = stage.GetPrimAtPath(f"{JET_SPILL_PATH}/Puddle")
    if puddle_prim:
        puddle_prim.SetActive(True)
    _configure_north1_model(_ACTIVE_CTRL)
    builtins._NORTH1_JET_CTRL = _ACTIVE_CTRL

    # Preserve custom rate in SessionLayer so advance() doesn't reset it to 25
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        rate_attr = stage.GetPrimAtPath(JET_SPILL_PATH).GetAttribute("spill:rate")
        if rate_attr:
            rate_attr.Set(EMISSION_RATE)

    _ACTIVE_CTRL.start()
    return _ACTIVE_CTRL


def set_angle(deg: float) -> None:
    """Set BottomHandle xformOp:rotateZ (0 to -90 deg) for quick testing."""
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
    """Clear droplets and floor meshes while preserving South_2 settings."""
    if _ACTIVE_CTRL is not None:
        _ACTIVE_CTRL.reset()
        _configure_north1_model(_ACTIVE_CTRL)


if __name__ == "__main__":
    run()
