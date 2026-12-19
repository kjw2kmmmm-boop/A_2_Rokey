"""
[단독 검증용] demo_final.usda 환경에서 IBC 하단 밸브 수평 분사(Gray / Yellow) + CCTV 4대 발행 스크립트.
- 찌꺼기 원형 메쉬(splashes) 없이 깔끔한 타원 웅덩이(0.40m x 1.00m)로 확산.
- GUI 또는 Script Editor 에서 North_1~4 / South_1~4 별 Gray/Yellow 개별 토글 가능.
"""
import builtins
import inspect
import math
from pathlib import Path
import sys
from typing import Dict, Optional

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "isaac_sim" / "scripts"
CONTAM_DIR = REPO_ROOT / "isaac_sim" / "assets" / "contamination"
JET_SPILL_USDA = CONTAM_DIR / "Jet_Spill.usda"

for p in (str(SCRIPTS_DIR), str(CONTAM_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from isaac_common import ros2_bridge, sim_loop, usd_utils  # noqa: E402
import jet_spill_live  # noqa: E402

TEST_ROOT = "/World/YoloJetVerify"
ROS_GRAPH_PATH = "/World/ROS2_CCTV_Verify"
FLOOR_PATH = "/World/Floor/Slab"

CCTV_CAMERAS: Dict[str, str] = {
    "cctv/nw": "/World/CCTV/CCTV_NW/Camera",
    "cctv/ne": "/World/CCTV/CCTV_NE/Camera",
    "cctv/sw": "/World/CCTV/CCTV_SW/Camera",
    "cctv/se": "/World/CCTV/CCTV_SE/Camera",
}

IBC_NOZZLES: Dict[str, Dict[str, float]] = {
    "North_1": {"x": 3.1, "y": 5.48, "z": 0.462, "rot_z": -90.0, "cx": 3.1, "cy": 4.30},
    "North_2": {"x": 4.8, "y": 5.48, "z": 0.462, "rot_z": -90.0, "cx": 4.8, "cy": 4.30},
    "North_3": {"x": 6.5, "y": 5.48, "z": 0.462, "rot_z": -90.0, "cx": 6.5, "cy": 4.30},
    "North_4": {"x": 8.2, "y": 5.48, "z": 0.462, "rot_z": -90.0, "cx": 8.2, "cy": 4.30},
    "South_1": {"x": 3.1, "y": 1.52, "z": 0.462, "rot_z": 90.0, "cx": 3.1, "cy": 2.70},
    "South_2": {"x": 4.8, "y": 1.52, "z": 0.462, "rot_z": 90.0, "cx": 4.8, "cy": 2.70},
    "South_3": {"x": 6.5, "y": 1.52, "z": 0.462, "rot_z": 90.0, "cx": 6.5, "cy": 2.70},
    "South_4": {"x": 8.2, "y": 1.52, "z": 0.462, "rot_z": 90.0, "cx": 8.2, "cy": 2.70},
}

COLOR_SPECS: Dict[str, dict] = {
    "gray": {
        "diffuseColor": (0.68, 0.69, 0.71),
        "clearcoat": 1.0,
        "clearcoatRoughness": 0.015,
        "opacity": 0.15,
        "roughness": 0.015,
        "displayColor": (0.68, 0.69, 0.71),
    },
    "yellow": {
        "diffuseColor": (0.95, 0.67, 0.06),
        "clearcoat": 0.25,
        "clearcoatRoughness": 0.25,
        "opacity": 1.0,
        "roughness": 0.38,
        "displayColor": (0.95, 0.67, 0.06),
    },
}

SURFACE_Z_OFFSET = 0.0055
DROPLET_RADIUS_M = 0.009
EMISSION_RATE = 45
START_ANGLE_DEG = -33.0
CELL = 0.015
THRESHOLD = 0.00005
DROP_DEPOSIT = 0.00045
MAX_HALF_WIDTH_X = 0.20
MAX_HALF_LENGTH_Y = 0.50


def _ensure_cctv_ros_bridge(stage, width_px: int = 640, height_px: int = 360) -> None:
    """씬에 이미 /cctv/nw/image_raw 발행 노드가 있으면 건너뛰고, 없을 때만 cctv_ros2_bridge 로 생성."""
    from pxr import Usd

    for prim in Usd.PrimRange(stage.GetPseudoRoot()):
        attr = prim.GetAttribute("inputs:topicName")
        if attr and attr.Get() and "cctv/nw/image_raw" in str(attr.Get()):
            return

    import cctv_ros2_bridge
    cctv_ros2_bridge.setup_cctv_ros2_bridge()


def _apply_liquid_appearance(stage, spill_path: str, color_key: str) -> None:
    """Jet_Spill 인스턴스의 Surface 셰이더, Puddle 메쉬, Drop 방울 색상을 Gray/Yellow로 덮어쓴다."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

    spec = COLOR_SPECS[color_key]
    rgb = Gf.Vec3f(*spec["diffuseColor"])
    disp = Vt.Vec3fArray([Gf.Vec3f(*spec["displayColor"])])

    mat_prim = stage.GetPrimAtPath(f"{spill_path}/LiquidMaterial")
    surf_prim = stage.GetPrimAtPath(f"{spill_path}/LiquidMaterial/Surface")
    if surf_prim.IsValid():
        shader = UsdShade.Shader(surf_prim)
        diff_in = shader.GetInput("diffuseColor") or shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
        if diff_in.HasConnectedSource():
            diff_in.DisconnectSource()
        diff_in.Set(rgb)
        (shader.GetInput("clearcoat") or shader.CreateInput("clearcoat", Sdf.ValueTypeNames.Float)).Set(
            float(spec["clearcoat"])
        )
        (
            shader.GetInput("clearcoatRoughness")
            or shader.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float)
        ).Set(float(spec["clearcoatRoughness"]))
        (shader.GetInput("opacity") or shader.CreateInput("opacity", Sdf.ValueTypeNames.Float)).Set(
            float(spec["opacity"])
        )
        (shader.GetInput("roughness") or shader.CreateInput("roughness", Sdf.ValueTypeNames.Float)).Set(
            float(spec["roughness"])
        )
        (
            shader.GetInput("opacityThreshold")
            or shader.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float)
        ).Set(0.0)

    for rel_child in ("Puddle", "Droplets/Prototypes/Drop"):
        target = stage.GetPrimAtPath(f"{spill_path}/{rel_child}")
        if not target.IsValid():
            continue
        gprim = UsdGeom.Gprim(target)
        gprim.CreateDisplayColorPrimvar(UsdGeom.Tokens.constant).Set(disp)
        gprim.CreateDisplayOpacityPrimvar(UsdGeom.Tokens.constant).Set(Vt.FloatArray([float(spec["opacity"])]))
        if mat_prim.IsValid():
            UsdShade.MaterialBindingAPI.Apply(target).Bind(
                UsdShade.Material(mat_prim), UsdShade.Tokens.strongerThanDescendants
            )

    drop_prim = stage.GetPrimAtPath(f"{spill_path}/Droplets/Prototypes/Drop")
    if drop_prim.IsValid() and drop_prim.GetAttribute("radius"):
        drop_prim.GetAttribute("radius").Set(DROPLET_RADIUS_M)


def _configure_clean_ellipse_model(ctrl, center_x: float, center_y: float) -> None:
    """
    작은 원형 찌꺼기 메쉬(splashes)를 제거하고, 노즐에서 분사된 액체가
    깔끔한 0.40m x 1.00m 타원 웅덩이 하나로만 번지도록 model.step / model.mesh 를 교체한다.
    """
    model = ctrl.model
    model.rate = EMISSION_RATE
    open_deg = jet_spill_live.LEVER_OPEN_DEG

    xs = np.arange(center_x - MAX_HALF_WIDTH_X - CELL, center_x + MAX_HALF_WIDTH_X + CELL * 1.5, CELL, dtype=np.float32)
    ys = np.arange(center_y - MAX_HALF_LENGTH_Y - CELL, center_y + MAX_HALF_LENGTH_Y + CELL * 1.5, CELL, dtype=np.float32)
    grid_x, grid_y = np.meshgrid(xs, ys)
    h = np.zeros_like(grid_x, dtype=np.float32)
    wettable = ((grid_x - center_x) / MAX_HALF_WIDTH_X) ** 2 + ((grid_y - center_y) / MAX_HALF_LENGTH_Y) ** 2 <= 1.0

    noise = 1.0 + 0.18 * np.sin(grid_x * 37.0 + grid_y * 23.0) + 0.12 * np.cos(grid_y * 51.0 - grid_x * 19.0)
    mob_y = (0.16 * noise).astype(np.float32)
    mob_x = (0.045 * noise).astype(np.float32)

    def _deposit(hx: float, hy: float) -> None:
        i = int(round((hx - float(xs[0])) / CELL))
        j = int(round((hy - float(ys[0])) / CELL))
        if 0 <= j < h.shape[0] and 0 <= i < h.shape[1] and wettable[j, i]:
            h[j, i] += DROP_DEPOSIT

    def ellipse_step() -> None:
        model.tick += 1
        now = model.tick * jet_spill_live.STEP
        model.splashes = []  # 작은 원형 잔여물 메쉬 생성 방지

        raw_deg = model.lever_angle_deg
        if model.leaking and model.rate > 0 and raw_deg <= START_ANGLE_DEG:
            span = open_deg - START_ANGLE_DEG
            opening = max(0.0, min(1.0, (raw_deg - START_ANGLE_DEG) / span)) if span != 0.0 else 1.0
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
                    land_x = center_x + rx * rho * math.cos(theta)
                    land_y = center_y + ry * rho * math.sin(theta)
                    vx = (land_x - x0) / fall_time
                    vy = (land_y - y0) / fall_time
                    model.born.append((now, x0, y0, z0, vx, vy, 0.01))
        else:
            model._amount = 0.0

        airborne = []
        for drop in model.born:
            born, x0, y0, z0, vx, vy, _ = drop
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

    def ellipse_mesh():
        n = h.shape[1]
        y, x = np.nonzero(np.maximum.reduce((h[:-1, :-1], h[:-1, 1:], h[1:, 1:], h[1:, :-1])) >= THRESHOLD)
        if len(x) == 0:
            return (
                np.zeros((0, 3), dtype=np.float32),
                np.zeros((0,), dtype=np.int32),
                np.zeros((0,), dtype=np.int32),
            )
        corners = np.stack((y * n + x, y * n + x + 1, (y + 1) * n + x + 1, (y + 1) * n + x), axis=1)
        unique, ix = np.unique(corners, return_inverse=True)
        z_vals = model.floor.z + SURFACE_Z_OFFSET + np.minimum(0.002, np.maximum(h.ravel()[unique] - THRESHOLD, 0.0) * 0.4)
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

    model.step = ellipse_step
    model.mesh = ellipse_mesh


def _start_controller(ctrl, spill_prim) -> None:
    sig = inspect.signature(ctrl.start)
    params = list(sig.parameters.keys())
    for candidate_angle in (START_ANGLE_DEG, abs(START_ANGLE_DEG), 55.0):
        if len(params) >= 2:
            ctrl.start(candidate_angle, EMISSION_RATE)
        elif len(params) == 1:
            ctrl.start(candidate_angle)
        else:
            ctrl.start()
        ctrl.advance(1.0 / 60.0)
        leaking_attr = spill_prim.GetAttribute("spill:leaking")
        if leaking_attr is None or bool(leaking_attr.Get()):
            return


class JetYoloVerifyManager:
    """여러 IBC 탱크의 Gray/Yellow 분사를 독립적으로 켜고 끄는 세션 매니저."""

    def __init__(self) -> None:
        from pxr import Usd, UsdGeom

        self.stage = usd_utils.get_stage()
        if not self.stage.GetPrimAtPath(FLOOR_PATH).IsValid():
            raise RuntimeError(f"{FLOOR_PATH} 가 없습니다. 먼저 demo_final.usda 를 열어 주세요.")

        _ensure_cctv_ros_bridge(self.stage)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if not self.stage.GetPrimAtPath(TEST_ROOT).IsValid():
                UsdGeom.Xform.Define(self.stage, TEST_ROOT)

        self.active: Dict[str, dict] = {}  # tank_name -> {color, spill_path, ctrl, elapsed, resolved, auto_stop_sec}
        self._loop = sim_loop.UpdateLoop(self._on_update, name="verify_jet_spill_sim").start()
        sim_loop.ensure_playing()
        import omni.timeline
        tl = omni.timeline.get_timeline_interface()
        if not tl.is_playing():
            tl.play()

    def start_tank(self, tank_name: str, color_key: str, auto_stop_sec: Optional[float] = 18.0) -> None:
        from pxr import Gf, Sdf, Usd, UsdGeom

        if tank_name not in IBC_NOZZLES:
            raise ValueError(f"알 수 없는 탱크: {tank_name}")
        if color_key not in COLOR_SPECS:
            raise ValueError(f"알 수 없는 색상: {color_key}")

        self.stop_tank(tank_name)
        noz = IBC_NOZZLES[tank_name]
        anchor_path = f"{TEST_ROOT}/Anchor_{tank_name}"
        spill_path = f"{anchor_path}/JetSpill"

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            anchor = UsdGeom.Xform.Define(self.stage, anchor_path)
            anchor.AddTranslateOp().Set(Gf.Vec3d(noz["x"], noz["y"], noz["z"]))
            anchor.AddRotateZOp().Set(float(noz["rot_z"]))

            spill_prim = UsdGeom.Xform.Define(self.stage, spill_path).GetPrim()
            spill_prim.GetReferences().AddReference(str(JET_SPILL_USDA))
            spill_prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray).Set([])

            rate_attr = spill_prim.GetAttribute("spill:rate")
            if rate_attr:
                rate_attr.Set(EMISSION_RATE)
            max_range_attr = spill_prim.GetAttribute("spill:maxRangeM")
            if max_range_attr:
                max_range_attr.Set(1.30)

            _apply_liquid_appearance(self.stage, spill_path, color_key)
            ctrl = jet_spill_live.JetSpillController(
                self.stage, spill_path, floor_path=FLOOR_PATH, bottom_handle_path=None
            )
            _configure_clean_ellipse_model(ctrl, noz["cx"], noz["cy"])
            _start_controller(ctrl, spill_prim)
            _apply_liquid_appearance(self.stage, spill_path, color_key)

        self.active[tank_name] = {
            "color": color_key,
            "spill_path": spill_path,
            "anchor_path": anchor_path,
            "ctrl": ctrl,
            "elapsed": 0.0,
            "resolved": False,
            "auto_stop_sec": auto_stop_sec,
        }

    def stop_tank(self, tank_name: str) -> None:
        from pxr import Usd, UsdGeom, Vt

        info = self.active.pop(tank_name, None)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if info is not None:
                try:
                    info["ctrl"].reset()
                except Exception:
                    pass
                puddle = self.stage.GetPrimAtPath(f"{info['spill_path']}/Puddle")
                if puddle.IsValid():
                    mesh = UsdGeom.Mesh(puddle)
                    mesh.GetPointsAttr().Set(Vt.Vec3fArray())
                    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray())
                    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray())
                drops = self.stage.GetPrimAtPath(f"{info['spill_path']}/Droplets")
                if drops.IsValid():
                    pi = UsdGeom.PointInstancer(drops)
                    pi.GetPositionsAttr().Set(Vt.Vec3fArray())
                    pi.GetProtoIndicesAttr().Set(Vt.IntArray())
            usd_utils.remove_prim_if_exists(self.stage, f"{TEST_ROOT}/Anchor_{tank_name}")
            usd_utils.remove_prim_if_exists(self.stage, f"{TEST_ROOT}/Anchor_gray_{tank_name}")
            usd_utils.remove_prim_if_exists(self.stage, f"{TEST_ROOT}/Anchor_yellow_{tank_name}")

    def stop_all(self) -> None:
        from pxr import Usd
        for tank_name in list(self.active.keys()):
            self.stop_tank(tank_name)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            root = self.stage.GetPrimAtPath(TEST_ROOT)
            if root.IsValid():
                for child in list(root.GetChildren()):
                    usd_utils.remove_prim_if_exists(self.stage, child.GetPath().pathString)

    def _on_update(self, dt: float) -> None:
        from pxr import Gf, Usd, UsdGeom, Vt

        if not self.active:
            return
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for tank_name, info in list(self.active.items()):
                info["elapsed"] += dt
                ctrl = info["ctrl"]
                ctrl.advance(dt)
                puddle = self.stage.GetPrimAtPath(f"{info['spill_path']}/Puddle")
                if puddle.IsValid():
                    rgb = COLOR_SPECS[info["color"]]["displayColor"]
                    UsdGeom.Gprim(puddle).GetDisplayColorPrimvar().Set(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
                if (
                    not info["resolved"]
                    and info["auto_stop_sec"] is not None
                    and info["elapsed"] >= info["auto_stop_sec"]
                ):
                    ctrl.resolve()
                    info["resolved"] = True

    def stop(self) -> None:
        if hasattr(self, "_loop") and self._loop:
            self._loop.stop()
        self.stop_all()


def get_manager() -> JetYoloVerifyManager:
    import omni.timeline
    mgr = getattr(builtins, "_jet_yolo_verify_manager", None)
    cur_stage = usd_utils.get_stage()
    if mgr is None or mgr.stage is None or mgr.stage != cur_stage:
        if mgr is not None and hasattr(mgr, "_loop") and mgr._loop:
            try:
                mgr._loop.stop()
            except Exception:
                pass
        mgr = JetYoloVerifyManager()
        builtins._jet_yolo_verify_manager = mgr
    else:
        _ensure_cctv_ros_bridge(mgr.stage)
    tl = omni.timeline.get_timeline_interface()
    if not tl.is_playing():
        tl.play()
    return mgr


def toggle_tank(tank_name: str, color_key: str, enable: bool, auto_stop_sec: Optional[float] = 18.0) -> None:
    mgr = get_manager()
    if enable:
        mgr.start_tank(tank_name, color_key, auto_stop_sec=auto_stop_sec)
    else:
        mgr.stop_tank(tank_name)


def stop_all() -> None:
    get_manager().stop_all()


def start(
    mode: str = "gray",
    gray_tank: str = "North_1",
    yellow_tank: str = "South_2",
    auto_stop_sec: Optional[float] = 18.0,
) -> JetYoloVerifyManager:
    mgr = get_manager()
    mgr.stop_all()
    if mode in ("gray", "both"):
        mgr.start_tank(gray_tank, "gray", auto_stop_sec=auto_stop_sec)
    if mode in ("yellow", "both"):
        mgr.start_tank(yellow_tank, "yellow", auto_stop_sec=auto_stop_sec)
    return mgr
