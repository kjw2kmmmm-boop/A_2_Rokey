"""
프론트엔드에서 고른 탱크 앞에 누출을 만들고, 팔이 닦은 자리를 지운다 (Isaac Sim 5.x).

누출 모양·퍼짐·방울은 팀 에셋 isaac_sim/assets/contamination/Jet_Spill.usda + jet_spill_live.py 와
horizn_spill_north1.py 의 타원 2D 퍼짐·메쉬 높이(노란 안전선 위)·큰 방울(-30°~-90°) 규격을 쓴다.

실행 (창고 + 마스터 로봇 씬을 연 상태에서)
    Window → Script Editor → 이 파일 열기 → Run → ▶ Play
    다시 실행하면 이전 것을 끄고 새로 시작한다.

토픽 (std_msgs/String JSON. Isaac 의 Python 은 solvent_interfaces 를 못 읽는다)
    구독 /sim/leak_command  {id, action: spawn | clear, x, y, diameter_m}   ← leak_scenario_node
    발행 /sim/leak_state    {reply_id, success, message, active, leaking, x, y, diameter_m}

동작
    1. spawn: 바닥 바로 위에서 방울이 떨어져 웅덩이가 커진다. 요청한 지름이 되면 누출을 멈추고 웅덩이를 굳힌다
       (그대로 두면 계속 퍼져서 '누출이 안 멈췄다'고 보이고, 닦은 자리로 다시 흘러든다)
    2. 팔의 link_6 이 아래를 보고 헤드가 바닥에 닿을 높이면 그 자리를 닦고, 청소 도구 모양을 보여 준다
       (도구는 보이기만 한다. 실제로 잡지 않는다)
       leak_clean_bridge.py 를 켜면 실제로 잡은 도구가 닦으므로 이 동작은 하지 않는다
    3. 남은 양이 없으면 active=false

주의: 씬 파일에 저장(Ctrl+S)하지 않는다. /World/LeakScenario 가 팀원 씬에 남는다.
"""
import json
import math
import os
import sys
import time


def _add_isaac_scripts_to_path() -> None:
    """isaac_common 이 있는 isaac_sim/scripts 를 sys.path 에 넣는다 (Script Editor 는 __file__ 이 없을 수 있다)."""
    candidates = []
    try:
        candidates.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    candidates += [os.environ.get('ISAAC_SCRIPTS_DIR', ''), os.getcwd(),
                   '~/a2_merge/isaac_sim/scripts', '~/project3/A_2_Rokey/isaac_sim/scripts',
                   '~/A_2_Rokey/isaac_sim/scripts']
    for folder in (os.path.expanduser(c) for c in candidates if c):
        if os.path.isfile(os.path.join(folder, 'isaac_common', '__init__.py')):
            assets = os.path.normpath(os.path.join(folder, '..', 'assets', 'contamination'))
            for path in (folder, assets):
                if path not in sys.path:
                    sys.path.insert(0, path)
            return
    raise RuntimeError('isaac_common 폴더를 찾지 못했습니다. ISAAC_SCRIPTS_DIR 환경변수에 '
                       'isaac_sim/scripts 경로를 넣거나 sys.path 에 직접 추가하세요')


_add_isaac_scripts_to_path()

import numpy as np  # noqa: E402,I100

ROOT_PATH = '/World/LeakScenario'
SPILL_PATH = f'{ROOT_PATH}/Spill'
TOOL_PATH = f'{ROOT_PATH}/Tool'
COMMAND_TOPIC = '/sim/leak_command'          # solvent/common/constants.py SIM_LEAK_* 와 같다
SEVERITY_TOPIC = '/sim/leak_severity'
STATE_TOPIC = '/sim/leak_state'
PUBLISH_PERIOD_SEC = 0.5                      # 실제 시간. 느린 시뮬레이션에서도 연결이 끊긴 것으로 보이지 않게

SEVERITY = 'Weak'
GROW_SPEED = 0.35                             # 웅덩이가 커지는 속도 배율 (1.0 보다 낮춰 천천히 퍼지게)
SEVERITY_SPEEDS = {'Weak': 0.35, 'Medium': 1.0, 'Strong': 2.0}
VALVE_OPEN_RAD, VALVE_CLOSED_RAD = math.radians(60.0), math.radians(10.0)
INSTANT = 'Instant'                           # 이 속도를 고르면 번지지 않고 처음부터 다 퍼져 있다
INSTANT_DEPTH_M = 0.0005                      # 한 번에 만드는 누출의 두께
# 누출 모양: Ryu 의 South_2 규격 (horizn_spill_north1.py). 탱크 폭 방향(x) 0.40 m,
# 통로 방향(y) 지름 그대로인 타원. -30°~-90° 에서만 큰 방울로 뿜으며 노란 안전선(0.0045 m) 위를 덮는다.
LEAK_WIDTH_M = 0.40
START_ANGLE_DEG = -33.0
SURFACE_Z_OFFSET = 0.0055                     # Above FloorMarkings top (0.0045 m)
DROPLET_RADIUS_M = 0.009
EMISSION_RATE = 45
SPILL_CELL_M = 0.015
SPILL_THRESHOLD_M = 0.00005
DROP_DEPOSIT_M = 0.00045
# 흡입기가 남기는 얼룩의 넓이 비율은 two_tool_clean.EXTRACTOR_LEAVES (약 10%, 대걸레가 닦는다)
MAX_CLEAN_STEPS = 25                          # 한 프레임에 돌리는 청소 step 상한 (jet_spill_live.advance 와 같음)
MIN_AREA_M2 = 0.0025                          # RealSense 잡음 기준(0.002 m²)과 맞춰 미세 잔여 점도 정리
# 대걸레 회차가 끝나면 도구가 안 닿은 칸까지 지울지. 끔(사용자 결정 2026-12-21): 남은 얼룩은 카메라 재확인 뒤
# 다음 회차가 닦는다. 켜면 폭을 잘라 안 닦은 가장자리도 사라져 2회차가 생기지 않았다 (2026-12-21 Isaac S_3 1.0 m)
MOP_CLEARS_LEFTOVER = False

# 도구 치수: config/amr_control.yaml tcp_offset_m, config/clean_area.yaml 과 같다
TCP_OFFSET_M = 0.19
TOOL_LENGTH_M = 0.40
HEAD_SIZE_M = (0.07, 0.24, 0.035)            # link_6 프레임 x, y, z
CLEAN_HEIGHT_M = 0.04                         # 헤드 밑면이 바닥에서 이 안이면 닦는 중
CLEAN_RADIUS_M = 0.12                         # 헤드 폭의 절반
CLEAN_DEPTH_RATE_MPS = 0.05                   # 1초에 빨아들이는 깊이 (한 번 지나가면 없어지게)
SHOW_TOOL_HEIGHT_M = 0.30                     # 이보다 높으면 도구를 숨긴다 (손목 카메라를 가리지 않게)
MIN_DOWNWARD = 0.9                            # link_6 z 축이 아래를 보는 정도 (cos)


def head_position(link6_world: np.ndarray) -> tuple:
    """link_6 월드 4x4 → (헤드 밑면 가운데 위치 m, 아래를 보는 정도 0~1)."""
    forward = link6_world[:3, 2]
    return link6_world[:3, 3] + forward * (TCP_OFFSET_M + TOOL_LENGTH_M), -float(forward[2])


def leak_half_axes(diameter_m: float) -> tuple:
    """누출 타원의 (x 반지름, y 반지름) m. 지름이 LEAK_WIDTH_M 보다 작으면 원."""
    return min(diameter_m, LEAK_WIDTH_M) / 2.0, diameter_m / 2.0


def inside_ellipse(x, y, center_xy, half_axes) -> np.ndarray:
    """격자 좌표 x, y(m) 가 center_xy 를 가운데로 한 타원 안인지."""
    return ((x - center_xy[0]) / half_axes[0]) ** 2 + ((y - center_xy[1]) / half_axes[1]) ** 2 <= 1.0


def configure_jet_spill_model(controller, center_xy, diameter_m: float, jet_spill_live) -> None:
    """
    horizn_spill_north1.py 의 타원 2D 퍼짐·깜빡임 없는 메쉬·청소 어댑터를 JetSpillController 에 붙인다.
    """
    model = controller.model
    model.rate = EMISSION_RATE
    open_deg = jet_spill_live.LEVER_OPEN_DEG
    half_x, half_y = leak_half_axes(diameter_m)
    cx, cy = float(center_xy[0]), float(center_xy[1])

    xs = np.arange(cx - half_x - SPILL_CELL_M, cx + half_x + SPILL_CELL_M * 1.5, SPILL_CELL_M, dtype=np.float32)
    ys = np.arange(cy - half_y - SPILL_CELL_M, cy + half_y + SPILL_CELL_M * 1.5, SPILL_CELL_M, dtype=np.float32)
    grid_x, grid_y = np.meshgrid(xs, ys)
    h = np.zeros_like(grid_x, dtype=np.float32)
    wettable = inside_ellipse(grid_x, grid_y, (cx, cy), (half_x, half_y))

    noise = 1.0 + 0.18 * np.sin(grid_x * 37.0 + grid_y * 23.0) + 0.12 * np.cos(grid_y * 51.0 - grid_x * 19.0)
    mob_y = (0.16 * noise).astype(np.float32)
    mob_x = (0.045 * noise).astype(np.float32)

    model.h = h
    model.wettable = wettable
    model.frozen = False
    model.cleaning = None
    model.h_start = None        # 청소를 처음 시작할 때의 깊이
    model.leave_cells = None    # 흡입기가 못 빨고 남기는 얼룩 칸 (대걸레가 닦는다)

    def _deposit(hx: float, hy: float) -> None:
        i = int(round((hx - float(xs[0])) / SPILL_CELL_M))
        j = int(round((hy - float(ys[0])) / SPILL_CELL_M))
        if 0 <= j < h.shape[0] and 0 <= i < h.shape[1] and wettable[j, i]:
            h[j, i] += DROP_DEPOSIT_M
            model.splashes.append((0.0, hx, hy, 0.01))
            if len(model.splashes) > 1:
                model.splashes = model.splashes[-1:]

    def _apply_cleaning() -> None:
        if model.cleaning is None:
            return
        kind = model.cleaning[0]
        if kind == 'circle':
            _, px, py, radius, depth_rate = model.cleaning
            mask = (grid_x - px) ** 2 + (grid_y - py) ** 2 <= radius ** 2
            leave = 0.0
        else:
            _, px, py, length, width, yaw, depth_rate, leave = model.cleaning
            dx, dy = grid_x - px, grid_y - py
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            lx = dx * cos_y + dy * sin_y
            ly = -dx * sin_y + dy * cos_y
            mask = (np.abs(lx) <= length * 0.5) & (np.abs(ly) <= width * 0.5)
        if model.h_start is None:
            model.h_start = h.copy()
        floor = np.zeros(int(mask.sum()), dtype=h.dtype)
        if leave > 0.0:
            if model.leave_cells is None:
                # 처음 젖은 넓이의 leave 비율만큼 가운데 한 덩어리로 남긴다 (사용자 결정 2026-12-18, 밀대가 닦는다)
                wet0 = model.h_start > SPILL_THRESHOLD_M
                model.leave_cells = np.zeros_like(wet0)
                if wet0.any():
                    cx0, cy0 = float(grid_x[wet0].mean()), float(grid_y[wet0].mean())
                    dist = np.hypot(grid_x - cx0, grid_y - cy0)
                    count = max(1, int(round(leave * np.count_nonzero(wet0))))
                    nearest = np.sort(dist[wet0])[count - 1]
                    model.leave_cells = wet0 & (dist <= nearest)
            floor = np.where(model.leave_cells[mask], model.h_start[mask], 0.0).astype(h.dtype)
        # 얼룩 칸은 흡입기가 줄이지 않는다
        h[mask] = np.maximum(h[mask] - depth_rate * jet_spill_live.STEP, np.minimum(h[mask], floor))

    def north1_step() -> None:
        model.tick += 1
        now = model.tick * jet_spill_live.STEP

        raw_deg = model.lever_angle_deg
        if not model.frozen and model.leaking and model.rate > 0 and raw_deg <= START_ANGLE_DEG:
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
                    land_x = cx + rx * rho * math.cos(theta)
                    land_y = cy + ry * rho * math.sin(theta)
                    vx = (land_x - x0) / fall_time
                    vy = (land_y - y0) / fall_time
                    model.born.append((now, x0, y0, z0, vx, vy, 0.01))
        else:
            model._amount = 0.0

        airborne = []
        for drop in model.born:
            born, x0, y0, z0, vx, vy, _hit_r = drop
            age = now - born
            z = z0 - 0.5 * jet_spill_live.GRAVITY * age * age
            if z > model.floor.z + jet_spill_live.IMPACT_OFFSET:
                airborne.append(drop)
                continue
            fall_time = model._fall_time(z0)
            hit_x = x0 + vx * fall_time
            hit_y = y0 + vy * fall_time
            if not model.frozen and model.floor.contains(hit_x, hit_y):
                _deposit(hit_x, hit_y)
        model.born = airborne

        if not model.frozen and model.tick % 2 == 0 and np.any(h > SPILL_THRESHOLD_M):
            for a, b, ca, cb, sup in (
                (h[:-1], h[1:], mob_y[:-1], mob_y[1:], wettable[:-1] & wettable[1:]),
                (h[:, :-1], h[:, 1:], mob_x[:, :-1], mob_x[:, 1:], wettable[:, :-1] & wettable[:, 1:]),
            ):
                delta = a - b
                grad = np.sign(delta) * np.maximum(np.abs(delta) - 0.00001, 0.0)
                flux = sup * grad * (ca + cb) * 0.5
                a -= flux
                b += flux

        _apply_cleaning()

    def north1_mesh():
        n = h.shape[1]
        y, x = np.nonzero(
            np.maximum.reduce((h[:-1, :-1], h[:-1, 1:], h[1:, 1:], h[1:, :-1])) >= SPILL_THRESHOLD_M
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
            0.002, np.maximum(h.ravel()[unique] - SPILL_THRESHOLD_M, 0.0) * 0.4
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
    controller.begin_cleaning = lambda px, py, radius, depth_rate: setattr(
        model, 'cleaning', ('circle', float(px), float(py), float(radius), float(depth_rate)))
    controller.begin_head_cleaning = lambda px, py, length, width, yaw, depth_rate, leave_fraction=0.0: setattr(
        model, 'cleaning', ('rect', float(px), float(py), float(length), float(width), float(yaw), float(depth_rate),
                            float(leave_fraction)))
    controller.end_cleaning = lambda: setattr(model, 'cleaning', None)


def wet_size(model, threshold_m: float, cell_m: float) -> tuple:
    """젖은 셀로 잰 (지름 m, 넓이 m^2)."""
    rows, columns = np.nonzero(model.h >= threshold_m)
    if not len(rows):
        return 0.0, 0.0
    span = max(np.ptp(rows), np.ptp(columns)) + 1
    return float(span * cell_m), float(len(rows) * cell_m ** 2)


class CleanerSpill:
    """실제 도구(spill_physical_clean)가 닦는 위치를 LeakScenario 로 넘긴다."""

    def __init__(self, scenario: 'LeakScenario'):
        """누출이 다 닦여 없어진 뒤에도 쓸 수 있게 바닥 정보는 미리 잡아 둔다."""
        self._scenario = scenario
        self.floor = scenario.controller.floor

    def begin_cleaning(self, x: float, y: float, radius: float, depth_rate: float) -> None:
        """헤드가 (x, y) 월드 m 에 있다. 범위와 빠는 속도는 이 파일의 값을 쓴다."""
        if self._scenario.controller is not None:
            self._scenario.controller.begin_cleaning(x, y, CLEAN_RADIUS_M, CLEAN_DEPTH_RATE_MPS)

    def begin_head_cleaning(self, x, y, length, width, yaw, depth_rate, leave_fraction: float = 0.0) -> None:
        """
        실제 헤드 자리(월드 m, yaw rad)를 넘긴다. 빠는 속도는 이 파일 값을 쓴다.

        leave_fraction: 처음 깊이의 이 비율까지만 지운다 (흡입기 0.10, 대걸레 0 = 다 닦음).
        """
        if self._scenario.controller is not None:
            self._scenario.controller.begin_head_cleaning(
                x, y, length, width, yaw, CLEAN_DEPTH_RATE_MPS, leave_fraction)

    def end_cleaning(self) -> None:
        """헤드가 바닥에서 떨어졌다."""
        if self._scenario.controller is not None:
            self._scenario.controller.end_cleaning()


class LeakScenario:
    """누출 하나를 만들고 지운다."""

    def __init__(self, stage):
        """지금 열린 씬에 누출 에셋을 붙이고 ROS 토픽을 연다."""
        from isaac_common import sim_loop
        import jet_spill_live
        self.stage, self.jet_spill_live = stage, jet_spill_live
        self.controller = None
        self.center = (0.0, 0.0)
        self.target_diameter = 0.0
        self.growing = False
        self.valve_id, self.valve_opened = None, False      # 지금 새는 밸브
        self.instant = False
        self.severity = SEVERITY
        self.grow_speed = GROW_SPEED
        self.external_cleaner = False     # True: leak_clean_bridge 가 실제 도구로 닦는다
        self.reply = None
        self.published_sec = 0.0
        self.link6_path = self._find_link6()
        self.tool_op = self._make_tool()
        self.node, self.publisher = self._start_ros()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'leak_scenario').start()
        print(f'[누출] 준비 완료. 로봇 손목 {self.link6_path}')

    def stop(self) -> None:
        """루프와 ROS 노드를 끄고 만든 prim 을 지운다."""
        from isaac_common import usd_utils
        self.loop.stop()
        self.node.destroy_node()
        usd_utils.remove_prim_if_exists(self.stage, ROOT_PATH)

    def spill_for_cleaner(self) -> CleanerSpill:
        """실제 도구에 넘길 누출. 누출이 있을 때만 부른다."""
        return CleanerSpill(self)

    # ── 씬 ───────────────────────────────────────────────
    def _find_link6(self) -> str:
        from isaac_common import usd_utils
        from pxr import UsdPhysics
        found = usd_utils.find_prims(
            self.stage, predicate=lambda p: p.GetName() == 'link_6'
            and p.HasAPI(UsdPhysics.RigidBodyAPI))
        if not found:
            raise RuntimeError('link_6 강체를 찾지 못했습니다. 마스터 로봇이 있는 씬인지 확인하세요')
        return found[0].GetPath().pathString

    def _make_tool(self):
        from isaac_common import usd_utils
        from pxr import UsdGeom
        usd_utils.remove_prim_if_exists(self.stage, ROOT_PATH)
        UsdGeom.Xform.Define(self.stage, ROOT_PATH)
        tool = UsdGeom.Xform.Define(self.stage, TOOL_PATH)
        usd_utils.define_shape(self.stage, f'{TOOL_PATH}/Head', 'cube', HEAD_SIZE_M,
                               (0.0, 0.0, -HEAD_SIZE_M[2] / 2.0), (0.15, 0.15, 0.17))
        usd_utils.define_shape(self.stage, f'{TOOL_PATH}/Wand', 'cylinder', (0.016, TOOL_LENGTH_M),
                               (0.0, 0.0, -TOOL_LENGTH_M / 2.0), (0.75, 0.75, 0.78))
        UsdGeom.Imageable(tool).MakeInvisible()
        return usd_utils.set_matrix_pose(tool.GetPrim(), np.eye(4))

    def _spawn(self, x: float, y: float, diameter_m: float) -> None:
        from pxr import Gf, UsdGeom
        self._clear()
        self._open_valve(x, y)
        sim, valve = self._valve()
        # 파이프 구멍(nozzle) 위치: 탱크 앞면에서 0.52 m, 바닥 위 0.462 m (horizn_spill_north1.py JET_EMITTER_POS 기준)
        ey = (y - 1.18) if y < 3.5 else (y + 1.18)
        ex, ez = x, 0.462
        yaw_deg = 90.0 if y < 3.5 else -90.0
        lever_deg = -math.degrees(valve.angle_rad(sim._body_world)) if valve is not None else -90.0

        asset = os.path.join(os.path.dirname(self.jet_spill_live.__file__), 'Jet_Spill.usda')
        prim = UsdGeom.Xform.Define(self.stage, SPILL_PATH).GetPrim()
        prim.GetReferences().AddReference(asset)
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(ex, ey, ez))
        xf.AddRotateZOp().Set(yaw_deg)

        drop_prim = self.stage.GetPrimAtPath(f'{SPILL_PATH}/Droplets/Prototypes/Drop')
        if drop_prim and drop_prim.IsValid():
            UsdGeom.Sphere(drop_prim).GetRadiusAttr().Set(DROPLET_RADIUS_M)
            UsdGeom.Sphere(drop_prim).GetExtentAttr().Set(
                [Gf.Vec3f(-DROPLET_RADIUS_M), Gf.Vec3f(DROPLET_RADIUS_M)]
            )

        self.controller = self.jet_spill_live.JetSpillController(self.stage, SPILL_PATH)
        puddle_prim = self.stage.GetPrimAtPath(f'{SPILL_PATH}/Puddle')
        if puddle_prim and puddle_prim.IsValid():
            puddle_prim.SetActive(True)
        configure_jet_spill_model(self.controller, (x, y), diameter_m, self.jet_spill_live)
        rate_attr = prim.GetAttribute('spill:rate')
        if rate_attr:
            rate_attr.Set(EMISSION_RATE)
        self.controller.start(lever_angle_deg=lever_deg, rate=EMISSION_RATE)
        self.center, self.target_diameter, self.growing = (x, y), diameter_m, True

    def _fill(self, _x: float, _y: float, _diameter_m: float) -> None:
        """번지는 과정 없이 타원 누출을 바로 깐다."""
        model = self.controller.model
        model.h[model.wettable] = INSTANT_DEPTH_M
        self.instant = False
        self._freeze()
        self.controller.draw()

    def _open_valve(self, x: float, y: float) -> None:
        """새는 탱크의 아래 밸브를 연다. 로봇이 이걸 잠그는 것부터 대응이 시작된다."""
        import builtins
        import valve_turn
        self.valve_opened = False
        self.valve_id = valve_turn.open_leaking_valve(getattr(builtins, '_leak_valve_sim', None), x, y)

    def _valve(self):
        """지금 새는 밸브 (valve_sim_setup.ValveHandle). 없으면 None."""
        import builtins
        sim = getattr(builtins, '_leak_valve_sim', None)
        if self.valve_id is None or sim is None:
            return None, None
        return sim, next((v for v in sim.valves if v.valve_id == self.valve_id), None)

    def _clear(self) -> None:
        from isaac_common import usd_utils
        self.controller, self.growing = None, False
        usd_utils.remove_prim_if_exists(self.stage, SPILL_PATH)

    # ── ROS ──────────────────────────────────────────────
    def _start_ros(self) -> tuple:
        from isaac_common import ros2_bridge
        ros2_bridge.enable_extension()
        import rclpy
        from std_msgs.msg import String
        self._rclpy, self._string = rclpy, String
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node(f'leak_scenario_sim_{os.getpid()}')
        node.create_subscription(String, COMMAND_TOPIC, self._on_command, 10)
        node.create_subscription(String, SEVERITY_TOPIC, self._on_severity, 10)
        return node, node.create_publisher(String, STATE_TOPIC, 10)

    def _on_severity(self, message) -> None:
        value = str(message.data).strip()
        self.instant = value == INSTANT
        if value in SEVERITY_SPEEDS:
            self.severity = value
            self.grow_speed = SEVERITY_SPEEDS[value]
            print(f'[누출] 속도 설정: {self.severity} (배율 {self.grow_speed})')

    def _on_command(self, message) -> None:
        request_id, success, text = None, True, ''
        try:
            data = json.loads(message.data)
            request_id = data['id']
            if data['action'] == 'spawn':
                values = [float(data[key]) for key in ('x', 'y', 'diameter_m')]
                if not all(map(math.isfinite, values)) or values[2] <= 0.0:
                    raise ValueError(f'위치·지름이 잘못됨: {values}')
                self._spawn(*values)
                if self.instant:
                    self._fill(*values)
            elif data['action'] == 'clear':
                self._clear()
            else:
                raise ValueError(f'모르는 요청: {data["action"]}')
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
            success, text = False, f'{type(error).__name__}: {error}'
            print(f'[누출] 요청 실패: {text}')
        if request_id is not None:
            self._publish(request_id, success, text)

    def _size(self) -> tuple:
        if self.controller is None:
            return 0.0, 0.0
        return wet_size(self.controller.model, SPILL_THRESHOLD_M, SPILL_CELL_M)

    def _publish(self, reply_id=None, success: bool = True, message: str = '') -> None:
        diameter, _area = self._size()
        state = {'reply_id': reply_id, 'success': success, 'message': message,
                 'active': self.controller is not None, 'leaking': self.growing,
                 'x': self.center[0], 'y': self.center[1], 'diameter_m': round(diameter, 3)}
        self.publisher.publish(self._string(data=json.dumps(state, ensure_ascii=False)))

    # ── 매 프레임 ────────────────────────────────────────
    def _on_update(self, dt_sec: float) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=0.0)
        head, downward = self._update_tool()
        if self.controller is not None:
            if self.growing:
                sim, valve = self._valve()
                if valve is not None:
                    self.controller.set_lever_angle(-math.degrees(valve.angle_rad(sim._body_world)))
                self.controller.advance(dt_sec * self.grow_speed)
                self._check_grown()
                self._check_valve()
            else:
                self._clean(head, downward, dt_sec)
        if time.monotonic() - self.published_sec >= PUBLISH_PERIOD_SEC:
            self.published_sec = time.monotonic()
            self._publish()

    def _check_grown(self) -> None:
        if self._size()[0] >= self.target_diameter:
            self._freeze()

    def _check_valve(self) -> None:
        """열렸던 밸브가 잠기면 목표 크기가 안 됐어도 그만 샌다."""
        import builtins
        if self.valve_id is None:
            return
        sim = builtins._leak_valve_sim
        angle = next(v.angle_rad(sim._body_world) for v in sim.valves if v.valve_id == self.valve_id)
        self.valve_opened = self.valve_opened or angle > VALVE_OPEN_RAD
        if self.valve_opened and angle < VALVE_CLOSED_RAD:
            print(f'[누출] {self.valve_id} 잠김: 누출을 멈춤')
            self._freeze()

    def _freeze(self) -> None:
        self.controller.resolve()
        self.controller.model.born.clear()               # 떨어지던 방울은 버린다
        self.controller.model.frozen = True              # 더 퍼지지 않게 굳힌다
        self.growing = False
        self.severity = SEVERITY
        self.grow_speed = GROW_SPEED
        print(f'[누출] 지름 {self._size()[0]:.2f} m 에서 멈춤')

    def _clean(self, head: np.ndarray, downward: float, dt_sec: float) -> None:
        self.controller.model.frozen = True
        if not self.external_cleaner:
            height = float(head[2]) - self.controller.floor.z
            if height > CLEAN_HEIGHT_M or downward < MIN_DOWNWARD:
                self.controller.end_cleaning()
                return
            self.controller.begin_cleaning(float(head[0]), float(head[1]), CLEAN_RADIUS_M,
                                           CLEAN_DEPTH_RATE_MPS)
        elif self.controller.model.cleaning is None:
            return
        self._step_cleaning(dt_sec)
        area = self._size()[1]
        # Physical head cleaning must not erase a visible leftover away from the head.
        # 실제 도구는 헤드가 닿은 곳만 지운다. 눈에 안 보이는 몇 칸(MIN_AREA_M2 미만)만 남으면 다 닦은 것으로 본다
        # (예전엔 0 이어야 해서 한 칸 때문에 누출이 끝나지 않았다, 2026-12-18 Isaac)
        if area < MIN_AREA_M2:
            print('[누출] 다 닦음')
            self._clear()

    def finish_by_mop(self) -> None:
        """
        밀대까지 끝까지 돌았을 때 부른다. 남은 칸 수를 알리고, MOP_CLEARS_LEFTOVER 일 때만 남은 칸까지 지운다.

        밀대 줄은 카메라가 본 넓이로 정해져, 그 밖 가장자리의 칸이 남을 수 있다 (2026-12-18 에는 지웠다).
        """
        if self.controller is None:
            return
        left = int(np.count_nonzero(self.controller.model.h >= SPILL_THRESHOLD_M))
        if not MOP_CLEARS_LEFTOVER:
            print(f'[누출] 대걸레 끝: 남은 {left}칸은 그대로 둠 (재확인 뒤 다음 회차)')
            return
        print(f'[누출] 대걸레 마무리: 남은 {left}칸까지 지움')
        self._clear()

    def _step_cleaning(self, dt_sec: float) -> None:
        """
        청소 칸을 시간만큼 지우고 다시 그린다.

        controller.advance() 는 새는 중이거나 방울이 남았을 때만 step 을 돌려서,
        밸브를 잠가 누출이 멈춘 뒤에는 헤드가 지나가도 아무것도 지워지지 않았다.
        """
        self.clean_accumulator_sec = getattr(self, 'clean_accumulator_sec', 0.0) + dt_sec
        steps = min(int((self.clean_accumulator_sec + 1e-12) / self.jet_spill_live.STEP), MAX_CLEAN_STEPS)
        self.clean_accumulator_sec -= steps * self.jet_spill_live.STEP
        for _ in range(steps):
            self.controller.model.step()
        if steps:
            self.controller.draw()

    def _update_tool(self) -> tuple:
        """도구 모양을 손목에 맞추고 (헤드 위치, 아래를 보는 정도) 를 돌려준다."""
        from isaac_common import usd_utils
        from pxr import UsdGeom
        link6 = usd_utils.world_transform(self.stage, self.link6_path)
        link6[:3, :3] /= np.linalg.norm(link6[:3, :3], axis=0)
        head, downward = head_position(link6)
        pose = link6.copy()
        pose[:3, 3] = head
        self.tool_op.Set(usd_utils.numpy_to_gf_matrix(pose))
        tool = UsdGeom.Imageable(self.stage.GetPrimAtPath(TOOL_PATH))
        if (not self.external_cleaner and downward > MIN_DOWNWARD
                and head[2] < SHOW_TOOL_HEIGHT_M):
            tool.MakeVisible()
        else:
            tool.MakeInvisible()
        return head, downward


def start() -> 'LeakScenario':
    """이전 실행을 끄고 새로 시작한다. 같은 Isaac 안에서 다시 Run 해도 하나만 돈다."""
    import builtins
    from isaac_common import usd_utils
    previous = getattr(builtins, '_leak_scenario', None)
    if previous is not None:
        previous.stop()
    builtins._leak_scenario = LeakScenario(usd_utils.get_stage())
    return builtins._leak_scenario


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    start()
