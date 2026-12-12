"""
누출 확인 테스트 (Isaac Sim Script Editor 용, 새 통합 로봇 ridgeback_m0609.usd 기준).

AMR 이 누출 근처에 섰다고 보고 (주행은 AMR 담당), 팔을 움직여 손목 D455 컬러 카메라로 바닥을 내려다보고,
그 영상 + 깊이만으로 누출 위치·넓이를 잰다. 거리(앞면 ↔ 누출 중심)와 웅덩이 크기를 바꿔 가며 여러 번 시험한다.

한 경우의 흐름 (자동):
  1. 멈춤 → 로봇을 '앞면이 누출 중심에서 distance_m' 인 자리에 놓는다 (/ridgeback 자세. bearing_deg 만큼 비스듬히도 가능).
  2. 누출: 팀 유출 에셋(contamination/Viscous_Spill.usda + spill_live.py)을 누출점 위에 놓고 grow_sec 동안 흘린다.
     spill='disc' 이면 고정 크기 원판 (폭 disc_width_m, 기본 10 cm).
  3. Play → 팔 HOME → plan_look(예상 반경 = 웅덩이 실제 반경 × (1 + radius_error)) → 팔 이동 → settle_sec 대기.
  4. 손목 카메라 RGB + 깊이 → check_floor_leak → 실제 웅덩이(유출 모델의 젖은 셀)와 위치·넓이 비교, 그림 저장.
  5. 팔 HOME, 다음 경우.

쓰는 법 (Window > Script Editor, 또는 VS Code Edition 의 Run Selected Text):
    import sys; sys.path.insert(0, '<저장소>/isaac_sim/scripts')
    import leak_inspect_test as t
    demo = t.run()                                            # 기본: 거리 0.3·0.5·0.8 m × 흘린 시간 5·20·60 s
    # demo = t.run(distances_m=[0.5], grow_secs=[30], severity='Medium')
    # demo = t.run(distances_m=[0.3, 0.5], spill='disc', disc_width_m=0.10)   # 고정 10 cm 원판
    # demo.stop()

설정: src/solvent/config/leak_inspect.yaml (카메라 자세 후보·그리퍼 가림·판정), amr_control.yaml (팔 받침·IK 시작 자세).
ROS 는 쓰지 않는다 (계산·판정 모듈만 직접 부른다). 씬의 ROS 그래프는 그대로 두며, ROS 2 Bridge 가 꺼져 있으면 경고만 난다.
"""

import importlib
import math
from pathlib import Path
import sys

import numpy as np

from isaac_common import articulation_utils, sim_loop, usd_utils as usd
import valve_test_demo as base_demo  # 설정 읽기·로봇 찾기·팔 따라가기를 같이 쓴다

REPO_ROOT = base_demo.REPO_ROOT
SOLVENT_SRC = base_demo.SOLVENT_SRC
INSPECT_CONFIG_FILE = SOLVENT_SRC / 'config' / 'leak_inspect.yaml'
SCENE_USD = REPO_ROOT / 'isaac_sim' / 'scenes' / 'ridgeback_m0609_navigation.usda'
SPILL_DIR = REPO_ROOT / 'isaac_sim' / 'assets' / 'contamination'
SPILL_USD = SPILL_DIR / 'Viscous_Spill.usda'
ROBOT_PRIM = '/ridgeback'
SPILL_PRIM = '/World/Spill'
FLOOR_PRIM = '/World/Floor/Slab'
TEST_ROOT = '/World/LeakInspectTest'
LOG = '[누출확인]'

DEFAULT_LEAK_XY = (4.8, 3.6)                   # 통로 가운데 (IBC 와 떨어진 바닥)
DEFAULT_APPROACH_YAW = math.pi / 2             # 로봇이 누출을 볼 때 방향 (남 → 북)
DEFAULT_DISTANCES_M = (0.3, 0.5, 0.8)          # 앞면 ↔ 누출 중심
DEFAULT_GROW_SECS = (5.0, 20.0, 60.0)          # Strong 기준 폭 약 17 · 32 · 53 cm
SPILL_HEIGHT_M = 0.35                          # 방울이 떨어지는 높이 (유출 에셋 검토 씬과 같다)
DISC_COLOR = (0.008, 0.034, 0.014)             # spill_live.GREEN 과 같다
DISC_THICKNESS_M = 0.002
FLOOR_Z_M = 0.0                                # floor.usda Slab 윗면
CAPTURE_WARMUP_FRAMES = 8                      # 렌더 결과가 카메라 자세를 따라올 때까지
CAPTURE_TIMEOUT_FRAMES = 120
PASS_CENTER_TOL_M = 0.03                       # 영상 중심 ↔ 실제 중심 이 안이면 위치 합격
PASS_AREA_TOL = 0.15                           # 넓이 ±15 % 안이면 넓이 합격
CAMERA_NAME_ORDER = ('color', 'rgb', 'camera')  # 손목 카메라 prim 이름 우선순위 (depth·적외선 제외)
CAMERA_NAME_SKIP = ('depth', 'infra', 'ir_', 'left', 'right')
EXPECTED_CAMERA_IN_LINK6_M = (-0.0115, 0.045, 0.0526)   # ridgeback_m0609.usd 에서 읽은 값 (확인 출력용)
OUTPUT_DIR = Path.home() / 'leak_inspect_test'

_NEEDED = [SOLVENT_SRC / 'solvent' / 'arm' / 'leak_inspect_plan.py',
           SOLVENT_SRC / 'solvent' / 'vision' / 'floor_leak_check.py', INSPECT_CONFIG_FILE]
_missing = [str(p) for p in _NEEDED if not p.is_file()]
if _missing:
    raise ImportError('누출 확인 테스트에 필요한 파일이 없습니다: ' + ', '.join(_missing))
importlib.invalidate_caches()
from solvent.arm import leak_inspect_plan as inspect_lib  # noqa: E402,I100
from solvent.arm.m0609_kinematics import ArmModel, make_pose, z_rotation  # noqa: E402,I100
from solvent.vision import floor_leak_check as vision  # noqa: E402,I100

MARKING_ROOTS = ('/World/FloorMarkings', '/World/RobotWaitingZone')   # 웅덩이 위로 그려지는 바닥 표시 (두께 3 mm)


# ── 순수 계산 (Isaac 없이 테스트) ──────────────────────────
def hue_pairs(flat: list) -> list:
    """Yaml 의 [lo, hi, lo, hi, ...] 를 [[lo, hi], ...] 로 바꾼다. 홀수 개면 ValueError."""
    values = list(flat or [])
    if len(values) % 2:
        raise ValueError(f'exclude_hue_ranges 는 [lo, hi] 짝으로 적습니다: {values}')
    return [[values[i], values[i + 1]] for i in range(0, len(values), 2)]


VIEW_KEYS = ('image_size_px', 'hfov_deg', 'usable_rows_frac', 'edge_margin_px', 'coverage_margin_m',
             'min_coverage', 'min_camera_distance_m')


def load_inspect_config(arm_cfg: dict, data: dict = None) -> tuple:
    """leak_inspect.yaml (+ amr_control 의 몸체 값) → (InspectOptions, FloorLeakParams, settle_sec)."""
    if data is None:
        import yaml
        data = yaml.safe_load(INSPECT_CONFIG_FILE.read_text(encoding='utf-8'))
    p = data['leak_inspect']['ros__parameters']
    plan = base_demo.plan_lib.PlanOptions(
        body_half_m=tuple(arm_cfg['body_half_m']), deck_top_m=float(arm_cfg['deck_top_m']),
        body_margin_m=float(arm_cfg['body_margin_m']))
    view = {key: (tuple(p[key]) if isinstance(p[key], list) else p[key]) for key in VIEW_KEYS if key in p}
    options = inspect_lib.InspectOptions(
        standoff_m=float(p['standoff_m']), body_front_m=float(p['body_front_m']),
        view_backs_m=tuple(p['view_backs_m']), view_heights_m=tuple(p['view_heights_m']),
        view_rolls_deg=tuple(p['view_rolls_deg']), plan=plan, **view)
    detector = dict(p['detector'])
    detector['exclude_hue_ranges'] = hue_pairs(detector.get('exclude_hue_ranges', []))
    params = vision.FloorLeakParams(**detector)
    params.validate()
    return options, params, float(p['settle_sec'])


def robot_base_pose(leak_xy, distance_m: float, body_front_m: float, approach_yaw_rad: float,
                    bearing_deg: float = 0.0) -> tuple:
    """
    로봇 base_link (x, y, yaw): approach_yaw 방향으로 누출을 보며 앞면이 중심에서 distance_m.

    bearing_deg: 그 자리에서 몸만 돌린 각 (AMR 이 비스듬히 선 경우).
    """
    back = distance_m + body_front_m
    x = leak_xy[0] - back * math.cos(approach_yaw_rad)
    y = leak_xy[1] - back * math.sin(approach_yaw_rad)
    return x, y, approach_yaw_rad + math.radians(bearing_deg)


def mesh_truth(points_m: np.ndarray, quad_indices: np.ndarray, hidden_boxes: tuple = ()) -> tuple:
    """
    유출 웅덩이 메시 (spill_live.SpillModel.mesh(): 월드 점 + 사각형 4개씩 꼭짓점 번호) → 카메라가 볼 수 있는 정답.

    반환: (넓이 m², 중심 (x, y), 중심에서 가장 먼 꼭짓점까지 반경 m). hidden_boxes: [(xmin, xmax, ymin, ymax)]
    바닥 표시선처럼 웅덩이 위에 그려져 가리는 곳 → 그 안의 삼각형은 넓이·중심에서 뺀다. 메시가 없으면 넓이 0.
    """
    points = np.asarray(points_m, float)
    quads = np.asarray(quad_indices, int).reshape(-1, 4)
    if len(quads) == 0:
        return 0.0, (0.0, 0.0), 0.0
    tris = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    a, b, c = (points[tris[:, i], :2] for i in range(3))
    areas = 0.5 * np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))
    centers = (a + b + c) / 3.0
    keep = np.ones(len(tris), bool)
    for x0, x1, y0, y1 in hidden_boxes:
        keep &= ~((centers[:, 0] >= x0) & (centers[:, 0] <= x1) & (centers[:, 1] >= y0) & (centers[:, 1] <= y1))
    all_center = (centers * areas[:, None]).sum(axis=0) / max(areas.sum(), 1e-12)
    radius = float(np.linalg.norm(points[np.unique(tris)][:, :2] - all_center, axis=1).max())
    seen = areas[keep]
    if seen.sum() <= 0.0:
        return 0.0, (float(all_center[0]), float(all_center[1])), radius
    center = (centers[keep] * seen[:, None]).sum(axis=0) / seen.sum()
    return float(seen.sum()), (float(center[0]), float(center[1])), radius


def pick_camera(paths: list) -> str:
    """카메라 prim 경로 중 컬러 카메라를 고른다 (이름에 color → rgb → camera 순, depth·적외선 제외). 없으면 ''."""
    names = [(p, p.rsplit('/', 1)[-1].lower()) for p in paths]
    usable = [(p, n) for p, n in names if not any(s in n for s in CAMERA_NAME_SKIP)]
    for word in CAMERA_NAME_ORDER:
        for path, name in usable:
            if word in name:
                return path
    return usable[0][0] if usable else ''


def judge(result, truth_xy, truth_area_m2: float) -> tuple:
    """(합격 여부, 상태, 출력 줄). 상태: ok | cut(잘림) | off(오차 큼) | miss(못 찾음)."""
    if not result.found:
        return False, 'miss', [f'손목 카메라로 누출을 못 찾음: {result.message}']
    center = np.asarray(result.center_xy_m, float)
    error = float(np.linalg.norm(center - np.asarray(truth_xy, float)))
    ratio = result.area_m2 / truth_area_m2 if truth_area_m2 > 0 else float('inf')
    ok = error <= PASS_CENTER_TOL_M and abs(ratio - 1.0) <= PASS_AREA_TOL and not result.touches_edge
    status = 'ok' if ok else ('cut' if result.touches_edge else 'off')
    lines = [
        f'중심 오차 {error * 100:.1f} cm (기준 {PASS_CENTER_TOL_M * 100:.0f}) | 넓이 {result.area_m2:.3f} / '
        f'실제 {truth_area_m2:.3f} m² = {ratio * 100:.0f} % (기준 ±{PASS_AREA_TOL * 100:.0f})'
        + (' | ⚠ 영상 끝·그리퍼에 잘림' if result.touches_edge else ''),
    ]
    return ok, status, lines


# ── Isaac ─────────────────────────────────────────────────
def _camera_paths(stage, root: str) -> list:
    from pxr import UsdGeom
    return [p.GetPath().pathString for p in usd.iter_descendants(stage.GetPrimAtPath(root)) if p.IsA(UsdGeom.Camera)]


def _rigid_with(stage, root: str, body: str) -> set:
    """Body 와 고정 관절로만 이어진 강체들 (손목 카메라가 link_6 에 붙어 있는지 확인용)."""
    from pxr import UsdPhysics
    pairs = []
    for prim in usd.iter_descendants(stage.GetPrimAtPath(root)):
        if prim.IsA(UsdPhysics.FixedJoint):
            body0, body1 = articulation_utils.joint_bodies(prim)
            if body0 and body1:
                pairs.append((body0, body1))
    return base_demo._connected_bodies(pairs, body, set())


def _body_of(stage, path: str) -> str:
    """Path 에서 위로 올라가며 처음 만나는 강체 경로."""
    from pxr import UsdPhysics
    prim = stage.GetPrimAtPath(path)
    while prim and prim.IsValid() and not prim.IsPseudoRoot():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return prim.GetPath().pathString
        prim = prim.GetParent()
    return ''


class LeakInspectTest(base_demo.ValveTestDemo):
    """경우(거리 × 웅덩이 크기)마다 놓기 → 흘리기 → 내려다보기 → 판정. stop() 으로 멈춘다."""

    def __init__(self, cases: list, leak_xy=DEFAULT_LEAK_XY, approach_yaw_rad=DEFAULT_APPROACH_YAW,
                 severity='Strong', spill='live', disc_width_m=0.10, radius_error=0.0, keep_leaking=True):
        """cases: [(distance_m, grow_sec 또는 None, bearing_deg)]. ValveTestDemo.__init__ 은 쓰지 않는다 (밸브 설정 불필요)."""
        import omni.timeline
        if spill not in ('live', 'disc'):
            raise ValueError("spill 은 'live'(팀 유출 에셋) 또는 'disc'(고정 원판)")
        cfg = base_demo._load_arm_config()
        self.arm_names = list(cfg['arm_joint_names'])
        self.home = np.array(cfg['home_joints_rad'], float)
        self.seeds = np.array(cfg['ik_seeds_rad'], float).reshape(-1, 6)
        self.speed = float(cfg['max_joint_speed_rad_s'])
        self.tolerance = float(cfg['joint_tolerance_rad'])
        self.settle_timeout = float(cfg['settle_timeout_sec'])
        self.options, self.params, self.settle_sec = load_inspect_config(cfg)
        self.model = ArmModel(make_pose(cfg['arm_mount_xyz_m']))   # TCP 는 _prepare 에서 카메라 광학 프레임으로
        self.cases = list(cases)
        self.leak_xy = np.asarray(leak_xy, float)
        self.approach_yaw = float(approach_yaw_rad)
        self.severity, self.spill_mode = severity, spill
        self.disc_width_m, self.radius_error, self.keep_leaking = disc_width_m, radius_error, keep_leaking

        self.timeline = omni.timeline.get_timeline_interface()
        self.stage = usd.get_stage()
        self.arm_candidates = base_demo._arm_root_candidates(self.stage)
        self.robot_path = base_demo._robot_model_path(self.stage, self.arm_candidates)
        self.base_path = base_demo._find_base_body(self.stage, self.robot_path)
        self.art, self.movers, self.base_joints = None, [], {}
        self.spill = None
        self.dt = 1.0 / 60.0
        self._need_play = False
        self._prepared = False
        self.results = []
        self.annotators = None
        self._job = self._run()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'leak_inspect_test', only_while_playing=False).start()
        print(f'{LOG} 로봇 {self.robot_path}, 몸체 {self.base_path}, 누출 ({leak_xy[0]:.2f}, {leak_xy[1]:.2f}), '
              f'{len(self.cases)}가지 경우, 웅덩이 {spill}')

    # ── 흐름 ──
    def _run(self):
        for index, (distance, grow_sec, bearing) in enumerate(self.cases):
            tag = f'[{index + 1}/{len(self.cases)}][거리 {distance:.2f} m'
            tag += f', 흘림 {grow_sec:.0f}s' if self.spill_mode == 'live' else f', 원판 {self.disc_width_m * 100:.0f} cm'
            tag += f', 비스듬히 {bearing:.0f}°]' if bearing else ']'
            try:
                yield from self._reset(distance, bearing)
                yield from self._make_leak(grow_sec)
                yield from self._play()
                ok, status, lines = yield from self._inspect()
            except (base_demo.StepFailed, ValueError, RuntimeError) as error:
                self._hold()
                ok, status, lines = False, 'fail', [f'실패: {error}']
            self.results.append((tag, ok, status, lines))
            print(f'{LOG}{tag} {"성공" if ok else status}: {lines[-1]}')

    def _reset(self, distance: float, bearing: float):
        self._need_play = False
        self.art = None
        self.timeline.stop()
        while self.timeline.is_playing():
            yield
        yield
        if not self._prepared:
            self._prepare()
        x, y, yaw = robot_base_pose(self.leak_xy, distance, self.options.body_front_m, self.approach_yaw, bearing)
        self._place_robot(x, y, yaw)
        yield

    def _make_leak(self, grow_sec):
        if self.spill_mode == 'disc':
            self._spawn_disc()
            return
        self.spill.reset()
        self.spill.start(self.severity)
        elapsed = 0.0
        while elapsed < grow_sec:                # 유출 모델은 Kit 프레임마다 돈다 (Play 와 상관없이)
            elapsed += self.dt
            yield
        if not self.keep_leaking:
            self.spill.resolve()

    def _play(self):
        self.timeline.play()
        self._need_play = True
        while not self.timeline.is_playing():
            yield
        yield from self._wait(base_demo.WARMUP_SEC)
        self._init_articulation()

    def _inspect(self):
        yield from self._follow([self._arm_q(), self.home], 'HOME')
        area, center, radius = self._truth()
        hint = radius * (1.0 + self.radius_error)
        base = self._body_world(self.base_path)
        plan = inspect_lib.plan_look(self.model, base, center, self._arm_q(), self.seeds, self.options,
                                     FLOOR_Z_M, hint)
        print(f'{LOG} 웅덩이 반경 {radius * 100:.0f} cm (계획에 쓴 값 {hint * 100:.0f}) → 카메라: 중심에서 '
              f'{plan.back_m:.2f} m 뒤, 높이 {plan.height_m:.2f} m, roll {plan.roll_deg:.0f}°, '
              f'들어옴 {plan.coverage * 100:.0f} %, {plan.mm_per_px:.1f} mm/px')
        yield from self._follow(plan.path, 'LOOK')
        yield from self._wait(self.settle_sec)
        self._report_fk(plan.q)
        rgb, depth = yield from self._capture()
        area, center, radius = self._truth()      # 보는 동안 더 퍼졌으면 찍은 순간 값으로
        camera_to_map = self._body_world(self.link6_path) @ self.model.tcp
        result = vision.check_floor_leak(rgb, depth, self._intrinsics(), camera_to_map, self.params,
                                         expected_xy=center, floor_z_m=FLOOR_Z_M)
        ok, status, lines = judge(result, center, area)
        lines.insert(0, f'실제 웅덩이 넓이 {area:.3f} m², 반경 {radius * 100:.0f} cm, '
                        f'계획 들어옴 {plan.coverage * 100:.0f} %')
        lines.append(f'영상 저장: {self._save(rgb, result, len(self.results) + 1)}')
        yield from self._follow([self._arm_q(), self.home], 'HOME')
        return ok, status, lines

    # ── 준비 ──
    def _prepare(self) -> None:
        """멈춘 상태에서 한 번: 손목 카메라 찾기, 카메라 TCP, 몸체 dummy 관절 고정 드라이브, 유출 에셋."""
        model = self.stage.GetPrimAtPath(self.robot_path)
        joint6 = articulation_utils.require_joints(model, [self.arm_names[-1]])[self.arm_names[-1]]
        self.link6_path = articulation_utils.joint_bodies(joint6)[1]
        self.camera_path = self._wrist_camera()
        link6 = usd.world_transform(self.stage, self.link6_path)
        camera = vision.usd_camera_to_optical(usd.world_transform(self.stage, self.camera_path))
        self.model.tcp = np.linalg.inv(link6) @ camera          # link_6 → 광학 프레임 (고정)
        print(f'{LOG} 손목 카메라 {self.camera_path}\n{LOG}   link_6 기준 위치 '
              f'{np.round(self.model.tcp[:3, 3], 4).tolist()} (에셋에서 읽은 값 {list(EXPECTED_CAMERA_IN_LINK6_M)}), '
              f'광학축 {np.round(self.model.tcp[:3, 2], 2).tolist()}')
        self.base_joints = base_demo.prepare_base_joints(model, LOG.strip('[]'))
        self.robot_local_base = np.linalg.inv(usd.world_transform(self.stage, self.robot_path)) @ \
            usd.world_transform(self.stage, self.base_path)
        if self.spill_mode == 'live':
            self._install_spill()
        self.marking_boxes = self._marking_boxes()
        self._prepared = True

    def _marking_boxes(self) -> list:
        """바닥 표시 도형의 월드 xy 범위 (웅덩이 위로 그려져 카메라가 그 밑을 못 본다)."""
        from pxr import Usd, UsdGeom
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        boxes = []
        for root in MARKING_ROOTS:
            prim = self.stage.GetPrimAtPath(root)
            if not prim.IsValid():
                continue
            for child in usd.iter_descendants(prim):
                if child.IsA(UsdGeom.Gprim):
                    r = cache.ComputeWorldBound(child).ComputeAlignedRange()
                    boxes.append((r.GetMin()[0], r.GetMax()[0], r.GetMin()[1], r.GetMax()[1]))
        return boxes

    def _wrist_camera(self) -> str:
        """link_6 에 고정 관절로 붙은 강체 아래의 컬러 카메라."""
        wrist = _rigid_with(self.stage, self.robot_path, self.link6_path)
        cameras = _camera_paths(self.stage, self.robot_path)
        on_wrist = [p for p in cameras if _body_of(self.stage, p) in wrist]
        chosen = pick_camera(on_wrist)
        if not chosen:
            raise base_demo.StepFailed(f'손목(link_6 에 고정된 몸체) 카메라가 없습니다. 로봇 안 카메라: {cameras}')
        return chosen

    def _place_robot(self, x: float, y: float, yaw: float) -> None:
        """base_link 가 (x, y, yaw) 에 오도록 /ridgeback 자세를 바꾼다 (높이는 그대로, 저장하지 않음)."""
        from pxr import Gf
        prim = self.stage.GetPrimAtPath(self.robot_path)
        now = usd.world_transform(self.stage, self.robot_path)
        target = make_pose((x, y, 0.0)) @ z_rotation(yaw)
        root = target @ np.linalg.inv(self.robot_local_base)
        root[2, 3] = now[2, 3]
        translate = prim.GetAttribute('xformOp:translate')
        orient = prim.GetAttribute('xformOp:orient')
        if not translate or not orient:
            raise base_demo.StepFailed(f'{self.robot_path} 에 xformOp:translate·orient 가 없습니다')
        translate.Set(Gf.Vec3d(*root[:3, 3].tolist()))
        angle = math.atan2(root[1, 0], root[0, 0])
        quat = (math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2))
        orient.Set(Gf.Quatd(quat[0], *quat[1:]) if 'quatd' in str(orient.GetTypeName()) else
                   Gf.Quatf(quat[0], *quat[1:]))
        print(f'{LOG} 로봇 base_link → ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

    def _install_spill(self) -> None:
        from pxr import Gf, UsdGeom
        if str(SPILL_DIR) not in sys.path:
            sys.path.insert(0, str(SPILL_DIR))
        import spill_live
        usd.remove_prim_if_exists(self.stage, SPILL_PRIM)
        prim = self.stage.DefinePrim(SPILL_PRIM, 'Xform')
        prim.GetReferences().AddReference(str(SPILL_USD))
        UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(float(self.leak_xy[0]), float(self.leak_xy[1]),
                                                           FLOOR_Z_M + SPILL_HEIGHT_M))
        self.spill = spill_live.install(SPILL_PRIM, floor_path=FLOOR_PRIM)
        print(f'{LOG} 유출 에셋 {SPILL_USD.name} → {SPILL_PRIM} (강도 {self.severity})')

    def _spawn_disc(self) -> None:
        usd.remove_prim_if_exists(self.stage, f'{TEST_ROOT}/Disc')
        radius = self.disc_width_m / 2
        geom = usd.define_shape(self.stage, f'{TEST_ROOT}/Disc', 'cylinder', (radius, DISC_THICKNESS_M),
                                (float(self.leak_xy[0]), float(self.leak_xy[1]), FLOOR_Z_M + DISC_THICKNESS_M / 2),
                                DISC_COLOR)
        material = usd.make_preview_material(self.stage, f'{TEST_ROOT}/DiscMaterial', DISC_COLOR, roughness=0.16)
        usd.bind_material(geom.GetPrim(), material)

    def _truth(self) -> tuple:
        if self.spill_mode == 'disc':
            r = self.disc_width_m / 2
            angles = np.linspace(0.0, 2.0 * math.pi, 64, endpoint=False)
            ring = np.c_[self.leak_xy[0] + r * np.cos(angles), self.leak_xy[1] + r * np.sin(angles), np.zeros(64)]
            points = np.vstack([[self.leak_xy[0], self.leak_xy[1], 0.0], ring])
            quads = [(0, 1 + i, 1 + (i + 1) % 64, 1 + (i + 1) % 64) for i in range(64)]   # 삼각형 = 겹친 사각형
            return mesh_truth(points, np.array(quads), self.marking_boxes)
        points, indices = self.spill.model.mesh()
        area, center, radius = mesh_truth(points, indices, self.marking_boxes)
        if area <= 0.0:
            raise base_demo.StepFailed('웅덩이가 아직 없습니다 (grow_sec 를 늘리세요)')
        return area, center, radius

    # ── 카메라 ──
    def _report_fk(self, q: np.ndarray) -> None:
        """계산한 link_6 자세 ↔ 실제 link_6 자세 차이 (크면 팔 받침·관절 표가 에셋과 다르다)."""
        base = self._body_world(self.base_path)
        expected = self.model.link_frames(q)[-2]
        actual = np.linalg.inv(base) @ self._body_world(self.link6_path)
        error = float(np.linalg.norm(expected[:3, 3] - actual[:3, 3]))
        print(f'{LOG} link_6 위치: 계산 ↔ 실제 {error * 100:.1f} cm'
              + (' ⚠ 크다: amr_control.yaml arm_mount_xyz_m 확인' if error > 0.03 else ''))

    def _capture(self):
        """손목 카메라 RGB(uint8) + 깊이(m, 광학 z) 한 장. 렌더가 따라올 때까지 몇 프레임 기다린다."""
        import omni.replicator.core as rep
        if self.annotators is None:
            product = rep.create.render_product(self.camera_path, tuple(self.options.image_size_px))
            self.annotators = []
            for name in ('rgb', 'distance_to_image_plane'):
                annotator = rep.AnnotatorRegistry.get_annotator(name)
                annotator.attach([product])
                self.annotators.append(annotator)
        for _ in range(CAPTURE_WARMUP_FRAMES):
            yield
        for _ in range(CAPTURE_TIMEOUT_FRAMES):
            rgb, depth = (np.asarray(a.get_data()) for a in self.annotators)
            if rgb.ndim == 3 and depth.ndim == 2 and rgb.shape[:2] == depth.shape and rgb.size:
                return rgb[..., :3].astype(np.uint8), depth.astype(np.float32)
            yield
        raise RuntimeError('손목 카메라 영상이 오지 않음 (렌더러가 RTX 인지, 카메라 경로가 맞는지 확인)')

    def _intrinsics(self) -> np.ndarray:
        from pxr import UsdGeom
        camera = UsdGeom.Camera(self.stage.GetPrimAtPath(self.camera_path))
        width, height = self.options.image_size_px
        return vision.intrinsics_from_aperture(width, height, float(camera.GetFocalLengthAttr().Get()),
                                               float(camera.GetHorizontalApertureAttr().Get()))

    def _save(self, rgb: np.ndarray, result, index: int) -> str:
        """원본 + 누출 픽셀을 빨갛게 칠한 그림 (PNG). PIL 이 없으면 npz."""
        OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        overlay = rgb.copy()
        if result.mask is not None and result.mask.any():
            rows = np.linspace(0, result.mask.shape[0] - 1, rgb.shape[0]).round().astype(int)
            cols = np.linspace(0, result.mask.shape[1] - 1, rgb.shape[1]).round().astype(int)
            full = result.mask[rows][:, cols]
            overlay[full] = (0.4 * overlay[full] + 0.6 * np.array([255, 0, 0])).astype(np.uint8)
        try:
            from PIL import Image
        except ImportError:
            path = OUTPUT_DIR / f'case_{index:02d}.npz'
            np.savez_compressed(path, rgb=rgb, overlay=overlay)
            return str(path)
        path = OUTPUT_DIR / f'case_{index:02d}.png'
        Image.fromarray(np.concatenate([rgb, overlay], axis=1)).save(path)
        return str(path)

    # ── 끝 ──
    def _print_summary(self) -> None:
        print(f'{LOG} ── 결과 ({sum(r[1] for r in self.results)}/{len(self.results)} 성공) ──')
        for tag, ok, status, lines in self.results:
            print(f'{LOG}{tag} {"성공" if ok else status}')
            for line in lines:
                print(f'{LOG}     {line}')
        if self.spill is not None:
            self.spill.resolve()

    def stop(self) -> None:
        """멈추고 팔을 지금 자세에 세운다. 유출도 멈춘다."""
        super().stop()
        if self.spill is not None:
            self.spill.resolve()


def make_cases(distances_m=DEFAULT_DISTANCES_M, grow_secs=DEFAULT_GROW_SECS, bearings_deg=(0.0,)) -> list:
    """[(distance_m, grow_sec, bearing_deg)] 모든 조합 (작은 웅덩이부터)."""
    return [(d, g, b) for g in grow_secs for b in bearings_deg for d in distances_m]


def open_scene() -> None:
    """창고 + 새 통합 로봇 씬을 연다 (지금 열린 씬은 저장하지 않고 닫힌다)."""
    import omni.usd
    if not SCENE_USD.is_file():
        raise RuntimeError(f'씬이 없습니다: {SCENE_USD} (feat/slam-navigation 의 에셋을 받았는지 확인)')
    if not omni.usd.get_context().open_stage(str(SCENE_USD)):
        raise RuntimeError(f'씬을 열지 못했습니다: {SCENE_USD}')
    print(f'{LOG} 씬 {SCENE_USD.name} 열림')


def start(distances_m=DEFAULT_DISTANCES_M, grow_secs=DEFAULT_GROW_SECS, bearings_deg=(0.0,), **kwargs):
    """씬이 이미 열려 있을 때 시작. kwargs: leak_xy, approach_yaw_rad, severity, spill, disc_width_m, radius_error."""
    grows = grow_secs if kwargs.get('spill', 'live') == 'live' else (None,)
    return LeakInspectTest(make_cases(distances_m, grows, bearings_deg), **kwargs)


def run(distances_m=DEFAULT_DISTANCES_M, grow_secs=DEFAULT_GROW_SECS, bearings_deg=(0.0,), **kwargs):
    """한 번에: 씬을 열고 시험을 시작한다."""
    open_scene()
    return start(distances_m, grow_secs, bearings_deg, **kwargs)
