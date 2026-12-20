"""
두 도구 바닥 청소 (Isaac Sim 5.x): 로봇이 누출 앞에 이미 와 있다고 보고 바로 청소만 한다 (주행·누출 확인 없음).

오른쪽 습식 청소기로 빨아들이고, 왼쪽 대걸레로 마무리한다. 도구마다 집기 → 위에서 누르기 → 앞뒤(위아래)로 왕복하며
밀 때 손잡이를 45° 까지 눕힌다 → 반납. 경로와 간격 검사는 two_tool_clean_plan.py 가 한다.

ridgeback_m0609.usd 에 들어 있는 /World/wet_extractor, /World/mop 을 쓴다. 에셋 파일은 고치지 않고, 아래는 세션 레이어
(저장되지 않는 임시 레이어)에서만 바꾼다. 그리퍼만 루트 레이어에 만들므로 끝나고 Ctrl+S 로 저장하지 않는다.
  - 볼 관절 제한 35° → 50° (45° 로 눕히려면 필요)
  - 헤드 수평 유지 관절을 새로 단다. 대걸레의 KeepUprightJoint 는 에셋에서 타입이 빠져 물리에 들어가지 않는다
  - 씬이 로봇만 옮겨 둔 경우 도구를 거치대로 옮기고, 잠금 관절을 거치 자세에 맞춘다
  - 손은 물리 청소 데모와 같은 2지 그리퍼로 바꾼다. 손잡이를 문 것을 확인한 뒤 고정 관절로 묶는다
    (45° 로 눕히면 마찰만으로는 손잡이가 돌 수 있다)

실행 (씬을 열어 둔 Script Editor):
    import two_tool_clean as c
    job = c.start(diameter_m=0.65)        # 0.50 ~ 0.80. 누출은 로봇 앞 알맞은 거리에 놓인다
    job.stop()                            # 멈추기
job.state: 'SETTLING' → 'PLANNING' → 'CLEANING' → 'DONE' | 'FAILED', job.message 에 이유
"""
from concurrent.futures import ThreadPoolExecutor
import math
import time
from types import SimpleNamespace

import numpy as np

import spill_physical_clean as base_demo
from isaac_common import articulation_utils as arts, physics_utils as phys, sim_loop, usd_utils as usd
from isaac_common.transform_utils import make_pose, rot_to_quat_wxyz
import two_tool_clean_plan as plan_lib

ROOT = base_demo.DEMO_ROOT
TOOL_PRIMS = {
    'wet_extractor': SimpleNamespace(
        root='/World/wet_extractor', handle='/World/wet_extractor/vacuum_handle/node_/mesh_',
        head='/World/wet_extractor/vaccum_head/node_/mesh_', ball='/World/wet_extractor/SphericalJoint',
        lock='/World/wet_extractor/LockToBaseJoint', upright='/World/wet_extractor/KeepUprightJoint'),
    'mop': SimpleNamespace(
        root='/World/mop', handle='/World/mop/mop_handle/node_/mesh_', head='/World/mop/mop_head/node_/mesh_',
        ball='/World/mop/mop_head/node_/mesh_/SphericalJoint', lock='/World/mop/LockToBaseJoint',
        upright='/World/mop/mop_head/KeepUprightJoint'),
}
MIN_DIAMETER_M, MAX_DIAMETER_M = 0.50, 0.80
CONE_LIMIT_DEG = 50.0
PLAN_TIMEOUT_SEC = 600.0
SETTLE_SEC = 1.0                          # 재생 뒤 로봇이 바닥에 앉기를 기다리는 시간
EXPECTED_FLOOR_M = (-0.15, 0.02)          # base_link 기준 바닥 높이로 볼 수 있는 범위
CELL_M = 0.04
MESH_UNIT_M = 0.001                       # 도구 메시 좌표는 mm
NECK_M = 0.020                            # 잡는 블록 밑 얇은 목 길이
SHAFT_RADIUS_M = 0.016                    # 손잡이 대의 반지름. 거치대 걸이 홈(폭 약 46 mm)에 들어간다
ALIGN_GAIN, ALIGN_LIMIT_M = 3.0, 0.02     # 홈 앞에서 맞추는 빠르기 1/s, 옮길 수 있는 최대 거리
EXTRACTOR_LEAVES = 0.10                   # 청소기가 지나간 자리에 남는 얇은 막 (대걸레가 닦는다, 사용자 결정 약 10%)
TOOL_HALF_M = 0.10                        # 누출 끝보다 도구가 더 나가는 폭
HEAD_CONTACT_M = 0.012                    # 헤드 밑면이 바닥에서 이 안쪽이면 닦는 중
HEAD_YAW_LIMIT_DEG = 25.0                 # 헤드가 계획 방향에서 이보다 돌아가면 멈춘다
HAND_ERROR_LIMIT_M, HAND_ERROR_SEC = 0.08, 1.0     # 손이 계획 위치에서 이만큼, 이 시간 벗어나면 걸린 것으로 본다
RETURN_ERROR_LIMIT_M = 0.025              # 놓기 전 도구가 거치 자리에서 이보다 벗어나면 놓지 않는다
RG2_OPEN_DEG, RG2_CLOSED_DEG = 0.0, 60.0    # finger_joint: 0° = 100 mm 벌림, 52° = 블록 30 mm, 67° = 닫힘 (실측)
RG2_DRIVE = (5.0, 0.5, 2.5)               # 강성 N·m/deg, 감쇠, 최대 힘 N·m (손끝에서 약 40 N, RG2 규격)
YAW_DRIVE = (2.0, 0.2, 6.0)               # 헤드 방향 드라이브 강성 N·m/deg, 감쇠, 최대 힘 N·m
X_TO_Z = make_pose((0.0, 0.0, 0.0), (math.cos(-math.pi / 4), 0.0, math.sin(-math.pi / 4), 0.0))   # 관절 x 축을 위로


def rigid(matrix: np.ndarray) -> np.ndarray:
    """4x4 에서 크기(mm 메시의 0.001 배율)를 뺀 자세."""
    out = np.array(matrix, float)
    out[:3, :3] /= np.linalg.norm(out[:3, :3], axis=0)
    return out


class TwoToolClean(base_demo.CleanFloorDemo):
    """그리퍼·관절 명령은 물리 청소 데모 것을 쓰고, 도구는 에셋의 두 도구를 쓴다."""

    def __init__(self, diameter_m: float = 0.65, params=None, spill=None):
        """
        시뮬레이션을 멈추고 그리퍼와 도구 관절을 준비한다. start() 를 불러야 움직인다.

        diameter_m: 시험 누출 지름. spill: 있으면 begin_head_cleaning/end_cleaning 으로 실제 헤드 위치를 알린다.
        """
        import omni.timeline
        from pxr import Usd, UsdPhysics
        if not MIN_DIAMETER_M <= diameter_m <= MAX_DIAMETER_M:
            raise ValueError(f'누출 지름은 {MIN_DIAMETER_M}~{MAX_DIAMETER_M} m: {diameter_m}')
        omni.timeline.get_timeline_interface().stop()
        self.state, self.message = 'PREPARING', ''
        self.diameter_m, self.spill = diameter_m, spill
        self.motion = params if params is not None else plan_lib.TwoToolParams()
        self.tools = {tool.name: tool for tool in plan_lib.TOOL_ORDER}
        self.stage = usd.get_stage()
        root = self.stage.GetPrimAtPath(base_demo.ROBOT_ROOT)
        missing = [path for names in TOOL_PRIMS.values() for path in (names.handle, names.head, names.ball, names.lock)
                   if not self.stage.GetPrimAtPath(path).IsValid()]
        if not root.IsValid() or missing:
            raise RuntimeError(f'새 도구가 달린 ridgeback_m0609.usd 씬이 아닙니다. 없는 prim: {missing or "/ridgeback"}')
        self.joint_prims = arts.require_joints(root, [f'joint_{i}' for i in range(1, 7)], UsdPhysics.RevoluteJoint)
        infos = {name: arts.revolute_joint_info(prim) for name, prim in self.joint_prims.items()}
        self.arm_base_path, self.link6_path = infos['joint_1']['body0'], infos['joint_6']['body1']
        mount, self.base_path = self._mount(root)
        self.model = plan_lib.default_model(self.motion, mount)
        physical = base_demo.plan_lib
        self.params = physical.CleanParams(tool=physical.ToolGeometry(grip_block_m=plan_lib.WET_EXTRACTOR.grip_block_m))
        self.palm_path = self.link6_path                                # 잡는 점은 link_6 기준으로 잰다
        # 팀 에셋 파일은 그대로 두고 저장되지 않는 세션 레이어에만 쓴다
        self.edit = lambda: Usd.EditContext(self.stage, self.stage.GetSessionLayer())
        with self.edit():
            usd.remove_prim_if_exists(self.stage, ROOT)
            self._set_physics_rate()
            self._prepare_rg2()
        with self.edit():
            for name in TOOL_PRIMS:
                self._prepare_tool(name)
        self.plan, self.future, self.active = None, None, None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.t, self.settle, self.bad_sec, self.segment_index = 0.0, 0.0, 0.0, -1
        self.grip_closed_frac, self.held, self.failed, self.cleaning_on = 0.0, False, False, False
        self.align_m = np.zeros(3)               # 홈에 맞추려고 손을 옮긴 양 (base_link)
        self.cells, self.cell_xy = [], np.zeros((0, 2))
        self.loop = sim_loop.UpdateLoop(self._on_update, name='two_tool_clean')

    # ── 준비 ──
    def _prepare_rg2(self):
        """로봇에 달린 RG2 를 그대로 쓴다: 손가락 안쪽 면을 재고, 블록을 물 만큼만 드라이브 힘을 올린다."""
        from pxr import Usd, UsdGeom, UsdPhysics
        arm = self.link6_path.rsplit('/', 1)[0]
        self.finger_joint = self.stage.GetPrimAtPath(f'{arm}/joints/finger_joint')
        paths = [f'{arm}/{side}_inner_finger' for side in ('left', 'right')]
        if not self.finger_joint.IsValid() or not all(self.stage.GetPrimAtPath(path).IsValid() for path in paths):
            raise RuntimeError('로봇에 RG2 그리퍼(finger_joint, inner_finger)가 없습니다')
        link6 = np.linalg.inv(usd.world_transform(self.stage, self.link6_path))
        self.finger_faces = []
        for path in paths:
            points = []
            for prim in Usd.PrimRange(self.stage.GetPrimAtPath(path), Usd.TraverseInstanceProxies()):
                if prim.IsA(UsdGeom.Mesh):
                    local = np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), float)
                    world = usd.world_transform(self.stage, str(prim.GetPath()))
                    points.append((link6 @ world @ np.c_[local, np.ones(len(local))].T)[:3].T)
            points = np.vstack(points)
            inner = points[np.abs(points[:, 0]).argmin()]
            finger = rigid(usd.world_transform(self.stage, path))
            self.finger_faces.append((path, np.linalg.inv(finger) @ np.linalg.inv(link6) @ np.array([*inner, 1.0])))
        self.rg2_asset_drive = self._set_rg2_drive(RG2_DRIVE)
        UsdPhysics.DriveAPI(self.finger_joint, 'angular').GetTargetPositionAttr().Set(RG2_OPEN_DEG)

    def _set_rg2_drive(self, values: tuple) -> tuple:
        """RG2 드라이브 (강성, 감쇠, 최대 힘)를 바꾸고 전 값을 돌려준다."""
        from pxr import UsdPhysics
        drive = UsdPhysics.DriveAPI(self.finger_joint, 'angular')
        attrs = (drive.GetStiffnessAttr(), drive.GetDampingAttr(), drive.GetMaxForceAttr())
        before = tuple(attr.Get() for attr in attrs)
        for attr, value in zip(attrs, values):
            attr.Set(value)
        return before

    def _drive_fingers(self, closed: bool, dt: float):
        """RG2 를 close_sec 동안 여닫는다. 닫힌 목표는 블록보다 안쪽이라 정해진 힘으로 누르고 있게 된다."""
        from pxr import UsdPhysics
        step = dt / max(self.params.gripper.close_sec, 1e-3)
        self.grip_closed_frac = min(1.0, max(0.0, self.grip_closed_frac + (step if closed else -step)))
        target = RG2_OPEN_DEG + (RG2_CLOSED_DEG - RG2_OPEN_DEG) * self.grip_closed_frac
        UsdPhysics.DriveAPI(self.finger_joint, 'angular').GetTargetPositionAttr().Set(float(target))

    def _finger_gap_m(self) -> float:
        """두 손가락 안쪽 면 사이 거리 (link_6 의 x 방향) 실측."""
        link6 = np.linalg.inv(self._body_world(self.link6_path))
        left, right = ((link6 @ self._body_world(path) @ face)[0] for path, face in self.finger_faces)
        return float(abs(left - right))

    def _fit_grip_collider(self, name: str):
        """
        손잡이의 충돌 모양을 실제 치수의 상자(잡는 블록)와 원기둥(대)으로 바꾼다.

        에셋의 convexDecomposition 은 30 mm 블록을 39 mm 로 부풀려 손가락이 덜 닫힌다 (Isaac 에서 잰 값).
        """
        from pxr import UsdGeom, UsdPhysics
        tool, prims = self.tools[name], TOOL_PRIMS[name]
        mesh = self.stage.GetPrimAtPath(prims.handle)
        UsdPhysics.CollisionAPI(mesh).CreateCollisionEnabledAttr().Set(False)
        unit = 1.0 / MESH_UNIT_M
        block = prims.ball_local[:3] + np.array(tool.grip_from_ball_m) * unit
        size = np.array(tool.grip_block_m) * unit
        top = block[2] - size[2] / 2 - NECK_M * unit                    # 블록 밑 얇은 목은 비워 손가락 턱이 들어가게
        low = prims.ball_local[2] + 0.03 * unit
        shaft = (block[0], block[1], (top + low) / 2)
        for part, shape, center, dims in (('Block', 'cube', block, size),
                                          ('Shaft', 'cylinder', shaft, (SHAFT_RADIUS_M * unit, top - low))):
            box = usd.define_shape(self.stage, f'{prims.handle}/Grip{part}', shape, tuple(float(v) for v in dims),
                                   tuple(float(v) for v in center))
            UsdGeom.Imageable(box).MakeInvisible()
            phys.add_collision(box.GetPrim())

    def _prepare_tool(self, name: str):
        """도구를 거치 자세에 놓고, 볼 관절 제한·수평 유지·잠금 관절을 맞춘다."""
        from pxr import UsdPhysics
        tool, prims = self.tools[name], TOOL_PRIMS[name]
        base = rigid(usd.world_transform(self.stage, self.base_path))
        ball = UsdPhysics.SphericalJoint(self.stage.GetPrimAtPath(prims.ball))
        local = np.array([*ball.GetLocalPos0Attr().Get(), 1.0])
        handle = usd.world_transform(self.stage, prims.handle)
        wanted = base @ make_pose(tool.ball_rest_m)                   # 볼 위치, 손잡이는 차체와 나란히
        now = rigid(handle)
        now[:3, 3] = (handle @ local)[:3]
        moved = wanted @ np.linalg.inv(now)
        if np.linalg.norm(moved[:3, 3] + (moved[:3, :3] - np.eye(3)) @ now[:3, 3]) > 1e-4 or \
                np.abs(moved[:3, :3] - np.eye(3)).max() > 1e-4:
            root = self.stage.GetPrimAtPath(prims.root)
            usd.set_matrix_pose(root, moved @ usd.world_transform(self.stage, prims.root))
            print(f'[두 도구] {tool.label}: 거치대 자리로 {np.linalg.norm(wanted[:3, 3] - now[:3, 3]):.3f} m 옮김')
        ball.GetConeAngle0LimitAttr().Set(CONE_LIMIT_DEG)
        ball.GetConeAngle1LimitAttr().Set(CONE_LIMIT_DEG)
        # 헤드 강체의 부모에도 강체가 걸려 있으면 겹쳐서 PhysX 가 무시하거나 따로 움직인다 (대걸레)
        parent = self.stage.GetPrimAtPath(prims.head).GetParent()
        while parent.IsValid() and str(parent.GetPath()) != prims.root:
            if parent.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(parent).CreateRigidBodyEnabledAttr().Set(False)
            parent = parent.GetParent()
        handle_in_base = np.linalg.inv(base) @ rigid(usd.world_transform(self.stage, prims.handle))
        phys.create_fixed_joint(self.stage, prims.lock, self.base_path, prims.handle, handle_in_base)
        old = self.stage.GetPrimAtPath(prims.upright)
        if old.IsValid() and old.IsA(UsdPhysics.Joint):
            phys.set_joint_enabled(self.stage, prims.upright, False)
        prims.head_rest = np.linalg.inv(base) @ rigid(usd.world_transform(self.stage, prims.head))
        prims.ball_local = local
        self._make_upright(name, base)
        self._fit_grip_collider(name)

    def _make_upright(self, name: str, base: np.ndarray):
        """헤드를 월드 기준으로 수평하게 잡는 관절. base: 지금 차체 자세 (헤드 방향 0° 의 기준)."""
        from pxr import Gf, UsdPhysics
        prims = TOOL_PRIMS[name]
        joint = UsdPhysics.Joint.Define(self.stage, f'{ROOT}/{name}_Upright')
        joint.CreateBody1Rel().SetTargets([prims.head])               # body0 이 없으면 월드
        for attr, rot in ((joint.CreateLocalRot0Attr(), (base @ prims.head_rest)[:3, :3] @ X_TO_Z[:3, :3]),
                          (joint.CreateLocalRot1Attr(), X_TO_Z[:3, :3])):
            w, x, y, z = rot_to_quat_wxyz(rot)
            attr.Set(Gf.Quatf(float(w), Gf.Vec3f(float(x), float(y), float(z))))
        joint.CreateExcludeFromArticulationAttr(True)
        for axis in ('rotY', 'rotZ'):                                  # 앞뒤·좌우로 안 기운다 (관절 x 축 = 위)
            limit = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), axis)
            limit.CreateLowAttr(1.0)
            limit.CreateHighAttr(-1.0)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'rotX')     # 손잡이를 돌린 만큼 헤드도 따라 돈다
        drive.CreateTypeAttr('force')
        for create, value in zip((drive.CreateStiffnessAttr, drive.CreateDampingAttr, drive.CreateMaxForceAttr),
                                 YAW_DRIVE):
            create(value)
        drive.CreateTargetPositionAttr(0.0)
        prims.drive = drive

    def _lock_base(self, base_world: np.ndarray):
        """차체를 지금 자리에 고정한다 (팔을 뻗을 때 밀리지 않게)."""
        from pxr import Gf, UsdPhysics
        w, x, y, z = rot_to_quat_wxyz(base_world[:3, :3])
        joint = UsdPhysics.FixedJoint.Define(self.stage, f'{ROOT}/BaseLock')
        joint.CreateBody1Rel().SetTargets([self.base_path])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in base_world[:3, 3]]))
        joint.CreateLocalRot0Attr(Gf.Quatf(float(w), Gf.Vec3f(float(x), float(y), float(z))))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
        joint.CreateExcludeFromArticulationAttr(True)

    def _floor_under(self, base_world: np.ndarray, x_m: float, y_m: float) -> float:
        """누출을 놓을 곳의 바닥 높이 (base_link 기준). 바닥이 아닌 것이 있으면 RuntimeError."""
        from omni.physx import get_physx_scene_query_interface
        start = (base_world @ np.array([x_m, y_m, 0.3, 1.0]))[:3]
        hit = get_physx_scene_query_interface().raycast_closest(tuple(float(v) for v in start), (0.0, 0.0, -1.0), 2.0)
        if not hit.get('hit'):
            raise RuntimeError('로봇 앞에서 바닥을 찾지 못했습니다')
        floor = 0.3 - float(hit['distance'])
        if not EXPECTED_FLOOR_M[0] <= floor <= EXPECTED_FLOOR_M[1]:
            raise RuntimeError(f'로봇 앞 {x_m:.2f} m, 옆 {y_m:+.2f} m 에 물체가 있습니다 '
                               f'({hit.get("collision")}, 높이 {floor:.2f} m)')
        return floor

    def _make_leak(self, center_x: float) -> SimpleNamespace:
        """지름 diameter_m 누출 셀을 그리고, 측정 격자와 같은 형식으로 돌려준다 (프레임 = base_link)."""
        n = math.ceil(self.diameter_m / CELL_M) + 1
        edges = (np.arange(n + 1) - n / 2) * CELL_M
        centers = (edges[:-1] + edges[1:]) / 2
        wet = np.hypot(*np.meshgrid(centers, centers)) <= self.diameter_m / 2 - CELL_M / 4
        xy = []
        for row, col in zip(*np.nonzero(wet)):
            x, y = center_x + centers[col], centers[row]
            world = self.base_world @ np.array([x, y, self.motion.floor_z_m + 0.002, 1.0])
            prim = usd.define_shape(self.stage, f'{ROOT}/Leak/c_{row}_{col}', 'cylinder', (CELL_M * 0.62, 0.002),
                                    tuple(float(v) for v in world[:3]), base_demo.LEAK_COLOR)
            self.cells.append({'depth': base_demo.PUDDLE_DEPTH_M, 'prim': prim, 'shown': True})
            xy.append((x, y))
        self.cell_xy = np.array(xy)
        return SimpleNamespace(x_edges_m=center_x + edges, y_edges_m=edges, width=n, height=n,
                               data=wet.astype(int).ravel(), header=SimpleNamespace(frame_id='map'))

    def _start_planning(self):
        """로봇이 앉은 뒤: 차체 고정, 바닥 높이 재기, 누출 놓기, 다른 스레드에서 경로 계산."""
        self.base_world = self._body_world(self.base_path)
        distance = plan_lib.stand_distance_m(self.diameter_m, self.motion)
        with self.edit():
            self._lock_base(self.base_world)
            self.motion.floor_z_m = self._floor_under(self.base_world, distance, 0.0)
            reach = self.motion.far_x_m + TOOL_HALF_M                     # 도구가 지나갈 바깥쪽에 탱크·벽이 없는지
            for x, y in ((reach, 0.0), (reach, 0.3), (reach, -0.3),
                         (distance, self.diameter_m / 2 + TOOL_HALF_M), (distance, -self.diameter_m / 2 - TOOL_HALF_M)):
                self._floor_under(self.base_world, x, y)
            grid = self._make_leak(distance)
        box = [(distance - 1.0, -1.0, distance + 1.0, 1.0)]
        lanes = {name: plan_lib.up_down_lanes(grid, box, np.eye(4), tool, self.motion.area_margin_m)
                 for name, tool in self.tools.items()}
        start_q = [math.radians(float(self._target_deg(i))) for i in range(1, 7)]
        print(f'[두 도구] 누출 지름 {self.diameter_m:.2f} m, 중심은 로봇 앞 {distance:.2f} m, '
              f'바닥 {self.motion.floor_z_m:.3f} m. 경로 계산 중 (1~3분)')
        self.future = self.worker.submit(plan_lib.plan_two_tool_cleaning, self.model, self.motion, lanes, start_q)
        self.plan_deadline = time.monotonic() + PLAN_TIMEOUT_SEC
        self._set_state('PLANNING')

    def _target_deg(self, index: int) -> float:
        from pxr import UsdPhysics
        return UsdPhysics.DriveAPI(self.joint_prims[f'joint_{index}'], 'angular').GetTargetPositionAttr().Get() or 0.0

    # ── 지금 자세 ──
    def _handle_in_base(self, name: str) -> tuple:
        """(볼 위치, 손잡이 회전) 실측 (base_link). 볼은 손잡이에 붙은 점으로 잰다."""
        prims = TOOL_PRIMS[name]
        world = rigid(self._body_world(prims.handle))
        in_base = np.linalg.inv(self.base_world) @ world
        return (in_base @ np.array([*(prims.ball_local[:3] * MESH_UNIT_M), 1.0]))[:3], in_base[:3, :3]

    def _head_in_base(self, name: str) -> tuple:
        """(헤드 밑면 가운데 xyz, 거치 자세에서 돌아간 각 rad) 실측."""
        tool = self.tools[name]
        head = np.linalg.inv(self.base_world) @ rigid(self._body_world(TOOL_PRIMS[name].head))
        yaw = math.atan2(head[1, 0], head[0, 0])
        ball, _ = self._handle_in_base(name)
        offset = head[:3, :3] @ np.array([*tool.head_from_ball_xy_m, -tool.ball_height_m])
        return ball + offset, yaw

    def _block_offset_m(self) -> float:
        """손잡이 블록 가운데가 손바닥 기준 잡는 점에서 벗어난 거리."""
        ball, rot = self._handle_in_base(self.active)
        block = ball + rot @ np.array(self.tools[self.active].grip_from_ball_m)
        palm = np.linalg.inv(self.base_world) @ self._body_world(self.palm_path)
        tcp = palm @ np.array([0.0, 0.0, self.motion.tcp_offset_m, 1.0])
        return float(np.linalg.norm(block - tcp[:3]))

    # ── 실행 ──
    def start(self):
        """재생하고 매 프레임 갱신을 시작한다."""
        self._set_state('SETTLING')
        sim_loop.ensure_playing()
        self.loop.start()
        return self

    def stop(self):
        """멈춘다. 팔은 마지막 목표값에 머물고, 들고 있던 도구는 놓지 않는다."""
        self.loop.stop()
        self.worker.shutdown(wait=False, cancel_futures=True)
        self._end_spill()
        if self.state not in ('DONE', 'FAILED'):
            self._set_state('FAILED', '사용자가 멈춤')

    def _set_state(self, state: str, message: str = ''):
        self.state, self.message = state, message
        print(f'[두 도구] {state} {message}')

    def _fail(self, reason: str):
        """안전 정지: 팔은 지금 목표에 두고, 든 도구는 놓지 않는다."""
        self.failed = True
        self._set_state('FAILED', reason)
        self.stop()

    def _on_update(self, dt: float):
        if self.failed:
            return
        try:
            self._step(dt)
        except Exception as error:  # noqa: B902 - 어떤 오류든 팔을 멈추고 이유를 남긴다
            self._fail(str(error) if isinstance(error, RuntimeError) else f'{type(error).__name__}: {error}')

    def _step(self, dt: float):
        if self.state == 'SETTLING':
            self.settle += dt
            if self.settle >= SETTLE_SEC:
                self._start_planning()
            return
        if self.state == 'PLANNING':
            if self.future.done():
                self.plan, reports = self.future.result()
                self.hand_deg = {report['tool']: report['hand_deg'] for report in reports}
                for report in reports:
                    print(f"[두 도구] {report['tool']}: 줄 {len(report['lanes'])}개, "
                          f"최소 틈 {report['min_clearance_m'] * 1000:.0f} mm ({report['where']})")
                print(f'[두 도구] 전체 {self.plan.duration_sec:.0f}초')
                with self.edit():
                    self._before_motion()
                self._set_state('CLEANING')
            elif time.monotonic() > self.plan_deadline:
                raise RuntimeError('경로 계산이 제한 시간 안에 끝나지 않았습니다')
            return
        self.t += dt
        q, seg = self.plan.sample(self.t)
        with self.edit():
            index = next(i for i, s in enumerate(self.plan.segments) if s is seg)
            while self.segment_index < index:                            # 짧은 구간을 건너뛰어도 순서대로 처리한다
                self._leave(self.segment_index)
                self.segment_index += 1
                self._enter(self.segment_index)
            self._align_to_slot(seg, dt)
            self._send_joints(plan_lib.shift_hand(self.model, q, self.align_m) if self.align_m.any() else q)
            self._drive_fingers(seg.gripper_closed, dt)
            tip = self.plan.sample_tip(self.t)
            if tip is not None and seg.tool_attached:
                TOOL_PRIMS[seg.tool].drive.GetTargetPositionAttr().Set(math.degrees(tip[3]))
            self._watch_hand(q, dt, seg)
            if seg.cleaning:
                self._wipe(seg, tip, dt)
            elif self.cleaning_on:
                self._end_spill()
        if self.t >= self.plan.duration_sec:
            with self.edit():
                self._leave(self.segment_index)
                self._after_motion()
            left = sum(1 for cell in self.cells if cell['depth'] > 0)
            self._set_state('DONE', f'남은 누출 셀 {left}/{len(self.cells)}')
            self.loop.stop()
            self.worker.shutdown(wait=False)

    def _before_motion(self):
        """경로가 나온 뒤 팔이 움직이기 직전에 할 일."""

    def _after_motion(self):
        """두 도구를 모두 반납한 뒤 할 일."""

    def _align_to_slot(self, seg, dt: float):
        """홈 앞에 멈춘 동안 도구가 계획에서 어긋난 만큼 손을 옮긴다. 놓을 때까지 유지하고 손을 빼며 되돌린다."""
        if seg.name == plan_lib.ALIGN_STEP:
            ball, _ = self._handle_in_base(seg.tool)
            self.align_m = self.align_m + (self.plan.sample_tip(self.t)[:3] - ball) * min(ALIGN_GAIN * dt, 1.0)
            size = float(np.linalg.norm(self.align_m))
            self.align_m *= min(1.0, ALIGN_LIMIT_M / max(size, 1e-9))
        elif seg.name in ('손 빼기', '처음 자세로') and self.align_m.any():
            self.align_m *= max(1.0 - ALIGN_GAIN * dt, 0.0)
            if np.abs(self.align_m).max() < 1e-5:
                self.align_m = np.zeros(3)

    def _enter(self, index: int):
        seg = self.plan.segments[index]
        self.active = seg.tool
        print(f'[두 도구] t={self.t:6.1f}s  {self.tools[seg.tool].label}: {seg.name}')
        if seg.name == '놓기':
            self._return_tool(seg.tool)

    def _leave(self, index: int):
        if index < 0:
            return
        seg = self.plan.segments[index]
        if seg.name == plan_lib.ALIGN_STEP:
            print(f'[두 도구] 거치 홈에 맞춤: {np.round(self.align_m * 1000, 1).tolist()} mm')
        if seg.name == '잡기':
            self._take_tool(seg.tool)
        elif seg.name == '누르고 멈추기':
            center, _ = self._head_in_base(seg.tool)
            gap = center[2] - self.motion.floor_z_m
            print(f'[두 도구] 누른 뒤 헤드 밑면 높이 {gap * 1000:.1f} mm')
            if gap > HEAD_CONTACT_M:
                raise RuntimeError(f'헤드가 바닥에 닿지 않았습니다 ({gap * 1000:.0f} mm 위). press_depth_m 을 늘리세요')

    def _take_tool(self, name: str):
        """손가락이 블록을 물었는지 보고, 손과 묶은 뒤 거치대 잠금을 푼다 (묶기 전에 풀면 떨어진다)."""
        tool = self.tools[name]
        width = plan_lib.jaw_width_m(tool, self.hand_deg[name])          # 손을 돌려 잡으면 블록의 다른 폭을 문다
        self.params.tool.grip_block_m = (tool.grip_block_m[0], width, tool.grip_block_m[2])
        if not self._check_grip():
            raise RuntimeError(f'{self.tools[name].label} 손잡이를 쥐지 못했습니다')
        palm = rigid(self._body_world(self.palm_path))
        handle = rigid(self._body_world(TOOL_PRIMS[name].handle))
        phys.create_fixed_joint(self.stage, f'{ROOT}/{name}_Grip', self.palm_path, TOOL_PRIMS[name].handle,
                                np.linalg.inv(palm) @ handle)
        phys.set_joint_enabled(self.stage, TOOL_PRIMS[name].lock, False)
        self.held = True

    def _return_tool(self, name: str):
        """거치 자리에 왔는지 보고, 거치대에 잠근 뒤 손을 뗀다."""
        ball, _ = self._handle_in_base(name)
        error = float(np.linalg.norm(ball - np.array(self.tools[name].ball_rest_m)))
        if error > RETURN_ERROR_LIMIT_M:
            raise RuntimeError(f'{self.tools[name].label}가 거치 자리에서 {error * 1000:.0f} mm 벗어나 놓지 않았습니다')
        phys.set_joint_enabled(self.stage, TOOL_PRIMS[name].lock, True)
        phys.set_joint_enabled(self.stage, f'{ROOT}/{name}_Grip', False)
        self.held = False

    def _watch_hand(self, q, dt: float, seg):
        """손이 계획 위치를 따라오는지 본다. 걸려서 못 가면 밀어붙이지 않고 멈춘다."""
        palm = np.linalg.inv(self.base_world) @ self._body_world(self.palm_path)
        real = (palm @ np.array([0.0, 0.0, self.motion.tcp_offset_m, 1.0]))[:3]
        error = float(np.linalg.norm(real - self.model.fk(q)[:3, 3]))
        self.bad_sec = self.bad_sec + dt if error > HAND_ERROR_LIMIT_M else 0.0
        if self.bad_sec > HAND_ERROR_SEC:
            raise RuntimeError(f'손이 계획 위치에서 {error * 100:.0f} cm 벗어났습니다 ({seg.name})')

    def _wipe(self, seg, tip, dt: float):
        """실제 헤드 밑의 누출을 줄인다. 청소기는 얇은 막을 남기고, 대걸레는 막까지 닦는다."""
        tool = self.tools[seg.tool]
        center, yaw = self._head_in_base(seg.tool)
        turned = abs(math.degrees((yaw - tip[3] + math.pi) % (2 * math.pi) - math.pi))
        if seg.tool == 'wet_extractor' and turned > HEAD_YAW_LIMIT_DEG:
            raise RuntimeError(f'흡입 헤드가 계획 방향에서 {turned:.0f}° 돌아갔습니다')
        if center[2] - self.motion.floor_z_m > HEAD_CONTACT_M:
            self._end_spill()
            return
        rel = (self.cell_xy - center[:2]) @ np.array([[math.cos(yaw), -math.sin(yaw)],
                                                      [math.sin(yaw), math.cos(yaw)]])
        length, width = tool.head_size_m[:2]
        under = (np.abs(rel[:, 0]) <= length / 2) & (np.abs(rel[:, 1]) <= width / 2)
        floor = EXTRACTOR_LEAVES * base_demo.PUDDLE_DEPTH_M if seg.tool == 'wet_extractor' else 0.0
        for i in np.nonzero(under)[0]:
            cell = self.cells[i]
            if cell['depth'] > floor:
                cell['depth'] = max(floor, cell['depth'] - base_demo.SUCTION_RATE_MPS * dt)
                if cell['depth'] <= 0.0:
                    cell['prim'].MakeInvisible()
                elif cell['depth'] <= floor:
                    from pxr import Gf
                    cell['prim'].GetDisplayColorAttr().Set([Gf.Vec3f(0.55, 0.50, 0.42)])      # 얇게 남은 막
        if self.spill is not None:
            world = self.base_world @ np.array([*center, 1.0])
            base_yaw = math.atan2(self.base_world[1, 0], self.base_world[0, 0])
            leave = EXTRACTOR_LEAVES if seg.tool == 'wet_extractor' else 0.0
            head = (float(world[0]), float(world[1]), length, width, base_yaw + yaw, base_demo.SUCTION_RATE_MPS)
            try:
                self.spill.begin_head_cleaning(*head, leave_fraction=leave)
            except TypeError:
                # 남길 막을 모르는 누출(팀 에셋 spill_live 등)은 예전처럼 다 지운다
                self.spill.begin_head_cleaning(*head)
        self.cleaning_on = True

    def _end_spill(self):
        if self.spill is not None and self.cleaning_on:
            self.spill.end_cleaning()
        self.cleaning_on = False


class RequestedClean(TwoToolClean):
    """
    풀사이클용 (leak_clean_bridge.py 가 쓴다): 도구는 Play 전에 로봇에 달아 두고, 청소는 요청이 올 때마다 한다.

    쉬는 동안에는 헤드를 차체에 고정하고 월드 기준 관절은 없앤다 (있으면 차체가 움직이고 도는 것을 막는다).
    RG2 드라이브도 원래 값으로 돌려놓는다 (밸브 작업에 쓴다). 차체 고정은 부르는 쪽이 한다.
    """

    def __init__(self, params=None):
        """시뮬레이션을 멈추고 두 도구를 로봇의 거치대에 단다. 다시 재생하는 것은 부르는 쪽이 한다."""
        super().__init__(params=params)
        self.fail_reason, self.kept = '', 1.0
        with self.edit():
            self._rest(lambda path: rigid(usd.world_transform(self.stage, path)))
        self.state = 'IDLE'

    def _rest(self, pose):
        """쉬는 상태로. pose(경로): 강체의 지금 월드 자세 4x4."""
        base = pose(self.base_path)
        for name, prims in TOOL_PRIMS.items():
            usd.remove_prim_if_exists(self.stage, f'{ROOT}/{name}_Upright')
            phys.create_fixed_joint(self.stage, f'{ROOT}/{name}_HeadLock', self.base_path, prims.head,
                                    np.linalg.inv(base) @ pose(prims.head))
        self._set_rg2_drive(self.rg2_asset_drive)

    def _before_motion(self):
        self._drive_fingers(True, 1e-3)                                # 다음 프레임의 '벌림'이 새 값으로 전달되게
        self._set_rg2_drive(RG2_DRIVE)
        for name in TOOL_PRIMS:
            self._make_upright(name, self.base_world)
            phys.set_joint_enabled(self.stage, f'{ROOT}/{name}_HeadLock', False)

    def _after_motion(self):
        self._rest(lambda path: rigid(self._body_world(path)))

    def begin(self, grid, start_q, spill=None, tool_names=None):
        """
        요청 한 건을 시작한다. 재생 중이고 차체가 고정돼 있어야 한다. 바닥에 물체가 있으면 RuntimeError.

        grid: 닦을 격자 (base_link, plan_lib.wet_grid 결과), start_q: 지금 팔 관절 (rad 6개).
        tool_names: 쓸 도구 이름 (None 이면 두 도구 모두, 예: ('wet_extractor',) 또는 ('mop',)).
        """
        if self.held or self.state in ('PLANNING', 'CLEANING'):
            raise RuntimeError('앞 청소가 끝나지 않았습니다')
        self.spill, self.plan, self.active, self.fail_reason, self.kept = spill, None, None, '', 1.0
        self.t, self.bad_sec, self.segment_index = 0.0, 0.0, -1
        self.grip_closed_frac, self.failed, self.align_m = 0.0, False, np.zeros(3)
        self.base_world = self._body_world(self.base_path)
        chosen = tuple(self.tools[name] for name in (tool_names or self.tools))
        lanes = {tool.name: plan_lib.grid_lanes(grid, tool, self.motion) for tool in chosen}
        self.motion.floor_z_m = self._checked_floor(lanes)
        self.worker = ThreadPoolExecutor(max_workers=1)                # 멈춘 요청의 계산이 남아 있어도 기다리지 않는다
        self.future = self.worker.submit(self._plan, grid, np.asarray(start_q, float), chosen)
        self.plan_deadline = time.monotonic() + PLAN_TIMEOUT_SEC
        self._set_state('PLANNING')
        self.loop.start()

    def _checked_floor(self, lanes: dict) -> float:
        """두 도구의 헤드가 닿을 줄 양 끝이 모두 바닥인지 보고, 그 높이(base_link)의 가운데 값을 돌려준다."""
        heights = []
        for name, rows in lanes.items():
            half = self.tools[name].stroke_head_m()[0] / 2
            heights += [self._floor_under(self.base_world, x, y)
                        for y, near, far in rows for x in (near - half, far + half)]
        return float(np.median(heights))

    def _plan(self, grid, start_q, tools=None):
        """다른 스레드: 경로 계산. 손이 안 닿아 줄였으면 남은 자리는 다음 회차가 닦는다."""
        plan, reports, self.kept = plan_lib.plan_reachable(self.model, self.motion, grid, start_q, tools)
        return plan, reports

    def _fail(self, reason: str):
        self.fail_reason = self.fail_reason or reason                  # 처음 이유가 원인이다
        super()._fail(reason)

    def dock_confirmed(self) -> bool:
        """손이 비었고 두 도구가 모두 거치 자리에 있는지."""
        errors = [np.linalg.norm(self._handle_in_base(name)[0] - np.array(tool.ball_rest_m))
                  for name, tool in self.tools.items()]
        return not self.held and max(errors) <= RETURN_ERROR_LIMIT_M


def prepare() -> RequestedClean:
    """풀사이클 준비: 재생하기 전에 불러 두 도구를 로봇에 단다. leak_clean_bridge.py 가 이어서 쓴다."""
    import builtins
    previous = getattr(builtins, '_leak_cleaner', None)
    builtins._leak_cleaner = None
    if previous is not None:
        previous.stop()
    builtins._leak_cleaner = RequestedClean()
    return builtins._leak_cleaner


def start(diameter_m: float = 0.65, spill=None, params=None) -> TwoToolClean:
    """로봇 앞에 누출을 놓고 바로 청소를 시작한다."""
    return TwoToolClean(diameter_m, params, spill).start()
