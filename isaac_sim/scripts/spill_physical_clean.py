"""
M0609 액체 흡입기 바닥 청소 데모 (Isaac Sim 5.x Script Editor 에서 실행).

시나리오: 로봇 앞 바닥에 액체가 새어 고여 있다. AMR 은 유출 지점이 팔 바로 앞 청소 범위(base_link 기준 헤드 가운데
x 0.84~0.96, y ±0.20, 닦이는 곳 x 0.72~1.08, y ±0.235, 가운데 x 0.90)에 오도록 와서 멈춘 상태라고 본다
(베이스 이동은 이 데모 밖).
  1. 몸체 위 거치대(쟁반 + U자 걸이)에 흡입기가 헤드를 아래로 세워져 있다
  2. 그리퍼가 손잡이 블록 위에서 곧게 내려와 손가락을 닫아 쥔다 (실제 마찰, 최대 40 N). 쥐어졌는지 확인한다
  3. 들어 걸이에서 빼고, 세운 채로 몸체 위를 돌아 앞쪽 바깥으로 옮겨 바닥 1 cm 위까지 내린다
  4. 웅덩이를 좌우로 훑으며 흡입 (헤드 폭 0.24 m 가 앞뒤 방향, 지나간 자리의 액체가 줄어든다)
  5. 갈 때 경로를 거꾸로 밟아 거치대에 다시 세워 넣고 손가락을 벌린 뒤 처음 자세로 돌아간다

그리퍼 (데모가 만든다, plan_lib.GripperGeometry):
  - 평행 2지 그리퍼 (OnRobot RG2 규격: 최대 힘 40 N, 최대 벌림 110 mm). 에셋 손(Allegro·RG2)은 숨기고 충돌을 끈다
    (크기를 정확히 아는 그리퍼라야 TCP·쥐는 위치가 맞고, Allegro 손가락 16개 관절은 마찰 잡기가 불안정하다)
  - 손바닥 강체를 link_6 에 고정 관절로 붙이고, 손가락 두 개는 prismatic 관절 + 힘 제한(maxForce) 드라이브
  - 손가락 = 평평한 고무 패드 + 끝 안쪽 턱. 턱이 손잡이 블록 밑으로 들어가 들 때 블록이 턱에 얹힌다
    (쥐는 힘이 모자라도 빠지지 않는 모양 잡기. 무게 1.05 kg 은 마찰만으로도 쥐는 힘 약 13 N 이면 버틴다: μ 0.8, 안전율 2)

물리:
  - 흡입기·그리퍼는 질량 있는 강체이고 충돌이 있다 (바닥·로봇 몸체·거치대와 부딪힌다)
  - 무게중심을 부품별 질량으로 계산해 직접 넣는다 (헤드는 속 빈 플라스틱, 막대는 금속 관)
  - 물리 계산 PHYSICS_HZ(120) 회/초, 흡입기·손가락 위치 반복 SOLVER_POSITION_ITERS(32) 회
  - 안전: 쥔 뒤 손가락 사이가 블록 폭과 다르거나, 들고 가는 중 블록이 손에서 3 cm 넘게 벗어나면 경로를 멈춘다
  - GRASP_MODE = 'fixed' 로 바꾸면 쥔 순간 고정 관절로 묶는다 (물리 잡기 문제를 가려낼 때 비교용)

호스:
  - 빨아들인 액체는 몸체 안 탱크로 들어간다고 보고, 몸체 윗면 흡입구(짧은 관)까지만 그린다
  - 흡입구 ↔ 흡입기 막대 옆 연결구를 호스로 늘 이어 둔다. 몸체 안 릴이 거리에 맞춰 감고 푸므로
    (거리 × 1.12 + 8 cm) 길게 늘어져 휘둘리지 않는다
  - 매 프레임 팔 링크·그리퍼·흡입기·거치대 기둥을 캡슐로 보고 호스가 그 밖으로 지나가게 다시 그린다
    (물리 호스가 아니라서 이렇게 하지 않으면 팔을 통과한다). 몸체 윗면·바닥도 뚫지 않는다
  - 호스·흡입구는 보이기만 하는 모양이다 (충돌·질량 없음 → 잡기 물리에 영향 없음)

실행:
  1. Isaac Sim 에서 main_robot.usd 를 연다 (손이 Allegro 든 RG2 든 상관없다: 숨기고 데모 그리퍼를 단다)
  2. Script Editor:
        import sys, importlib
        sys.path.insert(0, '/이 파일이 있는 폴더')      # isaac_common/ 폴더도 같은 곳에 있어야 한다
        import clean_floor_plan, clean_floor_demo as d
        from isaac_common import usd_utils, physics_utils, sim_loop, transform_utils, articulation_utils
        for m in (transform_utils, usd_utils, physics_utils, articulation_utils, sim_loop, clean_floor_plan, d):
            importlib.reload(m)
        demo = d.start()            # 팀원 오염 에셋을 깐 씬이면 d.start(spill=spill)
     멈추기: demo.stop()
  ⚠ 시작할 때 재생 중이면 시뮬레이션을 멈췄다가 다시 재생한다 (새 강체·관절을 처음부터 넣으려고)
  ⚠ 데모가 만든 /World/CleanDemo, 숨긴 손, 물리 설정이 스테이지에 들어가므로 끝나고 Ctrl+S 로 저장하지 않는다

한계:
  - 팔은 계산한 관절 목표값을 보내는 개루프 제어 (실제 위치를 다시 읽어 고치지 않는다)
  - 베이스는 움직이지 않는다. 거치대·흡입구는 시작할 때 베이스 위치에 맞춰 월드에 놓는다 (베이스를 따라가지 않음)
  - ⚠ link_6 원점이 플랜지 면이라고 본다. 다르면 그리퍼가 그만큼 뜨거나 파고든다 (시작 때 TCP 출력)
  - ⚠ 에셋의 기존 2칸 홀더(dual_tool) 크기를 몰라 가정하고 거치대 자리를 골랐다. 시작할 때 실제 겹침을 확인해 출력한다
"""
import os
import sys

import numpy as np


def _add_isaac_scripts_to_path() -> None:
    """isaac_common 이 있는 isaac_sim/scripts 를 sys.path 에 넣는다 (Script Editor 는 __file__ 이 없을 수 있다)."""
    candidates = []
    try:
        candidates.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    candidates += [os.environ.get('ISAAC_SCRIPTS_DIR', ''), os.getcwd(),
                   '~/project3/A_2_Rokey/isaac_sim/scripts', '~/A_2_Rokey/isaac_sim/scripts',
                   '~/clean_demo_scripts', '~/clean_demo']
    for folder in (os.path.expanduser(c) for c in candidates if c):
        if os.path.isfile(os.path.join(folder, 'isaac_common', '__init__.py')):
            if folder not in sys.path:
                sys.path.insert(0, folder)
            return
    raise RuntimeError('isaac_common 폴더를 찾지 못했습니다. ISAAC_SCRIPTS_DIR 환경변수에 '
                       'isaac_sim/scripts 경로를 넣거나 sys.path 에 직접 추가하세요')


_add_isaac_scripts_to_path()

import spill_physical_plan as plan_lib  # noqa: E402,I100
from isaac_common import articulation_utils as arts, physics_utils as phys, sim_loop, usd_utils as usd  # noqa: E402,I100,E501
from isaac_common.grasp import GraspAttachment  # noqa: E402,I100

# ── 설정 ───────────────────────────────────────────────────
ROBOT_ROOT = '/ridgeback'                 # main_robot.usd 를 그대로 열면 이 경로
DEMO_ROOT = '/World/CleanDemo'
# 'physics': 손가락 드라이브 힘(최대 40 N)과 마찰·턱으로 실제로 쥔다
# 'fixed'  : 쥔 순간 손바닥과 흡입기를 고정 관절로 묶는다 (물리 잡기가 문제일 때 비교용)
GRASP_MODE = 'physics'
HIDE_ASSET_HAND = True                    # 에셋에 달린 손(Allegro·RG2)을 숨기고 충돌을 끈다 (데모 그리퍼와 겹치지 않게)
PHYSICS_HZ = 120                          # 물리 계산 횟수/초. 이보다 낮으면 올린다 (마찰 잡기가 안정적이도록)
SOLVER_POSITION_ITERS = 32                # 흡입기·손가락 강체의 위치 반복 횟수 (접촉이 떨리지 않게)
PAD_FRICTION = (1.0, 0.9)                 # 손가락 고무 패드 정지·운동 마찰
TOOL_FRICTION = (0.8, 0.7)                # 흡입기 (손잡이 블록 포함) 정지·운동 마찰
FINGER_STIFFNESS_N_PER_M = 5000.0         # 닫힌 목표가 블록 안쪽 15 mm → 75 N 이지만 maxForce(40 N) 에서 잘린다
FINGER_DAMPING_N_S_PER_M = 150.0
GRIP_WIDTH_TOL_M = (0.004, 0.006)         # 쥔 뒤 손가락 사이가 블록 폭 -4 mm ~ +6 mm 면 잡힘
GRIP_SLIP_LIMIT_M = 0.015                 # 들고 가는 중 블록이 손바닥 기준 계획 위치에서 이만큼 벗어나면 떨어뜨림
HOSE_SEGMENTS = 28                        # 호스를 그리는 원기둥 수 (많을수록 매끈, 매 프레임 갱신)
HOSE_MIN_SLACK = 0.9                      # 경로 최대 거리 / 호스 길이 가 이보다 크면 호스를 늘린다
HOSE_SMOOTH_SEC = 0.08                    # 호스 모양 시간 평활 (0 이면 끔)
OLD_HOLDER_NAMES = ('dual_tool', 'slot_liquid_vacuum')  # 에셋의 기존 홀더 prim 이름 (일부만 맞아도 된다)
PUDDLE_CENTER_M = (0.90, 0.0)             # base_link 기준 웅덩이 중심 (청소 범위 가운데)
PUDDLE_RADIUS_M = (0.15, 0.20)            # x, y 반지름 (닦이는 곳 x 0.72~1.08, y ±0.235 안)
PUDDLE_CELL_M = 0.03
PUDDLE_DEPTH_M = 0.002                    # 셀마다 액체 깊이
SUCTION_RATE_MPS = 0.004                  # 헤드 밑에서 초당 줄어드는 깊이 (팀원 spill 의 depth_rate 와 같은 뜻)
LEAK_COLOR = (0.30, 0.18, 0.07)
COLORS = {'body': (0.12, 0.45, 0.85), 'dark': (0.08, 0.08, 0.09), 'metal': (0.78, 0.80, 0.83),
          'grip': (0.15, 0.15, 0.17), 'hose': (0.10, 0.11, 0.13), 'holster': (0.55, 0.57, 0.60),
          'gripper': (0.85, 0.86, 0.88), 'pad': (0.12, 0.12, 0.13)}


class CleanFloorDemo:
    """스테이지에서 로봇 값을 읽어 경로를 만들고, 매 프레임 관절·그리퍼 목표값을 보낸다."""

    def __init__(self, spill=None, params=None):
        """시뮬레이션을 멈추고 팔 관절·베이스를 찾아 경로를 계산한 뒤 그리퍼·흡입기·거치대·웅덩이·호스를 만든다."""
        import omni.timeline
        from pxr import UsdPhysics
        # 그리퍼·흡입기 강체와 관절을 새로 넣으므로 멈춘 상태에서 만들고 Play 때 처음부터 물리에 들어가게 한다
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing():
            timeline.stop()
            print('[청소 데모] 시뮬레이션을 멈췄습니다 (그리퍼·흡입기를 새로 만든 뒤 다시 재생)')
        self.stage = usd.get_stage()
        root = self.stage.GetPrimAtPath(ROBOT_ROOT)
        if not root.IsValid():
            raise RuntimeError(f'{ROBOT_ROOT} 가 없습니다. main_robot.usd 를 열었는지, ROBOT_ROOT 를 확인하세요')
        if GRASP_MODE not in ('physics', 'fixed'):
            raise ValueError(f"GRASP_MODE 는 'physics' 나 'fixed': {GRASP_MODE}")
        self.spill = spill
        arm_names = [f'joint_{i}' for i in range(1, 7)]
        self.joint_prims = arts.require_joints(root, arm_names, UsdPhysics.RevoluteJoint)
        infos = {name: arts.revolute_joint_info(prim) for name, prim in self.joint_prims.items()}
        frames = {name: plan_lib.JointFrame(name, i['pos0'], i['rot0_wxyz'], i['pos1'], i['rot1_wxyz'],
                                            i['axis'], i['lower_deg'], i['upper_deg'])
                  for name, i in infos.items()}
        self.arm_base_path = infos['joint_1']['body0']
        self.link6_path = infos['joint_6']['body1']
        arm_bodies = {infos[name][key] for name in infos for key in ('body0', 'body1')} - {self.link6_path}
        self.params = params if params is not None else plan_lib.CleanParams()
        self.asset_hand_paths = self._find_asset_hand(arm_bodies)
        mount, self.base_path = self._mount(root)
        tcp = plan_lib.make_pose((0.0, 0.0, self.params.tcp_offset_m))
        self.model = plan_lib.ArmModel(mount, [frames[f'joint_{i}'] for i in range(1, 7)], tcp_pose=tcp)
        print(f'[청소 데모] 그리퍼 TCP: link_6 z {self.params.tcp_offset_m:.4f} m (데모 그리퍼 치수로 계산)')
        print('[청소 데모] 경로 계산 중 (10~30초)...')
        self.plan = plan_lib.plan_cleaning(self.model, self.params)
        print(f'[청소 데모] 경로 {len(self.plan.segments)}구간, {self.plan.duration_sec:.0f}초, '
              f'IK 최대 오차 {self.plan.worst_ik_error_m * 1000:.1f} mm')
        self._check_plan()
        self.base_world = usd.world_transform(self.stage, self.base_path)
        self.collected_m3 = 0.0
        self._set_physics_rate()
        self._check_old_holder(root)
        if HIDE_ASSET_HAND:
            self._hide_asset_hand()
        self._make_holster()
        self._make_gripper()
        self._make_tool()
        self._make_puddle()
        self._make_inlet()
        self._make_hose()
        self.t, self.segment_name, self.cleaning_on = 0.0, None, False
        self.grip_closed_frac, self.held, self.failed = 0.0, False, False
        self.loop = sim_loop.UpdateLoop(self._on_update, name='clean_floor_demo')

    # ── 준비 ──
    def _mount(self, root) -> tuple:
        """base_link → 팔 base_link 고정 관절. 반환: (팔 장착 변환 4x4, 베이스 링크 경로)."""
        prim = arts.find_fixed_joint_to(root, self.arm_base_path)
        if prim is None:
            raise RuntimeError(f'{self.arm_base_path} 를 베이스에 붙이는 FixedJoint 를 찾지 못했습니다')
        f = arts.joint_frames(prim)
        t0 = plan_lib.make_pose(f['pos0'], f['rot0_wxyz'])
        t1 = plan_lib.make_pose(f['pos1'], f['rot1_wxyz'])
        return t0 @ np.linalg.inv(t1), f['body0']

    def _find_asset_hand(self, arm_bodies: set) -> list:
        """에셋에서 link_6 에 관절로 이어진 손 강체 경로들 (link_6 은 뺀다). 손 이름과 상관없이 찾는다."""
        from pxr import UsdPhysics
        pairs = []
        for prim in usd.iter_descendants(self.stage.GetPrimAtPath(ROBOT_ROOT)):
            if prim.IsA(UsdPhysics.Joint):
                body0, body1 = arts.joint_bodies(prim)
                if body0 and body1:
                    pairs.append((body0, body1))
        hand = plan_lib.connected_bodies(pairs, self.link6_path, arm_bodies) - {self.link6_path}
        print(f'[청소 데모] 에셋 손 강체 {len(hand)}개: {sorted(b.rsplit("/", 1)[-1] for b in hand)}')
        return sorted(hand)

    def _hide_asset_hand(self):
        """에셋 손을 숨기고 충돌을 끈다 (관절·질량은 그대로: 팔 관절 구조를 바꾸지 않으려고 지우지 않는다)."""
        from pxr import UsdGeom, UsdPhysics
        count = 0
        for path in self.asset_hand_paths:
            prim = self.stage.GetPrimAtPath(path)
            UsdGeom.Imageable(prim).MakeInvisible()
            for child in usd.iter_descendants(prim):
                if child.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
                    count += 1
        print(f'[청소 데모] 에셋 손 숨김, 충돌 {count}개 끔 (HIDE_ASSET_HAND)')

    def _set_physics_rate(self):
        """물리 계산 횟수를 PHYSICS_HZ 이상으로 (마찰로 쥔 물체가 떨리거나 미끄러지지 않게)."""
        from pxr import PhysxSchema, UsdPhysics
        for prim in self.stage.Traverse():
            if prim.IsA(UsdPhysics.Scene):
                api = PhysxSchema.PhysxSceneAPI.Apply(prim)
                attr = api.GetTimeStepsPerSecondAttr()
                now = attr.Get() if attr and attr.HasAuthoredValue() else 60
                if now < PHYSICS_HZ:
                    api.CreateTimeStepsPerSecondAttr(PHYSICS_HZ)
                    print(f'[청소 데모] 물리 {now} → {PHYSICS_HZ} 회/초 ({prim.GetPath()})')
                return
        print('[청소 데모] ⚠ PhysicsScene 이 없어 물리 계산 횟수를 못 바꿨습니다 (Play 때 기본값으로 생성됨)')

    def _part(self, path, shape, size, center, color, collide=True, rotate_xyz_deg=None):
        """도형 하나 (cube: size=(x,y,z), cylinder: size=(반지름, 높이), sphere: size=(반지름,))."""
        geom = usd.define_shape(self.stage, path, shape, size, center, color, rotate_xyz_deg=rotate_xyz_deg)
        if collide:
            phys.add_collision(geom.GetPrim())
        return geom

    def _rigid(self, prim, mass_kg: float, material=None, com=None):
        """강체 + 질량 (+ 무게중심) + 물리 재질 + 위치 반복 횟수."""
        from pxr import Gf, PhysxSchema, UsdPhysics
        phys.make_rigid_body(prim, mass_kg)
        if com is not None:
            UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
        if material is not None:
            phys.bind_physics_material(prim, material)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSolverPositionIterationCountAttr(SOLVER_POSITION_ITERS)

    def _make_gripper(self):
        """
        link_6 에 다는 평행 2지 그리퍼 (plan_lib.GripperGeometry, RG2 규격).

        손바닥 강체를 link_6 플랜지에 고정 관절로 붙이고, 손가락 두 개를 x 방향 prismatic 관절 + 힘 제한 드라이브로
        단다 (articulation 밖 관절). 손가락 = 평평한 패드 + 끝 안쪽 턱. 손가락 관절 값 = 안쪽 면의 x 위치.
        ⚠ link_6 원점이 플랜지 면이라고 본다 (RG2 TCP 0.15 m 도 같은 기준). 다르면 그리퍼가 그만큼 뜨거나 파고든다
        """
        from pxr import Gf, UsdGeom, UsdPhysics
        g = self.params.gripper
        root = f'{DEMO_ROOT}/Gripper'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        link6_world = usd.world_transform(self.stage, self.link6_path)
        pad_mat = phys.make_physics_material(self.stage, f'{DEMO_ROOT}/PadMaterial', *PAD_FRICTION, restitution=0.0)
        px, py, pz = g.palm_size_m
        palm = UsdGeom.Xform.Define(self.stage, f'{root}/Palm').GetPrim()
        usd.set_matrix_pose(palm, link6_world)
        self._part(f'{root}/Palm/Body', 'cube', (px, py, pz), (0, 0, pz / 2), COLORS['gripper'])
        self._rigid(palm, g.palm_mass_kg)
        phys.create_fixed_joint(self.stage, f'{root}/MountJoint', self.link6_path, str(palm.GetPath()), np.eye(4))
        thick, width, length = g.finger_m
        lip_x, lip_h = g.lip_m
        half_open = g.open_m / 2
        self.finger_prims, self.finger_joints = [], []
        for name, side in (('FingerL', 1.0), ('FingerR', -1.0)):
            finger = UsdGeom.Xform.Define(self.stage, f'{root}/{name}').GetPrim()
            usd.set_matrix_pose(finger, link6_world @ plan_lib.make_pose((side * half_open, 0.0, pz)))
            self._part(f'{root}/{name}/Pad', 'cube', (thick, width, length), (side * thick / 2, 0, length / 2),
                       COLORS['pad'])
            self._part(f'{root}/{name}/Lip', 'cube', (lip_x, width, lip_h), (-side * lip_x / 2, 0, length - lip_h / 2),
                       COLORS['pad'])
            self._rigid(finger, g.finger_mass_kg, pad_mat)
            joint = UsdPhysics.PrismaticJoint.Define(self.stage, f'{root}/{name}Joint')
            joint.CreateAxisAttr('X')
            joint.CreateBody0Rel().SetTargets([str(palm.GetPath())])
            joint.CreateBody1Rel().SetTargets([str(finger.GetPath())])
            joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(pz)))
            joint.CreateLocalRot0Attr(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            joint.CreateLocalRot1Attr(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
            limits = sorted((0.0, side * g.stroke_m / 2))
            joint.CreateLowerLimitAttr(float(limits[0]))
            joint.CreateUpperLimitAttr(float(limits[1]))
            joint.CreateExcludeFromArticulationAttr(True)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'linear')
            drive.CreateTypeAttr('force')
            drive.CreateStiffnessAttr(FINGER_STIFFNESS_N_PER_M)
            drive.CreateDampingAttr(FINGER_DAMPING_N_S_PER_M)
            drive.CreateMaxForceAttr(float(g.grip_force_n))
            drive.CreateTargetPositionAttr(float(side * half_open))
            self.finger_prims.append(finger)
            self.finger_joints.append((joint.GetPrim(), side))
        self.palm_path = str(palm.GetPath())
        self.gripper_paths = [self.palm_path] + [str(f.GetPath()) for f in self.finger_prims]
        # 그리퍼와 link_6·숨긴 손은 서로 부딪히지 않게 (붙어 있는 몸)
        for path in self.gripper_paths:
            phys.filter_collisions(self.stage.GetPrimAtPath(path), [self.link6_path] + self.asset_hand_paths)
        print(f'[청소 데모] 그리퍼: 최대 힘 {g.grip_force_n:.0f} N, 벌림 {g.open_m * 1000:.0f} mm '
              f'(최대 {g.stroke_m * 1000:.0f}), 잡기 방식 {GRASP_MODE}')

    def _make_tool(self):
        """
        습식 청소기 흡입 툴 (부품 모양·충돌 여부는 plan_lib.ToolGeometry.parts 그대로).

        도구 프레임: 원점 = 바닥 헤드 밑면 가운데, z = 막대 위쪽, x = 헤드 폭. 위 끝 손잡이 블록을 그리퍼가 쥔다.
        """
        from pxr import UsdGeom
        g = self.params.tool
        path = f'{DEMO_ROOT}/LiquidVacuum'
        usd.remove_prim_if_exists(self.stage, path)
        tool = UsdGeom.Xform.Define(self.stage, path)
        for name, shape, size, center, rot, collide, color in g.parts():
            self._part(f'{path}/{name}', shape, size, center, COLORS[color], collide=collide, rotate_xyz_deg=rot)
        prim = tool.GetPrim()
        material = phys.make_physics_material(self.stage, f'{DEMO_ROOT}/ToolMaterial', *TOOL_FRICTION, restitution=0.0)
        # 무게중심을 직접 넣는다 (부품별 질량으로 계산한 값. 안 넣으면 PhysX 가 부피로 계산해 헤드 쪽으로 쏠린다)
        self._rigid(prim, g.mass_kg, material, com=(0.0, 0.0, g.center_of_mass_m))
        self.tool_path = str(prim.GetPath())
        self.grasp = GraspAttachment(self.stage, f'{DEMO_ROOT}/GraspJoint', self.palm_path, self.tool_path)
        print(f'[청소 데모] 흡입기: {g.mass_kg:.2f} kg, 무게중심 {g.center_of_mass_m:.3f} m · '
              f'손잡이 블록 {g.grasp_m:.3f} m 높이, 길이 {g.length_m:.3f} m')
        self.tool_op = usd.set_matrix_pose(prim, self.base_world @ self.plan.tool_rest)

    def _make_holster(self):
        """몸체 위 흡입기 거치대 (쟁반 + U자 걸이 기둥). 고정 충돌체 (강체 아님)."""
        from pxr import UsdGeom
        root = f'{DEMO_ROOT}/Holster'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        for name, size, pose in plan_lib.holster_parts(self.params):
            geom = usd.define_shape(self.stage, f'{root}/{name}', 'cube', (1.0, 1.0, 1.0),
                                    color_rgb=COLORS['holster'])
            usd.set_matrix_pose(geom.GetPrim(), self.base_world @ pose @ np.diag([*size, 1.0]))
            phys.add_collision(geom.GetPrim())

    def _check_old_holder(self, robot_root):
        """에셋의 기존 2칸 홀더가 새 거치대와 겹치는지 실제 크기로 확인해 출력한다 (못 찾으면 그렇다고만)."""
        from pxr import Usd, UsdGeom
        prims = [prim for prim in usd.iter_descendants(robot_root)
                 if any(key in prim.GetName() for key in OLD_HOLDER_NAMES)]
        if not prims:
            print(f'[청소 데모] 기존 홀더({OLD_HOLDER_NAMES})를 찾지 못해 겹침 확인을 건너뜁니다')
            return
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        to_base = np.linalg.inv(self.base_world)
        corners = []
        for prim in prims:
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if box.IsEmpty():
                continue
            lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
            for corner in np.array(np.meshgrid(*zip(lo, hi))).T.reshape(-1, 3):
                corners.append((to_base @ np.append(corner, 1.0))[:2])
        if not corners:
            return
        old_lo, old_hi = np.min(corners, axis=0), np.max(corners, axis=0)
        new_lo, new_hi = (np.array(v) for v in plan_lib.holster_footprint_xy(self.params))
        gap = float(np.max(np.concatenate([new_lo - old_hi, old_lo - new_hi])))
        where = f'기존 홀더 x {old_lo[0]:.2f}~{old_hi[0]:.2f}, y {old_lo[1]:.2f}~{old_hi[1]:.2f} m'
        if gap < 0.0:
            print(f'[청소 데모] ⚠ 새 거치대가 기존 홀더와 {-gap * 1000:.0f} mm 겹칩니다 ({where}). '
                  'CleanParams.holster.center_xy_m 을 옮기세요')
        else:
            print(f'[청소 데모] 새 거치대 ↔ 기존 홀더 간격 {gap * 1000:.0f} mm ({where})')

    def _make_puddle(self):
        """로봇 앞 바닥의 웅덩이 (작은 셀 여러 개, 헤드가 지나가면 줄어든다). 충돌 없음."""
        from pxr import UsdGeom
        root = f'{DEMO_ROOT}/Puddle'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        cx, cy = PUDDLE_CENTER_M
        rx, ry = PUDDLE_RADIUS_M
        floor_z = self.params.floor_z_m + 0.0015
        self.cells, xy = [], []
        for i, x in enumerate(np.arange(cx - rx, cx + rx + 1e-6, PUDDLE_CELL_M)):
            for k, y in enumerate(np.arange(cy - ry, cy + ry + 1e-6, PUDDLE_CELL_M)):
                if ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2 > 1.0:
                    continue
                world = self.base_world @ np.array([x, y, floor_z, 1.0])
                cell = usd.define_shape(self.stage, f'{root}/c_{i}_{k}', 'cylinder',
                                        (PUDDLE_CELL_M * 0.62, 0.002), tuple(world[:3]), LEAK_COLOR)
                self.cells.append({'depth': PUDDLE_DEPTH_M, 'prim': cell})
                xy.append((x, y))
        self.cell_xy = np.array(xy)
        print(f'[청소 데모] 바닥 웅덩이 셀 {len(self.cells)}개 (base_link 기준 중심 {PUDDLE_CENTER_M} m)')

    # ── 경로 확인·흡입구·호스 ──
    def _check_plan(self):
        """경로 전체에서 흡입기 기울기, 몸체·거치대 충돌, 호스 길이·팔과의 간격을 확인해 출력한다."""
        p = self.params
        gap = plan_lib.clearance_report(self.model, self.plan, p)
        print(f"[청소 데모] 흡입기 최대 기울기 {gap['max_tilt_deg']:.2f}°, 몸체 윗면 간격 "
              f"{gap['deck_clearance_m'] * 1000:.0f} mm ({gap['deck_where']}), 바닥 간격 "
              f"{gap['floor_clearance_m'] * 1000:.0f} mm ({gap['floor_where']})")
        if gap['holster_penetration_m'] > 0.0:
            print(f"[청소 데모] ⚠ 거치대에 {gap['holster_penetration_m'] * 1000:.0f} mm 파고듭니다 "
                  f"({gap['holster_where']})")
        hose = plan_lib.hose_report(self.model, self.plan, p, samples=150)
        if hose['tautness'] > HOSE_MIN_SLACK:
            # 호스가 팽팽해지면 끊긴 것처럼 보이므로 경로에 맞춰 늘린다
            p.hose_length_m = hose['max_distance_m'] / HOSE_MIN_SLACK
            print(f"[청소 데모] ⚠ 호스가 모자라 {p.hose_length_m:.2f} m 로 늘렸습니다 "
                  f"(최대 거리 {hose['max_distance_m']:.2f} m, {hose['where']})")
        low, high = hose['paid_out_m']
        print(f"[청소 데모] 호스 {p.hose_length_m:.2f} m 중 {low:.2f}~{high:.2f} m 풀림, "
              f"팔·그리퍼·흡입기·거치대와 최소 간격 {hose['min_clearance_m'] * 1000:.0f} mm "
              f"({hose['clearance_where']})")
        if hose['min_clearance_m'] < 0.0:
            print('[청소 데모] ⚠ 호스가 팔 근처를 지나갑니다. CleanParams.inlet_xy_m 이나 tool.hose_cuff_axis 를 바꾸세요')

    def _make_inlet(self):
        """몸체 윗면 흡입구 (몸체 안 탱크로 이어지는 짧은 관 + 받침 고리). 보이기만 한다."""
        from pxr import UsdGeom
        p = self.params
        root = f'{DEMO_ROOT}/DeckInlet'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        radius, height = p.inlet_m
        x, y = p.inlet_xy_m
        for name, size, z, color in (('Flange', (radius * 1.8, 0.008), p.deck_top_m + 0.004, COLORS['dark']),
                                     ('Pipe', (radius, height), p.deck_top_m + height / 2, COLORS['body'])):
            world = self.base_world @ np.array([x, y, z, 1.0])
            usd.define_shape(self.stage, f'{root}/{name}', 'cylinder', size, tuple(world[:3]), color)

    def _make_hose(self):
        """호스: 원기둥 HOSE_SEGMENTS 개 + 이음새 구. 위치는 매 프레임 _update_hose 가 정한다."""
        from pxr import UsdGeom
        root = f'{DEMO_ROOT}/Hose'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        r = self.params.hose_radius_m
        self.hose_segments, self.hose_joints, self.hose_warned = [], [], False
        self.hose_shape = None
        for i in range(HOSE_SEGMENTS):
            geom = usd.define_shape(self.stage, f'{root}/s_{i:02d}', 'cylinder', (r, 1.0), color_rgb=COLORS['hose'])
            self.hose_segments.append(usd.set_matrix_pose(geom.GetPrim(), np.eye(4)))
        for i in range(HOSE_SEGMENTS - 1):
            geom = usd.define_shape(self.stage, f'{root}/j_{i:02d}', 'sphere', (r,), color_rgb=COLORS['hose'])
            self.hose_joints.append(usd.set_matrix_pose(geom.GetPrim(), np.eye(4)))
        self._update_hose(self.plan.segments[0].q[0], self.plan.tool_rest, 0.0)

    def _update_hose(self, q, tool: np.ndarray, dt: float):
        """몸체 흡입구 → 흡입기 연결구 끝까지 호스를 다시 그린다 (지금 흡입기 자세, 팔·그리퍼·거치대를 피해서)."""
        p = self.params
        inlet, inlet_dir, port, port_dir = plan_lib.hose_ends(p, tool)
        obstacles = plan_lib.hose_obstacles(self.model, q, tool, p)
        points, _ = plan_lib.hose_points(inlet, inlet_dir, port, port_dir, plan_lib.hose_paid_out_m(inlet, port, p),
                                         HOSE_SEGMENTS, p, obstacles)
        points = plan_lib.smooth_hose(self.hose_shape, points, dt, HOSE_SMOOTH_SEC, p, obstacles)
        self.hose_shape = points
        tautness = float(np.linalg.norm(port - inlet)) / p.hose_length_m
        if tautness > 1.0 and not self.hose_warned:
            self.hose_warned = True
            print(f'[청소 데모] ⚠ 호스가 팽팽합니다 (거리/길이 {tautness:.2f}). 호스 길이나 흡입구 위치를 확인하세요')
        for op, a, b in zip(self.hose_segments, points[:-1], points[1:]):
            op.Set(usd.numpy_to_gf_matrix(self.base_world @ plan_lib.segment_matrix(a, b)))
        for op, point in zip(self.hose_joints, points[1:-1]):
            op.Set(usd.numpy_to_gf_matrix(self.base_world @ plan_lib.make_pose(point)))

    # ── 그리퍼·잡기 ──
    def _body_world(self, path: str) -> np.ndarray:
        """강체의 지금 월드 자세. 물리 실행 중엔 PhysX 에서 읽는다 (USD 값은 갱신이 안 될 수 있다)."""
        try:
            from omni.physx import get_physx_interface
            pose = get_physx_interface().get_rigidbody_transformation(path)
            if pose and pose.get('ret_val'):
                x, y, z, w = pose['rotation']
                return plan_lib.make_pose(tuple(pose['position']), (w, x, y, z))
        except (ImportError, AttributeError, KeyError, TypeError) as error:
            if not getattr(self, '_physx_read_warned', False):
                self._physx_read_warned = True
                print(f'[청소 데모] ⚠ PhysX 에서 자세를 못 읽어 USD 값을 씁니다: {error}')
        return usd.world_transform(self.stage, path)

    def _tool_in_base(self) -> np.ndarray:
        """흡입기의 지금 자세 (base_link)."""
        return np.linalg.inv(self.base_world) @ self._body_world(self.tool_path)

    def _drive_fingers(self, closed: bool, dt: float):
        """손가락 목표를 close_sec 동안 벌림 ↔ 가운데(0) 로 옮긴다. 닫힌 목표는 블록 안쪽이라 maxForce 로 누른다."""
        from pxr import UsdPhysics
        g = self.params.gripper
        step = dt / max(g.close_sec, 1e-3)
        frac = self.grip_closed_frac + (step if closed else -step)
        self.grip_closed_frac = min(1.0, max(0.0, frac))
        half = g.open_m / 2 * (1.0 - self.grip_closed_frac)
        for prim, side in self.finger_joints:
            UsdPhysics.DriveAPI(prim, 'linear').GetTargetPositionAttr().Set(float(side * half))

    def _finger_gap_m(self) -> float:
        """두 손가락 안쪽 면 사이 거리 (손바닥 x 방향)."""
        palm = self._body_world(self.palm_path)
        xs = [(np.linalg.inv(palm) @ self._body_world(str(f.GetPath())))[0, 3] for f in self.finger_prims]
        return float(xs[0] - xs[1])

    def _block_offset_m(self) -> float:
        """손잡이 블록 가운데가 손바닥 기준 계획 위치(TCP)에서 벗어난 거리."""
        palm = self._body_world(self.palm_path)
        tool = self._body_world(self.tool_path)
        block = tool @ np.array([0.0, 0.0, self.params.tool.grasp_m, 1.0])
        tcp = palm @ np.array([0.0, 0.0, self.params.tcp_offset_m, 1.0])
        return float(np.linalg.norm(block[:3] - tcp[:3]))

    def _check_grip(self) -> bool:
        """쥔 뒤 손가락 사이가 블록 폭과 맞는지 (안 쥐어졌거나 엉뚱한 곳을 쥐었으면 False)."""
        gap = self._finger_gap_m()
        block = self.params.tool.grip_block_m[1]
        low, high = block - GRIP_WIDTH_TOL_M[0], block + GRIP_WIDTH_TOL_M[1]
        offset = self._block_offset_m()
        ok = low <= gap <= high and offset < GRIP_SLIP_LIMIT_M
        print(f'[청소 데모] 쥐기 확인: 손가락 사이 {gap * 1000:.1f} mm (블록 {block * 1000:.0f} mm), '
              f'블록 위치 차이 {offset * 1000:.1f} mm → {"잡힘" if ok else "실패"}')
        return ok

    def _fail(self, reason: str):
        """안전 정지: 경로를 멈추고 팔은 지금 목표에 둔다. 그리퍼는 그대로 쥔다 (흡입기를 떨어뜨리지 않게)."""
        self.failed = True
        print(f'[청소 데모] ✖ {reason} → 경로를 멈춥니다 (팔·그리퍼는 지금 목표 유지). demo.stop() 후 원인을 확인하세요')
        self.loop.stop()
        self._cleaning(False, None)

    # ── 실행 ──
    def start(self):
        """Play 를 누르고 매 프레임 갱신을 시작한다."""
        sim_loop.ensure_playing()
        self.loop.start()
        print('[청소 데모] 시작')
        return self

    def stop(self):
        """갱신을 멈춘다 (팔은 마지막 목표값에 머문다)."""
        self.loop.stop()
        self._cleaning(False, None)
        print('[청소 데모] 멈춤')

    def _on_update(self, dt: float):
        # 일시정지 중에는 UpdateLoop 가 부르지 않으므로 경로 시간도 멈춘다
        if self.failed:
            return
        self.t += dt
        q, seg = self.plan.sample(self.t)
        if seg.name != self.segment_name:
            finished = self.segment_name
            self.segment_name = seg.name
            print(f'[청소 데모] t={self.t:5.1f}s  {seg.name}')
            if finished == '잡기':
                self._on_grasped()
            elif finished == '놓기':
                self._on_released()
            if self.failed:
                return
        self._send_joints(q)
        self._drive_fingers(seg.gripper_closed, dt)
        if self.held and GRASP_MODE == 'physics' and self._block_offset_m() > GRIP_SLIP_LIMIT_M * 2:
            self._fail(f'흡입기가 그리퍼에서 빠졌습니다 ({seg.name})')
            return
        tool = self._tool_in_base()
        self._update_hose(q, tool, dt)
        self._cleaning(seg.cleaning, tool)
        if seg.cleaning:
            self._suck(tool, dt)
        if self.t >= self.plan.duration_sec:
            left = sum(1 for c in self.cells if c['depth'] > 0)
            print(f'[청소 데모] 끝. 남은 웅덩이 셀 {left}/{len(self.cells)}, '
                  f'빨아들인 액체 {self.collected_m3 * 1e3:.3f} L (몸체 안 탱크로)')
            self.stop()

    def _on_grasped(self):
        """'잡기' 가 끝난 순간: 물리 잡기면 쥐어졌는지 확인, 고정 관절 모드면 묶는다."""
        if GRASP_MODE == 'fixed':
            self.grasp.attach(self._body_world(self.palm_path), self._body_world(self.tool_path))
            print('[청소 데모] 흡입기 잡음 (고정 관절 모드)')
        elif not self._check_grip():
            self._fail('흡입기를 쥐지 못했습니다')
            return
        self.held = True

    def _on_released(self):
        """'놓기' 가 끝난 순간 (손가락은 이미 벌어짐)."""
        self.held = False
        if GRASP_MODE == 'fixed':
            self.grasp.release()
        print('[청소 데모] 흡입기 놓음')

    def _send_joints(self, q):
        for i, angle in enumerate(q):
            phys.set_revolute_target_rad(self.joint_prims[f'joint_{i + 1}'], angle)

    def _suck(self, tool_in_base: np.ndarray, dt: float):
        """헤드 밑면 아래 셀의 깊이를 줄이고, 0 이 되면 숨긴다."""
        under = plan_lib.head_covers(tool_in_base, self.cell_xy, self.params.tool)
        for idx in np.nonzero(under)[0]:
            cell = self.cells[idx]
            if cell['depth'] > 0:
                removed = min(cell['depth'], SUCTION_RATE_MPS * dt)
                cell['depth'] -= removed
                self.collected_m3 += removed * PUDDLE_CELL_M ** 2
                if cell['depth'] <= 0:
                    cell['prim'].MakeInvisible()

    def _cleaning(self, on: bool, tool_in_base):
        """실제 헤드 밑면의 월드 위치와 방향을 오염 모델에 전달한다."""
        if self.spill is None:
            return
        if on:
            world = self.base_world @ tool_in_base
            length, width = self.params.tool.head_size_m[:2]
            yaw = float(np.arctan2(world[1, 0], world[0, 0]))
            self.spill.begin_head_cleaning(float(world[0, 3]), float(world[1, 3]),
                                           length, width, yaw, SUCTION_RATE_MPS)
        elif self.cleaning_on:
            self.spill.end_cleaning()
        self.cleaning_on = on


def start(spill=None) -> CleanFloorDemo:
    """Script Editor 에서 demo = start() 로 시작하고 demo.stop() 으로 멈춘다."""
    return CleanFloorDemo(spill).start()
