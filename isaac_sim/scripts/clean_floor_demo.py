"""
M0609 액체 흡입기 바닥 청소 데모 (Isaac Sim 5.x Script Editor 에서 실행).

시나리오: 로봇 앞 바닥에 액체가 새어 고여 있다. AMR 은 유출 지점이 팔 바로 앞 청소 범위(base_link 기준 헤드 가운데
x 0.84~0.96, y ±0.20, 닦이는 곳 x 0.72~1.08, y ±0.235, 가운데 x 0.90)에 오도록 와서 멈춘 상태라고 본다
(베이스 이동은 이 데모 밖).
  1. 몸체 뒤 왼쪽 거치대(쟁반 + U자 걸이)에 흡입기가 헤드를 아래로 세워져 있다
  2. 팔이 뒤쪽(-x)으로 다가가 막대 위쪽 손잡이를 잡고(손잡이 아래 받침 턱이 손가락에 걸림), 들어 걸이에서 뺀다
  3. 세운 채로 몸체 위를 팔 축 둘레로 돌아 앞쪽 바깥으로 옮기고 바닥 1 cm 위까지 내린다
  4. 웅덩이를 좌우로 훑으며 흡입 (헤드 폭 0.24 m 가 앞뒤 방향, 지나간 자리의 액체가 줄어든다)
  5. 갈 때 경로를 거꾸로 밟아 거치대에 다시 세워 넣고 놓은 뒤 처음 자세로 돌아간다
  흡입기는 처음부터 끝까지 세운 채로만 움직인다 (뒤집거나 기울이지 않음: 계획 단계에서 기울기 0.1° 미만 확인).

물리:
  - 흡입기는 질량 있는 강체이고 모든 부품에 충돌이 있다 (바닥·로봇 몸체·거치대와 부딪힌다)
  - 무게중심을 부품별 질량으로 계산해 직접 넣는다 (헤드는 속 빈 플라스틱, 막대는 금속 관: 부피로 나누면 틀린다).
    손잡이는 무게중심보다 위에 있어 세운 채로는 매달린 모양이 된다 (비트는 힘 없음)
  - 거치대는 몸체 위에 놓인 고정 충돌체 (쟁반 벽 3 cm, U자 걸이 높이 0.40 m)
  - 잡는 순간 link_6 과 흡입기 사이에 고정 관절을 만들고, 놓을 때 끈다 (그 뒤엔 중력으로 쟁반에 앉는다)
  - 손(손바닥·손가락)과 흡입기 사이 충돌은 끈다: 손가락이 손잡이를 파고들어 서로 튕기는 것을 막는다

호스:
  - 빨아들인 액체는 몸체 안 탱크로 들어간다고 보고, 몸체 윗면 흡입구(짧은 관)까지만 그린다
  - 흡입구 ↔ 흡입기 막대 위 끝 연결구(손가락보다 위, 옆으로 꺾임)를 호스로 늘 이어 둔다. 몸체 안 릴이 거리에 맞춰 감고 푸므로
    (거리 × 1.12 + 8 cm) 길게 늘어져 휘둘리지 않는다
  - 매 프레임 팔 링크·그리퍼·흡입기·거치대 기둥을 캡슐로 보고 호스가 그 밖으로 지나가게 다시 그린다
    (물리 호스가 아니라서 이렇게 하지 않으면 팔을 통과한다). 몸체 윗면·바닥도 뚫지 않는다
  - 몸체 모서리에 걸칠 때 생기는 순간적인 튐은 HOSE_SMOOTH_SEC 로 부드럽게 한다
  - 호스·흡입구는 보이기만 하는 모양이다 (충돌·질량 없음 → 흡입기 잡기·넣기 물리에 영향 없음)

손 (Allegro Hand, NVIDIA 에셋):
  - 손의 강체·관절은 이름이 아니라 'link_6 에 관절로 이어진 것'으로 찾는다. 손바닥 링크 이름만 HAND_PALM_LINK 로 준다
  - TCP(손잡이를 쥐는 점)는 스테이지의 link_6 → 손바닥 고정 관절 값 + PALM_* 설정으로 계산한다
  - 시작할 때 찾은 손 관절·TCP 위치를 출력한다. ⚠ 표시 값은 에셋을 열어 확인한 뒤 맞춘다

실행:
  1. Isaac Sim 에서 Allegro Hand 를 link_6 에 단 main_robot.usd 를 연다 (packages 브랜치 에셋 기준)
  2. Script Editor:
        import sys, importlib
        sys.path.insert(0, '/이 파일이 있는 폴더')      # isaac_common/ 폴더도 같은 곳에 있어야 한다
        import clean_floor_plan, clean_floor_demo as d
        from isaac_common import usd_utils, physics_utils, sim_loop, transform_utils
        for m in (transform_utils, usd_utils, physics_utils, sim_loop, clean_floor_plan, d):
            importlib.reload(m)
        demo = d.start()            # 팀원 오염 에셋을 깐 씬이면 d.start(spill=spill)
     멈추기: demo.stop()
  ⚠ 데모가 만든 /World/CleanDemo 와 관절 목표값이 스테이지에 들어가므로 끝나고 Ctrl+S 로 저장하지 않는다

한계:
  - 팔은 계산한 관절 목표값을 보내는 개루프 제어 (실제 위치를 다시 읽어 고치지 않는다)
  - 베이스는 움직이지 않는다. 거치대·흡입구는 시작할 때 베이스 위치에 맞춰 월드에 놓는다 (베이스를 따라가지 않음)
  - 흡입 효과(웅덩이 줄어듦)는 계획한 헤드 위치로 계산한다
  - 호스는 계획한 팔·도구 자세로 그린다 (당기는 힘이 없다)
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

import clean_floor_plan as plan_lib  # noqa: E402,I100
from isaac_common import articulation_utils as arts, physics_utils as phys, sim_loop, usd_utils as usd  # noqa: E402,I100,E501
from isaac_common.grasp import GraspAttachment  # noqa: E402,I100

# ── 설정 ───────────────────────────────────────────────────
ROBOT_ROOT = '/ridgeback'                 # main_robot.usd 를 그대로 열면 이 경로
DEMO_ROOT = '/World/CleanDemo'
PHYSICS_TOOL = True                       # False: 물리 없이 손에 붙어 다니는 모양만 (문제 생길 때 비교용)
# 손 (Allegro Hand). 축·거리는 손바닥 링크 프레임 기준
HAND_SEARCH_ROOT = ROBOT_ROOT             # 손 관절을 찾을 범위 (손을 로봇 밖 prim 으로 붙였으면 그 경로 또는 '/')
HAND_PALM_LINK = 'palm_link'              # ⚠ 손바닥 강체 이름. 못 찾으면 찾은 강체 이름을 출력하고 RG2 TCP 로 동작
LEGACY_TCP_OFFSET_M = 0.15                # 손바닥을 못 찾을 때 (RG2 에셋) link_6 에서 손가락 사이까지
PALM_NORMAL_AXIS = '-x'                   # ⚠ 손바닥이 바라보는 방향 (Allegro URDF: 엄지가 -x 쪽, 손가락은 +z 로 뻗음)
PALM_WIDTH_AXIS = '+y'                    # ⚠ 검지(+y) ↔ 약지 방향. 손잡이를 이 방향으로 쥔다
GRASP_POINT_IN_PALM_M = (-0.045, 0.0, 0.03)  # ⚠ 쥐었을 때 손잡이 중심 (손바닥 앞 4.5 cm, 손가락 첫마디 높이) 추정값
# 관절 목표 각도 [(이름 정규식, deg)], 위에서부터 처음 맞는 값. 관절 한계로 자르므로 이름이 달라도 안전하다
# ⚠ 이름은 Isaac Lab Allegro 이름(index/middle/ring/thumb_joint_0~3) 기준. 다르면 시작 때 출력되는 이름에 맞춘다
HAND_OPEN_RULES = [('thumb_joint_0', 60.0), ('.*', 0.0)]   # 엄지는 처음부터 손바닥 맞은편으로 돌려 둔다
HAND_CLOSED_RULES = [('finger_joint', 30.0),                  # RG2 에셋으로 돌릴 때
                     ('thumb_joint_0', 80.0), ('thumb_joint_.*', 40.0),
                     ('.*_joint_0', 0.0),                       # 손가락 벌림 관절은 그대로
                     ('.*', 55.0)]                              # 나머지 굽힘 관절
HOSE_SEGMENTS = 14                        # 호스를 그리는 원기둥 수 (부하 감소 + 이음새 구로 매끈하게 유지)
HOSE_MIN_SLACK = 0.9                      # 경로 최대 거리 / 호스 길이 가 이보다 크면 호스를 늘린다
HOSE_SMOOTH_SEC = 0.08                    # 호스 모양 시간 평활 (0 이면 끔)
OLD_HOLDER_NAMES = ('dual_tool', 'slot_liquid_vacuum')  # 에셋의 기존 홀더 prim 이름 (일부만 맞아도 된다)
PUDDLE_CENTER_M = (0.90, 0.0)             # base_link 기준 웅덩이 중심 (청소 범위 가운데)
PUDDLE_RADIUS_M = (0.15, 0.20)            # x, y 반지름 (닦이는 곳 x 0.72~1.08, y ±0.235 안)
PUDDLE_CELL_M = 0.03
PUDDLE_DEPTH_M = 0.002                    # 셀마다 액체 깊이
SUCTION_RATE_MPS = 0.010                  # 헤드 밑에서 초당 줄어드는 깊이 (빠른 청소에 맞춘 흡입률)
SPILL_RADIUS_M = 0.10                     # 팀원 spill 에 넘기는 흡입 반경 (헤드 폭 0.24 를 원으로 근사)
LEAK_COLOR = (0.30, 0.18, 0.07)
COLORS = {'body': (0.12, 0.45, 0.85), 'dark': (0.08, 0.08, 0.09), 'metal': (0.78, 0.80, 0.83),
          'grip': (0.15, 0.15, 0.17), 'hose': (0.10, 0.11, 0.13), 'holster': (0.55, 0.57, 0.60)}


class CleanFloorDemo:
    """스테이지에서 로봇 값을 읽어 경로를 만들고, 매 프레임 관절 목표값을 보낸다."""

    def __init__(self, spill=None, params=None, start_q=None):
        """스테이지에서 팔 관절·베이스를 찾고 경로를 계산한 뒤 흡입기·웅덩이를 만든다."""
        from pxr import UsdPhysics
        self.stage = usd.get_stage()
        usd.remove_prim_if_exists(self.stage, DEMO_ROOT)
        root = self.stage.GetPrimAtPath(ROBOT_ROOT)
        if not root.IsValid():
            raise RuntimeError(f'{ROBOT_ROOT} 가 없습니다. main_robot.usd 를 열었는지, ROBOT_ROOT 를 확인하세요')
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
        hand_tcp = self._find_hand(arm_bodies)
        mount, self.base_path = self._mount(root)
        self.model = plan_lib.ArmModel(mount, [frames[f'joint_{i}'] for i in range(1, 7)], tcp_pose=hand_tcp)
        print('[청소 데모] 경로 계산 중 (10초 안쪽)...')
        self.params = params if params is not None else plan_lib.CleanParams(
            cart_speed_mps=0.22,
            joint_speed_rad_s=1.3,
            grip_dwell_sec=0.6,
        )
        self.plan = plan_lib.plan_cleaning(self.model, self.params, start_q=start_q)
        print(f'[청소 데모] 경로 {len(self.plan.segments)}구간, {self.plan.duration_sec:.0f}초, '
              f'IK 최대 오차 {self.plan.worst_ik_error_m * 1000:.1f} mm')
        self._check_plan()
        self.base_world = usd.world_transform(self.stage, self.base_path)
        self.collected_m3 = 0.0
        self._check_old_holder(root)
        self._make_holster()
        self._make_tool()
        if spill is None:
            self._make_puddle()
        else:
            self.cells, self.cell_xy = [], np.empty((0, 2))
        self._make_inlet()
        self._make_hose()
        self.t, self.segment_name, self.cleaning_on = 0.0, None, False
        self.loop = sim_loop.UpdateLoop(self._on_update, name='clean_floor_demo')
        self.attached = False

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

    def _find_hand(self, arm_bodies: set) -> np.ndarray:
        """
        link_6 에 달린 손의 강체·관절을 관절 연결로 찾고, 손 관절 목표값을 정한다.

        반환: link_6 → TCP 4x4. 손바닥이 없거나 link_6 과 고정 관절로 이어지지 않으면 RuntimeError.
        """
        from pxr import UsdPhysics
        search = self.stage.GetPrimAtPath(HAND_SEARCH_ROOT)
        if not search.IsValid():
            raise RuntimeError(f'HAND_SEARCH_ROOT {HAND_SEARCH_ROOT} 가 없습니다')
        joints = []
        for prim in usd.iter_descendants(search):
            # 데모가 만든 잡기 관절(link_6 ↔ 흡입기)은 손이 아니다
            if prim.IsA(UsdPhysics.Joint) and not str(prim.GetPath()).startswith(DEMO_ROOT):
                body0, body1 = arts.joint_bodies(prim)
                if body0 and body1:
                    joints.append((prim, body0, body1))
        hand_bodies = plan_lib.connected_bodies([(b0, b1) for _, b0, b1 in joints], self.link6_path, arm_bodies)
        self.hand_joints, limits = {}, {}
        for prim, body0, body1 in joints:
            if not (prim.IsA(UsdPhysics.RevoluteJoint) and body0 in hand_bodies and body1 in hand_bodies):
                continue
            if not prim.HasAPI(UsdPhysics.DriveAPI, 'angular'):
                print(f'[청소 데모] ⚠ 손 관절 {prim.GetName()} 에 드라이브가 없어 움직이지 않습니다')
                continue
            info = arts.revolute_joint_info(prim)
            self.hand_joints[prim.GetName()] = prim
            limits[prim.GetName()] = (info['lower_deg'], info['upper_deg'])
        if not self.hand_joints:
            print('[청소 데모] ⚠ 움직일 손 관절이 없습니다. 손은 펴진 채로 흡입기를 고정 관절로만 든다')
        self.hand_open = plan_lib.hand_joint_targets(limits, HAND_OPEN_RULES)
        self.hand_closed = plan_lib.hand_joint_targets(limits, HAND_CLOSED_RULES)
        # 흡입기와 충돌을 끌 손 강체들 (link_6 포함)
        self.hand_link_paths = [b for b in hand_bodies
                                if self.stage.GetPrimAtPath(b).HasAPI(UsdPhysics.RigidBodyAPI)]

        tcp = self._hand_tcp(joints, hand_bodies)
        print(f'[청소 데모] 손: 강체 {len(hand_bodies)}개, 관절 {len(self.hand_joints)}개 '
              f'{sorted(self.hand_joints)}')
        print(f'[청소 데모] 쥘 때 손 관절(deg): {self.hand_closed}')
        print(f'[청소 데모] TCP (link_6 기준) 위치 {np.round(tcp[:3, 3], 3)} m, '
              f'다가가는 방향 {np.round(tcp[:3, 2], 3)}')
        return tcp

    def _hand_tcp(self, joints: list, hand_bodies: set) -> np.ndarray:
        """link_6 → TCP. 손바닥(HAND_PALM_LINK)이 있으면 손바닥 기준으로, 없으면 RG2 처럼 link_6 z 로 앞."""
        from pxr import UsdPhysics
        palms = [b for b in hand_bodies if b.rsplit('/', 1)[-1] == HAND_PALM_LINK]
        if not palms:
            names = sorted(b.rsplit('/', 1)[-1] for b in hand_bodies)
            print(f'[청소 데모] ⚠ link_6 에 이어진 강체 중 {HAND_PALM_LINK} 가 없어 RG2 TCP '
                  f'(link_6 z {LEGACY_TCP_OFFSET_M} m) 로 동작합니다. 찾은 강체: {names}')
            return plan_lib.make_pose((0.0, 0.0, LEGACY_TCP_OFFSET_M))
        fixed_edges = []
        for prim, body0, body1 in joints:
            if prim.IsA(UsdPhysics.FixedJoint) and body0 in hand_bodies and body1 in hand_bodies:
                f = arts.joint_frames(prim)
                fixed_edges.append((body0, body1, plan_lib.make_pose(f['pos0'], f['rot0_wxyz'])
                                    @ np.linalg.inv(plan_lib.make_pose(f['pos1'], f['rot1_wxyz']))))
        link6_to_palm = plan_lib.chain_transform(fixed_edges, self.link6_path, palms[0])
        if link6_to_palm is None:
            raise RuntimeError(f'link_6 → {HAND_PALM_LINK} 가 고정 관절로만 이어져 있지 않아 TCP 를 계산할 수 없습니다')
        return link6_to_palm @ plan_lib.hand_tcp_in_palm(PALM_NORMAL_AXIS, PALM_WIDTH_AXIS, GRASP_POINT_IN_PALM_M)

    def _part(self, path, shape, size, center, color, collide=True, rotate_xyz_deg=None):
        """도형 하나 (cube: size=(x,y,z), cylinder: size=(반지름, 높이), sphere: size=(반지름,))."""
        geom = usd.define_shape(self.stage, path, shape, size, center, color, rotate_xyz_deg=rotate_xyz_deg)
        if collide and PHYSICS_TOOL:
            phys.add_collision(geom.GetPrim())
        return geom

    def _make_tool(self):
        """
        습식 청소기 흡입 툴 (부품 모양·충돌 여부는 plan_lib.ToolGeometry.parts 그대로).

        도구 프레임: 원점 = 바닥 헤드 밑면 가운데, z = 막대 위쪽, x = 헤드 폭. 손잡이는 막대 위쪽에 있다.
        """
        from pxr import Gf, UsdGeom, UsdPhysics
        g = self.params.tool
        path = f'{DEMO_ROOT}/LiquidVacuum'
        usd.remove_prim_if_exists(self.stage, path)
        tool = UsdGeom.Xform.Define(self.stage, path)
        for name, shape, size, center, rot, collide, color in g.parts():
            self._part(f'{path}/{name}', shape, size, center, COLORS[color], collide=collide, rotate_xyz_deg=rot)
        # 호스가 끼워진 자리 표시 (연결구 끝 고리)
        root, end, direction = plan_lib.hose_port_in_tool(g)
        self._part(f'{path}/HoseCuffRing', 'cylinder', (g.hose_cuff_m[0] * 1.15, 0.012),
                   tuple(end - direction * 0.006), COLORS['dark'], collide=False, rotate_xyz_deg=(90.0, 0.0, 0.0))
        prim = tool.GetPrim()
        if PHYSICS_TOOL:
            phys.make_rigid_body(prim, g.mass_kg)
            # 무게중심을 직접 넣는다 (부품별 질량으로 계산한 값. 안 넣으면 PhysX 가 부피로 계산해 헤드 쪽으로 쏠린다)
            UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, float(g.center_of_mass_m)))
            phys.bind_physics_material(prim, phys.make_physics_material(
                self.stage, f'{DEMO_ROOT}/ToolMaterial', static_friction=0.6, dynamic_friction=0.5, restitution=0.0))
        self.tool_prim = prim
        self.grasp = GraspAttachment(self.stage, f'{DEMO_ROOT}/GraspJoint', self.link6_path, str(prim.GetPath()))
        if PHYSICS_TOOL:
            # 손과 흡입기는 서로 충돌하지 않게 (손가락이 손잡이를 파고들어 튕기는 것 방지)
            count = self.grasp.ignore_collisions_with(self.hand_link_paths)
            print(f'[청소 데모] 흡입기: 강체 {g.mass_kg:.2f} kg, 무게중심 {g.center_of_mass_m:.3f} m · '
                  f'손잡이 {g.grasp_m:.3f} m 높이, 손 링크 {count}개와 충돌 끔')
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
        self._update_hose(self.plan.segments[0].q[0], False, 0.0)

    def _update_hose(self, q, attached: bool, dt: float):
        """몸체 흡입구 → 흡입기 연결구 끝까지 호스를 다시 그린다 (팔·그리퍼·흡입기·거치대를 피해서)."""
        p = self.params
        inlet, inlet_dir, port, port_dir, tool = plan_lib.hose_endpoints(self.model, self.plan, p, q, attached)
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

    # ── 잡기·놓기 (고정 관절) ──
    def _attach(self, q):
        """link_6 과 흡입기를 지금 계획상 상대 자세로 고정한다."""
        if not PHYSICS_TOOL:
            self.attached = True
            return
        # 계획상 link_6 자세와 거치대 보관 자세로 묶는다 (잡기 직전이라 실제와 차이가 작다)
        self.grasp.attach(self.model.link_frames(q)[6], self.plan.tool_rest)
        self.attached = True
        print('[청소 데모] 흡입기 잡음 (고정 관절 연결)')

    def _detach(self):
        self.attached = False
        if not PHYSICS_TOOL:
            return
        self.grasp.release()
        print('[청소 데모] 흡입기 놓음 (고정 관절 해제)')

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
        self.t += dt
        q, seg = self.plan.sample(self.t)
        if seg.name != self.segment_name:
            self.segment_name = seg.name
            print(f'[청소 데모] t={self.t:5.1f}s  {seg.name}')
        self._send_joints(q, seg.gripper_closed)
        if seg.tool_attached and not self.attached:
            self._attach(q)
        elif not seg.tool_attached and self.attached:
            self._detach()
        if not PHYSICS_TOOL:
            tool = plan_lib.tool_pose(self.model, self.plan, q) if self.attached else self.plan.tool_rest
            self.tool_op.Set(usd.numpy_to_gf_matrix(self.base_world @ tool))
        self._update_hose(q, self.attached, dt)
        tool_planned = plan_lib.tool_pose(self.model, self.plan, q)
        self._cleaning(seg.cleaning, tool_planned[:3, 3])
        if seg.cleaning:
            if self.spill is None:
                self._suck(tool_planned, dt)
        if self.t >= self.plan.duration_sec:
            left = sum(1 for c in self.cells if c['depth'] > 0)
            print(f'[청소 데모] 끝. 남은 웅덩이 셀 {left}/{len(self.cells)}, '
                  f'빨아들인 액체 {self.collected_m3 * 1e3:.3f} L (몸체 안 탱크로)')
            self.stop()

    def _send_joints(self, q, closed: bool):
        for i, angle in enumerate(q):
            phys.set_revolute_target_rad(self.joint_prims[f'joint_{i + 1}'], angle)
        targets = self.hand_closed if closed else self.hand_open
        for name, prim in self.hand_joints.items():
            phys.set_revolute_target_deg(prim, targets[name])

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

    def _cleaning(self, on: bool, nozzle_base):
        """팀원 오염 에셋(spill_live)이 있으면 같은 흡입 위치를 넘긴다."""
        if self.spill is None:
            return
        if on:
            world = self.base_world @ np.append(nozzle_base, 1.0)
            self.spill.begin_cleaning(x=float(world[0]), y=float(world[1]),
                                      radius=SPILL_RADIUS_M, depth_rate=SUCTION_RATE_MPS)
        elif self.cleaning_on:
            self.spill.end_cleaning()
        self.cleaning_on = on


def start(spill=None) -> CleanFloorDemo:
    """Script Editor 에서 demo = start() 로 시작하고 demo.stop() 으로 멈춘다."""
    return CleanFloorDemo(spill).start()
