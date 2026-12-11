"""
M0609 액체 흡입기 바닥 청소 데모 (Isaac Sim 5.x Script Editor 에서 실행).

시나리오: 로봇 앞 바닥에 액체가 새어 고여 있다고 가정한다.
  1. 몸체 위 홀더의 '액체 흡입기' 슬롯(파란 띠)에 흡입기가 거꾸로(바닥 헤드가 위) 꽂혀 있다
  2. 팔이 손잡이를 옆에서 잡고 뽑아, 몸체 위로 들고 앞쪽 바깥으로 옮긴다
  3. 몸체 밖에서 손목을 180° 돌려 헤드를 아래로 한 뒤 바닥 5 mm 위까지 내린다
  4. 웅덩이를 지그재그로 훑으며 흡입 (헤드 밑을 지난 자리의 액체가 줄어든다)
  5. 갈 때 경로를 거꾸로 밟아 슬롯에 다시 꽂고 놓은 뒤 처음 자세로 돌아간다

물리:
  - 흡입기는 질량 있는 강체이고 모든 부품에 충돌이 있다 (바닥·로봇 몸체·슬롯 컵과 부딪힌다)
  - 잡는 순간 link_6 과 흡입기 사이에 고정 관절을 만들고, 놓을 때 끈다 (그 뒤엔 중력으로 컵에 앉는다)
  - 손(손바닥·손가락)과 흡입기 사이 충돌은 끈다: 손가락이 손잡이를 파고들어 서로 튕기는 것을 막는다

수거통·호스:
  - 몸체 위 수거통(슬롯 왼쪽 뒤)과 흡입기 연결구(손잡이 아래 막대)를 호스로 늘 이어 둔다 (보관·이동·청소 내내)
  - 호스는 수거통 안 릴에서 필요한 만큼 풀려 나온 길이의 처진 곡선으로 매 프레임 다시 그린다
    (몸체 윗면·바닥·수거통을 뚫지 않게 얹힌 모양으로 맞춘다)
  - 빨아들인 웅덩이 부피만큼 수거통 수위가 오른다 (투명 통 + 옆 수위계)
  - 수거통·호스는 보이기만 하는 모양이다 (충돌·질량 없음 → 흡입기 잡기·꽂기 물리에 영향 없음)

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
  - 베이스는 움직이지 않는다. 청소 범위는 로봇 앞 0.88~1.12 m, 좌우 ±0.2 m
  - 흡입 효과(웅덩이 줄어듦)는 계획한 헤드 위치로 계산한다
  - 호스는 계획한 도구 자세를 따라 그린다 (물리 호스가 아니라 당기는 힘이 없다)
  - ⚠ 수거통 위치는 로봇 에셋의 홀더 배치를 확인하지 못하고 정했다. 겹치면 CleanParams.tank.center_xy_m 을 옮긴다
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
HOSE_SEGMENTS = 28                        # 호스를 그리는 원기둥 수 (많을수록 매끈, 매 프레임 갱신)
HOSE_MIN_SLACK = 0.9                      # 경로 최대 거리 / 호스 길이 가 이보다 크면 호스를 늘린다
TANK_SHELL_OPACITY = 0.35                 # 수거통 벽 불투명도 (렌더러가 투명을 안 보여 줘도 옆 수위계로 보인다)
PUDDLE_CENTER_M = (1.0, 0.0)              # base_link 기준 웅덩이 중심 (청소 범위 안)
PUDDLE_RADIUS_M = (0.11, 0.17)            # x, y 반지름
PUDDLE_CELL_M = 0.03
PUDDLE_DEPTH_M = 0.002                    # 셀마다 액체 깊이
SUCTION_RATE_MPS = 0.004                  # 헤드 밑에서 초당 줄어드는 깊이 (팀원 spill 의 depth_rate 와 같은 뜻)
SPILL_RADIUS_M = 0.10                     # 팀원 spill 에 넘기는 흡입 반경 (헤드 폭 0.24 를 원으로 근사)
LEAK_COLOR = (0.30, 0.18, 0.07)
COLORS = {'body': (0.12, 0.45, 0.85), 'dark': (0.08, 0.08, 0.09), 'metal': (0.78, 0.80, 0.83),
          'grip': (0.15, 0.15, 0.17), 'peg': (0.35, 0.36, 0.38), 'hose': (0.10, 0.11, 0.13),
          'tank': (0.80, 0.86, 0.90)}


class CleanFloorDemo:
    """스테이지에서 로봇 값을 읽어 경로를 만들고, 매 프레임 관절 목표값을 보낸다."""

    def __init__(self, spill=None):
        """스테이지에서 팔 관절·베이스를 찾고 경로를 계산한 뒤 흡입기·웅덩이를 만든다."""
        from pxr import UsdPhysics
        self.stage = usd.get_stage()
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
        self.params = plan_lib.CleanParams()
        self.plan = plan_lib.plan_cleaning(self.model, self.params)
        print(f'[청소 데모] 경로 {len(self.plan.segments)}구간, {self.plan.duration_sec:.0f}초, '
              f'IK 최대 오차 {self.plan.worst_ik_error_m * 1000:.1f} mm')
        self._check_hose_and_tank()
        self.base_world = usd.world_transform(self.stage, self.base_path)
        self.collected_m3 = 0.0
        self._make_tool()
        self._make_puddle()
        self._make_tank()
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

    def _part(self, path, shape, size, center, color, collide=True, rot_x_deg=0.0):
        """흡입기 부품 하나 (cube: size=(x,y,z), cylinder: size=(반지름, 높이), sphere: size=(반지름,))."""
        geom = usd.define_shape(self.stage, path, shape, size, center, color,
                                rotate_xyz_deg=(rot_x_deg, 0.0, 0.0) if rot_x_deg else None)
        if collide and PHYSICS_TOOL:
            phys.add_collision(geom.GetPrim())
        return geom

    def _make_tool(self):
        """
        습식 청소기 흡입 툴. 도구 프레임: 원점 = 바닥 헤드 밑면 가운데, z = 막대 방향, x = 헤드 폭.

        아래부터 바닥 헤드(본체 + 앞뒤 고무 립 + 흡입 슬릿) → 회전 목 → 막대 → 손잡이(+호스 연결구) → 도킹 핀.
        """
        from pxr import UsdGeom
        g = self.params.tool
        path = f'{DEMO_ROOT}/LiquidVacuum'
        usd.remove_prim_if_exists(self.stage, path)
        tool = UsdGeom.Xform.Define(self.stage, path)
        hx, hy, hz = g.head_size_m
        c = COLORS
        # 바닥 헤드: 본체는 립보다 3 mm 위, 립(고무)이 바닥 쪽으로 튀어나온 모양
        self._part(f'{path}/Head', 'cube', (hx, hy * 0.8, hz - 0.003), (0, 0, 0.003 + (hz - 0.003) / 2), c['body'])
        for side, y in (('Front', hy / 2 - 0.004), ('Back', -hy / 2 + 0.004)):
            self._part(f'{path}/Lip{side}', 'cube', (hx, 0.008, 0.012), (0, y, 0.006), c['dark'])
        for side, x in (('L', -hx / 2), ('R', hx / 2)):
            self._part(f'{path}/Cap{side}', 'cube', (0.012, hy, hz), (x, 0, hz / 2), c['dark'])
        self._part(f'{path}/SuctionSlit', 'cube', (hx * 0.85, 0.012, 0.002), (0, 0, 0.0035), c['dark'], collide=False)
        self._part(f'{path}/HeadTop', 'cube', (hx * 0.5, hy * 0.6, 0.012), (0, 0, hz + 0.006), c['dark'])
        nr, n0, n1 = g.neck_m
        self._part(f'{path}/Swivel', 'sphere', (nr * 1.2,), (0, 0, n0 + 0.01), c['dark'])
        self._part(f'{path}/Neck', 'cylinder', (nr, n1 - n0), (0, 0, (n0 + n1) / 2), c['dark'])
        wr, w0, w1 = g.wand_m
        self._part(f'{path}/Wand', 'cylinder', (wr, w1 - w0), (0, 0, (w0 + w1) / 2), c['metal'])
        hr, h0, h1 = g.handle_m
        self._part(f'{path}/Handle', 'cylinder', (hr, h1 - h0), (0, 0, (h0 + h1) / 2), c['grip'])
        # 호스 연결구: 막대에서 비스듬히 나온 관 (호스가 끝에 끼워진다). 축 z 를 바깥 방향으로 돌린다
        root, end, direction = plan_lib.hose_port_in_tool(g)
        cuff_r, cuff_len = g.hose_cuff_m
        tilt_x_deg = float(np.degrees(np.arctan2(-direction[1], direction[2])))
        self._part(f'{path}/HoseCuff', 'cylinder', (cuff_r, cuff_len), tuple((root + end) / 2), c['body'],
                   collide=False, rot_x_deg=tilt_x_deg)
        self._part(f'{path}/HoseCuffRing', 'cylinder', (cuff_r * 1.15, 0.012), tuple(end - direction * 0.006),
                   c['dark'], collide=False, rot_x_deg=tilt_x_deg)
        pr, p0, p1 = g.peg_m
        self._part(f'{path}/DockPeg', 'cylinder', (pr, p1 - p0 - 0.01), (0, 0, (p0 + p1 - 0.01) / 2), c['peg'])
        self._part(f'{path}/DockPegTip', 'cylinder', (pr * 0.8, 0.01), (0, 0, p1 - 0.005), c['peg'])
        prim = tool.GetPrim()
        if PHYSICS_TOOL:
            phys.make_rigid_body(prim, g.mass_kg)
            phys.bind_physics_material(prim, phys.make_physics_material(
                self.stage, f'{DEMO_ROOT}/ToolMaterial', static_friction=0.6, dynamic_friction=0.5, restitution=0.0))
        self.tool_prim = prim
        self.grasp = GraspAttachment(self.stage, f'{DEMO_ROOT}/GraspJoint', self.link6_path, str(prim.GetPath()))
        if PHYSICS_TOOL:
            # 손과 흡입기는 서로 충돌하지 않게 (손가락이 손잡이를 파고들어 튕기는 것 방지)
            count = self.grasp.ignore_collisions_with(self.hand_link_paths)
            print(f'[청소 데모] 흡입기: 강체 {g.mass_kg} kg, 손 링크 {count}개와 충돌 끔')
        self.tool_op = usd.set_matrix_pose(prim, self.base_world @ self.plan.tool_rest)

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

    # ── 수거통·호스 ──
    def _check_hose_and_tank(self):
        """경로 전체에서 호스가 모자라지 않은지, 팔·도구가 수거통과 겹치지 않는지 확인한다."""
        p = self.params
        hose = plan_lib.hose_report(self.model, self.plan, p)
        if hose['tautness'] > HOSE_MIN_SLACK:
            # 호스가 팽팽해지면 끊긴 것처럼 보이므로 경로에 맞춰 늘린다
            p.hose_length_m = hose['max_distance_m'] / HOSE_MIN_SLACK
            print(f"[청소 데모] ⚠ 호스가 모자라 {p.hose_length_m:.2f} m 로 늘렸습니다 "
                  f"(최대 거리 {hose['max_distance_m']:.2f} m, {hose['where']})")
        else:
            print(f"[청소 데모] 호스 {p.hose_length_m:.2f} m, 경로 최대 거리 {hose['max_distance_m']:.2f} m "
                  f"({hose['where']})")
        gap = plan_lib.tank_clearance(self.model, self.plan, p)
        if gap['tank_clearance_m'] < 0.03:
            print(f"[청소 데모] ⚠ 팔·흡입기가 수거통에 {gap['tank_clearance_m'] * 1000:.0f} mm 까지 붙습니다 "
                  f"({gap['tank_where']}). CleanParams.tank.center_xy_m 을 옮기세요")

    def _make_tank(self):
        """몸체 위 수거통: 바닥판 + 투명 벽 + 액체 + 뚜껑 + 흡입구 관 + 옆 수위계. 보이기만 한다."""
        from pxr import UsdGeom
        p, t, c = self.params, self.params.tank, COLORS
        root = f'{DEMO_ROOT}/RecoveryTank'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        z0 = p.deck_top_m

        def place(name, shape, size, center, color):
            world = self.base_world @ np.array([*center, 1.0])
            return usd.define_shape(self.stage, f'{root}/{name}', shape, size, tuple(world[:3]), color)

        cx, cy = t.center_xy_m
        place('Base', 'cylinder', (t.radius_m, t.wall_m), (cx, cy, z0 + t.wall_m / 2), c['dark'])
        shell = place('Shell', 'cylinder', (t.radius_m, t.height_m), (cx, cy, z0 + t.height_m / 2), c['tank'])
        usd.bind_material(shell.GetPrim(), usd.make_preview_material(
            self.stage, f'{root}/ShellMaterial', c['tank'], roughness=0.1, opacity=TANK_SHELL_OPACITY))
        lid_z = z0 + t.height_m + t.lid_m / 2
        place('Lid', 'cylinder', (t.radius_m * 1.04, t.lid_m), (cx, cy, lid_z), c['body'])
        inlet_r, inlet_h = t.inlet_m
        place('Inlet', 'cylinder', (inlet_r, inlet_h), (cx, cy, lid_z + t.lid_m / 2 + inlet_h / 2), c['dark'])
        # 수위계: 통 옆 세로 관 (통 벽이 투명하게 안 보여도 수위를 볼 수 있게)
        gauge_xy = np.array([cx, cy]) + self._gauge_direction() * (t.radius_m + 0.012)
        place('GaugeTube', 'cylinder', (0.009, t.height_m * 0.9), (*gauge_xy, z0 + t.height_m * 0.45), c['tank'])
        # 액체 두 개(통 안, 수위계 안)는 높이 1 원기둥을 수위만큼 늘여 쓴다
        self.tank_liquid = [
            (usd.define_shape(self.stage, f'{root}/Liquid', 'cylinder', (t.radius_m - t.wall_m, 1.0),
                              color_rgb=LEAK_COLOR), (cx, cy)),
            (usd.define_shape(self.stage, f'{root}/GaugeLiquid', 'cylinder', (0.0065, 1.0),
                              color_rgb=LEAK_COLOR), tuple(gauge_xy)),
        ]
        self.tank_liquid = [(usd.set_matrix_pose(geom.GetPrim(), np.eye(4)), xy) for geom, xy in self.tank_liquid]
        self.shown_level = None
        self._update_tank_level()

    def _gauge_direction(self) -> np.ndarray:
        """수위계를 붙일 방향: 통에서 로봇 바깥쪽 (몸체 가장자리 쪽, 팔에서 먼 쪽)."""
        outward = np.asarray(self.params.tank.center_xy_m, float) - self.model.mount[:2, 3]
        return outward / (np.linalg.norm(outward) or 1.0)

    def _update_tank_level(self):
        """모은 부피 → 수위. 0.5 mm 이상 바뀔 때만 다시 쓴다."""
        t = self.params.tank
        level = plan_lib.tank_level_m(self.collected_m3, t)
        if self.shown_level is not None and abs(level - self.shown_level) < 0.0005:
            return
        self.shown_level = level
        bottom = self.params.deck_top_m + t.wall_m
        for op, (x, y) in self.tank_liquid:
            local = np.diag([1.0, 1.0, max(level, 1e-4), 1.0])
            local[:3, 3] = (x, y, bottom + level / 2)
            op.Set(usd.numpy_to_gf_matrix(self.base_world @ local))

    def _make_hose(self):
        """호스: 원기둥 HOSE_SEGMENTS 개 + 이음새 구. 위치는 매 프레임 _update_hose 가 정한다."""
        from pxr import UsdGeom
        root = f'{DEMO_ROOT}/Hose'
        usd.remove_prim_if_exists(self.stage, root)
        UsdGeom.Xform.Define(self.stage, root)
        r = self.params.hose_radius_m
        self.hose_segments, self.hose_joints, self.hose_warned = [], [], False
        for i in range(HOSE_SEGMENTS):
            geom = usd.define_shape(self.stage, f'{root}/s_{i:02d}', 'cylinder', (r, 1.0), color_rgb=COLORS['hose'])
            self.hose_segments.append(usd.set_matrix_pose(geom.GetPrim(), np.eye(4)))
        for i in range(HOSE_SEGMENTS - 1):
            geom = usd.define_shape(self.stage, f'{root}/j_{i:02d}', 'sphere', (r,), color_rgb=COLORS['hose'])
            self.hose_joints.append(usd.set_matrix_pose(geom.GetPrim(), np.eye(4)))
        self._update_hose(self.plan.tool_rest)

    def _update_hose(self, tool_in_base: np.ndarray):
        """수거통 흡입구 → 흡입기 연결구 끝까지 호스를 다시 그린다 (base_link 에서 계산해 월드로)."""
        p = self.params
        inlet, inlet_dir = plan_lib.tank_inlet(p)
        _, port_end, port_dir = plan_lib.hose_port_in_tool(p.tool)
        port = (tool_in_base @ np.append(port_end, 1.0))[:3]
        port_dir = tool_in_base[:3, :3] @ port_dir
        points, _ = plan_lib.hose_points(inlet, inlet_dir, port, port_dir, plan_lib.hose_paid_out_m(inlet, port, p),
                                         HOSE_SEGMENTS, p)
        tautness = float(np.linalg.norm(port - inlet)) / p.hose_length_m
        if tautness > 1.0 and not self.hose_warned:
            self.hose_warned = True
            print(f'[청소 데모] ⚠ 호스가 팽팽합니다 (거리/길이 {tautness:.2f}). 호스 길이나 수거통 위치를 확인하세요')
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
        # 계획상 link_6 자세와 보관 자세로 묶는다 (잡기 직전이라 실제와 차이가 작다)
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
        self._update_hose(plan_lib.held_tool_pose(self.model, self.plan, q, self.attached))
        tool_planned = plan_lib.tool_pose(self.model, self.plan, q)
        self._cleaning(seg.cleaning, tool_planned[:3, 3])
        if seg.cleaning:
            self._suck(tool_planned, dt)
        if self.t >= self.plan.duration_sec:
            left = sum(1 for c in self.cells if c['depth'] > 0)
            print(f'[청소 데모] 끝. 남은 웅덩이 셀 {left}/{len(self.cells)}, '
                  f'수거통에 모은 액체 {self.collected_m3 * 1e3:.3f} L')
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
        self._update_tank_level()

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
