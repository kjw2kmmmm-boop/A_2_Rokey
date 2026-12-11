"""
M0609 바닥 청소 데모 (Isaac Sim 5.x Script Editor 에서 실행, 대충 버전).

시나리오: 로봇 앞 바닥에 액체가 새어 고여 있다고 가정한다.
  1. 몸체 위 홀더의 '액체 흡입기' 슬롯(파란 띠)에서 흡입기를 옆에서 잡아 뽑는다
  2. 몸체 위로 들고 앞으로 돌린 뒤 바닥 1 cm 위까지 내린다
  3. 웅덩이를 지그재그로 지나가며 흡입 (흡입구가 지나간 자리의 액체가 줄어든다)
  4. 갈 때 경로를 거꾸로 밟아 슬롯에 다시 꽂고 처음 자세로 돌아간다

실행:
  1. Isaac Sim 에서 isaac_sim/assets/Collected_main_robot/main_robot.usd 를 연다 (packages 브랜치 에셋)
  2. Window > Script Editor 에 이 파일 내용을 붙여 넣고 Run (Play 는 스크립트가 누른다)
     - 팀원 오염 에셋(spill_live)을 쓰는 씬이면:  demo = start(spill=spill)
  3. 멈추기: demo.stop()
  ⚠ 데모가 만든 /World/CleanDemo 와 관절 목표값이 스테이지에 들어가므로 끝나고 Ctrl+S 로 저장하지 않는다

한계 (대충 버전):
  - 흡입기는 물리 없는 모양만 있는 물체다. 그리퍼가 실제로 쥐는 대신 TCP 를 따라 붙인다
  - 팔은 계산한 관절 목표값을 그대로 보내는 개루프 제어 (실제 위치를 다시 읽어 고치지 않는다)
  - 베이스는 움직이지 않는다. 청소 범위는 로봇 앞 0.88~1.12 m, 좌우 ±0.2 m
"""
import math
import os
import sys

import numpy as np

try:
    _HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:     # Script Editor 에 붙여 넣으면 __file__ 이 없다
    _HERE = os.path.expanduser(os.environ.get(
        'CLEAN_DEMO_DIR', '~/project3/A_2_Rokey/isaac_sim/scripts'))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

import clean_floor_plan as plan_lib  # noqa: E402

# ── 설정 ───────────────────────────────────────────────────
ROBOT_ROOT = '/ridgeback'                 # main_robot.usd 를 그대로 열면 이 경로
DEMO_ROOT = '/World/CleanDemo'
TCP_OFFSET_M = 0.15                       # link_6 에서 손가락 사이까지 (그리퍼 RG2)
FINGER_OPEN_DEG = 0.0                     # ⚠ RG2 finger_joint 의 열림/닫힘 방향은 미확인. 반대면 두 값을 바꾼다
FINGER_CLOSED_DEG = 30.0
PUDDLE_CENTER_M = (1.0, 0.0)              # base_link 기준 웅덩이 중심 (청소 범위 안)
PUDDLE_RADIUS_M = (0.11, 0.17)            # x, y 반지름
PUDDLE_CELL_M = 0.03
PUDDLE_DEPTH_M = 0.002                    # 셀마다 액체 깊이
SUCTION_RATE_MPS = 0.004                  # 흡입구 아래에서 초당 줄어드는 깊이 (팀원 spill 의 depth_rate 와 같은 뜻)
LEAK_COLOR = (0.30, 0.18, 0.07)


def _vec(v) -> tuple:
    return tuple(float(x) for x in v)


def _quat(q) -> tuple:
    """Gf.Quatf/d → (w, x, y, z)."""
    im = q.GetImaginary()
    return (float(q.GetReal()), float(im[0]), float(im[1]), float(im[2]))


def _to_numpy(gf_matrix) -> np.ndarray:
    """Gf.Matrix4d (행 벡터 규약) → numpy 4x4 (열 벡터 규약)."""
    return np.array([[gf_matrix[i][j] for j in range(4)] for i in range(4)]).T


def _to_gf(matrix: np.ndarray):
    from pxr import Gf
    return Gf.Matrix4d(matrix.T.tolist())


class CleanFloorDemo:
    """스테이지에서 로봇 값을 읽어 경로를 만들고, 매 프레임 관절 목표값과 흡입기 자세를 갱신한다."""

    def __init__(self, spill=None):
        import omni.usd
        from pxr import UsdPhysics
        self.stage = omni.usd.get_context().get_stage()
        root = self.stage.GetPrimAtPath(ROBOT_ROOT)
        if not root.IsValid():
            raise RuntimeError(f'{ROBOT_ROOT} 가 없습니다. main_robot.usd 를 열었는지, ROBOT_ROOT 를 확인하세요')
        self.spill = spill
        self.joint_prims, frames, finger = {}, {}, None
        fixed_joints = []
        for prim in self._descendants(root):
            name = prim.GetName()
            if prim.IsA(UsdPhysics.RevoluteJoint) and name in [f'joint_{i}' for i in range(1, 7)]:
                j = UsdPhysics.RevoluteJoint(prim)
                frames[name] = plan_lib.JointFrame(
                    name, _vec(j.GetLocalPos0Attr().Get()), _quat(j.GetLocalRot0Attr().Get()),
                    _vec(j.GetLocalPos1Attr().Get()), _quat(j.GetLocalRot1Attr().Get()),
                    str(j.GetAxisAttr().Get()), float(j.GetLowerLimitAttr().Get()),
                    float(j.GetUpperLimitAttr().Get()))
                self.joint_prims[name] = prim
                if name == 'joint_1':
                    self.arm_base_path = str(j.GetBody0Rel().GetTargets()[0])
            elif prim.IsA(UsdPhysics.RevoluteJoint) and name == 'finger_joint':
                finger = prim
            elif prim.IsA(UsdPhysics.FixedJoint):
                fixed_joints.append(prim)
        if len(frames) != 6:
            raise RuntimeError(f'팔 관절 joint_1~6 을 다 찾지 못했습니다: {sorted(frames)}')
        self.finger = finger
        mount, self.base_path = self._mount(fixed_joints)
        self.model = plan_lib.ArmModel(mount, [frames[f'joint_{i}'] for i in range(1, 7)], TCP_OFFSET_M)
        print('[청소 데모] 경로 계산 중 (몇 초 걸림)...')
        self.params = plan_lib.CleanParams()
        self.plan = plan_lib.plan_cleaning(self.model, self.params)
        print(f'[청소 데모] 경로 {len(self.plan.segments)}구간, {self.plan.duration_sec:.0f}초, '
              f'IK 최대 오차 {self.plan.worst_ik_error_m * 1000:.1f} mm')
        self.base_world = self._world(self.base_path)
        self._make_tool()
        self._make_puddle()
        self.t, self.segment_name, self.cleaning_on, self.sub = 0.0, None, False, None

    # ── 준비 ──
    @staticmethod
    def _descendants(prim):
        from pxr import Usd
        return Usd.PrimRange(prim, Usd.TraverseInstanceProxies())

    def _mount(self, fixed_joints) -> tuple:
        """base_link → 팔 base_link 고정 관절."""
        from pxr import UsdPhysics
        for prim in fixed_joints:
            j = UsdPhysics.FixedJoint(prim)
            body0, body1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
            if body1 and str(body1[0]) == self.arm_base_path and body0:
                t0 = plan_lib.make_pose(_vec(j.GetLocalPos0Attr().Get()), _quat(j.GetLocalRot0Attr().Get()))
                t1 = plan_lib.make_pose(_vec(j.GetLocalPos1Attr().Get()), _quat(j.GetLocalRot1Attr().Get()))
                return t0 @ np.linalg.inv(t1), str(body0[0])
        raise RuntimeError(f'{self.arm_base_path} 를 베이스에 붙이는 FixedJoint 를 찾지 못했습니다')

    def _world(self, path) -> np.ndarray:
        from pxr import Usd, UsdGeom
        prim = self.stage.GetPrimAtPath(path)
        return _to_numpy(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))

    def _make_tool(self):
        """액체 흡입기 모양 (물리 없음): 흡입구 → 막대 → 손잡이. 원점 = 흡입구 바닥, z = 위."""
        from pxr import Gf, UsdGeom
        p = self.params
        path = f'{DEMO_ROOT}/LiquidVacuum'
        if self.stage.GetPrimAtPath(path):
            self.stage.RemovePrim(path)
        tool = UsdGeom.Xform.Define(self.stage, path)
        parts = [('Nozzle', 0.045, 0.0, 0.06, (0.10, 0.48, 0.88)),
                 ('Wand', 0.02, 0.06, p.grasp_from_bottom_m - 0.05, (0.75, 0.77, 0.80)),
                 ('Handle', 0.018, p.grasp_from_bottom_m - 0.05, p.tool_length_m, (0.10, 0.48, 0.88))]
        for name, radius, z0, z1, color in parts:
            cyl = UsdGeom.Cylinder.Define(self.stage, f'{path}/{name}')
            cyl.CreateRadiusAttr(radius)
            cyl.CreateHeightAttr(z1 - z0)
            cyl.CreateAxisAttr('Z')
            cyl.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            UsdGeom.XformCommonAPI(cyl).SetTranslate(Gf.Vec3d(0, 0, (z0 + z1) / 2))
        self.tool_op = tool.MakeMatrixXform()
        self._set_tool(self.plan.tool_rest)

    def _set_tool(self, tool_in_base: np.ndarray):
        self.tool_op.Set(_to_gf(self.base_world @ tool_in_base))

    def _make_puddle(self):
        """로봇 앞 바닥의 웅덩이 (작은 셀 여러 개, 흡입구가 지나가면 줄어든다)."""
        from pxr import Gf, UsdGeom
        root = f'{DEMO_ROOT}/Puddle'
        if self.stage.GetPrimAtPath(root):
            self.stage.RemovePrim(root)
        UsdGeom.Xform.Define(self.stage, root)
        cx, cy = PUDDLE_CENTER_M
        rx, ry = PUDDLE_RADIUS_M
        floor_z = self.params.floor_z_m + 0.002
        self.cells = []
        for i, x in enumerate(np.arange(cx - rx, cx + rx + 1e-6, PUDDLE_CELL_M)):
            for k, y in enumerate(np.arange(cy - ry, cy + ry + 1e-6, PUDDLE_CELL_M)):
                if ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2 > 1.0:
                    continue
                world = self.base_world @ np.array([x, y, floor_z, 1.0])
                cell = UsdGeom.Cylinder.Define(self.stage, f'{root}/c_{i}_{k}')
                cell.CreateRadiusAttr(PUDDLE_CELL_M * 0.62)
                cell.CreateHeightAttr(0.003)
                cell.CreateAxisAttr('Z')
                cell.CreateDisplayColorAttr([Gf.Vec3f(*LEAK_COLOR)])
                UsdGeom.XformCommonAPI(cell).SetTranslate(Gf.Vec3d(*world[:3]))
                self.cells.append({'xy': np.array([x, y]), 'depth': PUDDLE_DEPTH_M, 'prim': cell})
        print(f'[청소 데모] 바닥 웅덩이 셀 {len(self.cells)}개 (base_link 기준 중심 {PUDDLE_CENTER_M} m)')

    # ── 실행 ──
    def start(self):
        import omni.kit.app
        import omni.timeline
        timeline = omni.timeline.get_timeline_interface()
        if not timeline.is_playing():
            timeline.play()
        self.timeline = timeline
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._on_update, name='clean_floor_demo')
        print('[청소 데모] 시작')
        return self

    def stop(self):
        self.sub = None
        self._cleaning(False, None)
        print('[청소 데모] 멈춤')

    def _on_update(self, event):
        if not self.timeline.is_playing():
            return       # 일시정지 중에는 경로 시간도 멈춘다
        dt = float(event.payload.get('dt', 1 / 60)) if hasattr(event, 'payload') else 1 / 60
        self.t += min(dt, 0.1)
        q, seg = self.plan.sample(self.t)
        if seg.name != self.segment_name:
            self.segment_name = seg.name
            print(f'[청소 데모] t={self.t:5.1f}s  {seg.name}')
        self._send_joints(q, seg.gripper_closed)
        tool = self.model.fk(q) @ self.plan.tool_in_tcp if seg.tool_attached else self.plan.tool_rest
        self._set_tool(tool)
        nozzle = tool[:3, 3]
        self._cleaning(seg.cleaning, nozzle)
        if seg.cleaning:
            self._suck(nozzle, dt)
        if self.t >= self.plan.duration_sec:
            left = sum(1 for c in self.cells if c['depth'] > 0)
            print(f'[청소 데모] 끝. 남은 웅덩이 셀 {left}/{len(self.cells)}')
            self.stop()

    def _send_joints(self, q, closed: bool):
        from pxr import UsdPhysics
        for i, angle in enumerate(q):
            UsdPhysics.DriveAPI(self.joint_prims[f'joint_{i + 1}'], 'angular').GetTargetPositionAttr().Set(
                math.degrees(float(angle)))
        if self.finger is not None:
            UsdPhysics.DriveAPI(self.finger, 'angular').GetTargetPositionAttr().Set(
                FINGER_CLOSED_DEG if closed else FINGER_OPEN_DEG)

    def _suck(self, nozzle_base, dt):
        """흡입구 반경 안 셀의 깊이를 줄이고, 0 이 되면 숨긴다."""
        for c in self.cells:
            if c['depth'] > 0 and np.linalg.norm(c['xy'] - nozzle_base[:2]) < self.params.nozzle_radius_m:
                c['depth'] -= SUCTION_RATE_MPS * dt
                if c['depth'] <= 0:
                    c['prim'].MakeInvisible()

    def _cleaning(self, on: bool, nozzle_base):
        """팀원 오염 에셋(spill_live)이 있으면 같은 흡입 위치를 넘긴다."""
        if self.spill is None:
            return
        if on:
            world = self.base_world @ np.append(nozzle_base, 1.0)
            self.spill.begin_cleaning(x=float(world[0]), y=float(world[1]),
                                      radius=self.params.nozzle_radius_m, depth_rate=SUCTION_RATE_MPS)
        elif self.cleaning_on:
            self.spill.end_cleaning()
        self.cleaning_on = on


def start(spill=None) -> CleanFloorDemo:
    """Script Editor 에서: demo = start()  /  멈추기: demo.stop()."""
    return CleanFloorDemo(spill).start()


if 'omni.kit.app' in sys.modules and __name__ == '__main__':
    demo = start(globals().get('spill'))
