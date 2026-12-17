"""N_1을 300 L까지 채운 뒤 기존 에셋으로 하단 밸브 유출을 시연한다."""
import json
import sys

import numpy as np
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics
from std_msgs.msg import String
from solvent.common.constants import LEAK_EVENT_TOPIC
from solvent.common.payloads import leak_event

ASSETS = Path(__file__).resolve().parents[2] / 'assets/contamination'
SPILL_VOLUME_L = 1.0e9  # 시연: 유출 끔 (원래 300.0)
TEST_ANGLE_DEG = -37.5
OPEN_TOLERANCE_DEG = 2.0
OPEN_TIMEOUT_SEC = 3.0
DRIVE_STIFFNESS = 30.0
DRIVE_DAMPING = 3.0
DRIVE_TORQUE_LIMIT = 8.0
# 기존 North_1 분출점 (3.10, 5.48, 0.30)을 탱크 베이스 기준으로 옮긴 값이다.
OUTLET_IN_BASE_M = (0.0, -0.52, 0.30)


class TankJetRehearsal:
    """주입량 트리거와 탱크의 실제 분출구·레버를 연결한다."""

    def __init__(self, stage, facility, tank_path, evidence, node, run_id):
        sys.path.insert(0, str(ASSETS))
        from horizn_spill_north1 import BOTTOM_HANDLE_PATH, FLOOR_PATH, JET_SPILL_PATH, JET_ASSET_PATH
        from jet_spill_live import JET_RESTART_DEG, install
        self.flow_start_deg = -JET_RESTART_DEG

        self.stage = stage
        self.facility = facility
        self.tank_path = tank_path
        self.evidence = evidence
        self.event_id = f'{run_id}-jet-N_1-A'
        self.publisher = node.create_publisher(String, LEAK_EVENT_TOPIC, 10)
        self.started = None
        self.released = False
        self.reported_puddle = False
        self.reported_open = False
        self.base = stage.GetPrimAtPath(tank_path)
        joint = stage.GetPrimAtPath(f'{BOTTOM_HANDLE_PATH.rsplit("/", 1)[0]}/Joints/BottomHandleJoint')
        if not self.base or not joint.IsA(UsdPhysics.RevoluteJoint):
            raise RuntimeError('N_1 베이스 또는 하단 레버 관절이 없습니다.')
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self.drive = UsdPhysics.DriveAPI.Apply(joint, 'angular')
            self.drive.CreateTypeAttr('force')
            self.drive.CreateStiffnessAttr(DRIVE_STIFFNESS)
            self.drive.CreateDampingAttr(DRIVE_DAMPING)
            self.drive.CreateMaxForceAttr(DRIVE_TORQUE_LIMIT)
            self.target = self.drive.CreateTargetPositionAttr(0.0)
            prim = UsdGeom.Xform.Define(stage, JET_SPILL_PATH).GetPrim()
            if not prim.GetReferences().AddReference(JET_ASSET_PATH):
                raise RuntimeError('기존 Jet_Spill 에셋을 연결하지 못했습니다.')
            emitter = UsdGeom.Xformable(prim)
            emitter.ClearXformOpOrder()
            self.pose = emitter.AddTransformOp()
        self.controller = install(JET_SPILL_PATH, floor_path=FLOOR_PATH,
                                  bottom_handle_path=BOTTOM_HANDLE_PATH)
        self.controller.detach()

    def step(self, now, dt):
        """실제 공급량과 레버 자세를 관측하고 배송된 탱크에서 분출시킨다."""
        if self.started is None:
            fill = self.facility.supply_observation('A')
            if (fill.state.name != 'FLOWING' or fill.volume_l < SPILL_VOLUME_L
                    or self.facility.connected_tank_path('A') != self.tank_path):
                return
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                self.target.Set(TEST_ANGLE_DEG)
            self.started = now
            # 연결된 실측 레버가 에셋의 개방 임계각을 넘어야 실제로 분출된다.
            self.controller.start()
            self.evidence.write(event='leak_trigger', station='A', tank='N_1', sim_sec=now,
                                volume_l=fill.volume_l, target_valve_deg=TEST_ANGLE_DEG)
        base = UsdGeom.XformCache().GetLocalToWorldTransform(self.base)
        local = Gf.Matrix4d(1.0).SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), -90.0))
        local.SetTranslateOnly(Gf.Vec3d(*OUTLET_IN_BASE_M))
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.pose.Set(local * base)
        handle = self.controller._read_bottom_handle_deg()
        if handle is not None and handle <= self.flow_start_deg and not self.reported_open:
            self.reported_open = True
            self.evidence.write(event='leak_valve_observed', station='A', sim_sec=now,
                                angle_deg=handle)
        if not self.released:
            settled = handle is not None and abs(handle - TEST_ANGLE_DEG) <= OPEN_TOLERANCE_DEG
            expired = now - self.started >= OPEN_TIMEOUT_SEC
            if settled or (expired and self.reported_open):
                # 개방 후 구동 토크를 제거해 실제 대응 로봇이 밸브를 잠글 수 있다.
                with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                    self.drive.GetStiffnessAttr().Set(0.0)
                    self.drive.GetDampingAttr().Set(0.0)
                    self.drive.GetMaxForceAttr().Set(0.0)
                self.released = True
                self.evidence.write(event='leak_valve_drive_released', station='A', sim_sec=now,
                                    angle_deg=handle, reached_command_angle=settled)
            elif expired:
                with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                    self.target.Set(0.0)
                self.controller.resolve()
                self.released = True
                self.evidence.write(event='leak_valve_timeout', station='A', sim_sec=now,
                                    angle_deg=handle)
        self.controller.advance(dt)
        if self.controller.model.puddle.landed and not self.reported_puddle:
            self.reported_puddle = True
            self.evidence.write(event='leak_puddle_observed', station='A', sim_sec=now,
                                landed=int(self.controller.model.puddle.landed),
                                emitter_m=self.controller.model.emitter)

            puddle = self.controller.model.puddle
            wet = puddle.h > 0.
            if not np.any(wet):
                self.reported_puddle = False
                return
            x = float(np.average(puddle.x[wet], weights=puddle.h[wet]))
            y = float(np.average(puddle.y[wet], weights=puddle.h[wet]))
            payload = leak_event(self.event_id, 'Filling_A', 'detected', 'isaac_jet',
                                 x, y, tank_id='N_1')
            self.publisher.publish(String(data=json.dumps(payload)))
            self.evidence.write(event='JET_LEAK_EVENT', sim_sec=now, **payload)
