"""
새는 탱크의 아래 밸브에서 포물선으로 뿜어 나오는 모습 (팀 에셋 assets/contamination/Jet_Spill.usda + jet_spill_live.py).

바닥 누출 웅덩이는 leak_scenario 의 Viscous_Spill 이 그대로 맡고, 여기서는 밸브가 열려 있는 동안 나오는 줄기만 그린다.
우리 밸브 손잡이는 valve_sim_setup 이 따로 만든 강체라 IBC 의 BottomHandle 을 읽지 않고, 그 각도를 매 프레임 넣어 준다.

- 손잡이가 JET_MIN_OPEN_DEG 보다 열려 있으면 뿜고, 그 아래로 닫히면 새 줄기만 멈춘다 (팀원 규칙: -33° 부터 분출).
- 다 열렸을 때(OPEN_DEG) 줄기가 바닥 누출 가운데에 떨어지게 사거리를 맞춘다. 덜 열리면 그만큼 짧아진다.
"""
import math
from typing import Optional

import numpy as np

JET_MIN_OPEN_DEG = 33.0      # 이보다 덜 열리면 뿜지 않는다 (팀원 Jet_Spill 규칙)
FULL_OPEN_DEG = 90.0         # 에셋의 레버 최대 개방 (0° ~ -90°)
MIN_RANGE_M = 0.05           # 밸브와 누출 가운데가 거의 겹쳐도 사거리가 0 이 되지 않게


def jet_pose(outlet_xyz, spill_xy) -> tuple:
    """
    줄기를 놓을 자리. 반환: (x m, y m, z m, 방향 yaw °, 다 열렸을 때 사거리 m).

    에셋의 +x 가 뿜는 방향이라, 밸브에서 바닥 누출 가운데로 향하게 돌린다.
    """
    dx, dy = float(spill_xy[0]) - float(outlet_xyz[0]), float(spill_xy[1]) - float(outlet_xyz[1])
    distance = max(math.hypot(dx, dy), MIN_RANGE_M)
    return (float(outlet_xyz[0]), float(outlet_xyz[1]), float(outlet_xyz[2]),
            math.degrees(math.atan2(dy, dx)), distance)


def should_spray(open_deg: float) -> bool:
    """손잡이가 이만큼(°, 0 = 닫힘) 열려 있으면 뿜는다."""
    return open_deg >= JET_MIN_OPEN_DEG


class LeakJet:
    """줄기 하나. leak_scenario 가 만들고, 매 프레임 update, 누출을 치울 때 remove."""

    def __init__(self, stage, path: str, outlet_xyz, spill_xy):
        """outlet_xyz: 새는 밸브 손잡이 자리 (월드 m). spill_xy: 바닥 누출 가운데 (월드 m)."""
        import jet_spill_live
        from pxr import Gf, UsdGeom
        import os
        asset = os.path.join(os.path.dirname(jet_spill_live.__file__), 'Jet_Spill.usda')
        x, y, z, yaw_deg, self.full_range_m = jet_pose(outlet_xyz, spill_xy)
        prim = UsdGeom.Xform.Define(stage, path).GetPrim()
        prim.GetReferences().AddReference(asset)
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        xform.AddRotateZOp().Set(yaw_deg)
        prim.GetAttribute('spill:maxRangeM').Set(float(self.full_range_m))
        self.stage, self.path = stage, path
        # bottom_handle_path 를 주지 않는다: 각도는 update 로 넣는다 (위 설명)
        self.controller = jet_spill_live.JetSpillController(stage, path)
        self.spraying: Optional[bool] = None
        print(f'[누출] 밸브 줄기 ({x:.2f}, {y:.2f}, {z:.2f}) 방향 {yaw_deg:.0f}° 사거리 {self.full_range_m:.2f} m')

    def update(self, dt_sec: float, open_deg: float) -> None:
        """open_deg: 지금 손잡이 열림 (°, 0 = 닫힘)."""
        spray = should_spray(open_deg)
        self.controller.set_lever_angle(-float(np.clip(open_deg, 0.0, FULL_OPEN_DEG)))
        if spray != self.spraying:
            if spray:
                self.controller.start()
            else:
                self.controller.resolve()          # 떠 있던 방울은 마저 떨어진다
            if self.spraying is not None:
                print(f'[누출] 밸브 {open_deg:.0f}°: 줄기 {"뿜음" if spray else "멈춤"}')
            self.spraying = spray
        self.controller.advance(dt_sec)

    def remove(self) -> None:
        """줄기 prim 을 지운다."""
        from isaac_common import usd_utils
        self.controller.resolve()
        usd_utils.remove_prim_if_exists(self.stage, self.path)
