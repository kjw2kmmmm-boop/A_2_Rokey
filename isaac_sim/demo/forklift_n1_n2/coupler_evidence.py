"""시연 중 실제 강체의 안착 및 주입 관측을 JSONL에 기록한다."""
import json
from math import acos, hypot

import numpy as np
from pxr import UsdGeom


class CouplerEvidence:
    """안착 목표 보정과 실제 연결 및 공급 관측을 수집한다."""

    def __init__(self, stage, observer, couplers, tanks, facility, log):
        self.stage = stage
        self.observer = observer
        self.couplers = couplers
        self.tanks = tanks
        self.facility = facility
        self.log = log
        self.corrected = set()
        self.last = {}
        self.targets = {}

    def write(self, **fields):
        with self.log.open("a") as output:
            output.write(json.dumps(fields, allow_nan=False) + "\n")

    def frames(self, station):
        _, path = self.tanks[station]
        tank = self.observer.body_matrix(path)
        pipe = self.observer.body_matrix(self.couplers[station])
        if tank is None or pipe is None:
            return None
        neck, lip, _ = self.observer._necks[path]
        mating, markers = self.observer._seats[station]
        return tank @ neck, pipe, lip, mating, markers

    def correction(self, station, prim, current, endpoint, code):
        """현재 물리 자세에서 최종 스트로크의 세계 좌표 잔차를 추정한다."""
        if station in self.corrected or station not in self.tanks:
            return None
        sample = self.frames(station)
        if sample is None:
            return None
        neck, pipe, lip, mating, markers = sample
        cache = UsdGeom.XformCache()
        prefix = np.asarray(cache.GetParentToWorldTransform(prim)).T
        for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
            if op.GetOpName() == "xformOp:translate:stroke":
                break
            prefix = prefix @ np.asarray(op.GetOpTransform(0)).T
        else:
            return None
        basis = prefix[:3, :3]
        neck_from_pipe = np.linalg.solve(neck, pipe)
        remaining = basis @ (np.asarray(endpoint) - np.asarray(current))
        in_neck = np.linalg.solve(neck[:3, :3], remaining)
        center = (neck_from_pipe @ mating)[:3, 3] + in_neck
        heights = (neck_from_pipe @ markers)[2] + in_neck[2] - lip
        residual = np.array([-center[0], -center[1], -(heights.max() + heights.min()) / 2])
        offset = np.linalg.solve(basis, neck[:3, :3] @ residual)
        if not np.isfinite(offset).all():
            return None
        accepted = bool(hypot(*offset[:2]) <= .025 and abs(offset[2]) <= .025)
        self.write(event="descent", station=station, tank=self.tanks[station][0], code=code,
                   neck_world=neck.tolist(), pipe_world=pipe.tolist(),
                   predicted_xy_mm=float(np.linalg.norm(center[:2]) * 1000),
                   predicted_heights_mm=(heights * 1000).tolist(),
                   stroke_offset_mm=(offset * 1000).tolist(), accepted=accepted)
        self.corrected.add(station)
        return offset if accepted else None

    def record(self, now, active):
        for station, (expected, path) in self.tanks.items():
            command = active.get(station) or {}
            if command.get("target_l") is not None:
                self.targets[station] = command["target_l"]
            if not self.facility.pipe_at(station, "deployed"):
                continue
            sample = self.frames(station)
            if sample is None:
                continue
            neck, pipe, lip, mating, markers = sample
            observed_path = self.facility.connected_tank_path(station)
            supply = self.facility.supply_observation(station)
            signature = (observed_path, supply.state)
            previous, stamp = self.last.get(station, (None, -1.0))
            if signature == previous and now - stamp < 1.0:
                continue
            self.last[station] = signature, now
            relative = np.linalg.solve(neck, pipe)
            anchor = relative @ mating
            heights = (relative @ markers)[2] - lip
            self.write(event="station", sim_sec=now, station=station, expected=expected,
                       connected=next((tank for tank, body in self.observer.tank_paths.items()
                                       if body == observed_path), None),
                       xy_mm=float(np.linalg.norm(anchor[:2, 3]) * 1000),
                       max_height_mm=float(np.abs(heights).max() * 1000),
                       tilt_rad=acos(float(np.clip(anchor[2, 2], -1., 1.))),
                       flow=supply.state.name, volume_l=supply.volume_l,
                       target_l=self.targets.get(station))
