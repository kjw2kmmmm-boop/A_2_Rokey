"""One supervised two-IBC transport test in Isaac Sim."""
import asyncio
import math

import numpy as np
import omni.timeline
import omni.usd
from pxr import Gf, UsdGeom
from isaacsim.core.utils.types import ArticulationAction

from forklift_isaac import IsaacForklift, Waypoint


class CycleForklift(IsaacForklift):
    direct_control = False

    def _step(self, dt):
        if not self.direct_control:
            super()._step(dt)

    def _apply(self, speed, steer):
        super()._apply(float(np.clip(speed, -0.14, 0.14)), steer)


class Cycle:
    def __init__(self):
        self.driver = CycleForklift()
        self.stage = self.driver.stage
        self.timeline = omni.timeline.get_timeline_interface()
        self.body = self.stage.GetPrimAtPath("/World/Forklift/body")
        root = "/World/IBC"
        paths = {
            "S_1": f"{root}/Storage/South_1",
            "S_2": f"{root}/Storage/South_2",
            "A": f"{root}/Filling/North_4",
            "B": f"{root}/Filling/South_4",
        }
        self.slots = {name: self.stage.GetPrimAtPath(path) for name, path in paths.items()}
        missing = [name for name, prim in self.slots.items() if not prim]
        if missing:
            self.driver.detach()
            raise RuntimeError("배치 프림 누락: " + ", ".join(missing))
        self.tank = self.slots["S_1"]
        self.art = self.driver.articulation
        self.lift = np.array([self.art.get_dof_index("lift_joint")])
        self.driver.set_obstacle(False)
        self.task = None

    def _check(self):
        if not self.timeline.is_playing() or omni.usd.get_context().get_stage() != self.stage:
            raise RuntimeError("시험 씬이 재생 중이어야 합니다.")

    def _snapshot(self):
        self._check()
        cache = UsdGeom.XformCache()
        pose = cache.GetLocalToWorldTransform(self.body)
        chassis = np.array(pose.ExtractTranslation()[:2])
        heading = pose.TransformDir(Gf.Vec3d(-1, 0, 0)).GetNormalized()
        forward = np.array(heading[:2])
        pallet = np.array(cache.GetLocalToWorldTransform(self.tank).ExtractTranslation())
        return chassis + 0.65 * forward, forward, pallet

    async def _drive_to(self, xy, reverse=False):
        done = asyncio.get_running_loop().create_future()

        def finish(result):
            if not done.done():
                done.set_result(result)

        self.driver.follow([Waypoint(float(xy[0]), float(xy[1]), reverse)], finish)
        if await asyncio.wait_for(done, 110) != "ok":
            raise RuntimeError("경유점 주행 실패")

    async def _pivot(self, target_deg):
        self.driver.direct_control = True
        self.driver.hold_angle = None
        target = math.radians(target_deg)
        try:
            axle_start, forward, _ = self._snapshot()
            initial = math.atan2(forward[1], forward[0])
            error = math.atan2(math.sin(target - initial), math.cos(target - initial))
            if abs(error) < math.radians(3):
                return
            steer = math.copysign(math.radians(85), error)
            self.driver._apply(0.0, steer)
            await asyncio.sleep(2.0)
            actual = float(self.art.get_joint_positions()[self.driver.swivel[0]])
            if abs(actual - steer) > math.radians(3):
                raise RuntimeError("85° 조향 미도달")
            deadline = asyncio.get_running_loop().time() + 115.0
            while asyncio.get_running_loop().time() < deadline:
                axle, forward, _ = self._snapshot()
                yaw = math.atan2(forward[1], forward[0])
                error = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
                if np.linalg.norm(axle - axle_start) > 0.28:
                    raise RuntimeError("회전 중 전륜 기준점 이동이 0.28 m를 초과했습니다.")
                if abs(error) < math.radians(3):
                    return
                self.driver._apply(
                    0.075 if abs(error) > math.radians(15) else 0.035,
                    math.copysign(math.radians(85), error),
                )
                await asyncio.sleep(0.05)
            raise RuntimeError("방향 전환 시간 초과")
        finally:
            if self.timeline.is_playing() and omni.usd.get_context().get_stage() == self.stage:
                self.driver._apply(0, 0)
            self.driver.direct_control = False

    async def _lift_to(self, target):
        start = float(self.art.get_joint_positions()[self.lift[0]])
        for z in np.linspace(start, target, 41)[1:]:
            self._check()
            self.art.apply_action(ArticulationAction(
                joint_positions=np.array([z]), joint_indices=self.lift))
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.4)
        if abs(float(self.art.get_joint_positions()[self.lift[0]]) - target) > 0.025:
            raise RuntimeError("승강 관절이 목표 높이에 도달하지 못했습니다.")

    async def _dock(self, pallet_xy, forward):
        axle, heading, _ = self._snapshot()
        if float(heading @ forward) < math.cos(math.radians(12)):
            raise RuntimeError("도킹 방향 오차가 12°를 넘습니다.")
        # 성공한 수동 이송에서 관측한 전륜축 → 팔레트 중심 간격.
        await self._drive_to(pallet_xy - 0.74 * forward)

    async def _pickup(self, xy, forward):
        _, _, before = self._snapshot()
        await self._lift_to(-0.08)
        await self._dock(xy, forward)
        await self._lift_to(0.12)
        _, _, after = self._snapshot()
        if after[2] - before[2] < 0.035:
            raise RuntimeError("IBC가 포크와 함께 올라오지 않았습니다.")
        axle, _, _ = self._snapshot()
        await self._retreat(axle, forward)
        _, _, carried = self._snapshot()
        if carried[2] - before[2] < 0.035 or np.linalg.norm(carried[:2] - after[:2]) < 0.8:
            raise RuntimeError("후진 중 IBC가 함께 이송되지 않았습니다.")

    async def _drop(self, xy, forward, floor_z):
        await self._dock(xy, forward)
        await self._lift_to(-0.08)
        axle, _, landed = self._snapshot()
        if abs(landed[2] - floor_z) > 0.035 or np.linalg.norm(landed[:2] - xy) > 0.16:
            raise RuntimeError("하역 후 IBC 높이 또는 중심 위치가 허용 범위를 벗어났습니다.")
        await self._retreat(axle, forward)
        _, _, after = self._snapshot()
        if np.linalg.norm(after - landed) > 0.035:
            raise RuntimeError("포크 인출 중 IBC가 이동했습니다.")

    async def _retreat(self, axle, forward):
        distance = (axle[1] - 3.5) / forward[1]
        if distance < 0.8:
            raise RuntimeError("통로까지 직선 후진할 공간을 확보하지 못했습니다.")
        await self._drive_to(axle - distance * forward, reverse=True)

    async def _go_to_slot(self, xy, forward):
        axle, _, _ = self._snapshot()
        dx = xy[0] - axle[0]
        if abs(dx) > 0.07:
            await self._pivot(0 if dx > 0 else 180)
            axle, _, _ = self._snapshot()
            await self._drive_to((xy[0], axle[1]))
        await self._pivot(90 if forward[1] > 0 else -90)

    def _slot_position(self, name):
        return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(
            self.slots[name]).ExtractTranslation())

    def _direction(self, name):
        return np.array([0.0, 1.0 if name == "A" else -1.0])

    async def run(self):
        """Move two separate pallets and return each to its original storage slot."""
        plan = (
            ("S_1", "S_1", "A"),
            ("S_2", "S_2", "B"),
            ("S_1", "A", "S_1"),
            ("S_2", "B", "S_2"),
        )
        positions = {name: self._slot_position(name) for name in self.slots}
        print("[TEST] 지게차 이송 안정성 검증 — 고정 경로 / 작업 완료 신호 모의")
        try:
            for step, (tank_id, source, target) in enumerate(plan, 1):
                self.tank = self.slots[tank_id]
                print(f"[TEST {step}/4] {tank_id}: {source} → {target}")
                if source in ("A", "B"):
                    print(f"[TEST] {source} 작업 완료 및 배관 분리 모의")
                if step != 1:
                    await self._go_to_slot(positions[source][:2], self._direction(source))
                _, _, actual = self._snapshot()
                if np.linalg.norm(actual[:2] - positions[source][:2]) > 0.16:
                    raise RuntimeError(f"{tank_id} IBC가 {source}에 없습니다.")
                await self._pickup(actual[:2], self._direction(source))
                await self._go_to_slot(positions[target][:2], self._direction(target))
                await self._drop(positions[target][:2], self._direction(target), positions[tank_id][2])
            print("[TEST 완료] 두 IBC 모두 원래 보관 칸으로 복귀")
        except Exception as exc:
            print(f"[TEST 중단] {exc}")
        finally:
            if self.timeline.is_playing() and omni.usd.get_context().get_stage() == self.stage:
                self.driver.stop()

    def stop(self):
        if self.task and not self.task.done():
            self.task.cancel()
        if self.timeline.is_playing() and omni.usd.get_context().get_stage() == self.stage:
            self.driver.stop()


def start():
    cycle = Cycle()
    cycle.task = asyncio.ensure_future(cycle.run())
    return cycle
