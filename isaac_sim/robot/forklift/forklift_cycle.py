"""One supervised two-IBC transport test in Isaac Sim."""
import asyncio
import json
import math
import tempfile
import time
import traceback
from pathlib import Path

import numpy as np
import omni.timeline
import omni.usd
from pxr import Gf, UsdGeom
from isaacsim.core.utils.types import ArticulationAction

from forklift_isaac import IsaacForklift, Waypoint
import forklift_lane as lane

# 제자리 회전: 3°에서 멈추면 늘 한쪽으로 2.9° 치우쳐 끝났다(2026-12-13 반복 시험 9회).
TURN_TOLERANCE_DEG = 2.0
TURN_SPEED_FAR = 0.075      # 오차 15° 초과 (CycleForklift._apply 입력 단위)
TURN_SPEED_NEAR = 0.035     # 오차 5° 초과
TURN_SPEED_FINE = 0.02      # 마지막 5° 이내: 허용치 안에서 멈추도록 천천히
TURN_FINE_DEG = 5.0

# 차로 도킹: 점 하나를 따라가던 방식은 끝 방향을 맞추지 않아 하역이 +8.5° 돌아갔다.
DOCK_AXLE_TO_PALLET_M = 0.74          # 성공한 수동 이송에서 관측한 전륜축 → 팔레트 중심
DOCK_FINAL_LATERAL_M = 0.02
DOCK_FINAL_HEADING_DEG = 1.0
DOCK_GATE_LATERAL_M = 0.02            # 포크가 팔레트에 닿는 구간에 들어가기 전 조건
DOCK_GATE_HEADING_DEG = 1.5
DOCK_FORK_CONTACT_REMAINING_M = 1.0   # 목표까지 이 거리 안이면 포크가 팔레트에 닿을 수 있다(추정)
DOCK_GATE_MARGIN_M = 0.05             # 한 제어 주기 이동(최대 약 1.2 cm)+관성만큼 앞에서 판정한다
DOCK_PALLET_PRESENT_M = 0.16          # 목표에 IBC가 있으면 인양 도킹으로 본다
DOCK_ABORT_LATERAL_M = 0.15           # 이보다 벗어나면 보정하지 않고 정지한다
DOCK_ABORT_HEADING_DEG = 12.0
DOCK_BACKOFF_M = 0.6
DOCK_AISLE_CENTER_Y_M = 3.5           # _retreat와 같은 주 통로 중심선
DOCK_AISLE_CLEARANCE_M = 0.1
DOCK_MAX_ATTEMPTS = 3
DOCK_MIN_SPEED = 0.02
DOCK_MAX_SPEED = 0.08
DOCK_STOP_M = 0.005
DOCK_CONTROL_PERIOD_S = 0.05
DOCK_PASS_TIMEOUT_S = 60.0
# 주 통로 주행: 회전 뒤 축이 중심선(y=3.5)에서 약 0.39 m 남쪽에 남은 채 직진하던 것을
# 중심선 따라가기로 바꾼다. 8°로 비스듬히 붙어 7.3 m 구간의 앞 2.8 m 안에 중심선에 올라탄다.
AISLE_MAX_SPEED = 0.14                # 기존 경유점 주행 상한과 같다(CycleForklift._apply 입력 단위)
AISLE_APPROACH_DEG = 8.0
AISLE_ABORT_LATERAL_M = 0.5           # 통로 실선은 중심선 ±0.6 m
AISLE_ABORT_HEADING_DEG = 15.0
STEER_SETTLE_TOLERANCE_DEG = 3.0
# 회전 직후 조향 바퀴가 85° 근처에 남아 반대쪽 30°대까지 돌릴 수 있다(85° 이동에 약 2 s 관측).
STEER_SETTLE_TIMEOUT_S = 5.0


class CycleForklift(IsaacForklift):
    direct_control = False

    def _step(self, dt):
        if not self.direct_control:
            super()._step(dt)

    def _apply(self, speed, steer):
        super()._apply(3.0 * float(np.clip(speed, -0.14, 0.14)), steer)


class Cycle:
    def __init__(self, log_path):
        self.log_path = Path(log_path)
        self.phase = "initialization"
        self.driver = CycleForklift()
        self.stage = self.driver.stage
        self.timeline = omni.timeline.get_timeline_interface()
        self.body = self.stage.GetPrimAtPath("/World/Forklift/body")
        root = "/World/IBC"
        paths = {
            "N_1": f"{root}/Storage/North_1",
            "N_2": f"{root}/Storage/North_2",
            "A": f"{root}/Filling/North_4",
            "B": f"{root}/Filling/South_4",
        }
        self.slots = {name: self.stage.GetPrimAtPath(path) for name, path in paths.items()}
        missing = [name for name, prim in self.slots.items() if not prim]
        if missing:
            self.driver.detach()
            raise RuntimeError("배치 프림 누락: " + ", ".join(missing))
        self.tank = self.slots["N_1"]
        self.driver.on_error = self._on_control_error
        self.art = self.driver.articulation
        self.lift = np.array([self.art.get_dof_index("lift_joint")])
        self.driver.set_obstacle(False)
        self.task = None

    def _log(self, event, **details):
        record = {"time": round(time.time(), 3), "sim_time_s": self.timeline.get_current_time(), "phase": self.phase,
                  "event": event, "ibc": str(self.tank.GetPath()), **details}
        with self.log_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
        print(f"[TEST {self.phase}] {event} | {json.dumps(details, ensure_ascii=False)}")

    def _measurements(self):
        axle, forward, pallet = self._snapshot()
        return {
            "axle_xy_m": axle.tolist(),
            "heading_xy": forward.tolist(),
            "ibc_xyz_m": pallet.tolist(),
            "lift_position_m": float(self.art.get_joint_positions()[self.lift[0]]),
            "lift_velocity_m_s": float(self.art.get_joint_velocities()[self.lift[0]]),
            "steer_deg": math.degrees(float(self.art.get_joint_positions()[self.driver.swivel[0]])),
            "wheel_rad_s": float(self.art.get_joint_velocities()[self.driver.drive[0]]),
        }

    def _on_control_error(self, error, stack):
        self._log("physics_callback_failed", error=error, traceback=stack)

    def _check(self):
        if self.driver.failure:
            raise RuntimeError(self.driver.failure)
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

        goal = [float(xy[0]), float(xy[1])]
        self._log("drive_start", goal_xy_m=goal, reverse=reverse, **self._measurements())
        self.driver.follow([Waypoint(*goal, reverse)], finish)
        try:
            result = await asyncio.wait_for(done, 110)
        except TimeoutError as exc:
            raise RuntimeError(f"주행 시간 초과: 목표 {goal}, 후진={reverse}") from exc
        self._log("drive_result", goal_xy_m=goal, result=result, **self._measurements())
        if result != "ok":
            raise RuntimeError(f"경유점 주행 실패: 목표 {goal}, 후진={reverse}")
        await self._wait_until_still("주행 종료")

    async def _wait_until_still(self, reason):
        deadline = asyncio.get_running_loop().time() + 10
        previous_axle = None
        stable_samples = 0
        while asyncio.get_running_loop().time() < deadline:
            measured = self._measurements()
            axle = np.array(measured["axle_xy_m"])
            stable = (
                abs(measured["wheel_rad_s"]) <= 0.40
                and previous_axle is not None
                and np.linalg.norm(axle - previous_axle) <= 0.01
            )
            stable_samples = stable_samples + 1 if stable else 0
            if stable_samples >= 3:
                self._log("vehicle_still", reason=reason, **measured)
                return
            previous_axle = axle
            await asyncio.sleep(0.1)
        self._log("vehicle_still_timeout", reason=reason, **self._measurements())
        raise RuntimeError(f"{reason}: 차체와 후륜이 안정적으로 정지하지 않았습니다.")

    async def _pivot(self, target_deg):
        await self._turn(target_deg)
        await self._wait_until_still("회전 종료")

    async def _turn(self, target_deg):
        self._log("turn_start", target_deg=target_deg, **self._measurements())
        self.driver.direct_control = True
        self.driver.hold_angle = None
        target = math.radians(target_deg)
        try:
            axle_start, forward, _ = self._snapshot()
            initial = math.atan2(forward[1], forward[0])
            error = math.atan2(math.sin(target - initial), math.cos(target - initial))
            if abs(error) < math.radians(TURN_TOLERANCE_DEG):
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
                shift = float(np.linalg.norm(axle - axle_start))
                if shift > 0.28:
                    self._log("turn_displacement_exceeded", target_deg=target_deg,
                              start_axle_xy_m=axle_start.tolist(), shift_m=shift,
                              error_deg=math.degrees(error), **self._measurements())
                    raise RuntimeError("회전 중 전륜 기준점 이동이 0.28 m를 초과했습니다.")
                if abs(error) < math.radians(TURN_TOLERANCE_DEG):
                    self._log("turn_complete", target_deg=target_deg,
                              error_deg=math.degrees(error), **self._measurements())
                    return
                if abs(error) > math.radians(15):
                    speed = TURN_SPEED_FAR
                elif abs(error) > math.radians(TURN_FINE_DEG):
                    speed = TURN_SPEED_NEAR
                else:
                    speed = TURN_SPEED_FINE
                # 지나치면 조향을 반대로 170° 돌리는 대신 같은 조향각으로 후진해 되돌린다.
                self.driver._apply(math.copysign(speed, error * steer), steer)
                await asyncio.sleep(0.05)
            raise RuntimeError("방향 전환 시간 초과")
        finally:
            if (self.timeline.is_playing()
                    and omni.usd.get_context().get_stage() == self.stage
                    and self.art.get_joint_positions() is not None):
                self.driver._apply(0, 0)
            self.driver.direct_control = False

    async def _lift_to(self, target, action, *, pickup_floor_z=None):
        index = self.lift[0]
        start = float(self.art.get_joint_positions()[index])
        self._log("lift_start", action=action, target_m=target, **self._measurements())
        for z in np.linspace(start, target, 41)[1:]:
            self._check()
            self.art.apply_action(ArticulationAction(
                joint_positions=np.array([z]), joint_indices=self.lift))
            await asyncio.sleep(0.05)

        deadline = asyncio.get_running_loop().time() + 5.0
        stable = []
        for sample in range(55):
            self._check()
            measured = self._measurements()
            actual = measured["lift_position_m"]
            height = measured["ibc_xyz_m"][2]
            if pickup_floor_z is None:
                ready = abs(actual - target) <= 0.025
            else:
                ready = height - pickup_floor_z >= 0.035
            stable = (stable + [height])[-3:] if ready else []
            if sample % 5 == 0:
                self._log("lift_sample", action=action, target_m=target, **measured)
            if len(stable) == 3 and max(stable) - min(stable) <= 0.002:
                self._log("lift_complete", action=action, target_m=target,
                          joint_error_m=target - actual, **measured)
                return
            if asyncio.get_running_loop().time() >= deadline:
                break
            await asyncio.sleep(0.1)

        self._log("lift_failed", action=action, target_m=target,
                  pickup_floor_z_m=pickup_floor_z, **measured)
        raise RuntimeError(f"{action} 안정 조건 미충족: 목표 {target:+.4f}, 실제 {actual:+.4f} m")

    def _lane_error(self, target, forward):
        axle, heading, _ = self._snapshot()
        return lane.lane_error(axle, math.atan2(heading[1], heading[0]), target, forward)

    async def _settle_steer(self, steer):
        """Swing the rear wheel to the first command before rolling (it starts near ±85°)."""
        index = self.driver.swivel[0]
        deadline = asyncio.get_running_loop().time() + STEER_SETTLE_TIMEOUT_S
        while asyncio.get_running_loop().time() < deadline:
            self.driver._apply(0.0, steer)
            actual = float(self.art.get_joint_positions()[index])
            if abs(actual - steer) <= math.radians(STEER_SETTLE_TOLERANCE_DEG):
                return
            await asyncio.sleep(DOCK_CONTROL_PERIOD_S)
        raise RuntimeError("도킹 전 조향각이 명령에 도달하지 않았습니다.")

    async def _follow_lane(self, target, forward, stop_remaining, *, reverse=False,
                           guard_contact=False, max_speed=DOCK_MAX_SPEED,
                           approach_deg=90.0, abort_lateral_m=DOCK_ABORT_LATERAL_M,
                           abort_heading_deg=DOCK_ABORT_HEADING_DEG):
        """Drive along the lane line through target until remaining_m reaches stop_remaining.

        Returns "arrived", or "gate_blocked" when the forks would reach the pallet while
        misaligned (then the vehicle has stopped before touching it). Leaving the lane by
        more than abort_lateral_m / abort_heading_deg stops the vehicle with an error.
        """
        approach = math.radians(approach_deg)
        self._log("lane_start", target_xy_m=list(map(float, target)), reverse=reverse,
                  stop_remaining_m=float(stop_remaining), **self._measurements())
        self.driver.direct_control = True
        self.driver.hold_angle = None
        result = None
        try:
            await self._settle_steer(lane.lane_steer(self._lane_error(target, forward),
                                                     reverse=reverse,
                                                     max_approach_rad=approach))
            deadline = asyncio.get_running_loop().time() + DOCK_PASS_TIMEOUT_S
            while asyncio.get_running_loop().time() < deadline:
                error = self._lane_error(target, forward)
                if (abs(error.lateral_m) > abort_lateral_m
                        or abs(error.heading_rad) > math.radians(abort_heading_deg)):
                    raise RuntimeError(
                        f"도킹 차로 이탈: 옆 {error.lateral_m:+.3f} m, "
                        f"방향 {math.degrees(error.heading_rad):+.1f}°")
                if (guard_contact and not reverse
                        and error.remaining_m <= DOCK_FORK_CONTACT_REMAINING_M + DOCK_GATE_MARGIN_M
                        and not lane.within(error, DOCK_GATE_LATERAL_M,
                                            math.radians(DOCK_GATE_HEADING_DEG))):
                    result = "gate_blocked"
                    break
                to_go = (stop_remaining - error.remaining_m if reverse
                         else error.remaining_m - stop_remaining)
                if to_go <= DOCK_STOP_M:
                    result = "arrived"
                    break
                speed = lane.lane_speed(to_go, min_speed=DOCK_MIN_SPEED, max_speed=max_speed)
                self.driver._apply(-speed if reverse else speed,
                                   lane.lane_steer(error, reverse=reverse,
                                                   max_approach_rad=approach))
                await asyncio.sleep(DOCK_CONTROL_PERIOD_S)
            else:
                raise RuntimeError("도킹 차로 주행 시간 초과")
        finally:
            if (self.timeline.is_playing()
                    and omni.usd.get_context().get_stage() == self.stage
                    and self.art.get_joint_positions() is not None):
                self.driver._apply(0, 0)
            self.driver.direct_control = False
        await self._wait_until_still("도킹 차로 주행 종료")
        error = self._lane_error(target, forward)
        self._log("lane_result", result=result, lateral_m=error.lateral_m,
                  heading_deg=math.degrees(error.heading_rad),
                  remaining_m=error.remaining_m, **self._measurements())
        return result

    async def _dock(self, pallet_xy, forward):
        """Dock along the lane centre line, ending square to the slot.

        pallet_xy is the slot centre. When an IBC is already there (pickup) the lane runs
        through the measured IBC centre instead. A misaligned pickup backs off along the
        lane and tries again instead of pushing the IBC; after DOCK_MAX_ATTEMPTS the
        docking fails (the caller stops the task).
        """
        _, heading, pallet = self._snapshot()
        if float(heading @ forward) < math.cos(math.radians(DOCK_ABORT_HEADING_DEG)):
            raise RuntimeError("도킹 방향 오차가 12°를 넘습니다.")
        pallet_xy = np.asarray(pallet_xy, dtype=float)
        pallet_present = float(np.linalg.norm(pallet[:2] - pallet_xy)) < DOCK_PALLET_PRESENT_M
        if pallet_present:
            # 인양: 칸 중심이 아니라 실제 IBC 중심선으로 들어가야 포크가 팔레트를 밀지 않는다.
            pallet_xy = np.asarray(pallet[:2], dtype=float)
        target = pallet_xy - DOCK_AXLE_TO_PALLET_M * forward
        backoff_limit = lane.max_backoff_remaining(
            target, forward, DOCK_AISLE_CENTER_Y_M, DOCK_AISLE_CLEARANCE_M)
        for attempt in range(1, DOCK_MAX_ATTEMPTS + 1):
            result = await self._follow_lane(target, forward, 0.0, guard_contact=pallet_present)
            error = self._lane_error(target, forward)
            if result == "arrived" and lane.within(
                    error, DOCK_FINAL_LATERAL_M, math.radians(DOCK_FINAL_HEADING_DEG)):
                self._log("dock_complete", attempt=attempt, lateral_m=error.lateral_m,
                          heading_deg=math.degrees(error.heading_rad), **self._measurements())
                return
            self._log("dock_retry", attempt=attempt, reason=result or "final_out_of_tolerance",
                      lateral_m=error.lateral_m, heading_deg=math.degrees(error.heading_rad),
                      **self._measurements())
            if attempt == DOCK_MAX_ATTEMPTS:
                break
            back_to = min(error.remaining_m + DOCK_BACKOFF_M, backoff_limit)
            if back_to > error.remaining_m + DOCK_STOP_M:
                await self._follow_lane(target, forward, back_to, reverse=True)
        raise RuntimeError(f"도킹 정렬 실패({DOCK_MAX_ATTEMPTS}회): 옆 {error.lateral_m:+.3f} m, "
                           f"방향 {math.degrees(error.heading_rad):+.1f}°")

    async def _pickup(self, xy, forward):
        _, _, before = self._snapshot()
        await self._lift_to(-0.08, "삽입 전 하강")
        await self._dock(xy, forward)
        await self._lift_to(0.12, "IBC 인양", pickup_floor_z=float(before[2]))
        _, _, after = self._snapshot()
        if after[2] - before[2] < 0.035:
            raise RuntimeError("IBC가 포크와 함께 올라오지 않았습니다.")
        axle, _, _ = self._snapshot()
        self._log("pickup_verified", ibc_rise_m=float(after[2] - before[2]), **self._measurements())
        await self._retreat(axle, forward)
        _, _, carried = self._snapshot()
        if carried[2] - before[2] < 0.035 or np.linalg.norm(carried[:2] - after[:2]) < 0.8:
            raise RuntimeError("후진 중 IBC가 함께 이송되지 않았습니다.")

    async def _drop(self, xy, forward, floor_z):
        await self._dock(xy, forward)
        await self._lift_to(-0.08, "IBC 하역")
        axle, _, landed = self._snapshot()
        if abs(landed[2] - floor_z) > 0.035 or np.linalg.norm(landed[:2] - xy) > 0.16:
            raise RuntimeError("하역 후 IBC 높이 또는 중심 위치가 허용 범위를 벗어났습니다.")
        self._log("landed", floor_z_m=float(floor_z), goal_xy_m=xy.tolist(), **self._measurements())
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
            aisle_dir = np.array([1.0 if dx > 0 else -1.0, 0.0])
            await self._follow_lane(
                np.array([xy[0], DOCK_AISLE_CENTER_Y_M]), aisle_dir, 0.0,
                max_speed=AISLE_MAX_SPEED, approach_deg=AISLE_APPROACH_DEG,
                abort_lateral_m=AISLE_ABORT_LATERAL_M,
                abort_heading_deg=AISLE_ABORT_HEADING_DEG)
        await self._pivot(90 if forward[1] > 0 else -90)

    async def _go_to_initial(self, xy, target_deg):
        """초기 지정 좌표(통로 중심선 위)까지 가서 지정 방향으로 선다.

        _go_to_slot과 같은 차로 주행이다. 마지막에 칸 방향(±90°) 대신
        target_deg로 회전하는 것만 다르다.
        """
        axle, _, _ = self._snapshot()
        dx = xy[0] - axle[0]
        if abs(dx) > 0.07:
            await self._pivot(0 if dx > 0 else 180)
            aisle_dir = np.array([1.0 if dx > 0 else -1.0, 0.0])
            await self._follow_lane(
                np.array([xy[0], DOCK_AISLE_CENTER_Y_M]), aisle_dir, 0.0,
                max_speed=AISLE_MAX_SPEED, approach_deg=AISLE_APPROACH_DEG,
                abort_lateral_m=AISLE_ABORT_LATERAL_M,
                abort_heading_deg=AISLE_ABORT_HEADING_DEG)
        await self._pivot(target_deg)

    def _slot_position(self, name):
        return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(
            self.slots[name]).ExtractTranslation())

    def _direction(self, name):
        # 북쪽: A와 N_* 보관 칸, 남쪽: B와 S_* 보관 칸. (이전에는 N_3을 남쪽으로 잘못 판정했다.)
        return np.array([0.0, 1.0 if name == "A" or name.startswith("N_") else -1.0])

    async def run(self):
        """Move two separate pallets and return each to its original storage slot."""
        plan = (
            ("N_1", "N_1", "A"),
            ("N_2", "N_2", "B"),
            ("N_1", "A", "N_1"),
            ("N_2", "B", "N_2"),
        )
        positions = {name: self._slot_position(name) for name in self.slots}
        self._log("test_start", log_path=str(self.log_path), mode="고정 경로 / 작업 완료 신호 모의")
        try:
            for step, (tank_id, source, target) in enumerate(plan, 1):
                self.tank = self.slots[tank_id]
                self.phase = f"{step}/4 {tank_id} {source} → {target}"
                self._log("stage_start", **self._measurements())
                if source in ("A", "B"):
                    self._log("station_ready_simulated", station=source)
                if step != 1:
                    await self._go_to_slot(positions[source][:2], self._direction(source))
                _, _, actual = self._snapshot()
                if np.linalg.norm(actual[:2] - positions[source][:2]) > 0.16:
                    raise RuntimeError(f"{tank_id} IBC가 {source}에 없습니다.")
                await self._pickup(actual[:2], self._direction(source))
                await self._go_to_slot(positions[target][:2], self._direction(target))
                await self._drop(positions[target][:2], self._direction(target), positions[tank_id][2])
                self._log("stage_complete", **self._measurements())
            self._log("test_complete", result="두 IBC 원래 보관 칸 복귀")
        except asyncio.CancelledError:
            self._log("test_cancelled")
            raise
        except Exception as exc:
            details = {"error": str(exc), "traceback": traceback.format_exc()}
            try:
                details["last_state"] = self._measurements()
            except Exception as state_error:
                details["state_error"] = str(state_error)
            self._log("test_failed", **details)
        finally:
            self.driver.detach()

    def stop(self):
        if self.task and not self.task.done():
            self.task.cancel()
        self.driver.detach()


def start():
    with tempfile.NamedTemporaryFile(prefix="forklift_test_", suffix=".jsonl", delete=False) as log:
        log_path = log.name
    print(f"[TEST 로그 파일] {log_path}")
    try:
        cycle = Cycle(log_path)
    except Exception:
        with open(log_path, "a", encoding="utf-8") as stream:
            stream.write(json.dumps({"event": "initialization_failed",
                                     "traceback": traceback.format_exc()},
                                    ensure_ascii=False) + "\n")
        raise
    cycle.task = asyncio.ensure_future(cycle.run())
    return cycle
