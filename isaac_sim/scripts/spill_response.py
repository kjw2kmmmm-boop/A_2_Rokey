"""Isaac Sim 단건 오염 대응. 사건 접근, 손목 확인, 물리 파지 및 흡입을 연결한다."""

from __future__ import annotations

import asyncio
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from enum import Enum, auto
import math
from pathlib import Path
import time
from threading import Event

import numpy as np

_ACTIVE_TASK: asyncio.Task | None = None
HOSE_GUIDE_ASSET = Path(__file__).resolve().parents[1] / 'assets/hose_guide/hose_guide.usda'
DOCK_CENTER_XY_M = (0.035, -0.28)
FRONT_LEFT_OUTLET_M = (0.49, 0.36, 0.77)
FRONT_LEFT_DIRECTION = (1.0, 0.65, 0.1)
DOCK_ANGLE_TOLERANCE_RAD = math.radians(5.0)


class Phase(Enum):
    """단건 작업에서 관찰할 상태."""

    WAITING = auto()
    APPROACH = auto()
    INSPECT = auto()
    CLEAN = auto()
    VERIFY = auto()
    DONE = auto()
    FAILED = auto()


@dataclass(frozen=True)
class CleaningRequest:
    """Task Manager가 발행한 사건, 시도 번호와 작업 정보."""

    message: object
    attempt: int

    @classmethod
    def from_action(cls, message) -> CleaningRequest | None:
        """기존 action_id 계약에서 청소 시도 번호를 읽는다."""
        if (message.kind != message.KIND_START_CLEANING or message.target != 'spill'
                or not message.incident_id):
            return None
        parts = message.action_id.rsplit('/', 3)
        if len(parts) != 4 or parts[1:3] != ['start_cleaning', 'spill']:
            return None
        suffix = parts[-1]
        if not suffix.startswith('a') or not suffix[1:].isascii() or not suffix[1:].isdecimal():
            return None
        attempt = int(suffix[1:]) if len(suffix) <= 4 else 0
        return cls(message, attempt) if 1 <= attempt <= 255 else None


def region_bounds(regions) -> np.ndarray:
    """ROS 사각형 목록을 유효한 map 좌표 배열(m)로 변환한다."""
    bounds = np.array([
        (r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in regions
    ], dtype=float)
    if not bounds.size or not np.isfinite(bounds).all() or np.any(bounds[:, :2] >= bounds[:, 2:]):
        raise ValueError('유효한 오염 영역이 필요합니다')
    return bounds


def cleaning_bounds(regions, base_in_map: tuple) -> tuple:
    """회전된 베이스 기준으로 검출 영역 전체를 덮는 XY 범위(m)를 반환한다."""
    bounds = region_bounds(regions)
    x, y, yaw = base_in_map
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    corners = np.concatenate([bounds[:, [i, j]] for i in (0, 2) for j in (1, 3)])
    local = (corners - [x, y]) @ np.array([[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]])
    return tuple(zip(local.min(axis=0), local.max(axis=0)))


def front_left_hose(model, params, joints, tool, segments: int, previous, dt_sec: float,
                    smooth_sec: float) -> tuple:
    """C안의 보호 채널과 노출 호스 모양을 계산한다. 좌표와 길이는 m."""
    import spill_physical_plan as plan

    inlet, _, port, port_direction = plan.hose_ends(params, tool)
    outlet = np.asarray(FRONT_LEFT_OUTLET_M)
    protected_length = float(np.linalg.norm(outlet - inlet))
    free = replace(params, hose_length_m=params.hose_length_m - protected_length)
    obstacles = plan.hose_obstacles(model, joints, tool, free)
    length = plan.hose_paid_out_m(outlet, port, free)
    points, tautness = plan.hose_points(outlet, FRONT_LEFT_DIRECTION, port, port_direction,
                                        length, segments, free, obstacles)
    points = plan.smooth_hose(previous, points, dt_sec, smooth_sec, free, obstacles)
    return points, tautness


def dock_pose_matches(actual: np.ndarray, expected: np.ndarray, tolerance_m: float) -> bool:
    """차체 좌표에서 반납 위치와 방향을 확인한다."""
    if not (np.isfinite(actual).all() and np.isfinite(expected).all()):
        return False
    distance = np.linalg.norm(actual[:3, 3] - expected[:3, 3])
    relative_rotation = expected[:3, :3].T @ actual[:3, :3]
    angle = math.acos(float(np.clip((np.trace(relative_rotation) - 1) / 2, -1, 1)))
    return bool(distance <= tolerance_m and angle <= DOCK_ANGLE_TOLERANCE_RAD)


def make_cleaner(spill, regions, base_in_map, start_q):
    """기존 데모를 실검출 영역 전용으로 구성하고 시험 웅덩이 생성을 생략한다."""
    import spill_physical_clean as demo

    class SpillCleaner(demo.CleanFloorDemo):
        def _hide_asset_hand(self):
            from pxr import UsdPhysics

            # USD instance proxy는 편집할 수 없다. 기존 손의 충돌 메시 인스턴스만 푼다.
            for path in self.asset_hand_paths:
                root = self.stage.GetPrimAtPath(path)
                collisions = [child.GetPath() for child in demo.usd.iter_descendants(root)
                              if child.HasAPI(UsdPhysics.CollisionAPI)]
                for child_path in collisions:
                    child = self.stage.GetPrimAtPath(child_path)
                    while child.IsInstanceProxy():
                        instance = child.GetParent()
                        while instance.IsInstanceProxy():
                            instance = instance.GetParent()
                        instance.SetInstanceable(False)
                        child = self.stage.GetPrimAtPath(child_path)
            super()._hide_asset_hand()

        def _make_holster(self):
            # 도구와 거치대를 배치하기 전에 정지한 베이스 기준으로 경로를 만든다.
            self.params.area_x_m, self.params.area_y_m = cleaning_bounds(regions, base_in_map)
            self.base_world = self._body_world(self.base_path)
            self.params.floor_z_m = float(spill.floor.z - self.base_world[2, 3])
            self.plan = demo.plan_lib.plan_cleaning(self.model, self.params, start_q=start_q)
            self._check_plan()
            report = demo.plan_lib.clearance_report(self.model, self.plan, self.params)
            if min(report['deck_clearance_m'], report['floor_clearance_m']) < 0:
                raise RuntimeError('검출 영역의 청소 경로가 바닥 또는 베이스와 간섭합니다')
            from pxr import UsdGeom, UsdPhysics

            base = self.stage.GetPrimAtPath(self.base_path)
            if not base.HasAPI(UsdPhysics.RigidBodyAPI):
                raise RuntimeError('거치대를 장착할 베이스 강체를 찾지 못했습니다')
            self.mount_path = f'{self.base_path}/SpillResponseMount'
            demo.usd.remove_prim_if_exists(self.stage, self.mount_path)
            UsdGeom.Xform.Define(self.stage, self.mount_path)
            for name, size, pose in demo.plan_lib.holster_parts(self.params):
                geom = demo.usd.define_shape(self.stage, f'{self.mount_path}/Holster/{name}',
                                             'cube', (1.0, 1.0, 1.0),
                                             color_rgb=demo.COLORS['holster'])
                demo.usd.set_matrix_pose(geom.GetPrim(), pose @ np.diag([*size, 1.0]))
                demo.phys.add_collision(geom.GetPrim())

        @property
        def dock_path(self):
            return f'{demo.DEMO_ROOT}/ToolDockJoint'

        def _make_tool(self):
            demo.usd.remove_prim_if_exists(self.stage, self.dock_path)
            super()._make_tool()
            self._lock_dock(self.plan.tool_rest)

        def _lock_dock(self, tool_in_base):
            joint = demo.phys.create_fixed_joint(
                self.stage, self.dock_path, self.base_path, self.tool_path, tool_in_base)
            # 잠긴 상태에서는 차체·거치대 접촉이 고정 관절에 힘을 더하지 않는다.
            joint.CreateCollisionEnabledAttr().Set(False)

        def _on_grasped(self):
            super()._on_grasped()
            if self.held and not self.failed:
                demo.usd.remove_prim_if_exists(self.stage, self.dock_path)

        def _on_released(self):
            super()._on_released()
            actual = self._tool_in_base()
            if not dock_pose_matches(actual, self.plan.tool_rest, self.params.holster.tray_margin_m):
                self._fail('청소기가 거치대의 반납 위치 또는 방향에 맞지 않습니다')
                return
            self._lock_dock(actual)
            print('[청소 데모] 청소기 반납 자세 확인, 베이스에 잠금')

        def _tool_in_base(self):
            return np.linalg.inv(self._body_world(self.base_path)) @ self._body_world(self.tool_path)

        def dock_confirmed(self) -> bool:
            from pxr import UsdPhysics

            prim = self.stage.GetPrimAtPath(self.dock_path)
            if self.held or not prim or not prim.IsA(UsdPhysics.FixedJoint):
                return False
            joint = UsdPhysics.FixedJoint(prim)
            return bool(joint.GetJointEnabledAttr().Get()) and dock_pose_matches(
                self._tool_in_base(), self.plan.tool_rest, self.params.holster.tray_margin_m)

        def _make_inlet(self):
            # 호스와 가이드는 표시용 USD로 두어 충돌력이 팔이나 AMR로 전달되지 않게 한다.
            from pxr import UsdGeom

            path = f'{self.mount_path}/FrontLeftHoseGuide'
            demo.usd.remove_prim_if_exists(self.stage, path)
            guide = UsdGeom.Xform.Define(self.stage, path).GetPrim()
            if not guide.GetReferences().AddReference(str(HOSE_GUIDE_ASSET)):
                raise RuntimeError(f'호스 가이드 USD를 참조할 수 없습니다: {HOSE_GUIDE_ASSET}')
            if not guide.GetVariantSet('routing').SetVariantSelection('FrontLeftGuide'):
                raise RuntimeError('앞 왼쪽 가이드 variant를 선택할 수 없습니다')

        def _make_hose(self):
            root = f'{self.mount_path}/Hose'
            color = demo.COLORS['hose']
            radius = self.params.hose_radius_m
            self.hose_shape, self.hose_warned = None, False
            self.hose_segments, self.hose_joints = [], []
            for count, shape, size, transforms in (
                    (demo.HOSE_SEGMENTS, 'cylinder', (radius, 1.0), self.hose_segments),
                    (demo.HOSE_SEGMENTS - 1, 'sphere', (radius,), self.hose_joints)):
                for index in range(count):
                    geom = demo.usd.define_shape(self.stage, f'{root}/{shape}_{index:02d}',
                                                 shape, size, color_rgb=color)
                    transforms.append(demo.usd.set_matrix_pose(geom.GetPrim(), np.eye(4)))
            self._update_hose(self.plan.segments[0].q[0], self.plan.tool_rest, 0.0)

        def _update_hose(self, q, tool, dt):
            points, tautness = front_left_hose(
                self.model, self.params, q, tool, demo.HOSE_SEGMENTS, self.hose_shape,
                dt, demo.HOSE_SMOOTH_SEC)
            self.hose_shape = points
            if tautness > 1.0 and not self.hose_warned:
                self.hose_warned = True
                print(f'[청소 데모] C안 호스 필요 길이가 설정을 초과했습니다 ({tautness:.2f}배)')
            for op, start, end in zip(self.hose_segments, points[:-1], points[1:]):
                matrix = demo.plan_lib.segment_matrix(start, end)
                op.Set(demo.usd.numpy_to_gf_matrix(matrix))
            for op, point in zip(self.hose_joints, points[1:-1]):
                matrix = demo.plan_lib.make_pose(point)
                op.Set(demo.usd.numpy_to_gf_matrix(matrix))

        def _make_puddle(self):
            self.cells = []
            self.cell_xy = np.empty((0, 2))

        def _on_update(self, dt):
            # 정지 당시 자세를 기준으로 계획했으므로 베이스가 밀리면 경로를 끝낸다.
            current = self._body_world(self.base_path)
            offset = np.linalg.inv(self.base_world) @ current
            if (np.linalg.norm(offset[:3, 3]) > self.params.nozzle_gap_m
                    or abs(math.atan2(offset[1, 0], offset[0, 0])) > math.radians(1)):
                self._fail('청소 도중 베이스 자세가 변했습니다')
                return
            super()._on_update(dt)

        def _suck(self, tool_in_base, dt):
            # 실 오염 모델은 _cleaning에서 갱신한다.
            return None

        def _cleaning(self, on, tool_in_base):
            if on and not self.held:
                raise RuntimeError('도구 파지가 확인되지 않았습니다')
            if on and abs(tool_in_base[2, 3] - self.params.floor_z_m) > self.params.nozzle_gap_m * 2:
                super()._cleaning(False, None)
                return
            super()._cleaning(on, tool_in_base)

    holster = demo.plan_lib.HolsterGeometry(center_xy_m=DOCK_CENTER_XY_M)
    return SpillCleaner(spill, params=demo.plan_lib.CleanParams(holster=holster))


class SpillResponse:
    """Isaac 업데이트와 ROS 작업을 연결하는 단건 실행기."""

    def __init__(self, event_id: str | None, spill, timeout_sec: float, managed=False):
        import omni.kit.app
        import omni.usd
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from solvent.common.constants import MOVE_ARM_ACTION, SPILL_DETECTION_TOPIC, VERIFY_AREA_SERVICE
        from solvent_interfaces.action import MoveArm
        from solvent_interfaces.msg import SpillDetection
        from solvent_interfaces.srv import VerifyArea

        self.app = omni.kit.app.get_app()
        self.stage_context = omni.usd.get_context()
        self.spill = spill
        self.event_id = event_id
        self.timeout_sec = timeout_sec
        self.phase = Phase.WAITING
        self.event = None
        self.cleaner = None
        self.managed = managed
        self.stop_requested = Event()
        self.requests = {}
        self.last_attempt = 0
        self.report_client = None
        self.node = rclpy.create_node('isaac_spill_response', parameter_overrides=[
            Parameter('use_sim_time', value=True),
        ])
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.arm = ActionClient(self.node, MoveArm, MOVE_ARM_ACTION)
        self.camera = self.node.create_client(VerifyArea, VERIFY_AREA_SERVICE)
        if managed:
            self._connect_task_manager()
        else:
            self.node.create_subscription(SpillDetection, SPILL_DETECTION_TOPIC,
                                          self._receive, qos_profile_sensor_data)

    def _connect_task_manager(self):
        from solvent.task_manager import ros_names
        from solvent_interfaces.msg import SafetyAction, SafetyStatus
        from solvent_interfaces.srv import LeakReport

        self.report_client = self.node.create_client(LeakReport, ros_names.TASK_LEAK_REPORT_SERVICE)
        self.node.create_subscription(SafetyAction, ros_names.SAFETY_ACTION_TOPIC, self._action, 10)
        self.node.create_subscription(SafetyStatus, ros_names.SAFETY_STATUS_TOPIC, self._status, 10)

    def _action(self, message):
        if message.target == 'master' and message.kind in (
                message.KIND_SAFE_STOP_ROBOT, message.KIND_EMERGENCY_STOP_ROBOT):
            if self.event is not None:
                self.stop_requested.set()
            return
        request = CleaningRequest.from_action(message)
        if request is None or request.attempt <= self.last_attempt:
            return
        if self.event_id and message.incident_id != self.event_id:
            return
        if self.event_id is None:
            self.event_id = message.incident_id
        self.requests.setdefault(request.attempt, request)

    def _status(self, message):
        if self.event is not None and message.mode in (message.MODE_HOLD, message.MODE_ESTOP):
            self.stop_requested.set()

    async def _report(self, command, result=None):
        from solvent_interfaces.srv import LeakReport

        action = command.message
        request = LeakReport.Request(kind=LeakReport.Request.KIND_CLEAN_RESULT,
                                     incident_id=action.incident_id, attempt=command.attempt)
        if result is None:
            request.verdict = LeakReport.Request.VERDICT_UNKNOWN
            request.header.frame_id = action.header.frame_id
        else:
            request.verdict = result.verdict
            request.remaining = result.remaining
            request.header = result.header

        # 관측 결과의 촬영 시각은 유지한다. 실패 보고는 실제 전송 시각을 사용한다.
        await self._wait(self.report_client.service_is_ready, check_stop=False)
        for _ in range(3):
            if result is None:
                request.header.stamp = self.node.get_clock().now().to_msg()
            pending = self.report_client.call_async(request)
            try:
                await self._wait(pending.done, check_stop=False, timeout_sec=2.0)
            except TimeoutError:
                self.report_client.remove_pending_request(pending)
                continue
            response = pending.result()
            if response.accepted:
                self.node.get_logger().info(
                    f'[action={action.action_id}] 판정 {request.verdict}: {response.message}')
                return
            await self.app.next_update_async()
        raise RuntimeError(f'[action={action.action_id}] Task Manager 결과 수신 확인 실패')


    def _receive(self, message):
        from rclpy.time import Time

        if (self.phase is not Phase.WAITING or self.event is not None
                or message.event_id != self.event_id or message.header.frame_id != 'map'):
            return
        now = self.node.get_clock().now()
        stamp = Time.from_msg(message.header.stamp, clock_type=now.clock_type)
        if 0 < stamp.nanoseconds <= now.nanoseconds and (
                now - stamp).nanoseconds / 1e9 <= self.timeout_sec:
            self.event = message

    def _enter(self, phase: Phase):
        self.phase = phase
        self.node.get_logger().info(f'[event={self.event_id}] {phase.name}')

    async def _wait(self, ready, timeout_sec=None, check_stop=True):
        deadline = time.monotonic() + (self.timeout_sec if timeout_sec is None else timeout_sec)
        while True:
            if self.stage_context.get_stage() != self.spill.stage:
                raise RuntimeError('Isaac 스테이지가 변경되었습니다')
            self.executor.spin_once(timeout_sec=0)
            if check_stop and self.stop_requested.is_set():
                raise RuntimeError('Task Manager 정지 요청')
            if ready():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(f'{self.phase.name} 시간 초과')
            await self.app.next_update_async()

    async def _move_arm(self, pose, regions):
        from solvent_interfaces.action import MoveArm

        goal = MoveArm.Goal(pose=pose, incident_id=self.event_id, regions=regions)
        goal.header.frame_id = 'map'
        pending = self.arm.send_goal_async(goal)
        try:
            await self._wait(pending.done)
        except BaseException:
            # 뒤늦게 수락된 목표도 이 노드가 살아 있는 동안 취소한다.
            pending.add_done_callback(self._cancel_accepted)
            await self._wait(pending.done, timeout_sec=2.0, check_stop=False)
            raise
        handle = pending.result()
        if not handle.accepted:
            raise RuntimeError('팔 목표가 거절되었습니다')
        result = handle.get_result_async()
        try:
            await self._wait(result.done)
        except BaseException:
            cancel = handle.cancel_goal_async()
            await self._wait(cancel.done, timeout_sec=2.0, check_stop=False)
            raise
        if not result.result().result.success:
            raise RuntimeError(result.result().result.message)

    @staticmethod
    def _cancel_accepted(pending):
        handle = pending.result()
        if handle.accepted:
            handle.cancel_goal_async()

    async def _inspect(self, regions, attempt):
        from solvent_interfaces.action import MoveArm
        from solvent_interfaces.srv import VerifyArea

        await self._move_arm(MoveArm.Goal.POSE_LOOK_DOWN, regions)
        request = VerifyArea.Request(incident_id=self.event_id, attempt=attempt, regions=regions)
        request.header.frame_id = 'map'
        pending = self.camera.call_async(request)
        await self._wait(pending.done)
        result = pending.result()
        if not result.success or result.header.frame_id != 'map':
            raise RuntimeError(f'손목 CV 확인 실패: {result.message}')
        return result

    async def _approach(self, navigation):
        from solvent.nav.spill_geometry import Disk

        bounds = region_bounds(self.event.regions)
        centers = (bounds[:, :2] + bounds[:, 2:]) / 2
        radii = np.linalg.norm(bounds[:, 2:] - centers, axis=1)
        hazards = tuple(Disk(*center, radius) for center, radius in zip(centers, radii))
        first = bounds[(radii**2).argmax()]
        target = tuple((first[:2] + first[2:]) / 2)
        worker = ThreadPoolExecutor(max_workers=1)
        operation = asyncio.wrap_future(worker.submit(
            navigation.run_operation, 'approach', target, hazards))
        try:
            while not operation.done():
                self.executor.spin_once(timeout_sec=0)
                if self.stage_context.get_stage() != self.spill.stage:
                    self.stop_requested.set()
                await self.app.next_update_async()
            result = operation.result()
        except asyncio.CancelledError:
            # Kit를 멈추지 않고 기존 Navigation의 제한시간과 정지 확인을 기다린다.
            self.stop_requested.set()
            await asyncio.shield(operation)
            raise
        finally:
            worker.shutdown(wait=False)
        if self.stop_requested.is_set():
            raise RuntimeError('Task Manager 정지 요청')
        if not (result.success and result.stopped and result.actual_pose is not None):
            raise RuntimeError(f'접근 또는 정지 확인 실패: {result.message}')
        return result.actual_pose

    async def _clean(self, regions, base_in_map):
        import omni.timeline
        from isaacsim.core.prims import SingleArticulation
        from spill_physical_clean import ROBOT_ROOT
        from solvent_interfaces.action import MoveArm

        await self._move_arm(MoveArm.Goal.POSE_HOME, [])
        robot = SingleArticulation(prim_path=ROBOT_ROOT)
        robot.initialize()
        joints = [robot.get_dof_index(f'joint_{index}') for index in range(1, 7)]
        start_q = robot.get_joint_positions(joint_indices=joints)
        if start_q is None or not np.isfinite(start_q).all():
            raise RuntimeError('정지 자세의 팔 관절값을 읽지 못했습니다')
        timeline = omni.timeline.get_timeline_interface()
        timeline.pause()
        await self.app.next_update_async()
        if timeline.is_playing():
            raise RuntimeError('도구를 준비할 수 있도록 시뮬레이션을 일시정지하지 못했습니다')
        self.cleaner = make_cleaner(self.spill, regions, base_in_map, start_q)
        self.cleaner.start()
        await self._wait(lambda: self.cleaner.failed or not self.cleaner.loop.running,
                         timeout_sec=self.timeout_sec + self.cleaner.plan.duration_sec)
        if self.cleaner.failed or self.cleaner.t < self.cleaner.plan.duration_sec:
            raise RuntimeError('파지 또는 청소 모션이 완료되지 않았습니다')
        if not self.cleaner.dock_confirmed():
            raise RuntimeError('반납 후 차체 잠금이 확인되지 않았습니다')

    async def _execute(self, navigation, attempt):
        from solvent_interfaces.srv import VerifyArea

        if self.event.header.frame_id != 'map':
            raise ValueError('오염 영역은 map 좌표계여야 합니다')
        self._enter(Phase.APPROACH)
        base_in_map = await self._approach(navigation)
        self._enter(Phase.INSPECT)
        detected = await self._inspect(self.event.regions, attempt)
        if detected.verdict != VerifyArea.Response.REMAIN:
            raise RuntimeError(f'청소할 오염이 확인되지 않았습니다: {detected.message}')
        self._enter(Phase.CLEAN)
        await self._clean(detected.remaining, base_in_map)
        self._enter(Phase.VERIFY)
        # 최초 요청 범위 전체를 재검사하고 검사 자세에서도 거치 잠금이 유지되는지 확인한다.
        checked = await self._inspect(self.event.regions, attempt)
        if not self.cleaner.dock_confirmed():
            raise RuntimeError('청소 후 재검사 시 도구의 차체 잠금이 유지되지 않았습니다')
        return checked

    async def _run_managed(self, navigation_type):
        from solvent.task_manager.safety_policy import MAX_CLEANING_ATTEMPTS
        from solvent_interfaces.srv import LeakReport

        await self._wait(lambda: bool(self.requests))
        attempt = min(self.requests)
        command = self.requests.pop(attempt)
        self.last_attempt = attempt
        self.event = command.message
        result = None
        navigation = None
        try:
            navigation = navigation_type()
            self._check_navigation(navigation)
            await self._wait(lambda: self.arm.server_is_ready() and self.camera.service_is_ready())
            result = await self._execute(navigation, attempt)
        except Exception as error:
            self.node.get_logger().error(f'[action={command.message.action_id}] {error}')
            if self.cleaner is not None:
                self.cleaner.stop()
        finally:
            if navigation is not None:
                navigation.destroy_node()
        await self._report(command, result)
        if result is not None and result.verdict == LeakReport.Request.VERDICT_CLEAN:
            self._enter(Phase.DONE)
            return
        self._enter(Phase.FAILED)

        # 단건 시험에서는 파지·정지가 불확실할 수 있으므로 자동으로 모션을 다시 시작하지 않는다.
        for next_attempt in range(attempt + 1, MAX_CLEANING_ATTEMPTS + 1):
            try:
                await self._wait(lambda: next_attempt in self.requests or self.stop_requested.is_set(),
                                 check_stop=False)
            except TimeoutError:
                return
            if self.stop_requested.is_set() or next_attempt not in self.requests:
                return
            self.last_attempt = next_attempt
            await self._report(self.requests.pop(next_attempt))

    async def run(self):
        """단독 또는 Task Manager 승인 모드에서 한 건을 실행한다."""
        from solvent.nav.spill_navigation_node import SpillNavigationNode
        from solvent_interfaces.srv import VerifyArea

        stop_requested = self.stop_requested

        class ManagedNavigation(SpillNavigationNode):
            def interlock(self):
                if stop_requested.is_set():
                    raise RuntimeError('오염 대응 정지 요청')
                super().interlock()

            def readiness_problem(self):
                if stop_requested.is_set():
                    raise RuntimeError('오염 대응 정지 요청')
                return super().readiness_problem()

        navigation = None
        try:
            if self.managed:
                await self._run_managed(ManagedNavigation)
                return
            navigation = ManagedNavigation()
            self._check_navigation(navigation)
            await self._wait(lambda: self.event is not None)
            await self._wait(lambda: self.arm.server_is_ready() and self.camera.service_is_ready())
            checked = await self._execute(navigation, 1)
            if checked.verdict != VerifyArea.Response.CLEAN:
                raise RuntimeError(f'청소 후 잔류 판정: {checked.message}')
            self._enter(Phase.DONE)
        except BaseException as error:
            self._enter(Phase.FAILED)
            self.node.get_logger().error(f'[event={self.event_id}] {error}')
            raise
        finally:
            if self.cleaner is not None:
                self.cleaner.stop()
            if navigation is not None:
                navigation.destroy_node()
            self.executor.shutdown()
            self.node.destroy_node()

    @staticmethod
    def _check_navigation(navigation):
        if not navigation.execute or not navigation.get_parameter('use_sim_time').value:
            raise RuntimeError('시뮬레이션 시간 및 Navigation 실행 파라미터가 필요합니다')


def start(event_id: str, spill, timeout_sec: float = 60.0) -> asyncio.Task:
    """기존 오염 컨트롤러와 ROS를 사용해 Isaac Script Editor에서 단건을 시작한다."""
    if not event_id:
        raise ValueError('사건 ID가 필요합니다')
    return _start(event_id, spill, timeout_sec, managed=False)


def start_managed(spill, incident_id: str | None = None, timeout_sec: float = 60.0) -> asyncio.Task:
    """Task Manager START_CLEANING 요청 한 건을 실행해 LeakReport로 결과를 전달한다."""
    return _start(incident_id, spill, timeout_sec, managed=True)


def _start(event_id, spill, timeout_sec, managed):
    global _ACTIVE_TASK
    if _ACTIVE_TASK is not None and not _ACTIVE_TASK.done():
        raise RuntimeError('오염 대응 작업이 이미 실행 중입니다')
    if not math.isfinite(timeout_sec) or timeout_sec <= 0:
        raise ValueError('양의 제한시간이 필요합니다')
    _ACTIVE_TASK = asyncio.ensure_future(SpillResponse(event_id, spill, timeout_sec, managed=managed).run())
    return _ACTIVE_TASK
