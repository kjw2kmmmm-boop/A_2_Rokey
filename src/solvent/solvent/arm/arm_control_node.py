"""
arm_control_node: 마스터 로봇의 팔을 움직이는 노드. amr_control_node 를 이어받아 누출 확인 자세와 바닥 닦기를 더했다.

amr_control_node 의 밸브 잠그기를 그대로 포함하므로 **둘 중 하나만 켠다** (같은 팔에 명령이 겹친다).

액션 서버
  /arm_control/move_arm (solvent_interfaces/action/MoveArm)
    POSE_LOOK_DOWN: 손목 카메라가 누출 구역을 내려다보는 자세 (leak_inspect_plan.plan_look) 로 옮기고 유지
    POSE_HOME: 이동할 때 자세로 접기
  /arm_control/clean_area (solvent_interfaces/action/CleanArea)
    누출 범위를 지그재그로 닦고 (clean_area_plan), 같은 자리를 내려다보는 자세로 끝낸다.
    clean_backend 파라미터
      sweep: 이 노드가 닦는다. ⚠ 청소 도구를 이미 잡고 있다고 본다 (꺼내기·넣기 없음)
      physical: Isaac 의 leak_clean_bridge.py 가 도구를 집어 닦고 돌려놓는다. 이 노드는 닦을 범위를 보내고 감시한다
  /amr_control/close_valve, /amr_control/open_valve (CloseValve): 밸브 잠그기·열기. amr_control_node 와 같은 동작이고,
    잡기 전에 손목 카메라로 빨간 손잡이의 중심과 각도를 재서 정지 오차를 맞춘다
  한 번에 한 작업만 받는다. 작업 중이면 새 목표를 거절한다.
구독·발행·TF: amr_control_node 와 같다. 추가로 TF base_link → wrist_camera_optical_frame 을 보낸다 (비전용)
파라미터: amr_control.yaml + leak_inspect.yaml + clean_area.yaml + arm_control.yaml
  (launch/arm_control.launch.py 가 합친다)
physical 일 때만: 발행 /sim/clean_command, 구독 /sim/clean_state (std_msgs/String JSON)

안전
  - 닿지 않거나 몸체·바닥에 부딪히는 경로면 팔을 움직이지 않고 실패로 끝낸다
  - 취소·관절 상태 끊김·시간 초과·종료 때 지금 자세에 멈춘다
  - physical 청소가 도중에 멈추면 도구를 들고 있을 수 있어 새 팔·밸브 작업을 모두 거절한다 (씬을 새로 열 때까지)
  - 자세를 바꿀 때 그리퍼 명령은 보내지 않는다 (들고 있는 도구를 떨어뜨리지 않게)
"""
from dataclasses import fields, replace
import math
import time
from typing import Callable, Optional
import uuid

from geometry_msgs.msg import TransformStamped
import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from solvent.arm.amr_control_node import (
    AmrControlNode, Canceled, STAGE_PLANNING, StepFailed,
)
from solvent.arm.clean_area_plan import CleanOptions, plan_clean_via_home
from solvent.arm.leak_inspect_plan import InspectOptions, look_target, plan_direct, plan_look
from solvent.arm.m0609_kinematics import ArmModel, make_pose, rotation_vector
from solvent.arm.physical_clean import head_center_area, parse_state, PhysicalCleanJob
from solvent.arm.grid_clean_plan import grid_path
from solvent.arm.valve_operate_plan import (
    align_at_angle, align_to_measurement, lever_center_at, plan_views)
from solvent.common.constants import (
    ARM_JOINT_STATES_TOPIC, BASE_FRAME, CLEAN_AREA_ACTION, MAP_FRAME, MOVE_ARM_ACTION,
    SIM_CLEAN_COMMAND_TOPIC, SIM_CLEAN_STATE_TOPIC, WRIST_CAMERA_FRAME,
)
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import require_positive
from solvent.vision.valve_handle_detector import find_handle, HandleDetectorParams
from solvent.vision.wrist_frame_grabber import WristFrameGrabber
from solvent_interfaces.action import CleanArea, MoveArm
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

STAGE_MOVING = 'MOVING'
STAGE_SETTLING = 'SETTLING'
STAGE_APPROACHING = 'APPROACHING'
STAGE_CLEANING = 'CLEANING'
STAGE_LOOKING = 'LOOKING'
STAGE_LOCATING = 'LOCATING'
CLEAN_SWEEP, CLEAN_PHYSICAL = 'sweep', 'physical'
CLEAN_POLL_SEC = 0.2       # Isaac 은 명령이 3초 끊기면 멈추므로 그보다 훨씬 자주 보낸다
CLEAN_STOP_WAIT_SEC = 5.0  # 멈춤 명령을 보낸 뒤 멈췄다는 답을 기다리는 시간
SMOOTHSTEP_PEAK = 1.5      # StagePath 의 최고 속도 ÷ 평균 속도
# 정지점 계산용(주행 담당)이거나 다른 설정에서 오는 값이라 파라미터로 받지 않는다
NOT_PARAMETERS = ('plan', 'standoff_m', 'body_front_m')


class ArmControlNode(AmrControlNode):
    """MoveArm + CleanArea + 밸브 잠그기·열기 액션 서버."""

    def __init__(self) -> None:
        """파라미터를 읽고 액션을 연다. 설정이 잘못되면 ValueError (노드를 시작하지 않음)."""
        self._command_gripper = False      # 밸브 작업을 시작하기 전에는 그리퍼를 건드리지 않는다
        super().__init__('arm_control_node')
        self.settle_sec = float(self.declare_parameter('settle_sec', 1.0).value)
        # 청소가 끝나면 Isaac 이 팔 연결(관절 상태 그래프)을 새로 만들어 관절 상태가 잠깐 끊긴다 (2026-12-18 실패).
        # 확인 자세를 계산하기 전에 관절 상태가 다시 올 때까지 이만큼 기다린다 (실제 시간 s)
        self.joint_resume_wait_sec = require_positive(
            'joint_resume_wait_sec', self.declare_parameter('joint_resume_wait_sec', 10.0).value)
        self.plan_timeout_sec = require_positive(
            'plan_timeout_sec', self.declare_parameter('plan_timeout_sec', 20.0).value)
        self.floor_z_m = float(self.declare_parameter('floor_z_m', 0.0).value)
        camera_xyz = list(self.declare_parameter(
            'wrist_camera_xyz_m', [-0.0115, 0.045, 0.0526]).value)
        camera_quat = list(self.declare_parameter(
            'wrist_camera_wxyz', [0.0, 0.0, 0.0, 1.0]).value)
        norm = float(np.linalg.norm(camera_quat)) if len(camera_quat) == 4 else 0.0
        if len(camera_xyz) != 3 or not np.isclose(norm, 1.0, atol=1e-3) or self.settle_sec < 0:
            raise ValueError('wrist_camera_xyz_m 3개, wrist_camera_wxyz 단위 쿼터니언, '
                             'settle_sec ≥ 0 이어야 합니다')
        self.camera_model = ArmModel(make_pose(self.arm_mount_xyz_m))
        self.camera_model.tcp = make_pose(camera_xyz, [v / norm for v in camera_quat])
        self._camera_tf = TransformBroadcaster(self)
        self._camera_tf_period_sec = 1.0 / require_positive(
            'wrist_camera_tf_hz', self.declare_parameter('wrist_camera_tf_hz', 20.0).value)
        self._camera_tf_sent_sec = -math.inf
        self.look_options = InspectOptions(plan=self.plan_options,
                                           **self._declare_options(InspectOptions))
        if not (self.look_options.view_backs_m and self.look_options.view_heights_m
                and self.look_options.view_rolls_deg):
            raise ValueError('view_backs_m, view_heights_m, view_rolls_deg 는 비울 수 없습니다')
        # 2회차부터는 남은 작은 얼룩을 낮게(0.6 m) 내려다봐 깊이가 안 나오는 곳이 생겼다 (2026-12-21 Isaac:
        # 예상 100%, 실제 55~68% 관측 → 재확인 UNKNOWN 3번 → 청소 실패). 그때만 카메라를 이 높이 이상으로 든다
        min_height_m = float(self.declare_parameter('rework_look_min_height_m', 1.2).value)
        if not (math.isfinite(min_height_m) and min_height_m >= 0.0):
            raise ValueError(f'rework_look_min_height_m 는 0 이상이어야 합니다: {min_height_m}')
        self.rework_look_min_height_m = min_height_m
        self._last_clean = ('', 0)       # (사건 ID, 마지막으로 시작한 청소 회차)
        self.clean_options = CleanOptions(plan=self.plan_options,
                                          **self._declare_options(CleanOptions))
        self._connect_valve_camera()
        self._connect_physical_clean()
        self.move_server = ActionServer(
            self, MoveArm, MOVE_ARM_ACTION, execute_callback=self._execute_move,
            goal_callback=self._on_move_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.clean_server = ActionServer(
            self, CleanArea, CLEAN_AREA_ACTION, execute_callback=self._execute_clean,
            goal_callback=self._on_move_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'팔 액션 준비: {MOVE_ARM_ACTION}, {CLEAN_AREA_ACTION} '
                               f'(청소 방식 {self.clean_backend})')

    def _connect_valve_camera(self) -> None:
        """밸브 손잡이를 찾는 카메라와 색 기준을 읽는다."""
        declare = self.declare_parameter
        topics = [str(declare(f'wrist_{key}_topic', default).value)
                  for key, default in (('color', '/rgb'), ('depth', '/depth'), ('info', '/camera_info'))]
        self.wrist_frames = WristFrameGrabber(self, *topics, sync_tolerance_sec=require_positive(
            'valve_sync_tolerance_sec', declare('valve_sync_tolerance_sec', 0.05).value))
        self.valve_image_timeout_sec = require_positive(
            'valve_image_timeout_sec', declare('valve_image_timeout_sec', 5.0).value)
        self.valve_view_tries = int(require_positive(
            'valve_view_tries', declare('valve_view_tries', 3).value))
        mismatch_deg = float(declare('valve_angle_mismatch_deg', 10.0).value)
        if not (math.isfinite(mismatch_deg) and mismatch_deg >= 0.0):
            raise ValueError(f'valve_angle_mismatch_deg 는 0 이상이어야 합니다: {mismatch_deg}')
        self.valve_angle_mismatch_deg = mismatch_deg
        self.handle_params = HandleDetectorParams(**{
            item.name: item.type(declare(f'handle_{item.name}', item.default).value)
            for item in fields(HandleDetectorParams)})

    def _connect_physical_clean(self) -> None:
        """청소 방식을 정하고, physical 이면 Isaac 과 주고받는 토픽을 연다."""
        self.clean_backend = str(self.declare_parameter('clean_backend', CLEAN_SWEEP).value)
        if self.clean_backend not in (CLEAN_SWEEP, CLEAN_PHYSICAL):
            raise ValueError(f'clean_backend 는 {CLEAN_SWEEP} 나 {CLEAN_PHYSICAL}: '
                             f'{self.clean_backend}')
        self._clean_limits = [
            require_positive(name, self.declare_parameter(name, default).value)
            for name, default in (('physical_accept_timeout_sec', 5.0),
                                  ('physical_state_timeout_sec', 15.0),
                                  ('physical_clean_timeout_sec', 850.0))]
        self._clean_job: Optional[PhysicalCleanJob] = None
        self._tool_stowed = True           # Isaac 이 '도구가 나와 있다'고 하면 False
        if self.clean_backend == CLEAN_PHYSICAL:
            self._clean_pub = self.create_publisher(String, SIM_CLEAN_COMMAND_TOPIC, 10)
            self.create_subscription(String, SIM_CLEAN_STATE_TOPIC, self._on_clean_state, 10,
                                     callback_group=ReentrantCallbackGroup())

    def _on_clean_state(self, msg: String) -> None:
        try:
            state = parse_state(msg.data)
        except (TypeError, ValueError) as error:
            self.get_logger().warn(f'{SIM_CLEAN_STATE_TOPIC} 형식 오류: {error}',
                                   throttle_duration_sec=5.0)
            return
        self._tool_stowed = state['safe_to_move']
        job = self._clean_job
        if job is not None:
            job.on_state(state, time.monotonic())

    def _on_joint_states(self, msg: JointState) -> None:
        """관절값을 저장하고 손목 카메라 TF 를 보낸다 (비전이 영상 시각의 카메라 위치를 찾는다)."""
        super()._on_joint_states(msg)
        joints = dict(zip(msg.name, msg.position))
        if any(name not in joints for name in self.arm_joint_names):
            return
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        since = stamp_sec - self._camera_tf_sent_sec
        if 0.0 <= since < self._camera_tf_period_sec:      # 음수면 시뮬레이션을 다시 시작한 것
            return
        self._camera_tf_sent_sec = stamp_sec
        camera = self.camera_model.fk([joints[name] for name in self.arm_joint_names])
        turn = rotation_vector(camera[:3, :3])
        angle = float(np.linalg.norm(turn))
        axis = turn / angle * math.sin(angle / 2.0) if angle > 0.0 else turn
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id, tf.child_frame_id = BASE_FRAME, WRIST_CAMERA_FRAME
        position, rotation = tf.transform.translation, tf.transform.rotation
        position.x, position.y, position.z = (float(v) for v in camera[:3, 3])
        rotation.x, rotation.y, rotation.z = (float(v) for v in axis)
        rotation.w = math.cos(angle / 2.0)
        self._camera_tf.sendTransform(tf)

    def _declare_options(self, options_type: type) -> dict:
        """설정 dataclass 의 항목을 파라미터로 선언하고 {이름: 값} 으로 돌려준다."""
        values = {}
        for item in fields(options_type):
            if item.name in NOT_PARAMETERS:
                continue
            default = item.default
            value = self.declare_parameter(
                item.name, list(default) if isinstance(default, tuple) else default).value
            values[item.name] = tuple(value) if isinstance(default, tuple) else float(value)
        return values

    # ── 액션 ─────────────────────────────────────────────
    def _on_goal(self, goal) -> GoalResponse:
        """밸브 작업: 도구가 거치대에 없으면 받지 않는다."""
        if not self._tool_stowed:
            self.get_logger().error(f'[valve={goal.valve_id}] 청소가 도중에 멈춰 거절 '
                                    '(Isaac 씬을 새로 여세요)')
            return GoalResponse.REJECT
        return super()._on_goal(goal)

    def _locate_handle(self, goal_handle, spec, feedback_rad: float) -> tuple:
        """
        손잡이를 카메라로 보고 (실제 자리로 옮긴 spec, 지금 각도 rad) 를 준다.

        로봇이 정지점에서 벗어나 섰거나 탱크가 조금 밀려 있어도 실제 손잡이에 맞춘다. 못 찾으면 잡지 않는다.
        """
        self._feedback(goal_handle, STAGE_LOCATING, 0.1)
        base, reason, label = self._base_in_map(), '볼 수 있는 자세가 없음', f'[valve={spec.valve_id}]'
        checks = [self._valve_checkpoint(goal_handle)]      # 팔이 움직인 시간은 계산 제한 시간에서 뺀다
        views = plan_views(self.camera_model, spec, base, self._current_arm(),
                           self.valve_options, lambda: checks[0]())
        for _ in range(self.valve_view_tries):
            checks[0] = self._valve_checkpoint(goal_handle)
            path = next(views, None)
            if path is None:
                break
            # 앞에서 보던 자리에서 온 길로 되돌아간 뒤 다음 자리로 간다 (모든 경로가 처음 자세에서 시작한다)
            self._follow(goal_handle, path)
            self._settle(goal_handle)
            try:
                found, angle_rad = self._measure_handle(goal_handle, spec)
            except (TimeoutError, ValueError) as error:
                reason = str(error)
                self.get_logger().warn(f'{label} 손잡이를 못 찾음, 다른 자리에서 다시 봄: {error}')
                self._follow(goal_handle, path[::-1])
                continue
            shift_cm = (found.pivot_m - spec.pivot_m) * 100.0
            self.get_logger().info(
                f'{label} 손잡이 찾음: 예상에서 ({shift_cm[0]:+.1f}, {shift_cm[1]:+.1f}, {shift_cm[2]:+.1f}) cm, '
                f'각도 {math.degrees(angle_rad):.0f}° (토픽 {math.degrees(feedback_rad):.0f}°)')
            self._valve_retreat = path[::-1]
            return self._trust_feedback_angle(spec, found, angle_rad, feedback_rad)
        raise StepFailed(f'[VALVE_FAILED] 손잡이를 찾지 못함: {reason}')

    def _trust_feedback_angle(self, spec, found, angle_rad: float, feedback_rad: float) -> tuple:
        """
        카메라 각도가 밸브 각도 토픽과 valve_angle_mismatch_deg 넘게 다르면 토픽 각도로 다시 맞춘 (spec, 각도 rad).

        빨간 손잡이의 긴 방향은 옆 배관·누출 줄기가 섞이면 틀어진다. 2026-12-21 Isaac: 카메라 67° (토픽 89°) 로 잡고
        67° 만 돌려 23° 에 남았다. 자리(손잡이 가운데)는 카메라 값을 그대로 쓰고 각도만 바꾼다. 0 이면 끈다.
        """
        label = f'[valve={spec.valve_id}]'
        gap_deg = (abs(math.degrees(angle_rad - feedback_rad))
                   if math.isfinite(feedback_rad) else 0.0)
        if self.valve_angle_mismatch_deg <= 0.0 or gap_deg <= self.valve_angle_mismatch_deg:
            return found, angle_rad
        center_m = lever_center_at(found, angle_rad)
        try:
            moved = align_at_angle(spec, center_m, feedback_rad, self.valve_options)
        except ValueError as error:
            self.get_logger().warn(f'{label} 카메라 각도가 토픽과 {gap_deg:.0f}° 다르지만 토픽 각도로 맞추지 못해 '
                                   f'카메라 값을 씀: {error}')
            return found, angle_rad
        self.get_logger().warn(f'{label} 카메라 각도 {math.degrees(angle_rad):.0f}° 가 토픽 '
                               f'{math.degrees(feedback_rad):.0f}° 와 {gap_deg:.0f}° 달라 토픽 각도로 맞춤')
        return moved, feedback_rad

    def _measure_handle(self, goal_handle, spec) -> tuple:
        """지금 자리에서 새로 찍은 영상으로 잰다. 팔과 로봇이 서 있으므로 지금 관절값으로 카메라 자리를 구한다."""
        rgb, depth_m, intrinsics = self.wrist_frames.grab(
            self.valve_image_timeout_sec, lambda: self._check_cancel(goal_handle))
        camera_to_map = self._base_in_map() @ self.camera_model.fk(self._current_arm())
        middle = (lever_center_at(spec, 0.0) + lever_center_at(spec, spec.open_angle_rad)) / 2
        seen = find_handle(rgb, depth_m, intrinsics, camera_to_map, middle, spec.axis,
                           spec.lever_size_m, self.handle_params)
        return align_to_measurement(spec, seen.center_m, seen.direction, self.valve_options)

    def _on_move_goal(self, goal) -> GoalResponse:
        """MoveArm, CleanArea 공통: 팔은 하나라 한 번에 한 작업만 받는다."""
        if not self._tool_stowed:
            self.get_logger().error(f'[incident={goal.incident_id}] 청소가 도중에 멈춰 거절 '
                                    '(Isaac 씬을 새로 여세요)')
            return GoalResponse.REJECT
        with self._lock:
            if self._busy or self._shutting_down:
                self.get_logger().warn(f'[incident={goal.incident_id}] 다른 작업 중이라 거절')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute_move(self, goal_handle) -> MoveArm.Result:
        goal = goal_handle.request
        label = f'[incident={goal.incident_id}][pose={goal.pose}]'
        result = MoveArm.Result()

        def work() -> str:
            self._move_feedback(goal_handle, label, STAGE_PLANNING)
            # 이 사건에서 이미 닦았다면 다음 회차 전 재관측이다 (2회차 이상)
            cleaned = bool(goal.incident_id) and self._last_clean[0] == goal.incident_id
            path, result.coverage, text = self._plan_move(goal_handle, rework=cleaned)
            self._check_cancel(goal_handle)
            self._move_feedback(goal_handle, label, STAGE_MOVING)
            self._follow(goal_handle, path)
            self._move_feedback(goal_handle, label, STAGE_SETTLING)
            self._settle(goal_handle)
            return text

        return self._run_work(goal_handle, label, result, work)

    def _execute_clean(self, goal_handle) -> CleanArea.Result:
        goal = goal_handle.request
        label = f'[incident={goal.incident_id}][청소 {goal.attempt}회차]'
        result = CleanArea.Result()

        def feedback(stage: str, progress: float) -> None:
            self.get_logger().info(f'{label} 단계 {stage}')
            goal_handle.publish_feedback(CleanArea.Feedback(stage=stage, progress=progress))

        def work() -> str:
            feedback(STAGE_PLANNING, 0.0)
            self._last_clean = (goal.incident_id, int(goal.attempt))
            if self.clean_backend == CLEAN_PHYSICAL:
                done = self._clean_physically(goal_handle, feedback)
            else:
                if goal.use_grid:
                    raise ValueError('[BAD_REQUEST] grid cleaning requires physical backend')
                done = self._clean_by_sweep(goal_handle, feedback)
            feedback(STAGE_LOOKING, 0.8)
            self._wait_for_joints(goal_handle)
            path, result.coverage, text = self._plan_look(goal_handle, rework=goal.attempt >= 2)
            self._follow(goal_handle, path)
            self._settle(goal_handle)
            return f'{done}, {text}'

        return self._run_work(goal_handle, label, result, work)

    def _clean_by_sweep(self, goal_handle, feedback: Callable[[str, float], None]) -> str:
        """이 노드가 직접 닦는다 (도구를 이미 잡고 있다고 본다)."""
        plan = self._plan_clean(goal_handle)
        feedback(STAGE_APPROACHING, 0.1)
        self._follow(goal_handle, plan.approach)
        feedback(STAGE_CLEANING, 0.2)
        self._follow(goal_handle, plan.sweep, self._sweep_joint_speed(plan))
        self._follow(goal_handle, plan.lift)
        return f'{plan.sweep_length_m:.1f} m 를 닦음'

    def _clean_physically(self, goal_handle, feedback: Callable[[str, float], None]) -> str:
        """팔을 접고 Isaac 에 맡긴다. 끝날 때까지 이 노드는 관절 명령을 보내지 않는다."""
        base = self._base_in_map()
        options = self.clean_options
        area = head_center_area(self._goal_boxes(goal_handle.request), base, options.head_length_m,
                                options.head_width_m, options.area_margin_m)
        waypoints = None
        goal = goal_handle.request
        if goal.use_grid:
            label = f'[incident={goal.incident_id}][attempt={goal.attempt}][GRID_PLAN]'
            self.get_logger().info(f'{label} START')
            waypoints, count = grid_path(
                goal.grid, self._goal_boxes(goal), base, options.head_length_m,
                options.head_width_m, options.sweep_step_m, options.area_margin_m)
            self.get_logger().info(f'{label} SUCCESS wet_cells={count} waypoints={len(waypoints)}')
        feedback(STAGE_APPROACHING, 0.1)
        self._follow(goal_handle, plan_direct(self.camera_model, base, self._current_arm(),
                                              self.home_joints_rad, self.plan_options,
                                              self.floor_z_m))
        self._settle(goal_handle)
        feedback(STAGE_CLEANING, 0.2)
        job = PhysicalCleanJob(uuid.uuid4().hex, area, self._current_arm(), time.monotonic(),
                               *self._clean_limits, waypoints=waypoints)
        self._clean_job = job
        try:
            while not job.finished:
                self._check_cancel(goal_handle)
                problem = job.problem(time.monotonic())
                if problem:
                    raise StepFailed(problem)
                self._clean_pub.publish(String(data=job.start_command()))
                time.sleep(CLEAN_POLL_SEC)
            problem = job.problem(time.monotonic())
            if problem:
                raise StepFailed(problem)
            return job.state['message']
        finally:
            if not job.finished:
                self._stop_physical_clean(job)
            self._clean_job = None

    def _stop_physical_clean(self, job: PhysicalCleanJob) -> None:
        """멈춤 명령을 보내고 멈췄다는 답을 기다린다. 답이 없으면 도구가 나와 있다고 본다."""
        deadline = time.monotonic() + CLEAN_STOP_WAIT_SEC
        while not job.finished and time.monotonic() < deadline:
            self._clean_pub.publish(String(data=job.cancel_command()))
            time.sleep(CLEAN_POLL_SEC)
        if not job.finished and job.state is not None:
            self._tool_stowed = False
            self.get_logger().error('Isaac 청소가 멈췄는지 확인하지 못함. Isaac 을 일시정지하세요')

    def _run_work(self, goal_handle, label: str, result, work: Callable[[], str]):
        """작업을 실행하고 성공·취소·실패를 액션 결과로 바꾼다. 실패하면 지금 자세에서 멈춘다."""
        log = self.get_logger()
        self._command_gripper = False
        try:
            result.message = work()
            result.success = True
            log.info(f'{label} {result.message}')
            goal_handle.succeed()
        except Canceled:
            self._hold()
            result.message = '[CANCELED] 취소되어 지금 자세에서 멈춤'
            log.warn(f'{label} {result.message}')
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:                            # 노드 종료
                goal_handle.abort()
        except (StepFailed, ValueError) as error:
            self._hold()
            result.message = str(error)
            log.error(f'{label} 실패, 지금 자세에서 멈춤: {error}')
            goal_handle.abort()
        finally:
            with self._lock:
                self._busy = False
        return result

    def _plan_move(self, goal_handle, rework: bool = False) -> tuple:
        """(관절 경로, 예상 관측 비율, 결과 문구). 할 수 없으면 StepFailed/ValueError."""
        goal = goal_handle.request
        if goal.pose not in (MoveArm.Goal.POSE_LOOK_DOWN, MoveArm.Goal.POSE_HOME):
            raise ValueError(f'[BAD_REQUEST] 모르는 자세 번호: {goal.pose}')
        if goal.pose == MoveArm.Goal.POSE_LOOK_DOWN:
            return self._plan_look(goal_handle, rework)
        path = plan_direct(self.camera_model, self._base_in_map(), self._current_arm(),
                           self.home_joints_rad, self.plan_options, self.floor_z_m)
        return path, 0.0, '접은 자세 도착'

    def _look_options_for(self, rework: bool) -> InspectOptions:
        """확인 자세 후보. rework(2회차 이상)면 rework_look_min_height_m 이상 높이만 (없으면 원래 후보)."""
        if not rework or self.rework_look_min_height_m <= 0.0:
            return self.look_options
        heights = tuple(h for h in self.look_options.view_heights_m
                        if h >= self.rework_look_min_height_m)
        return replace(self.look_options, view_heights_m=heights) if heights else self.look_options

    def _plan_look(self, goal_handle, rework: bool = False) -> tuple:
        """Regions 를 내려다보는 (관절 경로, 예상 관측 비율, 결과 문구). rework: 2회차 이상이면 높이 든다."""
        center, radius = look_target(self._goal_boxes(goal_handle.request))
        base, current = self._base_in_map(), self._current_arm()
        options = self._look_options_for(rework)
        try:
            plan = plan_look(self.camera_model, base, center, current, self._seeds(),
                             options, self.floor_z_m, radius,
                             self._plan_checkpoint(goal_handle, '확인 자세를'))
        except ValueError as error:
            if options is self.look_options:
                raise StepFailed(f'[UNREACHABLE] {error}') from error
            # 높은 후보로 닿는 자세가 없으면 원래 후보로 (재확인을 아예 못 하는 것보다 낫다)
            self.get_logger().warn(f'재작업 확인 자세를 높이 {self.rework_look_min_height_m:.1f} m 이상에서 '
                                   f'못 찾아 원래 후보로 다시 찾음: {error}')
            return self._plan_look(goal_handle, rework=False)
        text = (f'확인 자세 도착: 카메라 높이 {plan.height_m:.1f} m, '
                f'구역 {plan.coverage * 100:.0f}% 보일 예정')
        if options is not self.look_options:
            text += ' (2회차 이상: 카메라를 높이 듦)'
        if plan.coverage < self.look_options.min_coverage:
            text += ' (다 안 보임: 로봇을 옮기거나 구역을 나눠야 함)'
        return plan.path, float(plan.coverage), text

    def _plan_clean(self, goal_handle):
        return plan_clean_via_home(
            self.model, self._base_in_map(), self._goal_boxes(goal_handle.request),
            self._current_arm(), self.home_joints_rad, self._seeds(), self.clean_options,
            self.floor_z_m, self._plan_checkpoint(goal_handle, '닦는 경로를'))

    def _sweep_joint_speed(self, plan) -> float:
        """헤드가 평균 clean_speed_mps 로 움직이게 하는 관절 최고 속도 (rad/s)."""
        travel = sum(float(np.abs(b - a).max()) for a, b in zip(plan.sweep[:-1], plan.sweep[1:]))
        duration = plan.sweep_length_m / self.clean_options.clean_speed_mps
        if travel <= 0.0 or duration <= 0.0:
            return self.max_joint_speed_rad_s
        return min(SMOOTHSTEP_PEAK * travel / duration, self.max_joint_speed_rad_s)

    def _goal_boxes(self, goal) -> list:
        if goal.header.frame_id not in ('', MAP_FRAME):
            raise ValueError(f'[BAD_REQUEST] regions 좌표는 {MAP_FRAME} 만 지원: '
                             f'{goal.header.frame_id}')
        return [(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in goal.regions]

    def _current_arm(self) -> np.ndarray:
        current = self._measured(self.arm_joint_names)
        if current is None:
            raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
        return current

    def _seeds(self) -> list:
        return [self.ik_seeds_rad[i:i + 6] for i in range(0, len(self.ik_seeds_rad), 6)]

    def _plan_checkpoint(self, goal_handle, label: str) -> Callable[[], None]:
        """경로 계산 중 취소·시간 초과를 확인하는 함수."""
        deadline = time.monotonic() + self.plan_timeout_sec

        def checkpoint() -> None:
            self._check_cancel(goal_handle)
            if time.monotonic() > deadline:
                raise StepFailed(f'[TIMEOUT] {label} {self.plan_timeout_sec:.0f}초 안에 찾지 못함 '
                                 '(로봇을 누출 쪽으로 옮겨야 할 수 있음)')

        return checkpoint

    def _wait_for_joints(self, goal_handle) -> None:
        """관절 상태가 다시 들어올 때까지 joint_resume_wait_sec 동안 기다린다. 넘으면 실패."""
        deadline = time.monotonic() + self.joint_resume_wait_sec
        warned = False
        while self._measured(self.arm_joint_names) is None:
            self._check_cancel(goal_handle)
            if time.monotonic() > deadline:
                raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 {self.joint_resume_wait_sec:.0f} s 넘게 '
                                 f'다시 오지 않음 ({ARM_JOINT_STATES_TOPIC})')
            if not warned:
                warned = True
                self.get_logger().warn('청소 뒤 팔 관절 상태가 끊김: 다시 올 때까지 기다림')
            time.sleep(1.0 / self.command_rate_hz)

    def _settle(self, goal_handle) -> None:
        """흔들림이 가라앉게 시뮬레이션 시간으로 settle_sec 기다린다."""
        start_sim = self._sim_now()
        wall_limit = (time.monotonic() + self.settle_sec * self.motion_timeout_factor
                      + self.settle_timeout_sec)
        while self._sim_now() - start_sim < self.settle_sec:
            self._check_cancel(goal_handle)
            if time.monotonic() > wall_limit:
                raise StepFailed('[TIMEOUT] 시뮬레이션 시간이 흐르지 않음 (/clock 확인)')
            time.sleep(1.0 / self.command_rate_hz)

    def _move_feedback(self, goal_handle, label: str, stage: str) -> None:
        self.get_logger().info(f'{label} 단계 {stage}')
        goal_handle.publish_feedback(MoveArm.Feedback(stage=stage))

    # ── 명령 ─────────────────────────────────────────────
    def _set_gripper(self, goal_handle, closed: bool) -> None:
        self._command_gripper = True
        super()._set_gripper(goal_handle, closed)

    def _send(self, arm_q: np.ndarray) -> None:
        if self._command_gripper:
            super()._send(arm_q)
            return
        self._arm_target = np.array(arm_q, float)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.arm_joint_names)
        msg.position = [float(v) for v in self._arm_target]
        self.command_pub.publish(msg)


def main(args=None) -> int:
    """노드를 MultiThreadedExecutor 로 실행한다 (액션 실행 중에도 관절 상태·TF 콜백이 돈다)."""
    return run_node(ArmControlNode, args=args, executor=MultiThreadedExecutor)


if __name__ == '__main__':
    raise SystemExit(main())
