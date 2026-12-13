"""
arm_control_node: 마스터 로봇의 팔을 움직이는 노드. amr_control_node 를 이어받아 누출 확인 자세와 바닥 닦기를 더했다.

amr_control_node 의 밸브 잠그기를 그대로 포함하므로 **둘 중 하나만 켠다** (같은 팔에 명령이 겹친다).

액션 서버
  /arm_control/move_arm (solvent_interfaces/action/MoveArm)
    POSE_LOOK_DOWN: 손목 카메라가 누출 구역을 내려다보는 자세 (leak_inspect_plan.plan_look) 로 옮기고 유지
    POSE_HOME: 이동할 때 자세로 접기
  /arm_control/clean_area (solvent_interfaces/action/CleanArea)
    누출 범위를 지그재그로 닦고 (clean_area_plan), 같은 자리를 내려다보는 자세로 끝낸다.
    ⚠ 청소 도구를 이미 잡고 있다고 본다. 꺼내기·넣기와 잡았는지 확인은 아직 없다
  /amr_control/close_valve (CloseValve): 밸브 잠그기 (amr_control_node 와 같은 동작, 이름 유지)
  한 번에 한 작업만 받는다. 작업 중이면 새 목표를 거절한다.
구독·발행·TF: amr_control_node 와 같다. 추가로 TF base_link → wrist_camera_optical_frame 을 보낸다 (비전용)
파라미터: amr_control.yaml + leak_inspect.yaml + clean_area.yaml + arm_control.yaml
  (launch/arm_control.launch.py 가 합친다)

안전
  - 닿지 않거나 몸체·바닥에 부딪히는 경로면 팔을 움직이지 않고 실패로 끝낸다
  - 취소·관절 상태 끊김·시간 초과·종료 때 지금 자세에 멈춘다
  - 자세를 바꿀 때 그리퍼 명령은 보내지 않는다 (들고 있는 도구를 떨어뜨리지 않게)
"""
from dataclasses import fields
import math
import time
from typing import Callable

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
from solvent.common.constants import (
    ARM_JOINT_STATES_TOPIC, BASE_FRAME, CLEAN_AREA_ACTION, MAP_FRAME, MOVE_ARM_ACTION,
    WRIST_CAMERA_FRAME,
)
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import require_positive
from solvent_interfaces.action import CleanArea, MoveArm
from tf2_ros import TransformBroadcaster

STAGE_MOVING = 'MOVING'
STAGE_SETTLING = 'SETTLING'
STAGE_APPROACHING = 'APPROACHING'
STAGE_CLEANING = 'CLEANING'
STAGE_LOOKING = 'LOOKING'
SMOOTHSTEP_PEAK = 1.5      # StagePath 의 최고 속도 ÷ 평균 속도
# 정지점 계산용(주행 담당)이거나 다른 설정에서 오는 값이라 파라미터로 받지 않는다
NOT_PARAMETERS = ('plan', 'standoff_m', 'body_front_m')


class ArmControlNode(AmrControlNode):
    """MoveArm + CleanArea + CloseValve 액션 서버."""

    def __init__(self) -> None:
        """파라미터를 읽고 액션을 연다. 설정이 잘못되면 ValueError (노드를 시작하지 않음)."""
        self._command_gripper = False      # 밸브 작업을 시작하기 전에는 그리퍼를 건드리지 않는다
        super().__init__('arm_control_node')
        self.settle_sec = float(self.declare_parameter('settle_sec', 1.0).value)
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
        self.clean_options = CleanOptions(plan=self.plan_options,
                                          **self._declare_options(CleanOptions))
        self.move_server = ActionServer(
            self, MoveArm, MOVE_ARM_ACTION, execute_callback=self._execute_move,
            goal_callback=self._on_move_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        # 수직 흡입 노드(suction_clean_node)가 같은 이름으로 청소를 받을 때는 끈다 (같은 이름 서버 둘 금지)
        clean_enabled = bool(self.declare_parameter('clean_server_enabled', True).value)
        self.clean_server = None
        if clean_enabled:
            self.clean_server = ActionServer(
                self, CleanArea, CLEAN_AREA_ACTION, execute_callback=self._execute_clean,
                goal_callback=self._on_move_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'팔 액션 준비: {MOVE_ARM_ACTION}'
                               + (f', {CLEAN_AREA_ACTION}' if clean_enabled else ' (청소 서버 끔)'))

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
    def _on_move_goal(self, goal) -> GoalResponse:
        """MoveArm, CleanArea 공통: 팔은 하나라 한 번에 한 작업만 받는다."""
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
            path, result.coverage, text = self._plan_move(goal_handle)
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
            plan = self._plan_clean(goal_handle)
            feedback(STAGE_APPROACHING, 0.1)
            self._follow(goal_handle, plan.approach)
            feedback(STAGE_CLEANING, 0.2)
            self._follow(goal_handle, plan.sweep, self._sweep_joint_speed(plan))
            self._follow(goal_handle, plan.lift)
            feedback(STAGE_LOOKING, 0.8)
            path, result.coverage, text = self._plan_look(goal_handle)
            self._follow(goal_handle, path)
            self._settle(goal_handle)
            return f'{plan.sweep_length_m:.1f} m 를 닦음, {text}'

        return self._run_work(goal_handle, label, result, work)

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

    def _plan_move(self, goal_handle) -> tuple:
        """(관절 경로, 예상 관측 비율, 결과 문구). 할 수 없으면 StepFailed/ValueError."""
        goal = goal_handle.request
        if goal.pose not in (MoveArm.Goal.POSE_LOOK_DOWN, MoveArm.Goal.POSE_HOME):
            raise ValueError(f'[BAD_REQUEST] 모르는 자세 번호: {goal.pose}')
        if goal.pose == MoveArm.Goal.POSE_LOOK_DOWN:
            return self._plan_look(goal_handle)
        path = plan_direct(self.camera_model, self._base_in_map(), self._current_arm(),
                           self.home_joints_rad, self.plan_options, self.floor_z_m)
        return path, 0.0, '접은 자세 도착'

    def _plan_look(self, goal_handle) -> tuple:
        """Regions 를 내려다보는 (관절 경로, 예상 관측 비율, 결과 문구)."""
        center, radius = look_target(self._goal_boxes(goal_handle.request))
        base, current = self._base_in_map(), self._current_arm()
        try:
            plan = plan_look(self.camera_model, base, center, current, self._seeds(),
                             self.look_options, self.floor_z_m, radius,
                             self._plan_checkpoint(goal_handle, '확인 자세를'))
        except ValueError as error:
            raise StepFailed(f'[UNREACHABLE] {error}') from error
        text = (f'확인 자세 도착: 카메라 높이 {plan.height_m:.1f} m, '
                f'구역 {plan.coverage * 100:.0f}% 보일 예정')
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
