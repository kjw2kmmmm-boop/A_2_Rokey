"""
arm_control_node: 마스터 로봇의 팔을 움직이는 노드. amr_control_node 를 이어받아 누출 확인 자세를 더했다.

amr_control_node 의 밸브 잠그기를 그대로 포함하므로 **둘 중 하나만 켠다** (같은 팔에 명령이 겹친다).

액션 서버
  /arm_control/move_arm (solvent_interfaces/action/MoveArm)
    POSE_LOOK_DOWN: 손목 카메라가 누출 구역을 내려다보는 자세 (leak_inspect_plan.plan_look) 로 옮기고 유지
    POSE_HOME: 이동할 때 자세로 접기
  /amr_control/close_valve (CloseValve): 밸브 잠그기 (amr_control_node 와 같은 동작, 이름 유지)
  한 번에 한 작업만 받는다. 작업 중이면 새 목표를 거절한다.
구독·발행·TF: amr_control_node 와 같다
파라미터: amr_control.yaml + leak_inspect.yaml + arm_control.yaml (launch/arm_control.launch.py 가 합친다)

안전
  - 닿지 않거나 몸체·바닥에 부딪히는 경로면 팔을 움직이지 않고 실패로 끝낸다
  - 취소·관절 상태 끊김·시간 초과·종료 때 지금 자세에 멈춘다
  - 자세를 바꿀 때 그리퍼 명령은 보내지 않는다 (들고 있는 도구를 떨어뜨리지 않게)
"""
from dataclasses import fields
import time

import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from solvent.arm.amr_control_node import (
    AmrControlNode, Canceled, STAGE_PLANNING, StepFailed,
)
from solvent.arm.leak_inspect_plan import InspectOptions, look_target, plan_direct, plan_look
from solvent.arm.m0609_kinematics import ArmModel, make_pose
from solvent.common.constants import ARM_JOINT_STATES_TOPIC, MAP_FRAME, MOVE_ARM_ACTION
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import require_positive
from solvent_interfaces.action import MoveArm

STAGE_MOVING = 'MOVING'
STAGE_SETTLING = 'SETTLING'
# 정지점 계산용(주행 담당)이거나 다른 설정에서 오는 값이라 파라미터로 받지 않는다
NOT_PARAMETERS = ('plan', 'standoff_m', 'body_front_m')


class ArmControlNode(AmrControlNode):
    """MoveArm + CloseValve 액션 서버."""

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
        self.look_options = self._look_options()
        self.move_server = ActionServer(
            self, MoveArm, MOVE_ARM_ACTION, execute_callback=self._execute_move,
            goal_callback=self._on_move_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'팔 자세 액션 준비: {MOVE_ARM_ACTION}')

    def _look_options(self) -> InspectOptions:
        values = {}
        for item in fields(InspectOptions):
            if item.name in NOT_PARAMETERS:
                continue
            default = item.default
            value = self.declare_parameter(
                item.name, list(default) if isinstance(default, tuple) else default).value
            values[item.name] = tuple(value) if isinstance(default, tuple) else float(value)
        if not (values['view_backs_m'] and values['view_heights_m'] and values['view_rolls_deg']):
            raise ValueError('view_backs_m, view_heights_m, view_rolls_deg 는 비울 수 없습니다')
        return InspectOptions(plan=self.plan_options, **values)

    # ── 액션 ─────────────────────────────────────────────
    def _on_move_goal(self, goal: MoveArm.Goal) -> GoalResponse:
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
        log = self.get_logger()
        self._command_gripper = False
        try:
            self._move_feedback(goal_handle, label, STAGE_PLANNING)
            path, result.coverage, text = self._plan_move(goal_handle)
            self._check_cancel(goal_handle)
            self._move_feedback(goal_handle, label, STAGE_MOVING)
            self._follow(goal_handle, path)
            self._move_feedback(goal_handle, label, STAGE_SETTLING)
            self._settle(goal_handle)
            result.success, result.message = True, text
            log.info(f'{label} {text}')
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
            if goal.header.frame_id not in ('', MAP_FRAME):
                raise ValueError(f'[BAD_REQUEST] regions 좌표는 {MAP_FRAME} 만 지원: '
                                 f'{goal.header.frame_id}')
            center, radius = look_target(
                [(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in goal.regions])
        base = self._base_in_map()
        current = self._measured(self.arm_joint_names)
        if current is None:
            raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
        if goal.pose == MoveArm.Goal.POSE_HOME:
            path = plan_direct(self.camera_model, base, current, self.home_joints_rad,
                               self.plan_options, self.floor_z_m)
            return path, 0.0, '접은 자세 도착'
        deadline = time.monotonic() + self.plan_timeout_sec

        def checkpoint() -> None:
            self._check_cancel(goal_handle)
            if time.monotonic() > deadline:
                raise StepFailed(f'[TIMEOUT] 확인 자세를 {self.plan_timeout_sec:.0f}초 안에 찾지 못함 '
                                 '(로봇을 누출 쪽으로 옮겨야 할 수 있음)')

        seeds = [self.ik_seeds_rad[i:i + 6] for i in range(0, len(self.ik_seeds_rad), 6)]
        try:
            plan = plan_look(self.camera_model, base, center, current, seeds, self.look_options,
                             self.floor_z_m, radius, checkpoint)
        except ValueError as error:
            raise StepFailed(f'[UNREACHABLE] {error}') from error
        text = (f'확인 자세 도착: 카메라 높이 {plan.height_m:.1f} m, '
                f'구역 {plan.coverage * 100:.0f}% 보일 예정')
        if plan.coverage < self.look_options.min_coverage:
            text += ' (다 안 보임: 로봇을 옮기거나 구역을 나눠야 함)'
        return plan.path, float(plan.coverage), text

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
