"""
amr_control_node: task_manager_node 의 요청으로 로봇(AMR + M0609 팔 + 그리퍼)을 움직인다. 1차 통합: 밸브 잠그기.

액션 서버
  /amr_control/close_valve (solvent_interfaces/action/CloseValve)
    밸브 정지점으로 이동(navigate=true 일 때) → 지금 로봇 위치(TF)로 팔 경로 계산 → 다가가 손잡이 무게중심을 잡고
    회전축 둘레로 90° 돌림 → 놓고 빠짐 → 기본 자세 → 밸브 각도 확인
구독
  /m0609/joint_states (sensor_msgs/JointState): 팔·그리퍼 관절 현재값
  /valve_states (sensor_msgs/JointState): 밸브 각도 (name = valve_id, position = rad, 0 = 처음, +가 잠그는 쪽)
  TF map → base_link
발행
  /m0609/joint_command (sensor_msgs/JointState): 팔·그리퍼 관절 위치 목표
    (Isaac ArticulationController 가 받는다)
액션 클라이언트
  navigate_to_pose (nav2_msgs/action/NavigateToPose)
파라미터: config/amr_control.yaml, 밸브 위치·정지점: config/valves.yaml (지금은 비전 대신 설정값)

안전
  - 경로가 닿지 않거나 몸체·바닥에 부딪히면 팔을 움직이지 않고 실패로 끝낸다
  - 관절 상태가 끊기거나(joint_states_timeout_sec) 목표에 못 가면(settle_timeout_sec) 지금 자세로 멈추고 실패
  - 취소·종료(Ctrl+C) 때 지금 자세를 목표로 다시 보내 팔을 세운다
  - 팔은 위치 목표로 움직이므로 이 노드가 죽으면 마지막 목표에서 멈춘다 (계속 움직이지 않음)
  - 밸브 각도를 확인하지 못하면 성공으로 보고하지 않는다 (require_valve_feedback)
"""
import math
from pathlib import Path
import threading
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
import numpy as np
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from solvent.arm.m0609_kinematics import ArmModel, make_pose
from solvent.arm.valve_close_plan import (
    load_valves, plan_valve_close, PlanOptions, STAGE_GRASPING, STAGE_RELEASING, StagePath,
)
from solvent.common.constants import (
    ARM_JOINT_COMMAND_TOPIC, ARM_JOINT_STATES_TOPIC, BASE_FRAME, CLOSE_VALVE_ACTION, MAP_FRAME,
    VALVE_STATES_TOPIC,
)
from solvent.common.geometry import quaternion_wxyz_to_matrix
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import make_pose_stamped
from solvent.common.watchdog import FreshnessWatch
from solvent_interfaces.action import CloseValve
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

STAGE_MOVING_BASE = 'MOVING_BASE'
STAGE_PLANNING = 'PLANNING'


class StepFailed(RuntimeError):
    """단계 실패. 메시지 앞에 실패 코드 ([TIMEOUT] 등, db.md 분류)를 붙인다."""


class Canceled(RuntimeError):
    """작업 관리자(task_manager)가 취소했다."""


class AmrControlNode(Node):
    """CloseValve 액션 서버. 한 번에 한 작업만 받는다."""

    def __init__(self, node_name: str = 'amr_control_node'):
        """파라미터·밸브 목록을 읽고 토픽·TF·액션을 연다. 설정이 잘못되면 ValueError (노드를 시작하지 않음)."""
        super().__init__(node_name)
        self._read_parameters()
        self.valves = load_valves(self._load_valves_file())
        self.model = ArmModel(make_pose(self.arm_mount_xyz_m), tcp_offset_m=self.tcp_offset_m)
        self.plan_options = PlanOptions(
            pre_grasp_m=self.pre_grasp_m, turn_steps=self.turn_steps,
            body_half_m=tuple(self.body_half_m),
            deck_top_m=self.deck_top_m, body_margin_m=self.body_margin_m,
            self_margin_m=self.self_margin_m)

        self._lock = threading.Lock()
        self._busy = False
        self._shutting_down = False
        self._joint_positions: dict = {}
        self._joint_watch = FreshnessWatch(self.joint_states_timeout_sec)
        self._valve_angles: dict = {}          # valve_id → (각도 rad, 받은 시각 monotonic s)
        self._arm_target: Optional[np.ndarray] = None
        self._gripper_target = list(self.gripper_open_rad)

        group = ReentrantCallbackGroup()
        self.command_pub = self.create_publisher(JointState, ARM_JOINT_COMMAND_TOPIC, 10)
        self.create_subscription(JointState, ARM_JOINT_STATES_TOPIC, self._on_joint_states,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(JointState, VALVE_STATES_TOPIC, self._on_valve_states,
                                 qos_profile_sensor_data, callback_group=group)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(
            self, NavigateToPose, self.nav_action_name, callback_group=group)
        self.action_server = ActionServer(
            self, CloseValve, CLOSE_VALVE_ACTION, execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        self.get_logger().info(f'밸브 {len(self.valves)}개 준비: {", ".join(self.valves)}')

    # ── 설정 ─────────────────────────────────────────────
    def _read_parameters(self) -> None:
        declare = self.declare_parameter
        self.valves_file = declare('valves_file', '').value
        self.arm_joint_names = list(
            declare('arm_joint_names', [f'joint_{i}' for i in range(1, 7)]).value)
        self.gripper_joint_names = list(declare('gripper_joint_names', ['finger_joint']).value)
        self.gripper_open_rad = [float(v) for v in declare('gripper_open_rad', [0.0]).value]
        self.gripper_closed_rad = [float(v) for v in declare('gripper_closed_rad', [1.18]).value]
        self.gripper_settle_sec = declare('gripper_settle_sec', 1.5).value
        self.grasp_empty_fraction = declare('grasp_empty_fraction', 0.95).value
        self.tcp_offset_m = declare('tcp_offset_m', 0.19).value
        self.arm_mount_xyz_m = list(declare('arm_mount_xyz_m', [0.3, 0.0, 0.7158]).value)
        self.home_joints_rad = list(
            declare('home_joints_rad', [0.0, -0.785, -0.785, 0.0, -1.571, 0.0]).value)
        self.ik_seeds_rad = list(declare('ik_seeds_rad', [0.0, 0.2, 1.2, 0.0, 1.5, 0.0]).value)
        self.max_joint_speed_rad_s = declare('max_joint_speed_rad_s', 0.5).value
        self.command_rate_hz = declare('command_rate_hz', 50.0).value
        self.joint_tolerance_rad = declare('joint_tolerance_rad', 0.03).value
        self.settle_timeout_sec = declare('settle_timeout_sec', 3.0).value
        self.motion_timeout_factor = declare('motion_timeout_factor', 3.0).value
        self.joint_states_timeout_sec = declare('joint_states_timeout_sec', 0.5).value
        self.nav_action_name = declare('nav_action_name', 'navigate_to_pose').value
        self.nav_server_timeout_sec = declare('nav_server_timeout_sec', 5.0).value
        self.nav_timeout_sec = declare('nav_timeout_sec', 120.0).value
        self.tf_timeout_sec = declare('tf_timeout_sec', 3.0).value
        self.valve_feedback_timeout_sec = declare('valve_feedback_timeout_sec', 1.0).value
        self.require_valve_feedback = declare('require_valve_feedback', True).value
        self.valve_closed_tolerance_deg = declare('valve_closed_tolerance_deg', 10.0).value
        self.pre_grasp_m = declare('pre_grasp_m', 0.10).value
        self.turn_steps = declare('turn_steps', 9).value
        self.body_half_m = list(declare('body_half_m', [0.466, 0.395]).value)
        self.deck_top_m = declare('deck_top_m', 0.716).value
        self.body_margin_m = declare('body_margin_m', 0.06).value
        self.self_margin_m = declare('self_margin_m', 0.01).value
        self._check_parameters()

    def _check_parameters(self) -> None:
        if len(self.arm_joint_names) != 6 or len(self.home_joints_rad) != 6:
            raise ValueError('arm_joint_names, home_joints_rad 는 6개여야 합니다')
        if len(self.ik_seeds_rad) % 6 != 0:
            raise ValueError('ik_seeds_rad 는 6개씩 묶인 목록이어야 합니다')
        if not self.self_margin_m >= 0.0:
            raise ValueError(f'self_margin_m 는 0 이상이어야 합니다: {self.self_margin_m}')
        count = len(self.gripper_joint_names)
        lengths = {len(self.gripper_open_rad), len(self.gripper_closed_rad)}
        if count == 0 or lengths != {count}:
            raise ValueError(
                'gripper_joint_names, gripper_open_rad, gripper_closed_rad 길이가 같아야 합니다')
        for name in ('max_joint_speed_rad_s', 'command_rate_hz', 'joint_tolerance_rad',
                     'settle_timeout_sec', 'joint_states_timeout_sec', 'nav_timeout_sec',
                     'tf_timeout_sec', 'tcp_offset_m',
                     'valve_feedback_timeout_sec', 'pre_grasp_m', 'gripper_settle_sec'):
            if not getattr(self, name) > 0.0:
                raise ValueError(f'{name} 는 0 보다 커야 합니다: {getattr(self, name)}')
        if (self.motion_timeout_factor < 1.0 or self.turn_steps < 1
                or not 0.0 < self.grasp_empty_fraction <= 1.0):
            raise ValueError('motion_timeout_factor ≥ 1, turn_steps ≥ 1, '
                             '0 < grasp_empty_fraction ≤ 1 이어야 합니다')

    def _load_valves_file(self) -> dict:
        path = Path(self.valves_file) if self.valves_file else \
            Path(get_package_share_directory('solvent')) / 'config' / 'valves.yaml'
        try:
            return yaml.safe_load(path.read_text(encoding='utf-8'))
        except (OSError, yaml.YAMLError) as error:
            raise ValueError(f'밸브 설정 파일을 읽지 못했습니다 ({path}): {error}') from error

    # ── 구독 ─────────────────────────────────────────────
    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            for name, position in zip(msg.name, msg.position):
                self._joint_positions[name] = float(position)
            self._joint_watch.mark(time.monotonic())

    def _on_valve_states(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            for name, position in zip(msg.name, msg.position):
                self._valve_angles[name] = (float(position), now)

    def _measured(self, names: list) -> Optional[np.ndarray]:
        """지금 관절값 (끊겼거나 없는 관절이 있으면 None)."""
        with self._lock:
            if not self._joint_watch.is_fresh(time.monotonic()):
                return None
            if any(name not in self._joint_positions for name in names):
                return None
            return np.array([self._joint_positions[name] for name in names])

    def _valve_angle(self, valve_id: str) -> Optional[float]:
        with self._lock:
            item = self._valve_angles.get(valve_id)
        if item is None or time.monotonic() - item[1] > self.valve_feedback_timeout_sec:
            return None
        return item[0]

    # ── 액션 ─────────────────────────────────────────────
    def _on_goal(self, goal: CloseValve.Goal) -> GoalResponse:
        with self._lock:
            if self._busy:
                self.get_logger().warn(f'[valve={goal.valve_id}] 다른 작업 중이라 거절')
                return GoalResponse.REJECT
            if goal.valve_id not in self.valves:
                self.get_logger().warn(f'[valve={goal.valve_id}] valves.yaml 에 없는 밸브라 거절')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle) -> CloseValve.Result:
        valve_id = goal_handle.request.valve_id
        spec = self.valves[valve_id]
        result = CloseValve.Result(valve_id=valve_id, valve_angle_rad=math.nan)
        log = self.get_logger()
        log.info(f'[valve={valve_id}] 잠그기 시작 (이동={goal_handle.request.navigate})')
        try:
            if goal_handle.request.navigate:
                self._feedback(goal_handle, STAGE_MOVING_BASE, 0.0)
                self._navigate(goal_handle, spec)
            self._feedback(goal_handle, STAGE_PLANNING, 0.2)
            plan = self._plan(spec)
            self._set_gripper(goal_handle, closed=False)
            count = len(plan.stages)
            for index, (stage, path, gripper_after) in enumerate(plan.stages):
                self._feedback(goal_handle, stage, 0.3 + 0.6 * index / count)
                self._follow(goal_handle, path)
                if gripper_after == 'close':
                    self._feedback(goal_handle, STAGE_GRASPING, 0.3 + 0.6 * (index + 0.5) / count)
                    self._set_gripper(goal_handle, closed=True)
                    self._check_grasp(valve_id)
                elif gripper_after == 'open':
                    result.valve_angle_rad = self._read_angle_or_nan(valve_id)
                    self._feedback(goal_handle, STAGE_RELEASING, 0.3 + 0.6 * (index + 0.5) / count)
                    self._set_gripper(goal_handle, closed=False)
            result.success, result.message = self._verify(spec, result.valve_angle_rad)
            (log.info if result.success else log.error)(f'[valve={valve_id}] {result.message}')
            if result.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        except Canceled:
            self._hold()
            result.success, result.message = False, '[CANCELED] 취소되어 지금 자세에서 멈춤'
            log.warn(f'[valve={valve_id}] {result.message}')
            goal_handle.canceled()
        except (StepFailed, ValueError) as error:
            self._hold()
            result.success, result.message = False, str(error)
            log.error(f'[valve={valve_id}] 실패, 지금 자세에서 멈춤: {error}')
            goal_handle.abort()
        finally:
            with self._lock:
                self._busy = False
        return result

    def _check_cancel(self, goal_handle) -> None:
        if goal_handle.is_cancel_requested or self._shutting_down:
            raise Canceled()

    def _feedback(self, goal_handle, stage: str, progress: float) -> None:
        self.get_logger().info(f'[valve={goal_handle.request.valve_id}] 단계 {stage}')
        goal_handle.publish_feedback(CloseValve.Feedback(stage=stage, progress=float(progress)))

    def _verify(self, spec, angle_rad: float) -> tuple:
        if math.isnan(angle_rad):
            if self.require_valve_feedback:
                return False, f'[VALVE_FAILED] 밸브 각도를 받지 못해 잠김을 확인하지 못함 ({VALVE_STATES_TOPIC})'
            return True, '동작 완료 (밸브 각도 확인 안 함: require_valve_feedback=false)'
        reached_deg = math.degrees(angle_rad)
        if reached_deg < spec.close_angle_deg - self.valve_closed_tolerance_deg:
            return False, (f'[VALVE_FAILED] 밸브가 {reached_deg:.0f}° 만 돌아감 '
                           f'(목표 {spec.close_angle_deg:.0f}°)')
        return True, f'잠김 확인 ({reached_deg:.0f}°)'

    def _read_angle_or_nan(self, valve_id: str) -> float:
        angle = self._valve_angle(valve_id)
        return math.nan if angle is None else angle

    # ── 단계 ─────────────────────────────────────────────
    def _navigate(self, goal_handle, spec) -> None:
        if spec.stop is None:
            raise StepFailed(f'[UNREACHABLE] {spec.valve_id} 는 닿는 정지점이 없습니다 (valves.yaml stop)')
        if not self.nav_client.wait_for_server(timeout_sec=self.nav_server_timeout_sec):
            raise StepFailed(f'[ROBOT_ERROR] Nav2 액션 서버({self.nav_action_name})가 없습니다')
        x_m, y_m, yaw_rad = spec.stop
        stamp = self.get_clock().now().to_msg()
        goal = NavigateToPose.Goal(pose=make_pose_stamped(x_m, y_m, yaw_rad, MAP_FRAME, stamp))
        send = self.nav_client.send_goal_async(goal)
        nav_handle = self._wait_future(goal_handle, send, self.nav_server_timeout_sec, '이동 요청')
        if not nav_handle.accepted:
            raise StepFailed('[ROBOT_ERROR] Nav2 가 이동 목표를 거절함')
        try:
            done = self._wait_future(
                goal_handle, nav_handle.get_result_async(), self.nav_timeout_sec, '이동')
        except (Canceled, StepFailed):
            nav_handle.cancel_goal_async()
            raise
        if done.status != GoalStatus.STATUS_SUCCEEDED:
            raise StepFailed(f'[ROBOT_ERROR] 정지점 이동 실패 (Nav2 상태 {done.status})')

    def _wait_future(self, goal_handle, future, timeout_sec: float, label: str):
        deadline = time.monotonic() + timeout_sec
        while not future.done():
            self._check_cancel(goal_handle)
            if time.monotonic() > deadline:
                raise StepFailed(f'[TIMEOUT] {label} {timeout_sec:.0f} s 초과')
            time.sleep(0.05)       # 액션 실행 스레드 안 (MultiThreadedExecutor): 다른 콜백은 계속 돈다
        return future.result()

    def _plan(self, spec):
        base = self._base_in_map()
        current = self._measured(self.arm_joint_names)
        if current is None:
            raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
        seeds = [self.ik_seeds_rad[i:i + 6] for i in range(0, len(self.ik_seeds_rad), 6)]
        plan = plan_valve_close(self.model, spec, base, current, self.home_joints_rad, seeds,
                                self.plan_options)
        self.get_logger().info(f'[valve={spec.valve_id}] 경로 계산 완료 (시작 자세 후보 {plan.seed_index})')
        return plan

    def _base_in_map(self) -> np.ndarray:
        deadline = time.monotonic() + self.tf_timeout_sec
        while True:
            try:
                tf = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
                break
            except TransformException as error:
                if time.monotonic() > deadline:
                    raise StepFailed(
                        f'[ROBOT_ERROR] {MAP_FRAME}→{BASE_FRAME} TF 없음: {error}') from error
                time.sleep(0.05)
        t, r = tf.transform.translation, tf.transform.rotation
        pose = np.eye(4)
        pose[:3, :3] = quaternion_wxyz_to_matrix((r.w, r.x, r.y, r.z))
        pose[:3, 3] = (t.x, t.y, t.z)
        return pose

    def _follow(self, goal_handle, path: list, max_speed_rad_s: Optional[float] = None) -> None:
        """
        관절 경유점을 시간표대로 보내고, 끝에서 실제 자세가 따라왔는지 확인한다.

        max_speed_rad_s: 이 구간만 더 천천히 (None 이면 max_joint_speed_rad_s)
        """
        stage = StagePath(path, max_speed_rad_s or self.max_joint_speed_rad_s)
        period = 1.0 / self.command_rate_hz
        start_sim = self._sim_now()
        wall_limit = (time.monotonic() + stage.duration_sec * self.motion_timeout_factor
                      + self.settle_timeout_sec)
        while True:
            self._check_cancel(goal_handle)
            if self._measured(self.arm_joint_names) is None:
                raise StepFailed(f'[ROBOT_ERROR] 움직이는 중 관절 상태가 끊김 ({ARM_JOINT_STATES_TOPIC})')
            elapsed = self._sim_now() - start_sim
            self._send(stage.sample(elapsed))
            if elapsed >= stage.duration_sec:
                break
            if time.monotonic() > wall_limit:
                raise StepFailed('[TIMEOUT] 시뮬레이션 시간이 흐르지 않음 (/clock 확인)')
            time.sleep(period)
        settle_deadline = time.monotonic() + self.settle_timeout_sec
        while True:
            measured = self._measured(self.arm_joint_names)
            worst = None if measured is None else float(np.abs(measured - stage.end).max())
            if worst is not None and worst < self.joint_tolerance_rad:
                return
            if time.monotonic() > settle_deadline:
                error = '?' if worst is None else f'{math.degrees(worst):.1f}°'
                raise StepFailed(f'[TIMEOUT] 팔이 목표 자세에 도착하지 못함 (최대 오차 {error})')
            time.sleep(period)

    def _set_gripper(self, goal_handle, closed: bool) -> None:
        self._gripper_target = list(self.gripper_closed_rad if closed else self.gripper_open_rad)
        if self._arm_target is None:
            current = self._measured(self.arm_joint_names)
            if current is None:
                raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
            self._arm_target = current
        start_sim = self._sim_now()
        wall_limit = time.monotonic() + self.gripper_settle_sec * self.motion_timeout_factor
        while self._sim_now() - start_sim < self.gripper_settle_sec:
            self._check_cancel(goal_handle)
            if time.monotonic() > wall_limit:
                raise StepFailed('[TIMEOUT] 시뮬레이션 시간이 흐르지 않음 (/clock 확인)')
            self._send(self._arm_target)
            time.sleep(1.0 / self.command_rate_hz)

    def _check_grasp(self, valve_id: str) -> None:
        """손가락이 거의 끝까지 닫혔으면 손잡이를 놓친 것 (사이에 아무것도 없음)."""
        measured = self._measured(self.gripper_joint_names)
        if measured is None:
            names = ', '.join(self.gripper_joint_names)
            raise StepFailed(f'[ROBOT_ERROR] 그리퍼 관절 상태가 없음 ({names})')
        opened = np.array(self.gripper_open_rad)
        span = np.array(self.gripper_closed_rad) - opened
        fraction = float(np.mean((measured - opened) / np.where(np.abs(span) > 1e-6, span, 1.0)))
        if fraction > self.grasp_empty_fraction:
            raise StepFailed(f'[VALVE_FAILED] 손잡이를 잡지 못함 (손가락 닫힘 {fraction:.0%})')
        self.get_logger().info(f'[valve={valve_id}] 잡음 (손가락 닫힘 {fraction:.0%})')

    # ── 명령 ─────────────────────────────────────────────
    def _send(self, arm_q: np.ndarray) -> None:
        self._arm_target = np.array(arm_q, float)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.arm_joint_names + self.gripper_joint_names
        msg.position = [float(v) for v in list(self._arm_target) + list(self._gripper_target)]
        self.command_pub.publish(msg)

    def _hold(self) -> None:
        """지금 자세를 목표로 보내 팔을 세운다 (관절 상태가 없으면 마지막 목표 유지)."""
        current = self._measured(self.arm_joint_names)
        if current is not None:
            self._send(current)
        elif self._arm_target is not None:
            self._send(self._arm_target)

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def stop_safely(self) -> None:
        """종료 때 팔을 지금 자세에 세운다 (run_node 가 부른다). 진행 중인 작업 루프도 멈춘다."""
        self._shutting_down = True
        self._hold()
        self.get_logger().info('종료: 팔을 지금 자세에 세움')


def main(args=None) -> int:
    """노드를 MultiThreadedExecutor 로 실행한다 (액션 실행 중에도 관절 상태·TF 콜백이 돈다)."""
    return run_node(AmrControlNode, args=args, executor=MultiThreadedExecutor)


if __name__ == '__main__':
    raise SystemExit(main())
