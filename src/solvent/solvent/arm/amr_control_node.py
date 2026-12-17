"""
amr_control_node: task_manager_node 의 요청으로 로봇(AMR + M0609 팔 + 그리퍼)을 움직인다. 밸브 잠그기·열기.

액션 서버
  /amr_control/close_valve (solvent_interfaces/action/CloseValve)
    이미 잠겨 있으면 그대로 성공. 아니면 정지점으로 이동(navigate=true 일 때) → 손잡이 자리 확인
    → 지금 로봇 위치(TF)로 팔 경로 계산 → 잡고 0°(에셋 기본 자세)까지 돌림 → 놓고 빠짐 → 기본 자세
    → 새로 받은 밸브 각도로 확인
  /amr_control/open_valve (같은 CloseValve 형식): 같은 순서로 열림(90°)까지 돌린다.
    아래 밸브는 로봇 쪽으로, 위 밸브는 위로 돌리면 열린다. 위 밸브는 탱크가 주입 작업장 A·B 에 있을 때만 연다
구독
  /m0609/joint_states (sensor_msgs/JointState): 팔·그리퍼 관절 현재값
  /valve_states (sensor_msgs/JointState): 밸브 각도 (name = valve_id, position = rad, 0 = 잠김, +가 여는 쪽)
  /facility/tank_state (solvent_interfaces/TankState): 탱크가 지금 있는 자리 (보관 칸, A, B, carrier)
  TF map → base_link
발행
  /m0609/joint_command (sensor_msgs/JointState): 팔·그리퍼 관절 위치 목표
    (Isaac ArticulationController 가 받는다)
액션 클라이언트
  navigate_to_pose (nav2_msgs/action/NavigateToPose)
파라미터: config/amr_control.yaml, 밸브 위치·정지점: config/valves.yaml
  이 노드는 손잡이가 설정 자리에 있다고 본다. 카메라로 찾는 것은 arm_control_node 가 한다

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
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path
import numpy as np
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from solvent.arm.fine_park import park_command, ParkOptions
from solvent.arm.m0609_kinematics import ArmModel, make_pose
from solvent.arm.valve_close_plan import (
    PlanOptions, STAGE_GRASPING, STAGE_RELEASING, STAGE_TURNING, StagePath,
)
from solvent.arm.valve_operate_plan import (
    load_operate_specs, load_tank_places, OperateOptions, plan_home, plan_operate, plan_shift_then_home, side_spec,
    spec_at_place, tank_id_of,
)
from solvent.common.constants import (
    ARM_JOINT_COMMAND_TOPIC, ARM_JOINT_STATES_TOPIC, CMD_VEL_TOPIC, BASE_FRAME, CLOSE_VALVE_ACTION, MAP_FRAME,
    OPEN_VALVE_ACTION, SPILL_DETECTION_TOPIC, VALVE_STATES_TOPIC,
)
from solvent.common.geometry import quaternion_to_yaw, quaternion_wxyz_to_matrix
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import make_pose_stamped, pose_to_xy_yaw
from solvent.nav.spill_names import PLAN, COSTMAP, ODOM
from solvent.nav.rectangular_footprint import clear_costmap, detour_waypoints
from solvent.arm.valve_spill_clearance import clear_motion
from solvent.common.watchdog import FreshnessWatch
from solvent.task_manager.ros_names import TANK_STATE_TOPIC
from solvent_interfaces.action import CloseValve
from solvent_interfaces.msg import SpillDetection, TankState
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

STAGE_MOVING_BASE = 'MOVING_BASE'
STAGE_PLANNING = 'PLANNING'
VALVE_SPILL_WATCH_SEC = 15.0
VALVE_TF_MAX_AGE_SEC = 1.0
VALVE_PATH_MARGIN_M = 0.02
VALVE_DRIVE_LOOKAHEAD_SEC = 0.25


# 시뮬레이션 시계로 재는 기다림도 실제 시간으로 이 배수를 넘기면 끝낸다 (시계가 멈춘 경우)
WALL_LIMIT_FACTOR = 10.0


class StepFailed(RuntimeError):
    """단계 실패. 메시지 앞에 실패 코드 ([TIMEOUT] 등, db.md 분류)를 붙인다."""


class SpillPathBlocked(StepFailed):
    """A path overlaps observed contamination or no candidate path exists."""


class NavigationStopUnconfirmed(StepFailed):
    """Child navigation has not confirmed a terminal state; never continue motion."""


class ArmNotArrived(StepFailed):
    """경로를 다 보냈는데 팔이 목표 자세에 오지 못했다 (무언가에 걸림)."""


class Canceled(RuntimeError):
    """작업 관리자(task_manager)가 취소했다."""


class AmrControlNode(Node):
    """밸브 잠그기·열기 액션 서버. 한 번에 한 작업만 받는다."""

    def __init__(self, node_name: str = 'amr_control_node'):
        """파라미터·밸브 목록을 읽고 토픽·TF·액션을 연다. 설정이 잘못되면 ValueError (노드를 시작하지 않음)."""
        super().__init__(node_name)
        self._read_parameters()
        valves_data = self._load_valves_file()
        self.valves = load_operate_specs(valves_data)
        self.tank_places = load_tank_places(valves_data, self.valves)
        self.model = ArmModel(make_pose(self.arm_mount_xyz_m), tcp_offset_m=self.tcp_offset_m)
        self.plan_options = PlanOptions(
            pre_grasp_m=self.pre_grasp_m, turn_steps=self.turn_steps,
            body_half_m=tuple(self.body_half_m),
            deck_top_m=self.deck_top_m, body_margin_m=self.body_margin_m,
            self_margin_m=self.self_margin_m)
        self.valve_options = OperateOptions(
            plan=self.plan_options, min_gap_m=self.valve_min_gap_m, view_gap_m=self.valve_view_gap_m,
            max_shift_m=self.valve_max_shift_m)

        self._lock = threading.Lock()
        self._busy = False
        self._shutting_down = False
        self._joint_positions: dict = {}
        self._joint_watch = FreshnessWatch(self.joint_states_timeout_sec)
        self._valve_angles: dict = {}          # valve_id → (각도 rad, 받은 시각 monotonic s)
        self._tank_locations: dict = {}        # tank_id → (자리 이름, 받은 시각 monotonic s)
        self._arm_target: Optional[np.ndarray] = None
        self._gripper_target = list(self.gripper_open_rad)
        self._spill_regions: dict = {}
        self._guarded_spill_regions: dict = {}
        self._guarding_valve = False
        self._valve_grid = None
        self._valve_odom = None
        self._valve_base_anchor = None
        self._turn_monitor = None
        self._valve_retreat: Optional[list] = None   # 경로를 못 찾았을 때 되돌아갈 길

        group = ReentrantCallbackGroup()
        self.command_pub = self.create_publisher(JointState, ARM_JOINT_COMMAND_TOPIC, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, CMD_VEL_TOPIC, 10)
        self.create_subscription(JointState, ARM_JOINT_STATES_TOPIC, self._on_joint_states,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(JointState, VALVE_STATES_TOPIC, self._on_valve_states,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(TankState, TANK_STATE_TOPIC, self._on_tank_state, 20,
                                 callback_group=group)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(
            self, NavigateToPose, self.nav_action_name, callback_group=group)
        if self.guard_valve_path:
            self.create_subscription(SpillDetection, SPILL_DETECTION_TOPIC, self._on_valve_spill,
                                     20, callback_group=group)
            self.create_subscription(Costmap, COSTMAP, self._on_valve_grid,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                     callback_group=group)
            self.create_subscription(Odometry, ODOM, self._on_valve_odom,
                                     qos_profile_sensor_data, callback_group=group)
            self.plan_client = ActionClient(self, ComputePathToPose, PLAN, callback_group=group)
            self.follow_client = ActionClient(self, FollowPath, 'follow_path', callback_group=group)
        self.valve_servers = [ActionServer(
            self, CloseValve, name,
            execute_callback=lambda handle, opening=opening: self._execute(handle, opening),
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group) for name, opening in ((CLOSE_VALVE_ACTION, False),
                                                        (OPEN_VALVE_ACTION, True))]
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
        self.joint_states_wait_sec = float(declare('joint_states_wait_sec', 10.0).value)
        self.nav_action_name = declare('nav_action_name', 'navigate_to_pose').value
        self.nav_server_timeout_sec = declare('nav_server_timeout_sec', 5.0).value
        self.nav_timeout_sec = declare('nav_timeout_sec', 120.0).value
        self.guard_valve_path = declare('guard_valve_path', False).value
        self.valve_approach = str(declare('valve_approach', 'side').value)
        self.fine_park_enabled = bool(declare('fine_park_enabled', True).value)
        self.fine_park_timeout_sec = float(declare('fine_park_timeout_sec', 40.0).value)
        self.prestop_aisle_m = float(declare('valve_prestop_aisle_m', 0.30).value)
        self.prestop_back_m = float(declare('valve_prestop_back_m', 0.30).value)
        self.park_options = ParkOptions(
            tolerance_m=float(declare('fine_park_tolerance_m', 0.02).value),
            yaw_tolerance_rad=math.radians(float(declare('fine_park_yaw_tolerance_deg', 2.0).value)),
            max_speed_mps=float(declare('fine_park_speed_mps', 0.10).value),
            max_error_m=float(declare('fine_park_max_error_m', 0.70).value))
        self.valve_retreat_m = max(0.0, float(declare('valve_retreat_m', 1.05).value))
        self.valve_fold_shift_m = max(0.0, float(declare('valve_fold_shift_m', 0.20).value))
        self.valve_fold_retries = max(0, int(declare('valve_fold_retries', 2).value))
        self.valve_fold_retry_shift_m = max(0.0, float(declare('valve_fold_retry_shift_m', 0.20).value))
        self.tf_timeout_sec = declare('tf_timeout_sec', 3.0).value
        self.valve_stop_timeout_sec = float(declare('valve_stop_timeout_sec', 12.0).value)
        self.valve_feedback_timeout_sec = declare('valve_feedback_timeout_sec', 1.0).value
        self.tank_location_timeout_sec = declare('tank_location_timeout_sec', 3.0).value
        self.require_valve_feedback = declare('require_valve_feedback', True).value
        self.valve_closed_tolerance_deg = declare('valve_closed_tolerance_deg', 10.0).value
        self.valve_plan_timeout_sec = declare('valve_plan_timeout_sec', 60.0).value
        self.valve_min_gap_m = declare('valve_min_gap_m', 0.005).value
        self.valve_view_gap_m = declare('valve_view_gap_m', 0.05).value
        self.valve_max_shift_m = declare('valve_max_shift_m', 0.20).value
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
        if self.valve_approach not in ('side', 'front'):
            raise ValueError(f'valve_approach 는 side 또는 front: {self.valve_approach}')
        if not self.self_margin_m >= 0.0:
            raise ValueError(f'self_margin_m 는 0 이상이어야 합니다: {self.self_margin_m}')
        count = len(self.gripper_joint_names)
        lengths = {len(self.gripper_open_rad), len(self.gripper_closed_rad)}
        if count == 0 or lengths != {count}:
            raise ValueError(
                'gripper_joint_names, gripper_open_rad, gripper_closed_rad 길이가 같아야 합니다')
        for name in ('max_joint_speed_rad_s', 'command_rate_hz', 'joint_tolerance_rad',
                     'settle_timeout_sec', 'joint_states_timeout_sec', 'joint_states_wait_sec', 'nav_timeout_sec',
                     'tf_timeout_sec', 'tcp_offset_m',
                     'tank_location_timeout_sec', 'valve_plan_timeout_sec',
                     'valve_min_gap_m', 'valve_view_gap_m', 'valve_max_shift_m',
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

    def _on_valve_spill(self, msg: SpillDetection) -> None:
        if msg.header.frame_id != MAP_FRAME or not msg.event_id:
            return
        regions = tuple((r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in msg.regions)
        if not regions or any(
                not all(map(math.isfinite, box)) or box[0] >= box[2] or box[1] >= box[3]
                for box in regions):
            return
        now = time.monotonic()
        with self._lock:
            self._spill_regions = {key: item for key, item in self._spill_regions.items()
                                   if now - item[0] <= VALVE_SPILL_WATCH_SEC}
            self._spill_regions[msg.event_id] = (now, regions)
            if self._guarding_valve:
                all_boxes = self._guarded_spill_regions.get(msg.event_id, ()) + regions
                # 카메라가 로봇에 가려도 이 동작 중 이미 관측한 영역은 지우지 않는다.
                self._guarded_spill_regions[msg.event_id] = ((
                    min(b[0] for b in all_boxes), min(b[1] for b in all_boxes),
                    max(b[2] for b in all_boxes), max(b[3] for b in all_boxes)),)

    def _start_spill_guard(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._guarded_spill_regions = {
                key: regions for key, (received, regions) in self._spill_regions.items()
                if now - received <= VALVE_SPILL_WATCH_SEC}
            self._guarding_valve = True
        if not self._guarded_spill_regions:
            raise StepFailed('[UNREACHABLE] 밸브 이동에 필요한 최신 CCTV 오염 범위가 없습니다')

    def _guard_pose(self) -> tuple:
        try:
            tf = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except TransformException as error:
            raise StepFailed(f'[ROBOT_ERROR] 밸브 이동 중 차체 TF 없음: {error}') from error
        stamp = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        if abs(self._sim_now() - stamp) > VALVE_TF_MAX_AGE_SEC:
            raise StepFailed('[ROBOT_ERROR] 밸브 이동 중 차체 TF가 오래됐습니다')
        pos, rot = tf.transform.translation, tf.transform.rotation
        pose = (pos.x, pos.y, quaternion_to_yaw(rot.x, rot.y, rot.z, rot.w))
        if not all(map(math.isfinite, pose)):
            raise StepFailed('[ROBOT_ERROR] 밸브 이동 중 차체 TF 좌표 오류')
        return pose

    def _guard_motion(self, start: tuple, end: tuple) -> None:
        with self._lock:
            regions = tuple(box for boxes in self._guarded_spill_regions.values() for box in boxes)
        if not clear_motion(start, end, regions, self.body_half_m, VALVE_PATH_MARGIN_M):
            raise SpillPathBlocked('[UNREACHABLE] 밸브 이동 경로의 차체 외곽이 CCTV 오염 범위와 겹칩니다')

    def _on_valve_grid(self, msg):
        with self._lock:
            self._valve_grid = (msg, time.monotonic())

    def _on_valve_odom(self, msg):
        with self._lock:
            self._valve_odom = (msg, time.monotonic())

    def _guard_costmap(self, start, end):
        with self._lock:
            item = self._valve_grid
        if (item is None or time.monotonic() - item[1] > max(30.0, self.valve_stop_timeout_sec)
                or item[0].header.frame_id != MAP_FRAME
                or abs(self._sim_now() - Time.from_msg(item[0].header.stamp).nanoseconds * 1e-9) > 3.0):
            raise StepFailed('[ROBOT_ERROR] 최신 map Costmap 없음')
        if not clear_costmap(item[0], start, end, self.body_half_m):
            raise StepFailed('[UNREACHABLE] 밸브 차체 이동 중 일반 장애물/지도 경계')

    def _fresh_base_twist(self):
        with self._lock:
            item = self._valve_odom
        if item is None or time.monotonic() - item[1] > max(2.0, self.valve_feedback_timeout_sec * 2):
            return None
        stamp = Time.from_msg(item[0].header.stamp).nanoseconds * 1e-9
        v = item[0].twist.twist
        if abs(self._sim_now() - stamp) > 1.0 or not all(map(math.isfinite, (
                v.linear.x, v.linear.y, v.angular.z))):
            return None
        return stamp, v

    def _wait_base_stop(self, goal_handle):
        """Distinct fresh stationary odometry over half a simulated second."""
        deadline = time.monotonic() + self.valve_stop_timeout_sec
        first, last = None, None
        self.cmd_vel_pub.publish(Twist())
        while time.monotonic() < deadline:
            self._check_cancel(goal_handle)
            item = self._fresh_base_twist()
            if item is not None:
                stamp, v = item
                if math.hypot(v.linear.x, v.linear.y) < 0.02 and abs(v.angular.z) < 0.03:
                    if first is None or stamp < last:
                        first = stamp
                    if last != stamp:
                        last = stamp
                        if stamp - first >= 0.5:
                            return
                else:
                    first, last = None, None
            else:
                first, last = None, None
            time.sleep(0.05)
        raise StepFailed('[TIMEOUT] 밸브 작업 전 차체 정지 확인 실패')

    def _check_base_anchor(self):
        if self._guarding_valve and self._valve_base_anchor is not None:
            pose = self._guard_pose()
            self._guard_motion(pose, pose)
            anchor = self._valve_base_anchor
            if (math.dist(anchor[:2], pose[:2]) > 0.02
                    or abs(math.remainder(pose[2]-anchor[2], 2*math.pi)) > math.radians(2)):
                raise StepFailed('[VALVE_FAILED] 팔 동작 중 차체 위치가 변함')

    def _on_valve_states(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            for name, position in zip(msg.name, msg.position):
                self._valve_angles[name] = (float(position), now)

    def _on_tank_state(self, msg: TankState) -> None:
        with self._lock:
            self._tank_locations[msg.tank_id] = (msg.location, time.monotonic())

    def _measured(self, names: list) -> Optional[np.ndarray]:
        """지금 관절값 (끊겼거나 없는 관절이 있으면 None)."""
        with self._lock:
            if not self._joint_watch.is_fresh(time.monotonic()):
                return None
            if any(name not in self._joint_positions for name in names):
                return None
            return np.array([self._joint_positions[name] for name in names])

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

    def _execute(self, goal_handle, opening: bool) -> CloseValve.Result:
        valve_id = goal_handle.request.valve_id
        spec = self.valves[valve_id]
        result = CloseValve.Result(valve_id=valve_id, valve_angle_rad=math.nan)
        log = self.get_logger()
        goal_rad = spec.open_angle_rad if opening else 0.0
        self._valve_retreat, moved = None, False
        log.info(f'[valve={valve_id}] {"열기" if opening else "잠그기"} 시작 (이동={goal_handle.request.navigate})')
        try:
            before = self._fresh_valve_angle(goal_handle, valve_id)
            if math.isfinite(before) and self._reached(before, goal_rad):
                if self.guard_valve_path and goal_handle.request.navigate and not opening and not spec.is_top:
                    self._wait_joints(goal_handle)
                    current = self._measured(self.arm_joint_names)
                    if current is None or not np.all(np.isfinite(current)) or np.max(np.abs(current - np.asarray(self.home_joints_rad))) > self.joint_tolerance_rad:
                        raise StepFailed('[VALVE_FAILED] 밸브는 잠겼으나 팔 접기 미완료: 안전 복구 필요')
                    self._wait_base_stop(goal_handle)
                result.valve_angle_rad = before
            else:
                spec = self._spec_where_tank_is(spec, opening)
                if self.valve_approach == 'side' and not spec.is_top:
                    spec = side_spec(spec)      # 앞 누출을 밟지 않게 오른쪽 옆에서 잠근다
                if goal_handle.request.navigate:
                    if self.guard_valve_path and not opening and not spec.is_top:
                        self._start_spill_guard()
                    self._feedback(goal_handle, STAGE_MOVING_BASE, 0.0)
                    self._navigate(goal_handle, spec.valve_id, self._prestop(spec))
                    moved = True
                    self._fine_park(goal_handle, spec.valve_id, spec.stop)
                if self._guarding_valve:
                    pose = self._guard_pose()
                    self._wait_base_stop(goal_handle)
                    pose = self._guard_pose()
                    self._guard_motion(pose, pose)
                    self._guard_costmap(pose, pose)
                    self._valve_base_anchor = pose
                before = self._fresh_valve_angle(goal_handle, valve_id)
                self._set_gripper(goal_handle, closed=False)
                spec, start_rad = self._locate_handle(goal_handle, spec, before)
                self._feedback(goal_handle, STAGE_PLANNING, 0.25)
                try:
                    plan = self._plan(goal_handle, spec, start_rad, goal_rad, allow_shift=moved)
                except StepFailed:
                    if self._valve_retreat:       # 팔을 뻗은 채 통로를 막지 않게 보던 자리에서 되돌아온다
                        self._follow(goal_handle, self._valve_retreat)
                    raise
                fold = (lambda: self._shift_before_fold(goal_handle, spec, required=plan.requires_shift)) if moved else None
                refold = (lambda: self._shift_and_refold(goal_handle, spec)) if moved else None
                self._run_plan(goal_handle, plan, fold, refold, turn_goal=goal_rad)
                self._valve_base_anchor = None
                # 놓고 물러난 뒤 새로 받은 각도로만 판정한다 (통합 환경 규약 ENV-03)
                result.valve_angle_rad = self._fresh_valve_angle(goal_handle, valve_id)
            result.success, result.message = self._verify(opening, goal_rad, result.valve_angle_rad)
            if result.success and moved:
                self._back_away(goal_handle, spec)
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
                self._guarding_valve = False
                self._valve_base_anchor = None
                self._turn_monitor = None
                self._guarded_spill_regions.clear()
                self._busy = False
        return result

    def _spec_where_tank_is(self, spec, opening: bool):
        """
        탱크가 지금 있는 자리로 옮긴 밸브 값. 다룰 수 없는 자리면 StepFailed.

        아래 밸브는 보관 칸에서 누출이 났을 때 잠그므로 늘 보관 칸으로 간다. /facility/tank_state 는 가짜 시설이
        보낼 때 Isaac 의 실제 탱크 자리와 다를 수 있어, 믿으면 빈 작업장으로 간다 (2026-12-16 Isaac 에서 확인).
        위 밸브는 주입 작업장(A·B)에서 폐액을 넣을 때만 열고, 자리를 모르면 거절한다.
        """
        if not spec.is_top:
            return spec
        tank_id = tank_id_of(spec.valve_id)
        with self._lock:
            place, received = self._tank_locations.get(tank_id, ('', -math.inf))
        if time.monotonic() - received > self.tank_location_timeout_sec:
            raise StepFailed(f'[ROBOT_ERROR] 탱크 {tank_id} 가 어느 작업장에 있는지 모름 ({TANK_STATE_TOPIC})')
        if opening and place not in self.tank_places.stations:
            raise StepFailed(f'[BAD_REQUEST] 위 밸브는 주입 작업장에서만 연다: 탱크 {tank_id} 는 {place}')
        try:
            moved = spec_at_place(spec, place, self.tank_places)
        except ValueError as error:
            raise StepFailed(f'[UNREACHABLE] {error}') from error
        self.get_logger().info(f'[valve={spec.valve_id}] 탱크 자리 {place}')
        return moved

    def _run_plan(self, goal_handle, plan, before_fold=None, refold=None, turn_goal=None) -> None:
        """
        계획대로 팔을 움직인다. before_fold: 마지막 단계(접기) 전에 부르는 함수. 새 접기 경로를 주면 그것을 따른다.

        refold: 접다가 팔이 걸렸을 때(ArmNotArrived) 새 접기 경로를 주는 함수. valve_fold_retries 번까지 다시 접는다.
        """
        count = len(plan.stages)
        for index, (stage, path, gripper_after) in enumerate(plan.stages):
            self._feedback(goal_handle, stage, 0.3 + 0.6 * index / count)
            last = index == count - 1
            if last and before_fold is not None:
                replacement = before_fold()
                if replacement is None and plan.requires_shift:
                    raise StepFailed('[UNREACHABLE] 필수 차체 이동 후 접기 경로 없음')
                path = replacement or path
            if last and refold is not None:
                self._fold_with_retries(goal_handle, path, refold)
            else:
                if stage == STAGE_TURNING and turn_goal is not None:
                    self._turn_monitor = [goal_handle.request.valve_id, turn_goal, None, self._sim_now()]
                try:
                    self._follow(goal_handle, path)
                finally:
                    self._turn_monitor = None
            if gripper_after is None:
                continue
            closing = gripper_after == 'close'
            self._feedback(goal_handle, STAGE_GRASPING if closing else STAGE_RELEASING,
                           0.3 + 0.6 * (index + 0.5) / count)
            self._set_gripper(goal_handle, closed=closing)
            if closing:
                self._check_grasp(goal_handle.request.valve_id)

    def _fold_with_retries(self, goal_handle, path: list, refold) -> None:
        """
        접는다. 팔이 걸려 목표 자세에 못 오면 그 자리에 세우고 refold 가 준 새 경로로 다시 접는다.

        2026-12-17 Isaac: 차체를 0.20 m 빼고 접는데 1번 관절이 74° 에서 더 돌지 못했다 (탱크 철창에 걸린 것으로 보임).
        """
        log = self.get_logger()
        valve_id = goal_handle.request.valve_id
        for attempt in range(1, self.valve_fold_retries + 2):
            try:
                self._follow(goal_handle, path)
                return
            except ArmNotArrived as error:
                if attempt > self.valve_fold_retries:
                    raise
                self._hold()
                log.warn(f'[valve={valve_id}] 접다가 팔이 걸림 ({error}), '
                         f'다시 접기 {attempt}/{self.valve_fold_retries}')
                path = refold()

    def _shift_and_refold(self, goal_handle, spec) -> list:
        """
        팔을 지금 자세로 둔 채 차체를 탱크 반대쪽으로 valve_fold_retry_shift_m 더 빼고, 지금 자세에서 접는 경로.

        빼면 부딪히면 그 자리에서 다시 접는다. 접는 길이 없으면 StepFailed.
        """
        log = self.get_logger()
        self._wait_joints(goal_handle)
        current = self._measured(self.arm_joint_names)
        if current is None:
            raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
        if self.valve_fold_retry_shift_m > 0.0:
            try:
                moved, _ = plan_shift_then_home(self.model, spec, self._base_in_map(), current, self.home_joints_rad,
                                                self.valve_fold_retry_shift_m, self.valve_options,
                                                self._valve_checkpoint(goal_handle))
                target = (moved[0, 3], moved[1, 3], math.atan2(moved[1, 0], moved[0, 0]))
                self._drive_fold_shift(goal_handle, spec, target, '다시 접기 전 차체 빼기')
            except ValueError as error:
                log.warn(f'[valve={spec.valve_id}] 차체를 더 빼지 못해 그 자리에서 다시 접음: {error}')
        self._wait_joints(goal_handle)
        current = self._measured(self.arm_joint_names)
        try:
            return plan_home(self.model, spec, self._base_in_map(), current, self.home_joints_rad,
                             self.valve_options, self._valve_checkpoint(goal_handle))
        except ValueError as error:
            raise StepFailed(f'[UNREACHABLE] 다시 접는 경로가 없음: {error}') from error

    def _shift_before_fold(self, goal_handle, spec, *, required=False) -> Optional[list]:
        """
        손잡이를 놓은 뒤 팔을 편 채 차체를 탱크에서 먼저 떼고, 옮긴 자리에서 접는 경로를 다시 구한다.

        빼면 부딪히는 자리면 차체를 움직이지 않고 원래 접기 경로(None)를 쓴다. 옮긴 뒤 접는 길이 없으면 StepFailed
        (팔을 편 채 멈춘다: 원래 경로는 옮기기 전 자리 기준이라 쓰면 안 된다).
        """
        if self.valve_fold_shift_m <= 0.0:
            return None
        self._wait_joints(goal_handle)
        current = self._measured(self.arm_joint_names)
        if current is None:
            raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
        base = self._base_in_map()
        log = self.get_logger()
        try:
            moved, _ = plan_shift_then_home(self.model, spec, base, current, self.home_joints_rad,
                                            self.valve_fold_shift_m, self.valve_options,
                                            self._valve_checkpoint(goal_handle))
        except ValueError as error:
            if required:
                raise StepFailed(f'[UNREACHABLE] 필수 차체 이동 불가: {error}') from error
            log.warn(f'[valve={spec.valve_id}] 차체를 먼저 빼지 않고 접음: {error}')
            return None
        target = (moved[0, 3], moved[1, 3], math.atan2(moved[1, 0], moved[0, 0]))
        shifted = self._drive_fold_shift(goal_handle, spec, target, '접기 전 차체 빼기')
        if required and not shifted:
            raise StepFailed('[UNREACHABLE] 필수 차체 이동 미완료')
        self._wait_joints(goal_handle)
        current = self._measured(self.arm_joint_names)
        try:
            path = plan_home(self.model, spec, self._base_in_map(), current, self.home_joints_rad,
                             self.valve_options, self._valve_checkpoint(goal_handle))
        except ValueError as error:
            raise StepFailed(f'[UNREACHABLE] 차체를 뺀 뒤 {error}') from error
        log.info(f'[valve={spec.valve_id}] 차체를 {self.valve_fold_shift_m:.2f} m 뺀 뒤 팔 접기')
        return path

    def _drive_fold_shift(self, goal_handle, spec, target, label):
        # A deliberate base shift invalidates the old arm anchor.
        self._valve_base_anchor = None
        self._wait_joints(goal_handle)
        held_q = self._measured(self.arm_joint_names)
        result = self._drive_to(goal_handle, spec.valve_id, target, label, held_q=held_q)
        if self._guarding_valve:
            self._wait_base_stop(goal_handle)
            self._valve_base_anchor = self._guard_pose()
        return result

    def _check_cancel(self, goal_handle) -> None:
        if goal_handle.is_cancel_requested or self._shutting_down:
            raise Canceled()

    def _feedback(self, goal_handle, stage: str, progress: float) -> None:
        self.get_logger().info(f'[valve={goal_handle.request.valve_id}] 단계 {stage}')
        goal_handle.publish_feedback(CloseValve.Feedback(stage=stage, progress=float(progress)))

    def _reached(self, angle_rad: float, goal_rad: float) -> bool:
        return abs(angle_rad - goal_rad) <= math.radians(self.valve_closed_tolerance_deg)

    def _verify(self, opening: bool, goal_rad: float, angle_rad: float) -> tuple:
        name = '열림' if opening else '잠김'
        if math.isnan(angle_rad):
            if self.require_valve_feedback:
                return False, f'[VALVE_FAILED] 밸브 각도를 받지 못해 {name}을 확인하지 못함 ({VALVE_STATES_TOPIC})'
            return True, '동작 완료 (밸브 각도 확인 안 함: require_valve_feedback=false)'
        text = f'{math.degrees(angle_rad):.0f}° (목표 {math.degrees(goal_rad):.0f}°)'
        if not self._reached(angle_rad, goal_rad):
            return False, f'[VALVE_FAILED] {name} 아님: 밸브 각도 {text}'
        return True, f'{name} 확인: {text}'

    def _fresh_valve_angle(self, goal_handle, valve_id: str) -> float:
        """지금부터 새로 받은 밸브 각도 (rad). 제한 시간 안에 안 오면 nan."""
        asked = time.monotonic()
        while time.monotonic() - asked < self.valve_feedback_timeout_sec:
            self._check_cancel(goal_handle)
            with self._lock:
                item = self._valve_angles.get(valve_id)
            if item is not None and item[1] > asked:
                return item[0]
            time.sleep(0.02)
        return math.nan

    def _locate_handle(self, goal_handle, spec, feedback_rad: float) -> tuple:
        """(손잡이 자리를 맞춘 spec, 지금 각도 rad). 이 노드는 카메라를 쓰지 않아 설정 자리와 각도 토픽을 믿는다."""
        if math.isnan(feedback_rad):
            raise StepFailed(f'[VALVE_FAILED] 지금 밸브 각도를 몰라 잡을 수 없음 ({VALVE_STATES_TOPIC})')
        return spec, feedback_rad

    # ── 단계 ─────────────────────────────────────────────
    def _back_away(self, goal_handle, spec) -> None:
        """
        바라보는 방향 그대로 뒤로 물러난다 (팔은 이미 접혀 있다).

        밸브 앞에서는 차체가 바닥의 누출을 가리고 그 위에 걸친다. 밸브는 이미 다뤘으므로 못 물러나도 실패로 보지 않는다.
        """
        if self.valve_retreat_m <= 0.0:
            return
        x_m, y_m, yaw_rad = spec.stop
        back = (x_m - self.valve_retreat_m * math.cos(yaw_rad), y_m - self.valve_retreat_m * math.sin(yaw_rad), yaw_rad)
        self._feedback(goal_handle, STAGE_MOVING_BASE, 0.95)
        try:
            self._navigate(goal_handle, spec.valve_id, back)
            self.get_logger().info(f'[valve={spec.valve_id}] {self.valve_retreat_m:.2f} m 물러남')
        except NavigationStopUnconfirmed:
            raise
        except StepFailed as error:
            if self._guarding_valve:
                self._wait_base_stop(goal_handle)
                pose = self._guard_pose()
                self._guard_motion(pose, pose)
                self._guard_costmap(pose, pose)
            self.get_logger().warn(f'[valve={spec.valve_id}] 밸브는 조작했으나 후퇴 미완료: {error}')

    def _navigate(self, goal_handle, valve_id: str, stop: Optional[tuple]) -> None:
        if stop is None:
            raise StepFailed(f'[UNREACHABLE] {valve_id} 는 닿는 정지점이 없습니다 (valves.yaml stop)')
        if self._guarding_valve:
            self._navigate_checked(goal_handle, stop)
            return
        if not self.nav_client.wait_for_server(timeout_sec=self.nav_server_timeout_sec):
            raise StepFailed(f'[ROBOT_ERROR] Nav2 액션 서버({self.nav_action_name})가 없습니다')
        x_m, y_m, yaw_rad = stop
        stamp = self.get_clock().now().to_msg()
        goal = NavigateToPose.Goal(pose=make_pose_stamped(x_m, y_m, yaw_rad, MAP_FRAME, stamp))
        send = self.nav_client.send_goal_async(goal)
        nav_handle = self._wait_future(goal_handle, send, self.nav_server_timeout_sec, '이동 요청')
        if not nav_handle.accepted:
            raise StepFailed('[ROBOT_ERROR] Nav2 가 이동 목표를 거절함')
        try:
            done = self._wait_future(
                goal_handle, nav_handle.get_result_async(), self.nav_timeout_sec, '이동', sim_time=True)
        except (Canceled, StepFailed):
            nav_handle.cancel_goal_async()
            raise
        if done.status != GoalStatus.STATUS_SUCCEEDED:
            raise StepFailed(f'[ROBOT_ERROR] 정지점 이동 실패 (Nav2 상태 {done.status})')

    def _navigate_checked(self, goal_handle, stop: tuple) -> None:
        """Direct path then bounded detours; follow only an inspected path."""
        if not (self.plan_client.wait_for_server(timeout_sec=self.nav_server_timeout_sec)
                and self.follow_client.wait_for_server(timeout_sec=self.nav_server_timeout_sec)):
            raise StepFailed('[ROBOT_ERROR] 밸브 이동의 Nav2 경로/추종 서버가 없습니다')
        for attempt in range(2):
            path = self._find_valve_path(goal_handle, stop)
            try:
                self._checked_nav_action(goal_handle, self.follow_client,
                                         FollowPath.Goal(path=path), '밸브 경로 추종')
                self._wait_base_stop(goal_handle)
                actual = self._guard_pose()
                self._guard_motion(actual, stop)
                if math.dist(actual[:2], stop[:2]) > 0.05:
                    raise StepFailed('[UNREACHABLE] 밸브 Nav2 정지점 오차 초과')
                return
            except SpillPathBlocked:
                if attempt:
                    raise
                # No replacement goal before cancellation and stop confirmation.
                self._wait_base_stop(goal_handle)
                self.get_logger().warn('오염 범위 변화: 밸브 우회 경로 재계산')

    def _find_valve_path(self, goal_handle, stop):
        start = self._guard_pose()
        self._guard_motion(start, start)
        self._guard_motion(stop, stop)
        with self._lock:
            boxes = tuple(b for regions in self._guarded_spill_regions.values() for b in regions)
        routes = [()] + detour_waypoints(start, stop, boxes, self.body_half_m, VALVE_PATH_MARGIN_M)
        last_error = '경로 없음'
        for route in routes:
            self._check_cancel(goal_handle)
            try:
                result = Path()
                previous = start
                for target in (*route, stop):
                    stamp = self.get_clock().now().to_msg()
                    target_msg = make_pose_stamped(*target, MAP_FRAME, stamp)
                    goal = ComputePathToPose.Goal(
                        start=make_pose_stamped(*previous, MAP_FRAME, stamp),
                        goal=target_msg, use_start=True)
                    path = self._checked_nav_action(goal_handle, self.plan_client, goal, '밸브 경로 계산').path
                    if path.header.frame_id != MAP_FRAME or not path.poses:
                        raise SpillPathBlocked('빈 경로 또는 map frame 불일치')
                    for item in path.poses:
                        current = pose_to_xy_yaw(item.pose)
                        if not all(map(math.isfinite, current)):
                            raise StepFailed('[ROBOT_ERROR] Nav2 밸브 경로 좌표 오류')
                        self._guard_motion(previous, current)
                        previous = current
                    if math.dist(previous[:2], target[:2]) > 0.05:
                        raise SpillPathBlocked('경유지 도달 불가')
                    self._guard_motion(previous, target)
                    result.header = path.header
                    result.poses.extend(path.poses)
                    result.poses.append(target_msg)
                    previous = target
                self.get_logger().info(f'밸브 접근 경로 선택: 우회 경유점 {len(route)}개')
                return result
            except SpillPathBlocked as error:
                last_error = str(error)
        raise StepFailed(f'[UNREACHABLE] 밸브 우회 경로 없음: {last_error}')

    def _checked_nav_action(self, goal_handle, client, goal, label: str):
        send = client.send_goal_async(goal)
        try:
            handle = self._wait_future(goal_handle, send, self.nav_server_timeout_sec, label)
        except (Canceled, StepFailed):
            def cancel_on_accept(future):
                if future.exception() is None and future.result().accepted:
                    future.result().cancel_goal_async()
            send.add_done_callback(cancel_on_accept)
            raise
        if not handle.accepted:
            raise StepFailed(f'[ROBOT_ERROR] Nav2가 {label} 요청을 거절했습니다')
        future = handle.get_result_async()
        try:
            reply = self._wait_future(goal_handle, future, self.nav_timeout_sec,
                                      label, sim_time=True, guard_motion=client is self.follow_client)
        except (Canceled, StepFailed):
            handle.cancel_goal_async()
            if client is self.follow_client:
                self.cmd_vel_pub.publish(Twist())
            deadline = time.monotonic() + self.valve_stop_timeout_sec
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not future.done() or future.result().status not in (GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED):
                raise NavigationStopUnconfirmed('[ROBOT_ERROR] Nav2 취소 결과 미확인: 재이동 금지')
            raise
        if reply.status != GoalStatus.STATUS_SUCCEEDED or getattr(reply.result, 'error_code', 0):
            error = f'[UNREACHABLE] {label} 실패 (Nav2 상태 {reply.status})'
            if client is self.plan_client:
                raise SpillPathBlocked(error)
            raise StepFailed(error)
        return reply.result

    def _prestop(self, spec) -> Optional[tuple]:
        """
        Nav2 로 갈 자리. 옆에서 잠글 때는 정지점에서 통로 쪽·누출 반대쪽으로 비킨 넓은 자리.

        옆 정지점은 탱크 앞 30 cm 라 Nav2 가 위험 구역(탱크 둘레 0.75 m)에서 조금씩 움직이다 덜 가고,
        25 cm 안이면 도착으로 봐서 누출 위에 서기도 했다 (2026-12-17 Isaac). 남은 길은 _fine_park 가 간다.
        """
        if spec.stop is None or spec.is_top or self.valve_approach != 'side':
            return spec.stop
        x_m, y_m, yaw = spec.stop
        tank_yaw = spec.tank_xyyaw[2]
        aisle = (math.sin(tank_yaw), -math.cos(tank_yaw))          # 탱크 앞면에서 통로 쪽
        return (x_m + self.prestop_aisle_m * aisle[0] - self.prestop_back_m * math.cos(yaw),
                y_m + self.prestop_aisle_m * aisle[1] - self.prestop_back_m * math.sin(yaw), yaw)

    def _fine_park(self, goal_handle, valve_id: str, stop: tuple) -> None:
        """
        Nav2 가 세운 자리를 정지점에 1 cm·1° 안으로 맞춘다 (solvent/arm/fine_park.py).

        못 맞추면 경고만 남기고 이어 간다: 팔 경로 계산이 지금 자리에서 되는지 다시 판단한다.
        """
        if self.fine_park_enabled:
            parked = self._drive_to(goal_handle, valve_id, stop, '정밀 주차')
            if self._guarding_valve and not parked:
                raise StepFailed('[UNREACHABLE] 정밀 주차 오차가 남아 밸브 조작을 중단합니다')

    def _drive_to(self, goal_handle, valve_id: str, stop: tuple, label: str, *, held_q=None) -> bool:
        """cmd_vel 로 짧은 거리를 직접 움직여 stop (x m, y m, yaw rad) 에 맞춘다. 못 맞추면 경고만 남긴다."""
        sim_deadline = self._sim_now() + self.fine_park_timeout_sec
        wall_deadline = time.monotonic() + self.fine_park_timeout_sec * WALL_LIMIT_FACTOR
        log = self.get_logger()
        try:
            if self._guarding_valve:
                start = self._guard_pose()
                self._guard_motion(start, stop)
                self._guard_costmap(start, stop)
            while True:
                self._check_cancel(goal_handle)
                if held_q is not None and self._guarding_valve:
                    measured = self._measured(self.arm_joint_names)
                    if (measured is None or not np.all(np.isfinite(measured))
                            or np.max(np.abs(measured-held_q)) > self.joint_tolerance_rad):
                        raise StepFailed('[VALVE_FAILED] 팔을 편 채 차체 이동 중 관절 자세 변동 또는 피드백 단절')
                if self._guarding_valve:
                    pose = self._guard_pose()
                else:
                    base = self._base_in_map()
                    pose = (base[0, 3], base[1, 3], math.atan2(base[1, 0], base[0, 0]))
                try:
                    vx, vy, wz, done = park_command(pose, stop, self.park_options)
                except ValueError as error:
                    log.warn(f'[valve={valve_id}] {error}')
                    return False
                if done:
                    log.info(f'[valve={valve_id}] {label} 끝')
                    return True
                if self._sim_now() > sim_deadline or time.monotonic() > wall_deadline:
                    error_cm = math.hypot(stop[0] - pose[0], stop[1] - pose[1]) * 100.0
                    error_deg = math.degrees(math.remainder(stop[2] - pose[2], 2 * math.pi))
                    log.warn(f'[valve={valve_id}] {label} {self.fine_park_timeout_sec:.0f} s 안에 못 맞춤 '
                             f'(남은 오차 {error_cm:.1f} cm, {error_deg:+.1f}°)')
                    return False
                if self._guarding_valve:
                    x, y, yaw = pose
                    duration = VALVE_DRIVE_LOOKAHEAD_SEC
                    predicted = (x + duration * (vx * math.cos(yaw) - vy * math.sin(yaw)),
                                 y + duration * (vx * math.sin(yaw) + vy * math.cos(yaw)),
                                 yaw + duration * wz)
                    self._guard_motion(pose, predicted)
                    self._guard_costmap(pose, predicted)
                command = Twist()
                command.linear.x, command.linear.y, command.angular.z = vx, vy, wz
                self.cmd_vel_pub.publish(command)
                time.sleep(0.05)
        finally:
            self.cmd_vel_pub.publish(Twist())     # 멈춤. 끊겨도 ridgeback_drive 가 0.5 s 뒤 스스로 멈춘다

    def _wait_future(self, goal_handle, future, timeout_sec: float, label: str,
                     sim_time: bool = False, guard_motion: bool = False):
        """
        Future 가 끝나기를 기다린다. sim_time 이면 시뮬레이션 시계로 잰다 (Nav2 도 그 시계로 움직인다).

        시뮬레이션이 느리게 돌 때 실제 시간으로 재면 이동이 끝나기 전에 시간 초과가 난다 (2026-12-17, 24% 속도).
        시계가 멈춰도 끝없이 기다리지 않게 실제 시간도 WALL_LIMIT_FACTOR 배까지만 기다린다.
        """
        wall_deadline = time.monotonic() + timeout_sec * (WALL_LIMIT_FACTOR if sim_time else 1.0)
        sim_deadline = self._sim_now() + timeout_sec
        while not future.done():
            self._check_cancel(goal_handle)
            if guard_motion:
                pose = self._guard_pose()
                self._guard_motion(pose, pose)
                odom = self._fresh_base_twist()
                if odom is None:
                    raise StepFailed('[ROBOT_ERROR] 밸브 이동 중 최신 odom 없음')
                v = odom[1]
                x, y, yaw = pose
                dt = 0.5
                predicted = (x + dt*(v.linear.x*math.cos(yaw)-v.linear.y*math.sin(yaw)),
                             y + dt*(v.linear.x*math.sin(yaw)+v.linear.y*math.cos(yaw)),
                             yaw + dt*v.angular.z)
                self._guard_motion(pose, predicted)
            if time.monotonic() > wall_deadline or (sim_time and self._sim_now() > sim_deadline):
                raise StepFailed(f'[TIMEOUT] {label} {timeout_sec:.0f} s 초과')
            time.sleep(0.05)       # 액션 실행 스레드 안 (MultiThreadedExecutor): 다른 콜백은 계속 돈다
        return future.result()

    def _plan(self, goal_handle, spec, start_rad: float, goal_rad: float, *, allow_shift=False):
        base = self._base_in_map()
        current = self._measured(self.arm_joint_names)
        if current is None:
            raise StepFailed(f'[ROBOT_ERROR] 팔 관절 상태가 없거나 끊김 ({ARM_JOINT_STATES_TOPIC})')
        try:
            plan = plan_operate(self.model, spec, base, current, self.home_joints_rad,
                                start_rad, goal_rad, self.valve_options,
                                self._valve_checkpoint(goal_handle),
                                fold_shift_m=self.valve_fold_shift_m if allow_shift else 0.0,
                                shift_clear=self._check_planned_shift if self._guarding_valve else None)
        except ValueError as error:
            raise StepFailed(f'[UNREACHABLE] {error}, {self._stop_error_text(spec, base)}') from error
        self.get_logger().info(f'[valve={spec.valve_id}] 경로 계산 완료 (손 방향 후보 {plan.seed_index})')
        return plan

    def _check_planned_shift(self, start, end):
        def xy_yaw(matrix):
            return matrix[0, 3], matrix[1, 3], math.atan2(matrix[1, 0], matrix[0, 0])
        try:
            self._guard_motion(xy_yaw(start), xy_yaw(end))
            self._guard_costmap(xy_yaw(start), xy_yaw(end))
        except StepFailed as error:
            raise ValueError(str(error)) from error

    @staticmethod
    def _stop_error_text(spec, base: np.ndarray) -> str:
        """정지점에서 얼마나 벗어나 섰는지 (실패 이유를 좁히는 데 쓴다)."""
        if spec.stop is None:
            return '정지점 없음'
        yaw = math.atan2(base[1, 0], base[0, 0]) - spec.stop[2]
        yaw = math.degrees(math.atan2(math.sin(yaw), math.cos(yaw)))
        return (f'정지 오차 x {(base[0, 3] - spec.stop[0]) * 100:+.0f} cm, '
                f'y {(base[1, 3] - spec.stop[1]) * 100:+.0f} cm, {yaw:+.0f}°')

    def _valve_checkpoint(self, goal_handle):
        """경로 계산 중 취소·시간 초과를 확인하는 함수."""
        deadline = time.monotonic() + self.valve_plan_timeout_sec

        def checkpoint() -> None:
            self._check_cancel(goal_handle)
            if time.monotonic() > deadline:
                raise StepFailed(f'[TIMEOUT] 밸브 경로를 {self.valve_plan_timeout_sec:.0f}초 안에 찾지 못함')

        return checkpoint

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
        self._wait_joints(goal_handle)
        # 관절 상태가 끊기면 지금 목표를 그대로 보내며(팔은 그 자리에 선다) 경로 시계를 멈추고, 다시 오면 이어 간다.
        # joint_states_wait_sec 넘게 안 오면 실패. Isaac 이 느릴 때 잠깐 끊기는 것을 실패로 보지 않기 위해서다.
        elapsed, last_sim, lost_since = 0.0, start_sim, None
        while True:
            self._check_cancel(goal_handle)
            now_sim = self._sim_now()
            self._check_base_anchor()
            self._check_turn_progress(now_sim)
            if self._measured(self.arm_joint_names) is None:
                if lost_since is None:
                    lost_since = time.monotonic()
                    self.get_logger().warn(f'관절 상태 끊김 ({ARM_JOINT_STATES_TOPIC}): 그 자리에서 기다림')
                lost_sec = time.monotonic() - lost_since
                if lost_sec > self.joint_states_wait_sec:
                    raise StepFailed(f'[ROBOT_ERROR] 움직이는 중 관절 상태가 {lost_sec:.1f} s 끊김 '
                                     f'({ARM_JOINT_STATES_TOPIC})')
            else:
                if lost_since is not None:
                    paused = time.monotonic() - lost_since
                    wall_limit += paused
                    self.get_logger().info(f'관절 상태 다시 들어옴 ({paused:.1f} s 기다림): 이어서 움직임')
                    lost_since = None
                elapsed += max(0.0, now_sim - last_sim)
            last_sim = now_sim
            self._send(stage.sample(min(elapsed, stage.duration_sec)))
            if elapsed >= stage.duration_sec:
                break
            if lost_since is None and time.monotonic() > wall_limit:
                raise StepFailed('[TIMEOUT] 시뮬레이션 시간이 흐르지 않음 (/clock 확인)')
            time.sleep(period)
        settle_deadline = time.monotonic() + self.settle_timeout_sec
        lost_since = None
        while True:
            self._check_cancel(goal_handle)
            self._check_base_anchor()
            self._check_turn_progress(self._sim_now())
            measured = self._measured(self.arm_joint_names)
            worst = None if measured is None else float(np.abs(measured - stage.end).max())
            if worst is not None and worst < self.joint_tolerance_rad:
                return
            if measured is None:          # 끊긴 동안은 도착 시간을 세지 않는다 (위와 같은 이유)
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since > self.joint_states_wait_sec:
                    raise StepFailed(f'[ROBOT_ERROR] 도착 확인 중 관절 상태가 끊김 ({ARM_JOINT_STATES_TOPIC})')
            elif lost_since is not None:
                settle_deadline += time.monotonic() - lost_since
                lost_since = None
            if lost_since is None and time.monotonic() > settle_deadline:
                error = '?' if worst is None else f'{math.degrees(worst):.1f}°'
                raise ArmNotArrived(f'[TIMEOUT] 팔이 목표 자세에 도착하지 못함 (최대 오차 {error})')
            time.sleep(period)

    def _check_turn_progress(self, now_sim):
        monitor = self._turn_monitor
        if monitor is None:
            return
        valve_id, target, best, since = monitor
        with self._lock:
            item = self._valve_angles.get(valve_id)
        if item is not None and time.monotonic() - item[1] <= self.valve_feedback_timeout_sec:
            if math.isfinite(item[0]):
                error = abs(item[0] - target)
                if error <= math.radians(self.valve_closed_tolerance_deg):
                    monitor[2:] = [error, now_sim]
                    return
                if best is None or error < best - math.radians(2):
                    monitor[2:] = [error, now_sim]
                    return
        # Do not demand exact tracking of every waypoint; tolerate normal physical lag.
        if now_sim - since > 3.0:
            raise StepFailed('[VALVE_FAILED] 회전 중 밸브 각도 진행 없음 또는 피드백 단절')

    def _wait_joints(self, goal_handle) -> None:
        """
        움직이기 전에 새 관절 상태를 기다린다 (joint_states_wait_sec 까지).

        경로 계산·차체 이동 직후나 Isaac 이 잠깐 멈췄을 때 마지막 값이 조금 오래됐을 뿐인데 바로 실패하지 않게 한다
        (2026-12-17, 24% 속도에서 '움직이는 중 관절 상태가 끊김'). 움직이는 도중의 끊김 판정은 그대로 둔다.
        """
        deadline = time.monotonic() + self.joint_states_wait_sec
        while self._measured(self.arm_joint_names) is None:
            self._check_cancel(goal_handle)
            if time.monotonic() > deadline:
                raise StepFailed(f'[ROBOT_ERROR] 관절 상태가 {self.joint_states_wait_sec:.1f} s 동안 안 옴 '
                                 f'({ARM_JOINT_STATES_TOPIC})')
            time.sleep(0.02)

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
        self.cmd_vel_pub.publish(Twist())
        self.get_logger().info('종료: 팔을 지금 자세에 세움')


def main(args=None) -> int:
    """노드를 MultiThreadedExecutor 로 실행한다 (액션 실행 중에도 관절 상태·TF 콜백이 돈다)."""
    return run_node(AmrControlNode, args=args, executor=MultiThreadedExecutor)


if __name__ == '__main__':
    raise SystemExit(main())
