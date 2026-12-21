"""
Isaac 대신 쓰는 가짜 로봇: 명령대로 움직이는 팔, 실제로 물었을 때만 도는 손잡이, 손목 카메라 영상 (ROS 노드).

test_valve_node.py 와 isaac_sim/tetete/valve_test.py --fake 가 같이 쓴다.
"""
import math
from pathlib import Path
import time

from geometry_msgs.msg import TransformStamped, Twist
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from solvent.arm.m0609_kinematics import ArmModel, axis_angle_matrix, make_pose, rotation_vector
from solvent.arm.valve_operate_plan import tank_id_of
from solvent_interfaces.msg import TankState
from tf2_ros import TransformBroadcaster
from valve_scene import HEIGHT_PX, INTRINSICS, render, WIDTH_PX
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CLOSED_RAD = 1.18
HOLDING_RAD = 1.07                  # 13 mm 손잡이를 물었을 때 손가락 각도 (메시로 잰 값)
BASE_HEIGHT_M = 0.026


def robot_pose(x_m: float, y_m: float, yaw_deg: float) -> np.ndarray:
    """로봇 자리 → map → base_link 4x4."""
    pose = np.eye(4)
    pose[:3, :3] = axis_angle_matrix((0, 0, 1), math.radians(yaw_deg))
    pose[:3, 3] = (x_m, y_m, BASE_HEIGHT_M)
    return pose


class FakeRobot(Node):
    """명령대로 바로 움직이는 팔, 물었을 때만 도는 손잡이, 손목 카메라."""

    def __init__(self, spec, base: np.ndarray, start_rad: float) -> None:
        """spec: 탱크가 실제로 있는 자리의 OperateSpec, base: map → base_link 4x4, start_rad: 밸브 시작 각도."""
        super().__init__('fake_valve_robot')
        params = yaml.safe_load((CONFIG / 'amr_control.yaml').read_text(encoding='utf-8'))
        params = params['amr_control_node']['ros__parameters']
        self.spec, self.base, self.angle = spec, base, start_rad
        self.back_off = spec.grip_back_off_m
        self.names = params['arm_joint_names']
        self.q, self.finger, self.held, self.camera_on = np.array(params['home_joints_rad']), 0.0, False, True
        self.place = ''                  # 탱크 자리. 비우면 알리지 않는다
        self.mute_after, self.mute_sec = 0, 0.0   # 팔 명령을 이만큼 받은 뒤 관절 상태를 mute_sec 동안 안 보낸다
        self._commands, self._mute_until = 0, 0.0
        # 손잡이를 놓은 뒤 차체를 처음 움직이면 팔이 걸려 안 움직이다가, 이 횟수째 움직이면 풀린다 (0 이면 안 걸림)
        self.stuck_until_drives, self._released, self._stuck, self._drives, self._driving = 0, False, False, 0, False
        # True 면 /cmd_vel 대로 차체를 옮긴다 (정밀 주차·다시 주차 시험). 기본은 예전처럼 차체가 서 있다
        self.drive_base, self._last_drive = False, None
        # 이 각도(rad)보다 더 돌리려 하면 레버가 막혀 쥔 팔도 멈춘다 (Isaac 에서 0° 에 닿은 레버). None 이면 안 막힘
        self.lever_stop_rad = None
        self.tank_pub = self.create_publisher(TankState, '/facility/tank_state', 10)
        self.arm = ArmModel(make_pose(params['arm_mount_xyz_m']), tcp_offset_m=params['tcp_offset_m'])
        self.camera = ArmModel(make_pose(params['arm_mount_xyz_m']))
        self.camera.tcp = make_pose([-0.0115, 0.045, 0.0526], [0.0, 0.0, 0.0, 1.0])
        self.joint_pub = self.create_publisher(JointState, '/m0609/joint_states', 10)
        self.valve_pub = self.create_publisher(JointState, '/valve_states', 10)
        self.rgb_pub = self.create_publisher(Image, '/rgb', 10)
        self.depth_pub = self.create_publisher(Image, '/depth', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera_info', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointState, '/m0609/joint_command', self._on_command, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_timer(0.02, self._publish)
        self.create_timer(0.3, self._publish_image)

    def _grip(self, q=None) -> np.ndarray:
        tcp = self.base @ self.arm.fk(self.q if q is None else q)
        return tcp[:3, 3] + tcp[:3, 2] * self.back_off

    def _lever_angle(self, q) -> float:
        start, now = self._grip_at(0.0) - self.spec.pivot_m, self._grip(q) - self.spec.pivot_m
        return math.atan2(np.cross(start, now) @ self.spec.axis, start @ now)

    def _grip_at(self, angle: float) -> np.ndarray:
        return self.spec.pivot_m + axis_angle_matrix(self.spec.axis, angle) @ (self.spec.grip_m - self.spec.pivot_m)

    def _on_cmd_vel(self, msg: Twist) -> None:
        moving = any(abs(v) > 1e-9 for v in (msg.linear.x, msg.linear.y, msg.angular.z))
        if self.drive_base:
            self._move_base(msg)
        if moving and not self._driving and self._released:
            self._drives += 1
            self._stuck = self._drives < self.stuck_until_drives
        self._driving = moving

    def _move_base(self, msg: Twist) -> None:
        """지난 명령부터 지금까지 받은 속도(차체 기준 m/s, rad/s)로 차체를 옮긴다. 0.2 s 넘게 끊겼으면 그 사이는 뺀다."""
        now = time.monotonic()
        dt = 0.0 if self._last_drive is None else min(now - self._last_drive, 0.2)
        self._last_drive = now
        yaw = math.atan2(self.base[1, 0], self.base[0, 0])
        moved = self.base.copy()
        moved[0, 3] += (msg.linear.x * math.cos(yaw) - msg.linear.y * math.sin(yaw)) * dt
        moved[1, 3] += (msg.linear.x * math.sin(yaw) + msg.linear.y * math.cos(yaw)) * dt
        moved[:3, :3] = axis_angle_matrix((0.0, 0.0, 1.0), yaw + msg.angular.z * dt)
        self.base = moved

    def _on_command(self, msg: JointState) -> None:
        joints = dict(zip(msg.name, msg.position))
        wanted = np.array([joints[name] for name in self.names])
        blocked = (self.held and self.lever_stop_rad is not None
                   and self._lever_angle(wanted) < self.lever_stop_rad)
        if not (self._stuck or blocked):
            self.q = wanted
        self._commands += 1
        if self.mute_after and self._commands == self.mute_after:
            self._mute_until = time.monotonic() + self.mute_sec
        if 'finger_joint' in joints:
            closing = joints['finger_joint'] > 0.5
            if closing and not self.held:
                self.held = np.linalg.norm(self._grip() - self._grip_at(self.angle)) < 0.02
            elif not closing:
                if self.held and self.stuck_until_drives:
                    self._released = True
                self.held = False
            self.finger = (HOLDING_RAD if self.held else CLOSED_RAD) if closing else 0.0
        if self.held:
            self.angle = min(max(self._lever_angle(self.q), 0.0), self.spec.open_angle_rad)

    def _publish(self) -> None:
        if time.monotonic() < self._mute_until:
            return                       # Isaac 이 잠깐 멈춘 것처럼
        stamp = self.get_clock().now().to_msg()
        for publisher, names, values in (
                (self.joint_pub, [*self.names, 'finger_joint'], [*self.q, self.finger]),
                (self.valve_pub, [self.spec.valve_id], [self.angle])):
            msg = JointState(name=names, position=[float(v) for v in values])
            msg.header.stamp = stamp
            publisher.publish(msg)
        if self.place:
            self.tank_pub.publish(TankState(tank_id=tank_id_of(self.spec.valve_id), location=self.place))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'map', 'base_link'
        position, rotation = tf.transform.translation, tf.transform.rotation
        position.x, position.y, position.z = (float(v) for v in self.base[:3, 3])
        yaw = rotation_vector(self.base[:3, :3])[2]
        rotation.z, rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tf)

    def _publish_image(self) -> None:
        if not self.camera_on or not self.rgb_pub.get_subscription_count():
            return
        stamp = self.get_clock().now().to_msg()
        rgb, depth_m = render(self.spec, self.angle, self.base @ self.camera.fk(self.q))
        for publisher, data, encoding, step in ((self.rgb_pub, rgb, 'rgb8', 3), (self.depth_pub, depth_m, '32FC1', 4)):
            msg = Image(width=WIDTH_PX, height=HEIGHT_PX, encoding=encoding, step=WIDTH_PX * step, data=data.tobytes())
            msg.header.stamp = stamp
            publisher.publish(msg)
        info = CameraInfo(width=WIDTH_PX, height=HEIGHT_PX, k=INTRINSICS.ravel().tolist())
        info.header.stamp = stamp
        self.info_pub.publish(info)
