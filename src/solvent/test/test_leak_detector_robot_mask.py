"""실제 설정(leak_detector.yaml)으로 감지 노드를 돌려 로봇이 누출로 잡히지 않는지 본다 (합성 영상)."""
from pathlib import Path

import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest
import rclpy
from solvent.vision.leak_color_detector import project_points, STATE_LEAK, STATE_WARMING
from solvent.vision.leak_detector_node import LeakDetectorNode

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'leak_detector.yaml'
FRAME_SEC = 0.5
WIDTH, HEIGHT = 640, 360
START, WORK = (1.0, 6.0), (4.8, 4.2)


def _box(image, calibration, x, y, half, height, color) -> None:
    corners = np.array([[x + dx, y + dy, z] for dx in (-half, half) for dy in (-half, half)
                        for z in (0.0, height)])
    pixels = project_points(corners, WIDTH, HEIGHT, **calibration)
    pixels = pixels[~np.isnan(pixels).any(axis=1)]
    if len(pixels) >= 3:
        hull = cv2.convexHull(np.clip(pixels, -6000, 6000).astype(np.int32))
        cv2.fillConvexPoly(image, hull, color)


class _Scene:
    """노드에 시계·영상·로봇 위치를 직접 넣는다."""

    def __init__(self, node):
        self.node, self.time = node, 100.0
        node._now = lambda: self.time

    def step(self, robot, arm=(0.0, 0.0), leak=None, send_pose=True, count=1) -> set:
        """Count 장을 넣고 누출로 확정한 카메라 이름을 돌려준다."""
        leaking = set()
        for _ in range(count):
            self.time += FRAME_SEC
            if send_pose:
                pose = PoseStamped()
                pose.pose.position.x, pose.pose.position.y = robot
                self.node._on_robot_pose('master', pose)
            for channel in self.node.channels.values():
                image = np.full((HEIGHT, WIDTH, 3), (150, 152, 155), np.uint8)
                if leak is not None:
                    _box(image, channel.calibration, *leak, 0.2, 0.0, (10, 30, 20))
                _box(image, channel.calibration, *robot, 0.45, 0.4, (60, 60, 60))
                _box(image, channel.calibration, robot[0] + arm[0], robot[1] + arm[1],
                     0.12, 1.5, (245, 245, 245))
                message = self.node.bridge.cv2_to_imgmsg(image, 'bgr8')
                message.header.stamp.sec = int(self.time)
                message.header.stamp.nanosec = int(self.time % 1.0 * 1e9)
                channel.latest, channel.latest_received_sec = message, self.time
            self.node._process()
            leaking |= {c.camera_id for c in self.node.channels.values() if c.state == STATE_LEAK}
        return leaking


@pytest.fixture(params=[True, False], ids=['mask_on', 'mask_off'])
def scene(request):
    """가리기를 켠 노드와 끈 노드."""
    rclpy.init(args=['--ros-args', '--params-file', str(CONFIG),
                     '-p', f'robot_mask.enabled:={str(request.param).lower()}'])
    node = LeakDetectorNode()
    node.timer.cancel()
    if not request.param:
        node._on_robot_pose = lambda *_: None
    yield _Scene(node), request.param
    node.destroy_node()
    rclpy.try_shutdown()


def test_moving_arm_is_not_a_leak_only_when_masked(scene):
    """팔이 움직여도 누출이 아니다. 가리기를 끄면 잡힌다 (2026-12-13 에 실제로 난 오탐)."""
    world, masked = scene
    assert not world.step(START, count=8)
    assert bool(world.step(START, arm=(0.8, -0.2), count=14)) is not masked


def test_start_position_leak_and_departure(scene):
    """기다렸다가 기준 화면을 만들고, 진짜 누출은 잡고, 로봇이 떠난 자리는 누출로 보지 않는다."""
    world, masked = scene
    if not masked:
        pytest.skip('가리기를 켠 경우만 본다')
    world.step(START, send_pose=False, count=10)
    assert all(c.state == STATE_WARMING for c in world.node.channels.values())
    assert not world.step(START, count=8)
    assert world.step(START, leak=(4.8, 5.0), count=14)
    world.step(WORK, leak=(4.8, 5.0), count=20)          # 로봇이 누출 앞에 있다
    # 로봇 마스크(반경 1.2 m)가 누출 자리를 가리고 있는 동안에는 경보를 유지한다
    assert world.step(WORK, count=20)
    # 로봇이 떠난 뒤 confirmed_clear_sec(5 s) 이상 깨끗한 바닥을 확인하면 경보가 해제된다
    world.step(START, count=14)
    assert not world.step(START, count=10)               # 떠난 시작 자리도, 닦은 자리도 누출이 아니다


def test_starts_without_pose_after_timeout(scene):
    """위치가 끝내 안 와도 감시는 시작한다."""
    world, masked = scene
    if not masked:
        pytest.skip('가리기를 켠 경우만 본다')
    world.step(START, send_pose=False, count=80)
    assert world.step(START, leak=(4.8, 5.0), send_pose=False, count=14)


def test_lift_mask_center_moves_forward_along_forks():
    """지게차 가림 원 중심은 몸통 위치에서 포크 쪽(몸통 -X)으로 forward_offset_m 만큼 옮겨진다."""
    rclpy.init(args=['--ros-args', '--params-file', str(CONFIG),
                     '-p', "robot_mask.robot_ids:=['master','lift']",
                     '-p', 'robot_mask.lift.radius_m:=2.0',
                     '-p', 'robot_mask.lift.forward_offset_m:=0.6',
                     '-p', 'robot_mask.lift.forward_yaw_offset_rad:=3.141592653589793'])
    node = LeakDetectorNode()
    try:
        node.timer.cancel()
        msg = PoseStamped()
        msg.pose.position.x, msg.pose.position.y, msg.pose.orientation.w = 2.4, 3.5, 1.0
        node._on_robot_pose('lift', msg)
        x, y = node.robots['lift']['pose']
        assert x == pytest.approx(1.8) and y == pytest.approx(3.5)
        node._on_robot_pose('master', msg)              # 기본 0: 위치 그대로
        assert node.robots['master']['pose'] == pytest.approx((2.4, 3.5))
        # S_2 앞 누출 자리 (4.6, 2.7) 은 가림 원 밖이다 (예전 원점 중심 2.4 m 에서는 안쪽)
        assert ((4.6 - x) ** 2 + (2.7 - y) ** 2) ** 0.5 > 2.0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_mask_without_start_wait_does_not_delay_monitoring():
    """wait_at_start false 인 가림(시연 배관)은 첫 위치가 없어도 감시 시작을 늦추지 않는다."""
    rclpy.init(args=['--ros-args', '--params-file', str(CONFIG),
                     '-p', "robot_mask.robot_ids:=['master','pipe_a']",
                     '-p', 'robot_mask.startup_wait_sec:=30.0',
                     '-p', 'robot_mask.pipe_a.wait_at_start:=false'])
    node = LeakDetectorNode()
    try:
        node.timer.cancel()
        assert node._waiting_for_robot_pose(10.0)        # master 는 아직 기다린다
        msg = PoseStamped()
        msg.pose.orientation.w = 1.0
        node._on_robot_pose('master', msg)
        assert not node._waiting_for_robot_pose(10.5)    # pipe_a 위치가 없어도 시작
        assert [b[:2] for b in node._robot_boxes(10.5)] == [(0.0, 0.0)]   # 안 보낸 배관은 가리지 않는다
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
