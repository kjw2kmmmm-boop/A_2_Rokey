"""solvent.common (geometry, watchdog, ros_msgs) 테스트."""
import math

import numpy as np
import pytest
from solvent.common.geometry import (
    angle_difference, clamp, distance_2d, heading_to, limit_norm_2d, normalize_angle,
    quaternion_to_yaw, quaternion_wxyz_to_matrix, rotate_2d, yaw_to_quaternion,
)
from solvent.common.watchdog import FreshnessWatch


@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0), (math.pi / 2, math.pi / 2),
    (3 * math.pi / 2, -math.pi / 2), (-5 * math.pi / 2, -math.pi / 2),
])
def test_normalize_angle(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected)


def test_angle_difference_takes_short_way():
    # 170° 에서 -170° 로: 반시계 20°
    diff = angle_difference(math.radians(-170), math.radians(170))
    assert diff == pytest.approx(math.radians(20))


@pytest.mark.parametrize('yaw', [0.0, 0.7, -2.5, math.pi - 1e-6])
def test_yaw_quaternion_round_trip(yaw):
    x, y, z, w = yaw_to_quaternion(yaw)
    assert (x, y) == (0.0, 0.0)
    assert quaternion_to_yaw(x, y, z, w) == pytest.approx(yaw)


def test_quaternion_matrix_matches_yaw():
    yaw = 0.9
    x, y, z, w = yaw_to_quaternion(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    expected = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    assert np.allclose(quaternion_wxyz_to_matrix((w, x, y, z)), expected)


def test_distance_and_heading():
    assert distance_2d(1.0, 1.0, 4.0, 5.0) == pytest.approx(5.0)
    assert heading_to(0.0, 0.0, 0.0, 2.0) == pytest.approx(math.pi / 2)


def test_rotate_2d_robot_to_world():
    # 로봇이 왼쪽(+90°)을 보고 있을 때 로봇 앞 1 m/s → 월드 +y 1 m/s
    vx, vy = rotate_2d(1.0, 0.0, math.pi / 2)
    assert (vx, vy) == pytest.approx((0.0, 1.0))


def test_limits():
    assert clamp(5.0, -1.0, 1.0) == 1.0
    assert limit_norm_2d(3.0, 4.0, 1.0) == pytest.approx((0.6, 0.8))
    assert limit_norm_2d(0.3, 0.4, 1.0) == (0.3, 0.4)
    assert limit_norm_2d(0.0, 0.0, 1.0) == (0.0, 0.0)


def test_freshness_watch():
    watch = FreshnessWatch(timeout_sec=0.5)
    assert not watch.is_fresh(10.0)              # 한 번도 안 받음 → 끊김
    watch.mark(10.0)
    assert watch.is_fresh(10.5)
    assert not watch.is_fresh(10.51)
    assert not watch.is_fresh(9.0)               # 시계가 거꾸로 감 (시뮬레이션 리셋) → 끊김
    assert watch.age_sec(10.2) == pytest.approx(0.2)
    watch.reset()
    assert not watch.ever_received


def test_freshness_watch_rejects_bad_timeout():
    with pytest.raises(ValueError):
        FreshnessWatch(timeout_sec=0.0)


def test_ros_msgs_round_trip():
    ros_msgs = pytest.importorskip('solvent.common.ros_msgs')   # ROS 환경(geometry_msgs)에서만
    msg = ros_msgs.make_pose_stamped(1.5, -2.0, 0.8, 'map')
    assert msg.header.frame_id == 'map'
    assert ros_msgs.pose_to_xy_yaw(msg.pose) == pytest.approx((1.5, -2.0, 0.8))
    data = {'stage': 'detected', 'zone': '구역A', 'x': 1.0}
    assert ros_msgs.parse_json_string(ros_msgs.to_json_string(data)) == data
    assert ros_msgs.parse_json_string(ros_msgs.String(data='깨진 json')) is None
    assert ros_msgs.parse_json_string(ros_msgs.String(data='[1, 2]')) is None
    assert ros_msgs.require_positive('max_speed_mps', '0.5') == 0.5
    for bad in (0, -1, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            ros_msgs.require_positive('max_speed_mps', bad)
