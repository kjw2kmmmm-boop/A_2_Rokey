"""
자주 쓰는 ROS 메시지를 만들고 읽는 헬퍼. 노드가 아니다 (AGENTS.md 5번).

  - PoseStamped ↔ (x, y, yaw): Nav2 목표, 로봇 위치 토픽
  - std_msgs/String JSON: 누출 알림·탱크 상태처럼 프론트엔드와 주고받는 JSON 문자열 토픽
  - 파라미터 값 검증: 속도·타임아웃처럼 양수여야 하는 값
"""
import json
import math
from typing import Optional

from geometry_msgs.msg import Pose, PoseStamped
from solvent.common.geometry import quaternion_to_yaw, yaw_to_quaternion
from std_msgs.msg import String


def make_pose_stamped(x_m: float, y_m: float, yaw_rad: float, frame_id: str,
                      stamp=None) -> PoseStamped:
    """
    평면 위치·방향으로 PoseStamped 를 만든다 (z = 0).

    frame_id: 좌표 기준 프레임 (보통 common.constants.MAP_FRAME)
    stamp: builtin_interfaces/Time. 노드에서 self.get_clock().now().to_msg() 를 넘긴다
           (None 이면 0 = '최신 TF')
    """
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    if stamp is not None:
        msg.header.stamp = stamp
    msg.pose.position.x = float(x_m)
    msg.pose.position.y = float(y_m)
    qx, qy, qz, qw = yaw_to_quaternion(float(yaw_rad))
    msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
    msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
    return msg


def pose_to_xy_yaw(pose: Pose) -> tuple:
    """
    Pose → (x m, y m, yaw rad).

    PoseStamped 는 msg.pose, Odometry 는 msg.pose.pose 를 넘긴다.
    """
    q = pose.orientation
    return pose.position.x, pose.position.y, quaternion_to_yaw(q.x, q.y, q.z, q.w)


def to_json_string(data: dict) -> String:
    """JSON 문자열 메시지(std_msgs/String)를 만든다. 한글이 그대로 보이게 ensure_ascii=False."""
    return String(data=json.dumps(data, ensure_ascii=False))


def parse_json_string(msg: String) -> Optional[dict]:
    """std_msgs/String (JSON) → dict. 깨졌거나 dict 가 아니면 None (호출한 쪽에서 warn 로그를 남긴다)."""
    try:
        data = json.loads(msg.data)
    except (json.JSONDecodeError, TypeError):
        return None
    return data if isinstance(data, dict) else None


def require_positive(name: str, value: float) -> float:
    """
    속도·타임아웃·주기처럼 0 보다 크고 유한해야 하는 파라미터를 검사한다.

    잘못되면 ValueError (노드를 시작하지 않는 쪽이 안전하다). 반환: float 로 바꾼 값.
    """
    number = float(value)
    if not (math.isfinite(number) and number > 0.0):
        raise ValueError(f'파라미터 {name} 는 0 보다 큰 유한한 값이어야 합니다: {value}')
    return number
