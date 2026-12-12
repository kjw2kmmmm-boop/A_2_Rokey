// 좌표·각도 계산. ROS 쪽 src/solvent/solvent/common/geometry.py 와 같은 식이다 (단위: m, rad).

/**
 * 쿼터니언 {x, y, z, w} (ROS geometry_msgs 순서) → z 축 회전각 yaw (rad).
 * @param {{x:number, y:number, z:number, w:number}} q
 * @returns {number}
 */
export function yawFromQuaternion(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

/**
 * z 축 회전각 yaw (rad) → 쿼터니언 {x, y, z, w}. 평면 이동 로봇의 목표 자세용.
 * @param {number} yaw
 */
export function quaternionFromYaw(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

/** 라디안 → 도 (반올림하지 않음) */
export function radToDeg(rad) {
  return (rad * 180) / Math.PI;
}
