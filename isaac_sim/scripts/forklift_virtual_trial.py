"""Isaac 없이 적재 후진·좌우 회전·CCTV 복귀를 재생하고 JSONL 증거를 남긴다."""

import argparse
from collections import deque
from hashlib import sha256
import json
from math import cos, radians, sin
from pathlib import Path

import numpy as np

from solvent.vision.forklift_loaded_exit import ExitObservation, LoadedExitCheck
from solvent.vision.forklift_recovery import (
    angle_delta, Bounds, plan_recovery, Pose, pose_clear, PoseFix, RecoveryApproval, RecoveryCheck,
    RecoveryObservation, VehicleEnvelope,
)
from solvent.vision.forklift_turn_check import TurnFrame, TurnObservation

_DT_SEC = .05
_FLOOR = Bounds(-2., -2., 4., 2.)
_VEHICLE = VehicleEnvelope(.55, .50, .31, .55, .12)
_LOADED = VehicleEnvelope(.72, .50, .50, .30, .12)


def _camera(pose: Pose, line: Pose, t: float, camera: str, *, obscured: bool = False):
    """가상 카메라 좌표에서 바닥 점선의 투영과 가림을 근사한다."""
    rgb = np.full((120, 160, 3), 89, dtype=np.uint8)
    if not obscured:
        dx, dy = pose.x - line.x, pose.y - line.y
        lateral = -dx * sin(line.heading) + dy * cos(line.heading)
        relative_heading = angle_delta(pose.heading, line.heading)
        for row in range(120):
            if row % 15 >= 10:
                continue
            center = round(79.5 - 33. * lateral - (row - 58) * relative_heading * .9)
            if 4 <= center < 156:
                rgb[row, center-4:center+4] = (242, 171, 15)
    return TurnFrame(camera, round(t / _DT_SEC), t, rgb)


def _write(output, name, t, pose, frame, decision, status, reason, **observations):
    output.write(json.dumps(dict(
        scenario=name, time_sec=t, pose=vars(pose), camera=frame.camera_id,
        image_sequence=frame.sequence, image_stamp_sec=frame.stamp_sec,
        rgb_sha256=sha256(frame.rgb.tobytes()).hexdigest(),
        command=vars(decision), state=status, reason=reason, **observations
    ), sort_keys=True) + '\n')


def _drive(pose, speed, yaw_rate):
    angle = pose.heading + yaw_rate * _DT_SEC
    if yaw_rate and speed:
        radius = speed / yaw_rate
        return Pose(pose.x + radius * (sin(angle) - sin(pose.heading)),
                    pose.y + radius * (cos(pose.heading) - cos(angle)), angle)
    return Pose(pose.x + speed * cos(angle) * _DT_SEC,
                pose.y + speed * sin(angle) * _DT_SEC, angle)


def _swept_clear(pose, target, direction, obstacles):
    side = 1 if direction == 'left' else -1
    remaining = max(0., side * angle_delta(target.heading, pose.heading))
    radius = side * _LOADED.turn_radius_m
    for offset in np.linspace(0., remaining, 25):
        yaw = pose.heading + side * offset
        sample = Pose(pose.x + radius * (sin(yaw) - sin(pose.heading)),
                      pose.y + radius * (cos(pose.heading) - cos(yaw)), yaw)
        if not pose_clear(sample, _LOADED, _FLOOR, obstacles):
            return False
    return True


def _exit_trial(output, direction, *, fault=None):
    pose = Pose(0., 0., 0.)
    turn_radius_m = .30
    side = 1 if direction == 'left' else -1
    target = Pose(-.5 + turn_radius_m, side * turn_radius_m, side * radians(90))
    check = LoadedExitCheck(anchor=pose, distance_m=.5, tank_id='N_2', direction=direction,
                            camera_id='rear', started_sec=0., target_route=target,
                            cctv_id='SW', cctv_coverage=_FLOOR,
                            frame_id='warehouse', robot_id='lift',
                            turn_reference_radius_m=turn_radius_m)
    speed = yaw_rate = 0.
    wheel_pose = pose
    history = deque(maxlen=3)
    for index in range(-3, 0):
        history.append(_cctv_fix(pose, index, 0.))
    for index in range(800):
        t = index * _DT_SEC
        slip = .04 if fault == 'slip' and pose.x < -.18 else 0.
        obstacles = ()
        if fault in ('blocked', 'combined') and abs(pose.heading) > .35:
            center_y = side * min(.85, .40 + abs(pose.heading) * .5)
            obstacles = (Bounds(-.42, center_y - .1, -.22, center_y + .1),)
        clear = _swept_clear(pose, target, direction, obstacles)
        # 후진으로 차체가 차지할 근거리 공간도 따로 확인한다.
        rear = pose_clear(Pose(pose.x - .25, pose.y, pose.heading), _LOADED, _FLOOR, obstacles)
        frame = _camera(pose, target, t, 'rear', obscured=frame_hidden(pose, target))
        if fault == 'reused_footage':
            frame = _camera(target, target, t, 'rear')
        if fault != 'cctv_frozen' or t < 1.0:
            history.append(_cctv_fix(pose, index, t))
        imu_source = wheel_pose if fault == 'ghost_turn' else pose
        imu_yaw = imu_source.heading + .0015 * sin(t * 1.3)
        if fault == 'combined' and abs(pose.heading) > .30:
            imu_yaw += radians(4.)
        odom_source = wheel_pose if fault in ('wheel_slip', 'ghost_turn') else pose
        odom = Pose(odom_source.x + .001 * sin(t), odom_source.y + .001 * cos(t),
                    odom_source.heading + .001 * cos(t * .8))
        turn = TurnObservation(t, imu_yaw, speed == yaw_rate == 0., clear,
                               t, t, t, 'N_2', not slip, frame)
        cctv = tuple(history)
        decision = check.step(ExitObservation(odom, t, turn, slip, 0., rear, t, cctv), t)
        _write(output, f'exit-{direction}-{fault or "normal"}', t, pose, frame, decision,
               check.status, check.reason, swept_area_clear=clear, load_shift_m=slip,
               odom=vars(odom), odom_stamp_sec=t, imu_yaw_rad=imu_yaw, imu_stamp_sec=t,
               stopped_stamp_sec=t, clear_stamp_sec=t, load_stamp_sec=t,
               obstacles=[vars(box) for box in obstacles],
               cctv_pose=vars(cctv[-1].pose), cctv_stamp_sec=cctv[-1].stamp_sec,
               cctv_sequence=cctv[-1].sequence)
        if check.status in ('complete', 'failed'):
            return check.status
        speed, yaw_rate = decision.linear_mps, decision.yaw_radps
        wheel_pose = _drive(wheel_pose, speed, yaw_rate)
        true_speed = speed * .25 if fault == 'wheel_slip' else speed
        if fault != 'ghost_turn' or yaw_rate == 0.:
            pose = _drive(pose, true_speed, yaw_rate)
        if fault in ('lateral_drift', 'slow_drift') and yaw_rate:
            drift = .02 if fault == 'lateral_drift' else .0006
            pose = Pose(pose.x, pose.y + drift, pose.heading)
    return 'timeout'


def frame_hidden(pose: Pose, target: Pose) -> bool:
    """가상 카메라 시야가 목표 통로 방향에서 너무 벗어났는지 확인한다."""
    return abs(angle_delta(pose.heading, target.heading)) > radians(15)


def _fixes(pose, t, *, expired=False):
    stamp = t - .5 if expired else t
    return tuple(PoseFix(Pose(pose.x + .004, pose.y, pose.heading), stamp - i * _DT_SEC,
                         'warehouse', 'SW', 'lift', round(stamp / _DT_SEC) - i, .95)
                 for i in (2, 1, 0))


def _cctv_fix(pose, index, t):
    stamp = (index * _DT_SEC if index < 0 else t) - .02
    observed = Pose(pose.x + .003 * sin(index * .27),
                    pose.y + .004 * cos(index * .33), pose.heading + .003 * sin(index * .21))
    return PoseFix(observed, stamp, 'warehouse', 'SW', 'lift', index, .94)


def _recovery_trial(output, offset, *, fault=None):
    pose = Pose(0., offset, 0.)
    target = Pose(2.4, 0., 0.)
    odom = PoseFix(pose, 1., 'warehouse', 'odom', 'lift', 20, .95)
    initial = _fixes(pose, 1.)
    plan = plan_recovery(initial, odom, target, robot_id='lift', camera_id='SW',
                         frame_id='warehouse', now_sec=1., floor=_FLOOR, coverage=_FLOOR,
                         obstacles=(), obstacle_stamp_sec=1., vehicle=_VEHICLE)
    if plan is None:
        return 'no_plan'
    check = RecoveryCheck(plan, line_camera_id='front', vehicle=_VEHICLE, floor=_FLOOR)
    speed = 0.
    for index in range(900):
        t = 1. + index * _DT_SEC
        fixes = _fixes(pose, t, expired=fault == 'stale_cctv' and index > 20)
        odom = PoseFix(pose, t, 'warehouse', 'odom', 'lift', round(t / _DT_SEC), .95)
        frame = _camera(pose, target, t, 'front')
        obstacles = ((Bounds(.65, -.15, .80, .15),)
                     if fault == 'obstacle' and index > 20 else ())
        sample = RecoveryObservation(odom, fixes, speed == 0., t, True, t, frame)
        approval = (RecoveryApproval(plan.plan_id, t, plan.pose_stamp_sec, 'simulation-operator')
                    if index == 1 else None)
        decision = check.step(sample, t, obstacles, approval=approval)
        _write(output, f'cctv-{offset}-{fault or "normal"}', t, pose, frame, decision,
               check.status, check.reason, cctv_stamp_sec=fixes[-1].stamp_sec,
               obstacle_entered=bool(obstacles))
        if check.status in ('complete', 'failed'):
            return check.status
        speed = decision.speed_mps
        pose = _drive(pose, speed, speed * decision.curvature)
    return 'timeout'


def main() -> int:
    """가상 가정과 증거 범위를 표시하고 시나리오별 통과 여부를 반환한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, required=True)
    args = parser.parse_args()
    with args.trace.open('w', encoding='utf-8') as output:
        output.write(json.dumps({'evidence': 'synthetic_kinematic_replay',
                                 'isaac_or_hardware': False, 'dt_sec': _DT_SEC}) + '\n')
        results = {
            'loaded_left': _exit_trial(output, 'left'),
            'loaded_right': _exit_trial(output, 'right'),
            'slip': _exit_trial(output, 'right', fault='slip'),
            'lateral_drift': _exit_trial(output, 'right', fault='lateral_drift'),
            'slow_drift': _exit_trial(output, 'left', fault='slow_drift'),
            'reused_footage': _exit_trial(output, 'left', fault='reused_footage'),
            'wheel_slip': _exit_trial(output, 'right', fault='wheel_slip'),
            'odom_and_imu_ghost_turn': _exit_trial(output, 'left', fault='ghost_turn'),
            'cctv_frozen': _exit_trial(output, 'right', fault='cctv_frozen'),
            'combined_fault': _exit_trial(output, 'left', fault='combined'),
            'swept_obstacle': _exit_trial(output, 'left', fault='blocked'),
            'cctv_left_offset': _recovery_trial(output, .24),
            'cctv_right_offset': _recovery_trial(output, -.23),
            'cctv_stale': _recovery_trial(output, .22, fault='stale_cctv'),
            'cctv_new_obstacle': _recovery_trial(output, .22, fault='obstacle'),
        }
    print(json.dumps(results, sort_keys=True))
    expected_stops = {'slip', 'lateral_drift', 'slow_drift', 'combined_fault',
                      'swept_obstacle', 'cctv_stale', 'cctv_new_obstacle',
                      'reused_footage', 'wheel_slip', 'odom_and_imu_ghost_turn', 'cctv_frozen'}
    return int(any(state != ('failed' if name in expected_stops else 'complete')
                   for name, state in results.items()))


if __name__ == '__main__':
    raise SystemExit(main())
