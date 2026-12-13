"""CCTV 복귀와 적재 후진·회전의 명령을 가상 모델에 넣어 닫힌 루프로 검증한다."""

from dataclasses import replace
from math import cos, pi, radians, sin

import numpy as np
import pytest

from solvent.vision.forklift_loaded_exit import ExitObservation, LoadedExitCheck
from solvent.vision.forklift_recovery import (
    Bounds, plan_recovery, Pose, pose_agrees, PoseFix, RecoveryApproval, RecoveryCheck,
    RecoveryObservation, VehicleEnvelope,
)
from solvent.vision.forklift_turn_check import TurnFrame, TurnObservation

FLOOR = Bounds(-2., -2., 4., 2.)
VEHICLE = VehicleEnvelope(.55, .50, .31, .55, .12)
TARGET = Pose(2.4, 0., 0.)


def _frame(t, camera='front', kind='dashed'):
    rgb = np.full((120, 160, 3), 84, np.uint8)
    if kind != 'missing':
        for row in range(120):
            if kind == 'solid' or row % 15 < 10:
                rgb[row, 76:84] = (242, 171, 15)
    return TurnFrame(camera, round(t * 20), t, rgb)


def _fixes(pose, t, *, camera='SW', frame='warehouse', shift=0.):
    return tuple(PoseFix(Pose(pose.x + shift, pose.y, pose.heading), t - i * .05,
                         frame, camera, 'lift', round(t * 20) - i, .95)
                 for i in (2, 1, 0))


def _odom(pose, t):
    return PoseFix(pose, t, 'warehouse', 'odom', 'lift', round(t * 20), .95)


def _plan(start, **overrides):
    args = {'robot_id': 'lift', 'camera_id': 'SW', 'frame_id': 'warehouse', 'now_sec': 1.,
            'floor': FLOOR, 'coverage': FLOOR, 'obstacles': (), 'obstacle_stamp_sec': 1.,
            'vehicle': VEHICLE}
    return plan_recovery(_fixes(start, 1.), _odom(start, 1.), TARGET, **(args | overrides))


def _move(pose, signed_distance, curvature):
    angle = pose.heading + curvature * signed_distance
    if not curvature:
        return Pose(pose.x + cos(angle) * signed_distance,
                    pose.y + sin(angle) * signed_distance, angle)
    return Pose(pose.x + (sin(angle) - sin(pose.heading)) / curvature,
                pose.y + (cos(pose.heading) - cos(angle)) / curvature, angle)


@pytest.mark.parametrize('y, heading', [(.24, 0.), (-.23, 0.), (.18, radians(13.))])
def test_recovery_follows_plan_with_feedback_from_integrated_pose(y, heading):
    pose = Pose(0., y, heading)
    plan = _plan(pose)
    assert plan is not None
    controller = RecoveryCheck(plan, line_camera_id='front', vehicle=VEHICLE, floor=FLOOR)
    previous_speed = 0.
    for tick in range(900):
        t = 1. + tick * .05
        line = _frame(t) if pose_agrees(pose, TARGET, .15, .15) else _frame(t, kind='missing')
        observation = RecoveryObservation(
            _odom(pose, t), _fixes(pose, t, shift=.004), previous_speed == 0, t, True, t, line)
        approval = (RecoveryApproval(plan.plan_id, t, plan.pose_stamp_sec, 'operator')
                    if tick == 1 else None)
        command = controller.step(observation, t, (), approval=approval)
        if tick == 0:
            assert command.speed_mps == 0
        assert abs(command.speed_mps) <= .08
        pose = _move(pose, command.speed_mps * .05, command.curvature)
        previous_speed = command.speed_mps
        if controller.status == 'complete':
            break
        assert controller.status != 'failed', controller.reason
    assert controller.status == 'complete', (controller.reason, pose)
    assert pose_agrees(pose, TARGET, .15, .15)


@pytest.mark.parametrize('variant', [
    'opposite', 'outside', 'wrong_camera', 'expired_map', 'obstacle',
])
def test_recovery_refuses_pose_or_route_that_cannot_be_trusted(variant):
    start = Pose(0., .20, 0.)
    args = {}
    if variant == 'opposite':
        start = replace(start, heading=pi)
    elif variant == 'outside':
        start = replace(start, y=.9)
    elif variant == 'wrong_camera':
        args['camera_id'] = 'NE'
    elif variant == 'expired_map':
        args['obstacle_stamp_sec'] = .6
    else:
        args['obstacles'] = (Bounds(.7, -1.9, 1., 1.9),)
    assert _plan(start, **args) is None


@pytest.mark.parametrize('fault', ['wrong_approval', 'late_approval', 'stale_cctv',
                                   'new_obstacle', 'lost_line'])
def test_recovery_does_not_resume_after_fault(fault):
    pose = Pose(0., .22, 0.)
    plan = _plan(pose)
    lane = RecoveryCheck(plan, line_camera_id='front', vehicle=VEHICLE, floor=FLOOR)
    approval = RecoveryApproval('wrong' if fault == 'wrong_approval' else plan.plan_id,
                                .1 if fault == 'late_approval' else 1.,
                                plan.pose_stamp_sec, 'operator')
    previous_speed = 0.
    for tick in range(1000):
        t = 1. + tick * .05
        fixes = _fixes(pose, t - .5 if fault == 'stale_cctv' and tick > 2 else t)
        obstacle = ((Bounds(.65, -.15, .8, .15),) if fault == 'new_obstacle' and tick > 2 else ())
        observation = RecoveryObservation(
            _odom(pose, t), fixes, previous_speed == 0, t, True, t, _frame(t, kind='missing'))
        command = lane.step(observation, t, obstacle, approval=approval if tick == 0 else None)
        pose = _move(pose, command.speed_mps * .05, command.curvature)
        previous_speed = command.speed_mps
        assert lane.status != 'complete'
        if lane.status == 'failed':
            assert command.speed_mps == 0
            assert lane.step(observation, t, ()).speed_mps == 0
            break
    assert lane.status == 'failed'


@pytest.mark.parametrize('direction', ['left', 'right'])
@pytest.mark.parametrize('fault', [
    None, 'slip', 'fork_drop', 'unsafe_rear', 'occluded_line', 'turn_drift',
    'wrong_route', 'repeat_pixels', 'cctv_wrong',
])
def test_loaded_exit_and_turn_from_feedback(direction, fault):
    pose = Pose(0., 0., 0.)
    heading_target = radians(90 if direction == 'left' else -90)
    route = Pose(-.5, .35 if fault == 'wrong_route' else 0., heading_target)
    exit_check = LoadedExitCheck(anchor=pose, distance_m=.5, tank_id='N_2',
                                 direction=direction, camera_id='rear', target_route=route,
                                 started_sec=0., cctv_id='SW', cctv_coverage=FLOOR,
                                 frame_id='warehouse', robot_id='lift')
    linear = angular = 0.
    for tick in range(800):
        t = tick * .05
        stopped = linear == angular == 0
        kind = ('dashed' if fault != 'occluded_line'
                and abs(pose.heading - heading_target) <= radians(3.01) else 'missing')
        frame = _frame(t, 'rear', 'dashed' if fault == 'repeat_pixels' else kind)
        turn = TurnObservation(t, pose.heading, stopped, True, t, t, t, 'N_2', True, frame)
        active = pose.x < -.16
        cctv = _fixes(pose, t, camera='NE' if active and fault == 'cctv_wrong' else 'SW')
        observation = ExitObservation(pose, t, turn, .04 if active and fault == 'slip' else 0.,
                                      .04 if active and fault == 'fork_drop' else 0.,
                                      not (active and fault == 'unsafe_rear'), t, cctv)
        command = exit_check.step(observation, t)
        linear, angular = command.linear_mps, command.yaw_radps
        drift = .02 if fault == 'turn_drift' and angular else 0.
        pose = Pose(pose.x + linear * .05 * cos(pose.heading),
                    pose.y + linear * .05 * sin(pose.heading) + drift,
                    pose.heading + angular * .05)
        if exit_check.status in ('complete', 'failed'):
            break
    if fault is None:
        assert exit_check.status == 'complete', exit_check.reason
        assert pose.x == pytest.approx(-.5, abs=.02)
        assert pose.heading == pytest.approx(heading_target, abs=radians(3.01))
    else:
        assert exit_check.status == 'failed'
        assert linear == angular == 0.


def test_planner_never_authorizes_a_goal_outside_the_verified_cctv_coverage():
    assert _plan(Pose(0., .20, 0.), coverage=Bounds(-.5, -.5, 1., .5)) is None


@pytest.mark.parametrize(('offset_m', 'heading_deg', 'accepted'), [
    (.299, 0., True), (-.299, 0., True),
    (.301, 0., False), (-.301, 0., False),
    (.10, 19.9, True), (.10, -19.9, True),
    (.10, 20.1, False), (.10, -20.1, False),
])
def test_cctv_recovery_admission_boundaries(offset_m, heading_deg, accepted):
    plan = _plan(Pose(0., offset_m, radians(heading_deg)))
    assert (plan is not None) is accepted
