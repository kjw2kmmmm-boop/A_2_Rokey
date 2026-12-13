"""적재 N_2 후진에서 정지·좌우 회전·노란선 재획득으로 연결하는 가상 제어기."""

from dataclasses import dataclass, replace
from hashlib import sha256
from math import cos, hypot, isfinite, radians, sin

from .forklift_recovery import angle_delta, Bounds, confirmed_pose, Pose, pose_agrees, PoseFix
from .forklift_turn_check import _QuarterTurnCheck, TurnObservation


@dataclass(frozen=True)
class ExitObservation:
    """차체 자세·시각과 독립 적재 치수(m), 후진 경로 관측."""

    pose: Pose
    pose_stamp_sec: float
    turn: TurnObservation
    load_shift_m: float
    fork_drop_m: float
    rear_clear: bool | None
    rear_stamp_sec: float
    cctv: tuple[PoseFix, ...]


@dataclass(frozen=True)
class ExitCommand:
    """가상 모델에만 적용할 후진 속도(m/s), 회전 속도(rad/s)."""

    linear_mps: float = 0.
    yaw_radps: float = 0.


class LoadedExitCheck:
    """후진 거리와 하중 상태를 확인한 뒤에만 회전 단계로 넘어간다."""

    def __init__(self, *, anchor: Pose, distance_m: float, tank_id: str, direction: str,
                 camera_id: str, target_route: Pose, started_sec: float, cctv_id: str,
                 cctv_coverage: Bounds, frame_id: str, robot_id: str, timeout_sec: float = 70.,
                 turn_reference_radius_m: float = 0.) -> None:
        values = (anchor.x, anchor.y, anchor.heading, target_route.x, target_route.y,
                  target_route.heading, started_sec, timeout_sec)
        if (not tank_id or not all(map(isfinite, values))
                or not .3 <= distance_m <= 3. or timeout_sec <= 0
                or direction not in ('left', 'right') or not camera_id
                or not all((cctv_id, frame_id, robot_id))
                or not 0 <= turn_reference_radius_m <= .5):
            raise ValueError('후진 거리, IBC ID, 카메라와 회전 설정을 확인해 주세요.')
        self.status, self.reason = 'wait_initial_stop', 'waiting_for_load_and_stop'
        self._anchor, self._distance, self._tank_id = anchor, distance_m, tank_id
        self._direction, self._camera = direction, camera_id
        self._started, self._deadline = started_sec, started_sec + timeout_sec
        self._stopped_since = None
        self._previous_pose = None
        self._last_now = started_sec
        self._turn = None
        self._turn_anchor = None
        self._turn_radius_m = turn_reference_radius_m
        self._target = target_route
        self._cctv_id, self._coverage = cctv_id, cctv_coverage
        self._frame_id, self._robot_id = frame_id, robot_id
        self._latest_cctv = None
        self._pre_turn_frame = None

    def _fail(self, reason: str) -> ExitCommand:
        self.status, self.reason = 'failed', reason
        return ExitCommand()

    def _cctv_confirmed(self, observation: ExitObservation, now_sec: float) -> bool:
        odom = PoseFix(observation.pose, observation.pose_stamp_sec, self._frame_id,
                       'odom', self._robot_id, 0, 1.)
        pose = confirmed_pose(observation.cctv, odom, robot_id=self._robot_id,
                              camera_id=self._cctv_id, frame_id=self._frame_id,
                              now_sec=now_sec, coverage=self._coverage, max_age_sec=.25)
        if pose is None:
            return False
        latest = observation.cctv[-1]
        previous = self._latest_cctv
        if previous is not None and (
                latest.stamp_sec < previous.stamp_sec or latest.sequence < previous.sequence
                or (latest.sequence == previous.sequence and latest != previous)
                or (latest.stamp_sec == previous.stamp_sec and latest != previous)):
            return False
        self._latest_cctv = latest
        return abs(angle_delta(pose.heading, observation.turn.yaw_rad)) <= radians(3.)

    def _image_digest(self, observation: ExitObservation, now_sec: float) -> bytes | None:
        frame = observation.turn.frame
        if (frame is None or frame.camera_id != self._camera
                or not 0 <= now_sec - frame.stamp_sec <= .25
                or frame.rgb.ndim != 3 or frame.rgb.size == 0):
            return None
        return sha256(frame.rgb.tobytes()).digest()

    def step(self, observation: ExitObservation, now_sec: float) -> ExitCommand:
        """새 관측에서 가상 모델용 이동 명령을 계산한다."""
        if self.status in ('failed', 'complete'):
            return ExitCommand()
        if not self._last_now <= now_sec < self._deadline:
            return self._fail('invalid_exit_clock_or_timeout')
        self._last_now = now_sec
        pose, turn = observation.pose, observation.turn
        stamps = (observation.pose_stamp_sec, turn.stamp_sec, turn.stopped_stamp_sec,
                  turn.area_stamp_sec, turn.load_stamp_sec)
        if (not all(isfinite(value) for value in (pose.x, pose.y, pose.heading, turn.yaw_rad))
                or not all(0 <= now_sec - stamp <= .25 for stamp in stamps)
                or turn.stopped is None):
            return self._fail('missing_fresh_exit_observation')
        if abs(angle_delta(pose.heading, turn.yaw_rad)) > radians(2.):
            return self._fail('odom_and_imu_disagree')
        if not self._cctv_confirmed(observation, now_sec):
            return self._fail('independent_cctv_pose_disagrees_or_missing')
        if (turn.load_tank_id != self._tank_id or turn.load_stable is not True
                or not 0 <= observation.load_shift_m <= .02
                or not 0 <= observation.fork_drop_m <= .02):
            return self._fail('load_displaced_or_missing')
        if turn.swept_area_clear is not True:
            return self._fail('swept_area_not_clear')
        previous = self._previous_pose
        if previous is not None:
            prev_stamp, prev_pose = previous
            elapsed = observation.pose_stamp_sec - prev_stamp
            displacement = hypot(pose.x - prev_pose.x, pose.y - prev_pose.y)
            max_speed_mps = .12 if self._turn is None else .13
            if (elapsed < 0 or elapsed > .25 + 1e-9
                    or displacement > max_speed_mps * elapsed + .004):
                return self._fail('unexpected_exit_position_change')
        self._previous_pose = observation.pose_stamp_sec, pose

        if self._turn is not None:
            anchor = self._turn_anchor
            direction_sign = 1 if self._direction == 'left' else -1
            signed_radius = direction_sign * self._turn_radius_m
            nominal_x = anchor.x + signed_radius * (sin(pose.heading) - sin(anchor.heading))
            nominal_y = anchor.y + signed_radius * (cos(anchor.heading) - cos(pose.heading))
            if hypot(pose.x - nominal_x, pose.y - nominal_y) > .05:
                return self._fail('outside_planned_turn_arc')
            # 각도가 맞더라도 다른 평행선이 보이는 위치에서는 영상으로 완료할 수 없다.
            in_target = (pose_agrees(pose, self._target, .10, radians(3.))
                         and pose_agrees(self._latest_cctv.pose, self._target, .10, radians(4.)))
            digest = self._image_digest(observation, now_sec)
            verified_frame = in_target and digest is not None and digest != self._pre_turn_frame
            checked = turn if verified_frame else replace(turn, frame=None)
            action = self._turn.step(checked, now_sec)
            if self._turn.status in ('complete', 'failed'):
                self.status, self.reason = self._turn.status, self._turn.reason
            angular = .20 if action == 'left' else -.20 if action == 'right' else 0.
            return ExitCommand(abs(angular) * self._turn_radius_m, angular)

        if (observation.rear_clear is not True
                or not 0 <= now_sec - observation.rear_stamp_sec <= .25):
            return self._fail('rear_path_not_clear')
        dx, dy = pose.x - self._anchor.x, pose.y - self._anchor.y
        along, across = cos(self._anchor.heading), sin(self._anchor.heading)
        progress = -(dx * along + dy * across)
        if (abs(dy * along - dx * across) > .03 or progress < -.03
                or progress > self._distance + .03
                or abs(angle_delta(pose.heading, self._anchor.heading)) > radians(1.5)):
            return self._fail('reverse_pose_outside_tolerance')
        if self.status == 'wait_initial_stop':
            if turn.stopped is not True:
                self._stopped_since = None
                return ExitCommand()
            if self._stopped_since is None:
                self._stopped_since = turn.stopped_stamp_sec
            if abs(progress) > .03:
                return self._fail('start_outside_loading_pose')
            if turn.stopped_stamp_sec - self._stopped_since + 1e-9 < .5:
                return ExitCommand()
            self.status, self.reason = 'reversing', 'controlled_reverse'
        remaining = self._distance - progress
        if remaining > .012:
            return ExitCommand(linear_mps=-min(.08, max(.025, remaining)))
        if turn.stopped is True:
            self._pre_turn_frame = self._image_digest(observation, now_sec)
            if self._pre_turn_frame is None:
                return ExitCommand()
            self._turn_anchor = pose
            self._turn = _QuarterTurnCheck(
                self._direction, now_sec, expected_load_tank_id=self._tank_id,
                camera_id=self._camera, timeout_sec=15., angle_tolerance_rad=radians(1.))
            self.status, self.reason = 'turning', 'reverse_distance_confirmed'
        return ExitCommand()
