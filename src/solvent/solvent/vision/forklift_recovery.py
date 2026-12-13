"""CCTV로 확인한 지게차 자세에서 지정 통로로 돌아오는 가상 경로를 계산한다."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import atan2, cos, hypot, isfinite, radians, sin
from uuid import uuid4

from .forklift_turn_check import TurnFrame


def angle_delta(angle: float, target: float) -> float:
    """target에서 angle까지 최단 방향(rad)을 계산한다."""
    return atan2(sin(angle - target), cos(angle - target))


@dataclass(frozen=True)
class Pose:
    """전륜축 중심과 차체 전진 방향. 단위는 m, rad."""

    x: float
    y: float
    heading: float


@dataclass(frozen=True)
class Bounds:
    """지도 좌표에서 축과 평행한 직사각형 영역(m)."""

    left: float
    bottom: float
    right: float
    top: float


@dataclass(frozen=True)
class VehicleEnvelope:
    """전륜 기준 전후 길이, 반폭, 최소 회전 반경과 검토 시 여유(m)."""

    front_m: float
    rear_m: float
    half_width_m: float
    turn_radius_m: float
    clearance_m: float

    def __post_init__(self) -> None:
        if not all(isfinite(value) and value > 0 for value in vars(self).values()):
            raise ValueError('차체·적재 외곽과 회전 반경은 양의 유한값이어야 합니다.')


@dataclass(frozen=True)
class PoseFix:
    """CCTV 또는 odom에서 독립적으로 읽은 지게차 자세."""

    pose: Pose
    stamp_sec: float
    frame_id: str
    source_id: str
    robot_id: str
    sequence: int
    confidence: float


@dataclass(frozen=True)
class RecoveryPlan:
    """한 번의 명시적 승인에 묶이는 가상 복귀 경로."""

    plan_id: str
    start: Pose
    target: Pose
    steps: tuple[tuple[int, float, tuple[Pose, ...]], ...]
    created_sec: float
    robot_id: str
    frame_id: str
    camera_id: str
    coverage: Bounds
    pose_stamp_sec: float


def _covered(pose: Pose, region: Bounds) -> bool:
    return region.left <= pose.x <= region.right and region.bottom <= pose.y <= region.top


def pose_agrees(a: Pose, b: Pose, xy_m: float, heading_rad: float) -> bool:
    """유한한 두 위치가 거리와 각도 오차 안에서 일치하는지 확인한다."""
    values = (a.x, a.y, a.heading, b.x, b.y, b.heading)
    return (all(map(isfinite, values)) and hypot(a.x - b.x, a.y - b.y) <= xy_m
            and abs(angle_delta(a.heading, b.heading)) <= heading_rad)


def confirmed_pose(cctv: tuple[PoseFix, ...], odom: PoseFix, *, robot_id: str,
                   camera_id: str, frame_id: str, now_sec: float,
                   coverage: Bounds, max_age_sec: float = .4) -> Pose | None:
    """보정된 지정 CCTV의 연속 3개 표본을 odom과 대조한다."""
    if len(cctv) < 3 or not isfinite(now_sec):
        return None
    samples = cctv[-3:]
    if (odom.robot_id != robot_id or odom.frame_id != frame_id
            or not odom.source_id or odom.source_id == camera_id
            or not 0 <= now_sec - odom.stamp_sec <= max_age_sec):
        return None
    if not all(sample.robot_id == robot_id and sample.frame_id == frame_id
               and sample.source_id == camera_id and .8 <= sample.confidence <= 1.
               and coverage.left <= sample.pose.x <= coverage.right
               and coverage.bottom <= sample.pose.y <= coverage.top
               and 0 <= now_sec - sample.stamp_sec <= max_age_sec for sample in samples):
        return None
    if (not samples[0].stamp_sec < samples[1].stamp_sec < samples[2].stamp_sec
            or not samples[0].sequence < samples[1].sequence < samples[2].sequence):
        return None
    latest = samples[-1].pose
    if not all(pose_agrees(sample.pose, latest, .05, radians(2)) for sample in samples):
        return None
    return latest if pose_agrees(latest, odom.pose, .10, radians(3)) else None


def _corners(pose: Pose, vehicle: VehicleEnvelope):
    c, s = cos(pose.heading), sin(pose.heading)
    # 경로 표본 사이 최대 이동과 회전 모서리 이동도 충돌 여유에 반영한다.
    margin = vehicle.clearance_m + .025 * (1 + hypot(
        max(vehicle.front_m, vehicle.rear_m), vehicle.half_width_m) / vehicle.turn_radius_m)
    return tuple((pose.x + x*c - y*s, pose.y + x*s + y*c)
                 for x in (-vehicle.rear_m - margin, vehicle.front_m + margin)
                 for y in (-vehicle.half_width_m - margin, vehicle.half_width_m + margin))


def pose_clear(pose: Pose, vehicle: VehicleEnvelope,
               floor: Bounds, obstacles: tuple[Bounds, ...]) -> bool:
    """차체·적재 외곽이 바닥 안에 있고 장애물과 겹치지 않는지 검사한다."""
    corners = _corners(pose, vehicle)
    if not all(floor.left <= x <= floor.right and floor.bottom <= y <= floor.top
               for x, y in corners):
        return False
    axes = ((1., 0.), (0., 1.), (cos(pose.heading), sin(pose.heading)),
            (-sin(pose.heading), cos(pose.heading)))
    for box in obstacles:
        obstacle = ((box.left, box.bottom), (box.left, box.top),
                    (box.right, box.bottom), (box.right, box.top))
        for ax, ay in axes:
            current = [x*ax+y*ay for x, y in corners]
            other = [x*ax+y*ay for x, y in obstacle]
            if max(current) < min(other) or max(other) < min(current):
                break
        else:
            return False
    return True


def _trace(start: Pose, distance: float, curvature: float) -> tuple[Pose, ...]:
    count_steps = max(1, int(abs(distance) / .025 + .99))
    points = []
    for index in range(1, count_steps + 1):
        length = distance * index / count_steps
        yaw = start.heading + curvature * length
        if curvature:
            x = start.x + (sin(yaw) - sin(start.heading)) / curvature
            y = start.y + (cos(start.heading) - cos(yaw)) / curvature
        else:
            x = start.x + length * cos(yaw)
            y = start.y + length * sin(yaw)
        points.append(Pose(x, y, angle_delta(yaw, 0.)))
    return tuple(points)


def plan_recovery(cctv: tuple[PoseFix, ...], odom: PoseFix, target: Pose, *,
                  robot_id: str, camera_id: str, frame_id: str, now_sec: float,
                  floor: Bounds, coverage: Bounds, obstacles: tuple[Bounds, ...],
                  obstacle_stamp_sec: float, vehicle: VehicleEnvelope,
                  allow_reverse: bool = False, max_nodes: int = 6000) -> RecoveryPlan | None:
    """제한된 곡률을 갖는 가상 복귀 후보를 찾는다. 이 함수는 차량을 움직이지 않는다."""
    start = confirmed_pose(cctv, odom, robot_id=robot_id, camera_id=camera_id,
                           frame_id=frame_id, now_sec=now_sec, coverage=coverage)
    if (start is None or not all(map(isfinite, (target.x, target.y, target.heading)))
            or not 0 <= now_sec - obstacle_stamp_sec <= .25
            or hypot(start.x - target.x, start.y - target.y) > 4.
            or abs(angle_delta(start.heading, target.heading)) > radians(20)
            or abs(-(start.x-target.x)*sin(target.heading)
                   + (start.y-target.y)*cos(target.heading)) > .30
            or not pose_clear(start, vehicle, floor, obstacles)
            or not _covered(target, coverage)
            or not pose_clear(target, vehicle, floor, obstacles)):
        return None

    step_m = .20
    tie = count()
    queue = [(0., next(tie), 0., start, ())]
    best = {}
    for _ in range(max_nodes):
        if not queue:
            break
        _, _, cost, current, steps = heappop(queue)
        if pose_agrees(current, target, .13, .13):
            return RecoveryPlan(uuid4().hex, start, target, steps, now_sec,
                                robot_id, frame_id, camera_id, coverage, cctv[-1].stamp_sec)
        for direction in ((1, -1) if allow_reverse else (1,)):
            for curvature in (-1., -.5, 0., .5, 1.):
                curvature /= vehicle.turn_radius_m
                trace = _trace(current, direction * step_m, curvature)
                end = trace[-1]
                key = (round(end.x / .10), round(end.y / .10), round(end.heading / .13))
                new_cost = cost + step_m * (1.4 if direction < 0 else 1.0)
                if new_cost >= best.get(key, float('inf')) or not all(
                        _covered(pose, coverage) and pose_clear(pose, vehicle, floor, obstacles)
                        for pose in trace):
                    continue
                best[key] = new_cost
                estimate = hypot(end.x - target.x, end.y - target.y)
                estimate += .3 * abs(angle_delta(end.heading, target.heading))
                heappush(queue, (new_cost + estimate, next(tie), new_cost, end,
                                 steps + ((direction, curvature, trace),)))
    return None


@dataclass(frozen=True)
class RecoveryApproval:
    """현재 계획과 위치 관측에 대해 운영자가 부여한 일회 승인."""

    plan_id: str
    stamp_sec: float
    pose_stamp_sec: float
    operator_id: str


@dataclass(frozen=True)
class RecoveryObservation:
    """복귀 중 위치, 차체 정지, 장애물, 진행 방향 카메라의 독립 관측."""

    odom: PoseFix
    cctv: tuple[PoseFix, ...]
    stopped: bool | None
    stopped_stamp_sec: float
    corridor_clear: bool | None
    corridor_stamp_sec: float
    frame: TurnFrame | None = None


@dataclass(frozen=True)
class RecoveryDecision:
    """가상 주행기에 권장하는 종속도(m/s)와 곡률(rad/m)."""

    speed_mps: float = 0.
    curvature: float = 0.


class RecoveryCheck:
    """승인된 복귀 경로를 진행하고, 정지와 카메라 재획득 이후 완료한다."""

    def __init__(self, plan: RecoveryPlan, *, line_camera_id: str,
                 vehicle: VehicleEnvelope, floor: Bounds) -> None:
        if not line_camera_id:
            raise ValueError('복귀 완료를 확인할 카메라가 필요합니다.')
        self.plan = plan
        self.status, self.reason = 'waiting_approval', 'waiting_for_explicit_approval'
        self._camera_id, self._vehicle, self._floor = line_camera_id, vehicle, floor
        self._step_index = 0
        self._point_index = 0
        self._stopped_since = None
        self._last_now = plan.created_sec
        self._deadline = float('inf')
        self._last_frame = -1
        self._last_frame_stamp = float('-inf')
        self._observed = {}

    def _fail(self, reason: str) -> RecoveryDecision:
        self.status, self.reason = 'failed', reason
        return RecoveryDecision()

    def step(self, observation: RecoveryObservation, now_sec: float,
             obstacles: tuple[Bounds, ...], *, approval: RecoveryApproval | None = None
             ) -> RecoveryDecision:
        """불확실한 위치나 경로가 관측되면 재승인 전까지 정지를 래치한다."""
        if self.status in ('failed', 'complete'):
            return RecoveryDecision()
        if not isfinite(now_sec) or now_sec < self._last_now or now_sec >= self._deadline:
            return self._fail('invalid_recovery_clock_or_timeout')
        self._last_now = now_sec
        if self.status == 'waiting_approval' and approval is None:
            return RecoveryDecision()
        pose = confirmed_pose(observation.cctv, observation.odom, robot_id=self.plan.robot_id,
                              camera_id=self.plan.camera_id, frame_id=self.plan.frame_id,
                              now_sec=now_sec, coverage=self.plan.coverage)
        if pose is None:
            return self._fail('lost_independent_pose')
        if (observation.corridor_clear is not True or
                not 0 <= now_sec - observation.corridor_stamp_sec <= .25 or
                not pose_clear(pose, self._vehicle, self._floor, obstacles)):
            return self._fail('recovery_corridor_blocked')
        if not 0 <= now_sec - observation.stopped_stamp_sec <= .25 or observation.stopped is None:
            return self._fail('recovery_stop_state_unknown')
        inputs = (
            ('camera', observation.cctv[-1].stamp_sec, observation.cctv[-1].sequence, pose),
            ('odom', observation.odom.stamp_sec, observation.odom.sequence, observation.odom.pose),
            ('stopped', observation.stopped_stamp_sec, None, observation.stopped),
            ('corridor', observation.corridor_stamp_sec, None, observation.corridor_clear),
        )
        for name, stamp, sequence, value in inputs:
            previous = self._observed.get(name)
            if previous is not None:
                old_stamp, old_seq, old_value = previous
                if (stamp < old_stamp or (stamp == old_stamp and value != old_value)
                        or (sequence is not None and
                            (sequence < old_seq or (stamp > old_stamp and sequence <= old_seq)))):
                    return self._fail('inconsistent_recovery_' + name)
            self._observed[name] = stamp, sequence, value
        if self.status == 'waiting_approval':
            if (approval is None or approval.plan_id != self.plan.plan_id
                    or not approval.operator_id.strip()
                    or approval.pose_stamp_sec != self.plan.pose_stamp_sec
                    or not self.plan.created_sec <= approval.stamp_sec <= now_sec
                    or now_sec - approval.stamp_sec > .5 or now_sec - self.plan.created_sec > 5.
                    or observation.stopped is not True
                    or not pose_agrees(pose, self.plan.start, .10, .10)):
                return self._fail('recovery_approval_or_start_mismatch')
            self.status, self.reason = 'following', 'following_approved_recovery_path'
            self._deadline = now_sec + 10. + 3. * len(self.plan.steps)
        fresh_frame = self._new_frame(observation.frame, now_sec)
        if self.status == 'following':
            return self._follow(pose, obstacles, observation.stopped)
        return self._reacquire(pose, observation, fresh_frame, obstacles)

    def _follow(self, pose, obstacles, stopped):
        if self._step_index == len(self.plan.steps):
            self.status, self.reason = 'reacquiring', 'waiting_for_stop_and_route_line'
            return RecoveryDecision()
        direction, curvature, trace = self.plan.steps[self._step_index]
        start = (self.plan.start if self._step_index == 0
                 else self.plan.steps[self._step_index - 1][2][-1])
        points = (start,) + trace
        candidates = range(self._point_index, len(points))
        nearest = min(candidates, key=lambda index: hypot(
            points[index].x - pose.x, points[index].y - pose.y))
        if not pose_agrees(pose, points[nearest], .07, .14):
            return self._fail('recovery_left_planned_path')
        if not all(pose_clear(point, self._vehicle, self._floor, obstacles)
                   for point in points[nearest:]):
            return self._fail('recovery_path_obstructed')
        self._point_index = nearest
        goal, reference = trace[-1], points[nearest]
        dx, dy = goal.x - pose.x, goal.y - pose.y
        distance_to_end = direction * (dx * cos(goal.heading) + dy * sin(goal.heading))
        if distance_to_end <= .004:
            if not pose_agrees(pose, goal, .04, .10):
                return self._fail('recovery_segment_end_mismatch')
            if stopped is True:
                self._step_index += 1
                self._point_index = 0
            return RecoveryDecision()
        lateral = -(pose.x - reference.x) * sin(reference.heading) + (
            pose.y - reference.y) * cos(reference.heading)
        heading_error = angle_delta(reference.heading, pose.heading)
        correction = 2. * direction * heading_error - 4. * lateral
        limit = 1. / self._vehicle.turn_radius_m
        steering = max(-limit, min(limit, curvature + correction))
        return RecoveryDecision(direction * min(.08, max(.025, distance_to_end)), steering)

    def _new_frame(self, frame, now_sec):
        if (frame is None or frame.camera_id != self._camera_id
                or frame.sequence <= self._last_frame
                or frame.stamp_sec <= self._last_frame_stamp
                or not 0 <= now_sec - frame.stamp_sec <= .25):
            return False
        self._last_frame = frame.sequence
        self._last_frame_stamp = frame.stamp_sec
        return True

    def _reacquire(self, pose, observation, fresh_frame, obstacles):
        from .forklift_line_jog import LineCalibration, observe_yellow_line

        if not pose_agrees(pose, self.plan.target, .15, .15):
            return self._fail('outside_target_corridor')
        if not all(pose_clear(point, self._vehicle, self._floor, obstacles)
                   for point in _trace(pose, .25, 0.)):
            return self._fail('target_corridor_blocked')
        if observation.stopped is not True:
            self._stopped_since = None
            return RecoveryDecision()
        if self._stopped_since is None:
            self._stopped_since = observation.stopped_stamp_sec
        if (fresh_frame and observation.frame.stamp_sec >= self._stopped_since + .5
                and observation.stopped_stamp_sec >= self._stopped_since + .5):
            try:
                line = observe_yellow_line(observation.frame.rgb,
                                           LineCalibration(require_dashes=True))
            except (AttributeError, ValueError):
                line = None
            if line is not None and line.aligned:
                self.status, self.reason = 'complete', 'route_reacquired'
        return RecoveryDecision()
