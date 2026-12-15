"""Lane-following docking math for the rear-steered forklift (pure Python, no Isaac).

The reference point is the fixed front axle, which has no sideways slip, so it moves
along the vehicle heading: d(lateral)/dt = v * sin(heading error) and
d(heading)/dt = v * tan(steer) / WHEELBASE_M. Positive steer with positive speed turns
counter-clockwise, the same sign convention forklift_route and Cycle._turn use.
"""
from dataclasses import dataclass
import math

# Effective wheelbase forklift_route uses for the same vehicle (m).
WHEELBASE_M = 1.19
MAX_STEER_RAD = math.pi / 4


@dataclass(frozen=True)
class LaneError:
    """Front-axle error against a lane line that passes through the docking target.

    lateral_m: + when the axle is left of the lane direction (m).
    heading_rad: + when the vehicle is rotated counter-clockwise from the lane (rad).
    remaining_m: distance still to go along the lane to the target, + when ahead (m).
    """

    lateral_m: float
    heading_rad: float
    remaining_m: float


@dataclass(frozen=True)
class LaneGains:
    """Controller gains in distance units, so the response does not depend on speed.

    The linearised loop is e'' + k_h e' + k_h k_e e = 0 (derivatives along the travelled
    distance), damping ratio sqrt(k_h / (4 k_e)) ~ 0.87 with these values. They were
    picked with a kinematic model and a 0.1-0.5 s steering lag so the observed drive:A
    error (7 cm, -3.3 deg) settles inside 1 cm / 1 deg over the 1.5 m docking run.
    """

    lateral_per_m: float = 2.0
    heading_per_m: float = 6.0


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle to [-pi, pi] (rad)."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def lane_error(axle_xy, yaw_rad: float, target_xy, lane_dir_xy) -> LaneError:
    """Measure the front axle against the lane line through target_xy along lane_dir_xy."""
    norm = math.hypot(lane_dir_xy[0], lane_dir_xy[1])
    if not norm > 0.0:
        raise ValueError('lane direction must be non-zero')
    ux, uy = lane_dir_xy[0] / norm, lane_dir_xy[1] / norm
    dx, dy = axle_xy[0] - target_xy[0], axle_xy[1] - target_xy[1]
    return LaneError(
        lateral_m=ux * dy - uy * dx,
        heading_rad=wrap_angle(yaw_rad - math.atan2(uy, ux)),
        remaining_m=-(ux * dx + uy * dy),
    )


def lane_steer(error: LaneError, *, reverse: bool = False,
               gains: LaneGains = LaneGains(),
               max_approach_rad: float = math.pi / 2) -> float:
    """Steer angle (rad) that brings the axle onto the lane line, forward or in reverse.

    The reference heading points back toward the line; in reverse both the reference and
    the curvature change sign so the loop stays stable while backing up.
    max_approach_rad caps the angle used to rejoin the line from far away (rad), so a
    large sideways offset is closed with a shallow, straight approach.
    """
    sign = -1.0 if reverse else 1.0
    approach = math.atan(gains.lateral_per_m * error.lateral_m)
    approach = min(max(approach, -max_approach_rad), max_approach_rad)
    heading_ref = -sign * approach
    curvature = sign * gains.heading_per_m * wrap_angle(heading_ref - error.heading_rad)
    steer = math.atan(WHEELBASE_M * curvature)
    return min(max(steer, -MAX_STEER_RAD), MAX_STEER_RAD)


def lane_speed(distance_to_go_m: float, *, min_speed: float, max_speed: float,
               slow_down_per_s: float = 0.5) -> float:
    """Speed command magnitude that slows down linearly near the stop point."""
    if not 0.0 < min_speed <= max_speed:
        raise ValueError('need 0 < min_speed <= max_speed')
    return min(max(slow_down_per_s * distance_to_go_m, min_speed), max_speed)


def within(error: LaneError, lateral_m: float, heading_rad: float) -> bool:
    """Return True when both the sideways offset and the heading error are inside the limits."""
    return abs(error.lateral_m) <= lateral_m and abs(error.heading_rad) <= heading_rad


def max_backoff_remaining(target_xy, lane_dir_xy, aisle_center_y_m: float,
                          clearance_m: float) -> float:
    """Largest remaining distance allowed when backing up, so the axle stays off the aisle.

    Only north/south lanes are used in this warehouse; lane_dir_xy must have a y part.
    """
    norm = math.hypot(lane_dir_xy[0], lane_dir_xy[1])
    uy = lane_dir_xy[1] / norm if norm > 0.0 else 0.0
    if abs(uy) < 1e-6:
        raise ValueError('lane must run north/south to bound the back-off')
    limit_y = aisle_center_y_m + math.copysign(clearance_m, uy)
    return (target_xy[1] - limit_y) / uy
