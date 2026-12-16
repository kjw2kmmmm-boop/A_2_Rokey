"""Directional spill-boundary geometry, preserving main's nominal stop poses.

The rectangle is the envelope of the same regions used by the legacy disk.
Its radial edge is the intersection of the centre-to-robot ray, not the
globally nearest edge. Collision checks still use the original disk.
"""
from dataclasses import dataclass
import math

from .spill_geometry import candidates, rotation_adjustment


@dataclass(frozen=True)
class BoundaryReference:
    """All distances in m; unit vector points from spill centre to robot."""

    point: tuple[float, float]
    outward: tuple[float, float]
    extent_m: float
    actual_m: float
    target_m: float

    def stop(self) -> tuple[float, float]:
        """Nominal stop on the same ray, measured from the boundary."""
        return tuple(p + self.target_m * u for p, u in zip(self.point, self.outward))

    def offsets(self, pose: tuple) -> tuple[float, float, float, float]:
        """Edge forward/left and centre-equivalent forward error/left in robot frame."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.point[0] - x, self.point[1] - y
        forward, left = dx * c + dy * s, -dx * s + dy * c
        ux, uy = self.outward
        # Translate the old tolerances, rather than relaxing them for a nearer reference.
        centre_forward = forward - self.extent_m * (ux * c + uy * s)
        centre_left = left - self.extent_m * (-ux * s + uy * c)
        return forward, left, centre_forward - (self.target_m + self.extent_m), centre_left


def bounds_from_regions(boxes) -> tuple[float, float, float, float]:
    """Return the map-axis envelope (xmin, ymin, xmax, ymax), rejecting invalid boxes."""
    boxes = tuple(tuple(box) for box in boxes)
    if not boxes or not all(len(b) == 4 and all(map(math.isfinite, b))
                            and b[0] < b[2] and b[1] < b[3] for b in boxes):
        raise ValueError('Invalid spill rectangle')
    return (min(b[0] for b in boxes), min(b[1] for b in boxes),
            max(b[2] for b in boxes), max(b[3] for b in boxes))


def edge_reference(bounds: tuple, observer: tuple, centre_goal_m: float) -> BoundaryReference:
    """Translate the legacy centre goal into a direction-dependent edge goal."""
    if len(bounds) == 3:
        cx, cy, extent = bounds
        dx, dy = observer[0] - cx, observer[1] - cy
        distance = math.hypot(dx, dy)
        if not all(map(math.isfinite, (*bounds, *observer[:2], centre_goal_m))) or extent <= 0:
            raise ValueError('Invalid spill circle')
        if distance <= extent or centre_goal_m <= extent:
            raise ValueError('Robot or legacy stop inside spill circle')
        ux, uy = dx / distance, dy / distance
        return BoundaryReference((cx + extent * ux, cy + extent * uy),
                                 (ux, uy), extent, distance - extent,
                                 centre_goal_m - extent)
    x0, y0, x1, y1 = bounds
    if not (all(map(math.isfinite, (*bounds, *observer[:2], centre_goal_m)))
            and x0 < x1 and y0 < y1 and centre_goal_m > 0):
        raise ValueError('Invalid boundary geometry')
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    dx, dy = observer[0] - cx, observer[1] - cy
    distance = math.hypot(dx, dy)
    if distance <= 0:
        raise ValueError('Robot at spill centre')
    ux, uy = dx / distance, dy / distance
    extent = min((x1 - x0) / (2 * abs(ux)) if ux else math.inf,
                 (y1 - y0) / (2 * abs(uy)) if uy else math.inf)
    actual, target = distance - extent, centre_goal_m - extent
    if actual <= 0 or target <= 0:
        raise ValueError('Robot or legacy stop inside spill envelope')
    return BoundaryReference((cx + extent * ux, cy + extent * uy),
                             (ux, uy), extent, actual, target)


def boundary_candidates(bounds: tuple, centre: tuple, robot: tuple,
                        radius: float, samples: int) -> list:
    """Keep main's sample directions and ranking; express each stop from its edge."""
    points = []
    for nominal in candidates(centre, robot, radius, samples):
        try:
            points.append(edge_reference(bounds, nominal, radius).stop())
        except ValueError:
            continue
    return points


def boundary_rotation(pose: tuple, bounds: tuple, radius: float,
                      max_angle: float, max_distance: float) -> tuple:
    """Rotate toward the radial edge, preserving the original radial displacement."""
    ref = edge_reference(bounds, pose, radius)
    return rotation_adjustment(pose, ref.point, ref.target_m, max_angle, max_distance)


def boundary_translation(pose: tuple, bounds: tuple, radius: float,
                         lateral_tolerance: float, max_distance: float) -> float:
    """Translate from the measured edge, compensating for remaining yaw error.

    Solve the original stop-radius intersection in edge-relative coordinates.
    This preserves the old lateral limit and final stop even for nonzero yaw error.
    """
    ref = edge_reference(bounds, pose, radius)
    forward, _, forward_error, lateral = ref.offsets(pose)
    if forward_error + radius <= 0 or abs(lateral) > lateral_tolerance or abs(lateral) >= radius:
        raise ValueError('Refined spill outside longitudinal correction range')
    ux, uy = ref.outward
    projection = -ref.extent_m * (ux * math.cos(pose[2]) + uy * math.sin(pose[2]))
    goal_forward = math.sqrt((ref.target_m + ref.extent_m)**2 - lateral**2) - projection
    delta = forward - goal_forward
    if abs(delta) > max_distance:
        raise ValueError('Refinement exceeds translation limit')
    return delta


def circle_for_regions(boxes, circles=()) -> tuple:
    """Target circle at the existing selected AABB centre (m).

    Reuse a matching measured component; cropped or multiple targets use their
    enclosing rectangle's circumcircle. Hazard circles remain separate.
    """
    x0, y0, x1, y1 = bounds_from_regions(boxes)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    radius = math.hypot(x1 - x0, y1 - y0) / 2
    for x, y, r in circles:
        if (math.isclose(x, cx, abs_tol=1e-8) and math.isclose(y, cy, abs_tol=1e-8)
                and 0 < r <= radius + 1e-8):
            # Only reuse an actual component for one uncropped matching region.
            if len(boxes) == 1:
                return cx, cy, r
    return cx, cy, radius
