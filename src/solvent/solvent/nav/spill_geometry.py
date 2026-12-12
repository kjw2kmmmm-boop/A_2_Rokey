"""ROS-independent geometry for conservative spill avoidance, in metres/radians."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Disk:
    """Bounding disk supplied by vision/Task, including observation uncertainty."""

    x: float
    y: float
    radius: float

    def __post_init__(self) -> None:
        """Reject invalid or unknown region sizes."""
        if not all(map(math.isfinite, (self.x, self.y, self.radius))) or self.radius <= 0:
            raise ValueError('Invalid spill bounding disk')


def candidates(spill: tuple, robot: tuple, radius: float, samples: int) -> list:
    """Sample the circle, starting with the exact nearest point."""
    sx, sy = spill
    a0 = math.atan2(robot[1]-sy, robot[0]-sx)
    points = [(sx+radius*math.cos(a0+2*math.pi*i/samples),
               sy+radius*math.sin(a0+2*math.pi*i/samples)) for i in range(samples)]
    return sorted(points, key=lambda p: math.hypot(p[0]-robot[0], p[1]-robot[1]))


def segment_distance(x: float, y: float, a: tuple, b: tuple) -> float:
    """Distance from a point to a closed segment."""
    dx, dy = b[0]-a[0], b[1]-a[1]
    d = dx*dx+dy*dy
    t = max(0., min(1., ((x-a[0])*dx+(y-a[1])*dy)/d)) if d else 0.
    return math.hypot(x-a[0]-t*dx, y-a[1]-t*dy)


def clear_spills(a: tuple, b: tuple, radius: float, disks: tuple,
                 margin: float) -> bool:
    """Check a swept disk against all known spill disks."""
    return all(segment_distance(d.x, d.y, a, b) > d.radius+radius+margin for d in disks)


def clear_segment(grid, a: tuple, b: tuple, radius: float) -> bool:
    """Reject lethal/unknown cells or map boundaries within a swept disk."""
    m = grid.metadata
    r = m.resolution
    ox, oy = m.origin.position.x, m.origin.position.y
    w, h = m.size_x, m.size_y
    q = m.origin.orientation
    if (not all(map(math.isfinite, (r, ox, oy, *a, *b, radius))) or r <= 0 or radius < 0
            or len(grid.data) != w*h or abs(q.x)+abs(q.y)+abs(q.z) > 1e-6
            or abs(abs(q.w)-1.) > 1e-6):
        return False
    margin = radius+r/math.sqrt(2)
    lo_x = math.floor((min(a[0], b[0])-margin-ox)/r)
    hi_x = math.floor((max(a[0], b[0])+margin-ox)/r)
    lo_y = math.floor((min(a[1], b[1])-margin-oy)/r)
    hi_y = math.floor((max(a[1], b[1])+margin-oy)/r)
    if lo_x < 0 or lo_y < 0 or hi_x >= w or hi_y >= h:
        return False
    for j in range(lo_y, hi_y+1):
        for i in range(lo_x, hi_x+1):
            if (grid.data[j*w+i] >= 254 and segment_distance(
                    ox+(i+.5)*r, oy+(j+.5)*r, a, b) <= margin):
                return False
    return True


def parse_disks(values: list[float]) -> tuple[Disk, ...]:
    """Parse flat x/y/r triples; explicit [0, 0, 0] denotes no known hazards."""
    if list(values) == [0., 0., 0.]:
        return ()
    if not values or len(values) % 3:
        raise ValueError('Expected hazard x/y/r triples')
    return tuple(Disk(*values[i:i+3]) for i in range(0, len(values), 3))


def rotation_adjustment(pose: tuple, spill: tuple, radius: float,
                        max_angle: float, max_distance: float) -> tuple:
    """Return target yaw and signed radial displacement, or reject excessive change."""
    x, y, yaw = pose
    dx, dy = spill[0]-x, spill[1]-y
    if not all(map(math.isfinite, (x, y, yaw, dx, dy, radius, max_angle, max_distance))):
        raise ValueError('Nonfinite refinement input')
    distance = math.hypot(dx, dy)
    if distance < 1e-6 or min(radius, max_angle, max_distance) <= 0:
        raise ValueError('Invalid refinement geometry')
    target = math.atan2(dy, dx)
    angle = math.atan2(math.sin(target-yaw), math.cos(target-yaw))
    delta = distance-radius
    if abs(angle) > max_angle or abs(delta) > max_distance:
        raise ValueError('Refinement exceeds rotation or translation limit')
    return target, delta


def longitudinal_adjustment(pose: tuple, spill: tuple, radius: float,
                            lateral_tolerance: float, max_distance: float) -> float:
    """Return signed forward motion after rotation; reject excessive lateral error."""
    x, y, yaw = pose
    dx, dy = spill[0]-x, spill[1]-y
    forward = dx*math.cos(yaw)+dy*math.sin(yaw)
    lateral = -dx*math.sin(yaw)+dy*math.cos(yaw)
    if forward <= 0 or abs(lateral) > lateral_tolerance or abs(lateral) >= radius:
        raise ValueError('Refined spill outside longitudinal correction range')
    delta = forward-math.sqrt(radius*radius-lateral*lateral)
    if abs(delta) > max_distance:
        raise ValueError('Refinement exceeds translation limit')
    return delta
