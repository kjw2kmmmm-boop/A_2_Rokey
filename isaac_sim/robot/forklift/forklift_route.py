"""Waypoint commands for an Isaac Sim rear-steered forklift."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    reverse: bool = False


class RouteFollower:
    def __init__(self, waypoints):
        self.waypoints = tuple(waypoints)
        if not self.waypoints or any(not all(map(math.isfinite, (p.x, p.y))) for p in self.waypoints):
            raise ValueError("Provide finite XY waypoints.")
        self.index = 0
        self.status = "running"

    def update(self, x, y, yaw, blocked=False):
        if self.status in {"complete", "heading_error"}:
            return 0., 0.
        if blocked:
            self.status = "blocked"
            return 0., 0.
        self.status = "running"
        waypoint = self.waypoints[self.index]
        dx, dy = waypoint.x - x, waypoint.y - y
        distance = math.hypot(dx, dy)
        if distance <= .07:
            self.index += 1
            if self.index == len(self.waypoints):
                self.status = "complete"
            return 0., 0.
        direction = -1 if waypoint.reverse else 1
        travel_heading = yaw + (math.pi if waypoint.reverse else 0)
        error = math.atan2(math.sin(math.atan2(dy, dx) - travel_heading),
                           math.cos(math.atan2(dy, dx) - travel_heading))
        if abs(error) >= math.pi / 2:
            self.status = "heading_error"
            return 0., 0.
        curvature = 2 * math.sin(error) / max(.65, distance)
        # Sign is for a rear swivel joint with the chassis on body1.
        steer = direction * math.atan(1.19 * curvature)
        steer = min(max(steer, -math.pi/4), math.pi/4)
        speed = direction * min(.28, .8 * distance) * max(.25, math.cos(error))
        return speed, steer
