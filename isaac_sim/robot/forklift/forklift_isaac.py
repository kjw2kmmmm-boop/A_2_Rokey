"""Isaac Sim 5.1 adapter for the native forklift_b wheel and swivel joints."""
import math

import numpy as np
import omni.physx
import omni.timeline
import omni.usd
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
from isaacsim.core.utils.types import ArticulationAction

from forklift_route import RouteFollower, Waypoint


class IsaacForklift:
    def __init__(self, path="/World/Forklift"):
        self.stage = omni.usd.get_context().get_stage()
        if not self.stage or not self.stage.GetPrimAtPath(path).GetChild("body"):
            raise RuntimeError("Open forklift_navigation_review.usda and allow ForkliftB to load.")
        if not omni.timeline.get_timeline_interface().is_playing():
            raise RuntimeError("Press Play so Isaac Sim initializes the physics world.")
        self.articulation = SingleArticulation(prim_path=path)
        self.body = SingleRigidPrim(prim_path=path + "/body")
        self.articulation.initialize()
        self.body.initialize()
        self.drive = np.array([self.articulation.get_dof_index("back_wheel_drive")])
        self.swivel = np.array([self.articulation.get_dof_index("back_wheel_swivel")])
        self.route = None
        self.on_result = None
        self.blocked = True
        self.subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(self._step)

    def follow(self, waypoints, on_result=None):
        if self.route is not None:
            raise RuntimeError("Wait for the active route to finish, or stop it first.")
        self.route = RouteFollower(waypoints)
        self.on_result = on_result

    def set_obstacle(self, occupied):
        self.blocked = bool(occupied)

    def _apply(self, speed, steer):
        # The rear joint binds wheel as body0. Its positive drive rolls toward vehicle rear.
        wheel_rate = -speed / (.16 * .8)
        self.articulation.apply_action(ArticulationAction(
            joint_velocities=np.array([wheel_rate]), joint_indices=self.drive))
        self.articulation.apply_action(ArticulationAction(
            joint_positions=np.array([steer]), joint_indices=self.swivel))

    def _step(self, _dt):
        if omni.usd.get_context().get_stage() != self.stage or not omni.timeline.get_timeline_interface().is_playing():
            return
        if self.route is None:
            self._apply(0., 0.)
            return
        pos, q = self.body.get_world_pose()
        w, x, y, z = q
        body_yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        yaw = body_yaw + math.pi  # the authored forklift nose points toward local -X
        axle_x = pos[0] + .65 * math.cos(yaw)
        axle_y = pos[1] + .65 * math.sin(yaw)
        speed, steer = self.route.update(axle_x, axle_y, yaw, self.blocked)
        self._apply(speed, steer)
        status = self.route.status
        if status in {"complete", "heading_error"}:
            callback, self.on_result = self.on_result, None
            self.route = None
            if callback is not None:
                callback("ok" if status == "complete" else "failed")

    def stop(self):
        self.route = None
        self.on_result = None
        if omni.timeline.get_timeline_interface().is_playing():
            self._apply(0., 0.)

    def detach(self):
        self.stop()
        self.subscription = None
