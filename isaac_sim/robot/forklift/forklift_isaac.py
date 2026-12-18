"""Isaac Sim 5.1 adapter for the native forklift_b wheel and swivel joints."""
import math
import traceback

import numpy as np
import omni.physics.tensors as tensors
import omni.physx
import omni.timeline
import omni.usd
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
from isaacsim.core.utils.types import ArticulationAction

from forklift_route import RouteFollower, Waypoint

# 재생 중 다른 스크립트가 물리 관절을 만들거나 지우면 PhysX 가 장면을 다시 읽고, 만들어 둔 물리 뷰가 무효가 된다
# (2026-12-18 108: 두 도구 청소 종료 때 관절 재생성 → 'Failed to get rigid body transforms from backend' 10분).
# 그때 뷰를 새로 만들어 같은 articulation·body 객체에 다시 붙인다. 계속 깨지면 이 횟수에서 실패로 끝낸다.
MAX_REBINDS = 20
BACKEND_ERROR_TEXT = "from backend"


def is_backend_error(error: Exception) -> bool:
    """물리 뷰가 무효가 되어 텐서 API 가 값을 못 읽을 때 나는 예외인지."""
    return BACKEND_ERROR_TEXT in str(error)


class IsaacForklift:
    def __init__(self, path="/World/Forklift"):
        self.stage = omni.usd.get_context().get_stage()
        if not self.stage or not self.stage.GetPrimAtPath(path).GetChild("body"):
            raise RuntimeError("Open forklift_navigation_review.usda and allow ForkliftB to load.")
        if not omni.timeline.get_timeline_interface().is_playing():
            raise RuntimeError("Press Play so Isaac Sim initializes the physics world.")
        self.articulation = SingleArticulation(prim_path=path)
        self.body = SingleRigidPrim(prim_path=path + "/body")
        self.physics_view = None
        self.rebinds = 0
        self._bind()
        self.drive = np.array([self.articulation.get_dof_index("back_wheel_drive")])
        self.swivel = np.array([self.articulation.get_dof_index("back_wheel_swivel")])
        self.route = None
        self.hold_angle = None
        self.on_result = None
        self.blocked = True
        self.failure = None
        self.on_error = None
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline_subscription = self.timeline.get_timeline_event_stream().create_subscription_to_pop(
            self._on_timeline)
        self.subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(self._step)

    def _bind(self):
        """물리 뷰를 새로 만들고 articulation·body 를 거기에 붙인다 (같은 객체라 다른 코드의 참조도 그대로 산다)."""
        view = tensors.create_simulation_view("numpy")
        if view is None:
            raise RuntimeError("PhysX 뷰를 초기화하지 못했습니다.")
        view.set_subspace_roots("/")
        self.articulation.initialize(physics_sim_view=view)
        self.body.initialize(physics_sim_view=view)
        self.physics_view = view

    def rebind(self, reason):
        """무효가 된 물리 뷰를 다시 만든다. MAX_REBINDS 를 넘으면 RuntimeError."""
        if self.rebinds >= MAX_REBINDS:
            raise RuntimeError(f"물리 뷰를 {MAX_REBINDS}번 다시 만들어도 계속 무효입니다: {reason}")
        self.rebinds += 1
        print(f"[지게차] 물리 뷰 다시 연결 ({self.rebinds}/{MAX_REBINDS}): {reason}")
        self._bind()

    def ensure_bound(self):
        """물리 뷰가 무효면 다시 만든다. 다시 만들었으면 True."""
        if self.physics_view is not None and self.physics_view.is_valid:
            return False
        self.rebind("물리 뷰 무효 (is_valid=False)")
        return True

    def follow(self, waypoints, on_result=None):
        if self.route is not None:
            raise RuntimeError("Wait for the active route to finish, or stop it first.")
        self.hold_angle = None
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

    def _hold(self):
        positions = self.articulation.get_joint_positions()
        if positions is None:
            raise RuntimeError("PhysX 승강·주행 관절 핸들이 해제되었습니다.")
        angle = float(positions[self.drive[0]])
        if self.hold_angle is None:
            self.hold_angle = angle
        rate = float(np.clip(4.0 * (self.hold_angle - angle), -0.15, 0.15))
        self.articulation.apply_action(ArticulationAction(
            joint_velocities=np.array([rate]), joint_indices=self.drive))

    def _on_timeline(self, event):
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            self.detach()

    def _step(self, _dt):
        if omni.usd.get_context().get_stage() != self.stage:
            self.detach()
            return
        if not self.timeline.is_playing():
            return
        try:
            if self.ensure_bound():
                return              # 다시 붙인 프레임은 건너뛴다 (새 뷰는 다음 스텝부터 값이 맞다)
            self._control_step()
        except Exception as exc:
            if is_backend_error(exc) and self.rebinds < MAX_REBINDS:
                try:
                    self.rebind(str(exc))
                    return
                except Exception as rebind_error:
                    exc = rebind_error
            self.failure = str(exc)
            callback = self.on_result
            self.detach()
            if self.on_error is not None:
                self.on_error(self.failure, traceback.format_exc())
            if callback is not None:
                callback("failed")

    def _control_step(self):
        if self.route is None or self.blocked:
            self._hold()
            return
        pos, q = self.body.get_world_pose()
        w, x, y, z = q
        body_yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        yaw = body_yaw + math.pi  # the authored forklift nose points toward local -X
        axle_x = pos[0] + .65 * math.cos(yaw)
        axle_y = pos[1] + .65 * math.sin(yaw)
        speed, steer = self.route.update(axle_x, axle_y, yaw, self.blocked)
        if speed == 0.0:
            self._hold()
        else:
            self.hold_angle = None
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
        if (omni.usd.get_context().get_stage() == self.stage
                and self.timeline.is_playing()
                and self.articulation.get_joint_positions() is not None):
            self._apply(0., 0.)

    def detach(self):
        self.subscription = None
        self.timeline_subscription = None
        try:
            self.stop()
        except Exception:
            # The simulation can release its handles during timeline shutdown.
            self.route = None
            self.on_result = None
