"""Isaac Sim 5.1 adapter for the native forklift_b wheel and swivel joints."""
import math
import time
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
# 그때 뷰를 새로 만들어 같은 articulation·body 객체에 다시 붙인다.
# 바로 다시 만든 뷰도 한동안 값을 못 읽는다 (2026-12-18 108: 매 스텝 재시도로 20번을 0.24 s 만에 다 쓰고 포기 →
# 지게차 분리, 청소 뒤 시퀀스 정지). 청소 쪽 팔 재연결은 2 s 기다린 뒤 성공했다. 그래서 시간 간격을 두고 다시 만들고,
# 이어서 실패한 시간이 REBIND_GIVE_UP_SEC 를 넘을 때만 포기한다. 시간은 실제 시간 (시뮬 시간은 이때 멈출 수 있다).
REBIND_RETRY_SEC = 0.5
REBIND_GIVE_UP_SEC = 20.0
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
        self.path = path
        self.articulation = SingleArticulation(prim_path=path)
        self.body = SingleRigidPrim(prim_path=path + "/body")
        self.physics_view = None
        self.rebinds = 0
        self.broken_since = None    # 물리 뷰가 깨진 뒤 아직 한 번도 정상 스텝을 못 한 동안의 시작 시각 (monotonic s)
        self.last_rebind = None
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
        """처음 연결: 물리 뷰를 새로 만들고 articulation·body 를 거기에 붙인다."""
        view = tensors.create_simulation_view("numpy")
        if view is None:
            raise RuntimeError("PhysX 뷰를 초기화하지 못했습니다.")
        view.set_subspace_roots("/")
        self.articulation.initialize(physics_sim_view=view)
        self.body.initialize(physics_sim_view=view)
        self.physics_view = view

    def _renew_handles(self):
        """articulation·body 객체를 새로 만들어 Isaac 공용 물리 뷰에 붙인다.

        기존 객체를 다시 initialize 하면 새 뷰를 줘도 계속 'from backend' 로 실패했다 (2026-12-18 109 재현:
        청소 연결이 공용 뷰를 새로 만든 뒤). 새로 만든 객체는 바로 읽혔다. 그래서 객체를 바꾼다.
        다른 코드는 driver.articulation / driver.body 를 그때그때 읽어야 한다 (객체를 따로 저장하지 않는다).
        """
        articulation = SingleArticulation(prim_path=self.path)
        body = SingleRigidPrim(prim_path=self.path + "/body")
        articulation.initialize()
        body.initialize()
        self.articulation, self.body = articulation, body
        self.physics_view = None    # 공용 뷰를 쓴다. 무효 여부는 읽기 예외로 안다
        # 정지 유지 각도는 새 핸들로 다시 잡는다. 예전 값을 쓰면 새로 읽은 바퀴 각도와 어긋나 차이를 메우려
        # 천천히 계속 굴렀다 (2026-12-18 108: 청소 뒤 51 s 동안 약 1 m 후진 → 재개 때 포크 인출 거부)
        self.hold_angle = None

    def rebind(self, reason):
        """무효가 된 물리 뷰를 다시 만든다. 깨진 지 REBIND_GIVE_UP_SEC 를 넘으면 RuntimeError."""
        now = time.monotonic()
        if self.broken_since is None:
            self.broken_since = now
        if now - self.broken_since > REBIND_GIVE_UP_SEC:
            raise RuntimeError(f"물리 뷰를 {REBIND_GIVE_UP_SEC:.0f} s 동안 다시 만들어도 계속 무효입니다: {reason}")
        self.rebinds += 1
        self.last_rebind = now
        print(f"[지게차] 물리 뷰 다시 연결 ({self.rebinds}번째, {now - self.broken_since:.1f} s): {reason}")
        self._renew_handles()

    def waiting_rebind(self):
        """다시 만든 뒤 REBIND_RETRY_SEC 가 아직 안 지났으면 True (그동안은 읽지도 다시 만들지도 않는다)."""
        return (self.broken_since is not None and self.last_rebind is not None
                and time.monotonic() - self.last_rebind < REBIND_RETRY_SEC)

    def ensure_bound(self):
        """물리 뷰가 무효면 다시 만든다. 다시 만들었으면 True."""
        if self.physics_view is None or self.physics_view.is_valid:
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
        if self.waiting_rebind():
            return                  # 새 뷰가 값을 읽을 수 있을 때까지 기다린다 (명령도 보내지 않음: 마지막 목표 유지)
        try:
            if self.ensure_bound():
                return
            self._control_step()
            if self.broken_since is not None:
                print(f"[지게차] 물리 뷰 복구 ({time.monotonic() - self.broken_since:.1f} s)")
                self.broken_since = None
        except Exception as exc:
            if is_backend_error(exc):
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
