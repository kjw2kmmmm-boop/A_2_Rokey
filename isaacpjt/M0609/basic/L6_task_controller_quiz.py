"""[L6 연습문제] 큐브를 바라보는 로봇

실행: isaac_python L6_cube_tracking_grounded.py
"""
from pathlib import Path
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]
CUBE_SIZE = 0.0515
CUBE_POSITION = np.array([0.45, 0.2, CUBE_SIZE / 2])


ROBOT_PRIM = "/World/m0609_rg2_d455"
BASE_Z_OFFSET = 0.0  # additional vertical adjustment (m)


def fix_robot_base():
    """Find the root rigid body and attach it to the world."""
    stage = omni.usd.get_context().get_stage()
    robot_prim = stage.GetPrimAtPath(ROBOT_PRIM)
    prims = list(Usd.PrimRange(robot_prim))
    bodies = {p.GetPath(): p for p in prims
              if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    children = set()
    world_joints = []
    for p in prims:
        if not p.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(p)
        if not j.GetJointEnabledAttr().Get():
            # A disabled fixed world joint can be reused below.
            if not p.IsA(UsdPhysics.FixedJoint):
                continue
        a = j.GetBody0Rel().GetTargets()
        b = j.GetBody1Rel().GetTargets()
        if a and b and j.GetJointEnabledAttr().Get():
            children.update(t for t in b if t in bodies)
        if p.IsA(UsdPhysics.FixedJoint) and bool(a) != bool(b):
            targets = a or b
            if len(targets) == 1 and targets[0] in bodies:
                world_joints.append((j, targets[0]))

    roots = set(bodies) - children
    if len(roots) != 1:
        raise RuntimeError(f"Cannot uniquely identify base link: {roots}")
    base_path = next(iter(roots))
    base = bodies[base_path]
    # Measure only the base geometry, not the entire arm.
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(),
                            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
                            useExtentsHint=False)
    bound = cache.ComputeWorldBound(base).ComputeAlignedRange()
    if bound.IsEmpty():
        raise RuntimeError(f"Base geometry bounds unavailable: {base_path}")
    bottom_z = float(bound.GetMin()[2])
    # Translate the complete robot in world Z before creating the anchor.
    xform = UsdGeom.Xformable(robot_prim)
    parent_world = xform.ComputeParentToWorldTransform(Usd.TimeCode.Default())
    world_delta = Gf.Vec3d(0, 0, -bottom_z + BASE_Z_OFFSET)
    local_delta = world_delta if xform.GetResetXformStack() else parent_world.GetInverse().TransformDir(world_delta)
    local = xform.GetLocalTransformation()
    # Preserve the original transform; add translation in parent coordinates.
    local.SetTranslateOnly(local.ExtractTranslation() + local_delta)
    reset_stack = xform.GetResetXformStack()
    xform.MakeMatrixXform().Set(local)
    xform.SetResetXformStack(reset_stack)

    existing = [j for j, path in world_joints if path == base_path]
    if len(existing) > 1:
        raise RuntimeError("Multiple world fixed joints on base link")
    joint = existing[0] if existing else UsdPhysics.FixedJoint.Define(stage, ROBOT_PRIM + "/WorldFixedJoint")
    # Re-author both sides even for existing anchors, so no old height remains.
    joint.CreateBody0Rel().SetTargets([])
    joint.CreateBody1Rel().SetTargets([base_path])
    joint.CreateJointEnabledAttr().Set(True)
    joint.CreateExcludeFromArticulationAttr().Set(False)
    transform = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    pos = transform.ExtractTranslation()
    quat = transform.ExtractRotationQuat()
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*pos))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(float(quat.GetReal()), Gf.Vec3f(*quat.GetImaginary())))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, Gf.Vec3f(0, 0, 0)))
    print(f"Base bottom before correction: {bottom_z:.6f} m")
    print(f"Base anchor world position: {pos}")
    # Place articulation root on the robot container for fixed-base parsing.
    for p in prims:
        if p != robot_prim and p.HasAPI(UsdPhysics.ArticulationRootAPI):
            p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    UsdPhysics.ArticulationRootAPI.Apply(robot_prim)
    print(f"Fixed base: {base_path}")


# (가) Task: 로봇과 큐브의 장면, 초기 자세, 관측값
class RobotEnvTask(BaseTask):
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        fix_robot_base()
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._cube = scene.add(DynamicCuboid(
            prim_path="/World/Cube",
            name="cube",
            position=CUBE_POSITION,
            size=CUBE_SIZE,
            color=np.array([0.0, 0.0, 1.0]),
        ))
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

    def get_observations(self):
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": self._cube.get_world_pose()[0]},
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
        }


# (나) Controller: 큐브의 방향으로 joint_1 회전
class CubeTrackingController(BaseController):
    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self.goal_deg = 0.0

    def forward(self, current_arm, cube_position):
        x, y = cube_position[:2]
        # 원점에서는 방향이 정의되지 않으므로 현재 각도를 유지
        if np.hypot(x, y) > 1e-6:
            self.goal_deg = np.degrees(np.arctan2(y, x))
        else:
            self.goal_deg = np.degrees(current_arm[0])
        goal_arm = np.radians(HOME_DEG)
        goal_arm[0] = np.radians(self.goal_deg)
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# (다) 등록과 준비
world = World(stage_units_in_meters=1.0)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
task = RobotEnvTask(name="robot_env")
world.add_task(task)
world.reset()
params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = CubeTrackingController("cube_tracking_controller", arm_indices=arm)

# 3. 메인 루프: 관측 -> 계산 -> 명령
reset_needed = False
frame = 0
while simulation_app.is_running():
    world.step(render=True)
    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        if reset_needed:
            world.reset()
            controller.reset()
            frame = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")
        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        cube_position = observations[cube_name]["position"]
        action = controller.forward(current_arm, cube_position)
        robot.apply_action(action)
        frame += 1
        if frame % 60 == 0:
            x, y, z = cube_position
            print(f"{frame:4d} 프레임 | 큐브 x {x:5.2f} y {y:5.2f} m | joint_1 {np.degrees(current_arm[0]):6.1f} deg")

simulation_app.close()