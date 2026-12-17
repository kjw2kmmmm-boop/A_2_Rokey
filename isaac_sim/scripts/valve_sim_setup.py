"""
밸브 손잡이 물리 + ROS 연결 (Isaac Sim 5.x Script Editor). ROS 의 amr_control_node 와 함께 1차 통합에 쓴다.

하는 일
  1. src/solvent/config/valves.yaml 의 밸브마다 손잡이(레버·스템)를 질량·마찰이 있는 강체로 다시 만들고,
     회전 관절(0 ~ close_angle_deg, + 가 잠그는 쪽, 감쇠·마찰 있음)로 탱크(또는 월드)에 연결한다.
     원래 에셋 prim 은 숨기고 충돌만 끈다 (팀원 에셋 파일은 고치지 않는다: 열린 스테이지에만 덧붙인다).
  2. ROS 그래프: /m0609/joint_command (JointState) → 로봇 ArticulationController,
                 로봇 관절 → /m0609/joint_states (JointState)
  3. 밸브 각도를 /valve_states (JointState, name=밸브 ID, position=rad) 로 보낸다 (Isaac 안의 rclpy).
     rclpy 를 못 불러오면 콘솔에 각도만 출력한다 → amr_control 의 require_valve_feedback 를 false 로 해야 성공 처리됨

토픽 이름은 src/solvent/solvent/common/constants.py 와 같아야 한다 (Isaac 은 solvent 를 import 하지 않는다).

실행 (solvent_warehouse.usda 를 열고 로봇을 놓은 뒤):
    import sys, importlib
    sys.path.insert(0, '/저장소/isaac_sim/scripts')      # isaac_common/ 도 같은 폴더
    import valve_sim_setup as v
    importlib.reload(v)
    sim = v.start()                # 멈추기: sim.stop()
  ⚠ 시작할 때 재생 중이면 멈췄다가 다시 재생한다 (새 강체·관절을 처음부터 넣으려고)
  ⚠ 덧붙인 것(/World/ValveSim, 숨김)이 스테이지에 들어가므로 끝나고 Ctrl+S 로 저장하지 않는다

한계
  - 밸브 위치는 valves.yaml 값을 쓴다 (에셋에서 계산한 값. 씬에서 탱크를 옮기면 같이 바꾼다)
  - 탱크 위 밸브처럼 stop 이 null 인 밸브도 물리는 만든다 (팔이 닿지 않을 뿐)
"""
import math
import os
from pathlib import Path

import numpy as np

from isaac_common import articulation_utils, physics_utils as phys, ros2_bridge, sim_loop, usd_utils as usd
from isaac_common.transform_utils import make_pose, rot_to_quat_wxyz

# ── 설정 ──────────────────────────────────────────────────
VALVES_FILE = Path(__file__).resolve().parents[2] / 'src' / 'solvent' / 'config' / 'valves.yaml'
SIM_ROOT = '/World/ValveSim'
GRAPH_PATH = '/World/ValveSim/ROSGraph'
ROBOT_PATH = None                       # None 이면 joint_1 이 있는 articulation root 를 찾는다
ARM_JOINT_NAME = 'joint_1'
JOINT_COMMAND_TOPIC = '/m0609/joint_command'
JOINT_STATES_TOPIC = '/m0609/joint_states'
VALVE_STATES_TOPIC = '/valve_states'
VALVE_PUBLISH_HZ = 20.0
PRINT_STEP_RAD = math.radians(10.0)     # 각도가 이만큼 바뀔 때만 콘솔에 찍는다
MAKE_ARM_GRAPH = True                   # 로봇에 이미 joint_command 그래프가 있으면 False

NODE_SUB_JOINT_STATE = 'isaacsim.ros2.bridge.ROS2SubscribeJointState'
NODE_PUB_JOINT_STATE = 'isaacsim.ros2.bridge.ROS2PublishJointState'
NODE_ARTICULATION_CONTROLLER = 'isaacsim.core.nodes.IsaacArticulationController'


def _load_config() -> dict:
    try:
        import yaml
    except ImportError as error:
        raise RuntimeError('Isaac Python 에 PyYAML 이 없습니다') from error
    data = yaml.safe_load(VALVES_FILE.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or not data.get('valves'):
        raise RuntimeError(f'{VALVES_FILE} 에 valves: 가 없습니다')
    return data


def _axis_frame(pivot: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """관절 프레임 (월드): x = 회전축, 원점 = pivot. USD 회전 관절 axis 'X' 와 맞춘다."""
    x = axis / np.linalg.norm(axis)
    helper = np.array([0.0, 0.0, 1.0]) if abs(x[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    y = np.cross(helper, x)
    y /= np.linalg.norm(y)
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack([x, y, np.cross(x, y)])
    frame[:3, 3] = pivot
    return frame


def _set_joint_local(joint, which: int, local: np.ndarray) -> None:
    from pxr import Gf
    w, x, y, z = rot_to_quat_wxyz(local[:3, :3])
    pos = Gf.Vec3f(*(float(v) for v in local[:3, 3]))
    rot = Gf.Quatf(float(w), Gf.Vec3f(float(x), float(y), float(z)))
    if which == 0:
        joint.CreateLocalPos0Attr(pos)
        joint.CreateLocalRot0Attr(rot)
    else:
        joint.CreateLocalPos1Attr(pos)
        joint.CreateLocalRot1Attr(rot)


def _copy_shape(stage, src, path: str, local: np.ndarray):
    """에셋의 Cube/Cylinder 하나를 같은 모양·재질로 path 에 만든다 (local: 새 부모 기준 4x4, 크기 포함)."""
    from pxr import UsdGeom, UsdShade
    kind = src.GetTypeName()
    if kind == 'Cube':
        dst = UsdGeom.Cube.Define(stage, path)
        dst.CreateSizeAttr(UsdGeom.Cube(src).GetSizeAttr().Get())
    elif kind == 'Cylinder':
        dst = UsdGeom.Cylinder.Define(stage, path)
        cyl = UsdGeom.Cylinder(src)
        dst.CreateRadiusAttr(cyl.GetRadiusAttr().Get())
        dst.CreateHeightAttr(cyl.GetHeightAttr().Get())
        dst.CreateAxisAttr(cyl.GetAxisAttr().Get())
    else:
        raise RuntimeError(f'{src.GetPath()}: Cube/Cylinder 만 옮길 수 있습니다 ({kind})')
    usd.set_matrix_pose(dst.GetPrim(), local)
    material = UsdShade.MaterialBindingAPI(src).ComputeBoundMaterial()[0]
    if material:
        UsdShade.MaterialBindingAPI.Apply(dst.GetPrim()).Bind(material)
    return dst.GetPrim()


def _hide(prim) -> None:
    from pxr import UsdGeom, UsdPhysics
    UsdGeom.Imageable(prim).MakeInvisible()
    if prim.HasAPI(UsdPhysics.CollisionAPI):
        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)


def _static_colliders(stage, root_path: str) -> list:
    from pxr import UsdPhysics
    return [p.GetPath().pathString for p in usd.iter_descendants(stage.GetPrimAtPath(root_path))
            if p.HasAPI(UsdPhysics.CollisionAPI)]


class ValveHandle:
    """밸브 하나: 새 손잡이 강체 + 회전 관절. angle_rad() 로 지금 돌아간 각도."""

    def __init__(self, stage, valve_id: str, item: dict, defaults: dict, friction_material):
        """에셋 손잡이를 강체로 다시 만들고 관절을 단다. 에셋 prim 이 없으면 RuntimeError."""
        from pxr import PhysxSchema, Sdf, UsdGeom, UsdPhysics
        self.valve_id = valve_id
        sim = item['sim']
        root = f'{SIM_ROOT}/{valve_id}'
        usd.remove_prim_if_exists(stage, root)
        pivot = np.array(item['pivot_m'], float)
        axis = np.array(item['axis'], float)
        self.handle_path = f'{root}/Handle'
        handle_world = make_pose(pivot)
        handle = UsdGeom.Xform.Define(stage, self.handle_path).GetPrim()
        for part in sim['parts']:
            src = stage.GetPrimAtPath(f"{sim['prim']}/{part}")
            if not src.IsValid():
                raise RuntimeError(f'[{valve_id}] 에셋 손잡이 {sim["prim"]}/{part} 가 없습니다 (씬 확인)')
            world = usd.world_transform(stage, src.GetPath().pathString)
            phys.add_collision(_copy_shape(stage, src, f'{self.handle_path}/{part}',
                                           np.linalg.inv(handle_world) @ world))
            _hide(src)
        open_deg = float(item.get('close_angle_deg', 90.0)) if valve_id.endswith('_Outlet') else 0.0
        if open_deg != 0.0:
            axis_u = axis / np.linalg.norm(axis)
            c, s = math.cos(math.radians(open_deg)), math.sin(math.radians(open_deg))
            kx, ky, kz = axis_u
            rot = np.array([
                [c + kx * kx * (1 - c), kx * ky * (1 - c) - kz * s, kx * kz * (1 - c) + ky * s],
                [ky * kx * (1 - c) + kz * s, c + ky * ky * (1 - c), ky * kz * (1 - c) - kx * s],
                [kz * kx * (1 - c) - ky * s, kz * ky * (1 - c) + kx * s, c + kz * kz * (1 - c)],
            ])
            spawn_pose = handle_world.copy()
            spawn_pose[:3, :3] = rot
            usd.set_matrix_pose(handle, spawn_pose)
        else:
            usd.set_matrix_pose(handle, handle_world)
        phys.make_rigid_body(handle, float(sim['handle_mass_kg']))
        phys.bind_physics_material(handle, friction_material)

        joint_world = _axis_frame(pivot, axis)
        joint = UsdPhysics.RevoluteJoint.Define(stage, f'{root}/Joint')
        joint.CreateAxisAttr('X')
        self.body0 = sim.get('body0') or ''
        if self.body0:
            if not stage.GetPrimAtPath(self.body0).IsValid():
                raise RuntimeError(f'[{valve_id}] body0 {self.body0} 가 없습니다')
            joint.CreateBody0Rel().SetTargets([Sdf.Path(self.body0)])
            body0_world = usd.world_transform(stage, self.body0)
        else:
            body0_world = np.eye(4)
            # 월드에 고정된 밸브 몸통 충돌과 처음부터 겹치지 않게 (스템이 몸통 안에 들어가 있다)
            phys.filter_collisions(handle, _static_colliders(stage, str(Sdf.Path(sim['prim']).GetParentPath())))
        joint.CreateBody1Rel().SetTargets([Sdf.Path(self.handle_path)])
        self.local0 = np.linalg.inv(body0_world) @ joint_world
        self.local1 = np.linalg.inv(handle_world) @ joint_world
        _set_joint_local(joint, 0, self.local0)
        _set_joint_local(joint, 1, self.local1)
        joint.CreateLowerLimitAttr(0.0)
        joint.CreateUpperLimitAttr(float(item.get('close_angle_deg', 90.0)))
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'angular')
        drive.CreateTypeAttr('force')
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(float(defaults.get('joint_damping', 0.02)))
        PhysxSchema.PhysxJointAPI.Apply(joint.GetPrim()).CreateJointFrictionAttr(
            float(defaults.get('joint_friction', 0.05)))

    def angle_rad(self, body_world) -> float:
        """손잡이가 처음 자세에서 회전축 둘레로 돈 각도 (rad, +가 잠그는 쪽)."""
        b0 = body_world(self.body0) if self.body0 else np.eye(4)
        j0 = b0 @ self.local0
        j1 = body_world(self.handle_path) @ self.local1
        rel = j0[:3, :3].T @ j1[:3, :3]
        return math.atan2(rel[2, 1], rel[1, 1])


class ValveSim:
    """밸브 물리 + ROS 그래프 + 밸브 각도 발행. stop() 으로 끝낸다."""

    def __init__(self):
        """타임라인을 멈추고 밸브·그래프를 만든다."""
        import omni.timeline
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing():
            timeline.stop()
        self.stage = usd.get_stage()
        config = _load_config()
        defaults = config.get('sim_defaults', {})
        usd.remove_prim_if_exists(self.stage, SIM_ROOT)
        material = phys.make_physics_material(self.stage, f'{SIM_ROOT}/HandleFriction',
                                              defaults.get('static_friction', 0.9),
                                              defaults.get('dynamic_friction', 0.8))
        self.valves = [ValveHandle(self.stage, name, item, defaults, material)
                       for name, item in config['valves'].items()]
        print(f'[밸브] 손잡이 물리 {len(self.valves)}개: {", ".join(v.valve_id for v in self.valves)}')
        if MAKE_ARM_GRAPH:
            self._make_arm_graph()
        self._ros = self._start_rclpy()
        self._since_publish = 0.0
        self._printed = {}
        self._is_rigid = {}         # 경로 → 강체 여부 (PhysX 에 물어볼지)
        self.loop = sim_loop.UpdateLoop(self._on_update, 'valve_sim').start()
        timeline.play()

    def _robot_path(self) -> str:
        if ROBOT_PATH:
            return ROBOT_PATH
        from pxr import UsdPhysics
        for prim in self.stage.Traverse():
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI) and \
                    articulation_utils.find_joints(prim, [ARM_JOINT_NAME]):
                return prim.GetPath().pathString
        raise RuntimeError(f'{ARM_JOINT_NAME} 가 있는 로봇(articulation root)을 찾지 못했습니다. ROBOT_PATH 를 정하세요')

    def _make_arm_graph(self) -> None:
        ros2_bridge.enable_extension()
        robot = self._robot_path()
        edits = {
            'create': [('OnTick', ros2_bridge.NODE_ON_TICK), ('Context', ros2_bridge.NODE_CONTEXT),
                       ('SimTime', ros2_bridge.NODE_READ_SIM_TIME),
                       ('SubCommand', NODE_SUB_JOINT_STATE), ('Controller', NODE_ARTICULATION_CONTROLLER),
                       ('PubStates', NODE_PUB_JOINT_STATE)],
            'connect': [
                ('OnTick.outputs:tick', 'SubCommand.inputs:execIn'),
                ('Context.outputs:context', 'SubCommand.inputs:context'),
                ('SubCommand.outputs:execOut', 'Controller.inputs:execIn'),
                ('SubCommand.outputs:jointNames', 'Controller.inputs:jointNames'),
                ('SubCommand.outputs:positionCommand', 'Controller.inputs:positionCommand'),
                ('SubCommand.outputs:velocityCommand', 'Controller.inputs:velocityCommand'),
                ('SubCommand.outputs:effortCommand', 'Controller.inputs:effortCommand'),
                ('OnTick.outputs:tick', 'PubStates.inputs:execIn'),
                ('Context.outputs:context', 'PubStates.inputs:context'),
                ('SimTime.outputs:simulationTime', 'PubStates.inputs:timeStamp'),
            ],
            'values': [
                ('SubCommand.inputs:topicName', JOINT_COMMAND_TOPIC),
                ('Controller.inputs:targetPrim', robot),
                ('PubStates.inputs:topicName', JOINT_STATES_TOPIC),
                ('PubStates.inputs:targetPrim', robot),
            ],
        }
        ros2_bridge.apply_graph_edits(self.stage, GRAPH_PATH, edits)
        print(f'[밸브] ROS 그래프: {JOINT_COMMAND_TOPIC} → {robot}, 관절 → {JOINT_STATES_TOPIC}')

    def _start_rclpy(self):
        try:
            import rclpy
            from sensor_msgs.msg import JointState
        except ImportError as error:
            print(f'[밸브] ⚠ Isaac 안에서 rclpy 를 못 불러와 {VALVE_STATES_TOPIC} 를 보내지 않습니다: {error}')
            return None
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node(f'valve_sim_{os.getpid()}')
        return node, node.create_publisher(JointState, VALVE_STATES_TOPIC, 10), JointState

    def _body_world(self, path: str) -> np.ndarray:
        """
        강체면 PhysX 자세, 아니거나 PhysX 값이 비정상이면 USD 자세 (4x4).

        2026-12-17 Isaac: 탱크 루트에 강체가 겹쳐 붙은 씬에서 PhysX 가 ret_val True 와 함께 쓰레기 값(위치 2e7,
        회전 4e-41)을 돌려줘 각도가 ±180° 로 튀었다. 그래서 값이 유한하고 쿼터니언 크기가 1 일 때만 믿는다.
        """
        from omni.physx import get_physx_interface
        from pxr import UsdPhysics
        if path not in self._is_rigid:
            prim = self.stage.GetPrimAtPath(path)
            self._is_rigid[path] = bool(prim) and prim.HasAPI(UsdPhysics.RigidBodyAPI)
        if self._is_rigid[path]:
            pose = get_physx_interface().get_rigidbody_transformation(path)
            if pose and pose.get('ret_val'):
                position = np.asarray(tuple(pose['position']), dtype=float)
                x, y, z, w = pose['rotation']
                quat = np.array([w, x, y, z], dtype=float)
                if np.isfinite(position).all() and np.isfinite(quat).all() and abs(np.linalg.norm(quat) - 1.0) < 1e-3:
                    return make_pose(tuple(position), tuple(quat))
        return usd.world_transform(self.stage, path)

    def _on_update(self, dt: float) -> None:
        self._since_publish += dt
        if self._since_publish < 1.0 / VALVE_PUBLISH_HZ:
            return
        self._since_publish = 0.0
        angles = {v.valve_id: v.angle_rad(self._body_world) for v in self.valves}
        for valve_id, angle in angles.items():
            # 10° 넘게 바뀔 때만 출력. 칸(//10)으로 나누면 ±180° 경계에서 -180·180 을 오가며 매번 찍혔다
            if abs(math.remainder(angle - self._printed.get(valve_id, 0.0), 2 * math.pi)) >= PRINT_STEP_RAD:
                self._printed[valve_id] = angle
                print(f'[밸브] {valve_id} {math.degrees(angle):.0f}°')
        if self._ros is not None:
            node, publisher, joint_state = self._ros
            msg = joint_state()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = list(angles)
            msg.position = [float(a) for a in angles.values()]
            publisher.publish(msg)

    def stop(self) -> None:
        """각도 발행을 멈춘다 (만든 물리·그래프는 스테이지에 남는다)."""
        self.loop.stop()
        if self._ros is not None:
            self._ros[0].destroy_node()
            self._ros = None
        print('[밸브] 멈춤')


def start() -> ValveSim:
    """밸브 물리·ROS 연결을 만들고 재생한다."""
    return ValveSim()
