"""[Color Sorting] Pick & Place FSM + ROS2 색상 감지 (PC A: Isaac Sim)

- Wrist Camera RGB 영상을 `/rgb` (`sensor_msgs/msg/Image`) 로 발행 (타임스탬프 포함 -> ros2 bag 기록/재생 호환)
- PC B가 판별한 색상 결과 `/color_id` (`std_msgs/msg/Int32`, 1=파랑, 2=초록) 를 구독하여 해당 마커 위치에 Place

실행 (PC A):
    echo $ROS_DOMAIN_ID
    isaac_ros
    cd ~/cobot3_ws/isaacpjt/M0609/color_sorting
    isaac_python pick_place_color.py

ros2 bag 기록/재생 예시:
    ros2 bag record /rgb -o rgb_bag
    ros2 bag play rgb_bag --loop
"""

from pathlib import Path
import random

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({
    "headless": False,
    "extra_args": ["--/log/level=error", "--/log/outputStreamLevel=error"],
})

# ============================================================
# 2. Isaac 모듈 & ROS2 브릿지 활성화
# ============================================================
import carb
carb.settings.get_settings().set("/log/outputStreamLevel", "error")
import numpy as np
import omni.kit.commands
import omni.replicator.core as rep
import omni.usd
from omni.kit.viewport.utility import create_viewport_window
from pxr import Sdf, UsdGeom

from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid, VisualCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator

enable_extension("isaacsim.ros2.bridge")

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

# ============================================================
# 3. 상수 설정
# ============================================================
ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

# 관절 목표 자세 (deg)
HOME_DEG = [0, 0, 0, 0, 0, 0]             # 시작 자세: 로봇 팔이 똑바로 서서 그리퍼가 하늘을 바라봄
ABOVE_PICK_DEG = [0, 12, 83, 0, 85, 0]    # 픽업 위치 위 (카메라로 큐브 관측 자세 겸용)
PICK_DEG = [0, 18, 101, 0, 61, 0]         # 큐브를 집는 자세

ABOVE_BLUE_DEG = [75, 12, 83, 0, 85, 0]   # 파란 마커 위 (+y 먼 왼쪽)
PLACE_BLUE_DEG = [75, 18, 101, 0, 61, 0]  # 파란 마커 내려놓기

ABOVE_GREEN_DEG = [-75, 12, 83, 0, 85, 0]   # 초록 마커 위 (-y 먼 오른쪽)
PLACE_GREEN_DEG = [-75, 18, 101, 0, 61, 0]  # 초록 마커 내려놓기

# 물체 위치 (m)
CUBE_SIZE = 0.0515
PICK_RADIUS = 0.45
PICK_YAW_RANGE_DEG = (-15.0, 15.0)  # 시작 시 랜덤 각도 범위 (deg)

BLUE_RGB = (0.0, 0.0, 1.0)
GREEN_RGB = (0.0, 1.0, 0.0)

BLUE_MARKER_POS = np.array([0.12, 0.43, 0.001])
GREEN_MARKER_POS = np.array([0.12, -0.43, 0.001])

TOLERANCE_DEG = 2.5
MAX_STEP_DEG = 0.3  # 프레임당 최대 이동 각도 (deg/frame, 60fps 기준 약 18 deg/s 로 서서히 이동)
ARM_SETTLE_FRAMES = 360  # 목표 명령 도달 후 물리적 접촉 등으로 미세 오차가 남아도 최대 6초 후 다음 단계 진행
GRIPPER_FRAMES = 60
PUBLISH_EVERY_N_FRAMES = 3  # 60fps 기준 약 20Hz로 /rgb 발행


# ============================================================
# 4. ROS2 통신 노드 (/rgb 발행, /color_id 구독)
# ============================================================
class ColorSortingRosNode(Node):
    """Isaac Sim에서 /rgb 이미지를 발행하고 PC B로부터 /color_id를 수신하는 ROS2 노드"""

    def __init__(self):
        super().__init__("isaac_color_sorting_node")
        self.rgb_pub = self.create_publisher(Image, "/rgb", 10)
        self.color_sub = self.create_subscription(
            Int32, "/color_id", self._color_callback, 10
        )
        self.detected_color_id = None  # 1: 파랑, 2: 초록
        self._first_pub_logged = False
        self._peer_connected_logged = False
        self._last_rx_color = None
        print("[ROS2] 노드 시작 | 발행 토픽: /rgb | 구독 토픽: /color_id (다른 PC 연결 대기 중...)")

    def check_peer_connection(self):
        """다른 PC(PC B)의 /rgb 구독자 또는 /color_id 발행자가 연결되면 로그를 출력한다."""
        if self._peer_connected_logged:
            return
        rgb_subs = self.count_subscribers("/rgb")
        color_pubs = self.count_publishers("/color_id")
        if rgb_subs > 0 or color_pubs > 0:
            print(
                f"[ROS2] 다른 PC(PC B)와 연동 확인! "
                f"(/rgb 구독자: {rgb_subs}개, /color_id 발행자: {color_pubs}개)"
            )
            self._peer_connected_logged = True

    def _color_callback(self, msg: Int32):
        if msg.data != self._last_rx_color:
            label = "파랑" if msg.data == 1 else "초록" if msg.data == 2 else "미감지"
            print(f"[ROS2] /color_id 구독 수신 -> {msg.data} ({label})")
            self._last_rx_color = msg.data
        if msg.data in (1, 2):
            self.detected_color_id = msg.data

    def publish_rgb(self, rgb_array: np.ndarray):
        if rgb_array is None or rgb_array.size == 0 or rgb_array.ndim < 3:
            return
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "wrist_camera"
        msg.height, msg.width = int(rgb_array.shape[0]), int(rgb_array.shape[1])
        msg.encoding = "rgb8"
        msg.is_bigendian = False
        msg.step = msg.width * 3
        msg.data = np.ascontiguousarray(rgb_array[:, :, :3], dtype=np.uint8).tobytes()
        self.rgb_pub.publish(msg)
        if not self._first_pub_logged:
            print(f"[ROS2] /rgb 영상 발행 시작! ({msg.width}x{msg.height})")
            self._first_pub_logged = True

    def reset_color(self):
        self.detected_color_id = None
        self._last_rx_color = None


# ============================================================
# 5. Task: 로봇, 큐브 1개(시작 시 랜덤 색상/위치), 마커 2개 구성
# ============================================================
class ColorSortingTask(BaseTask):
    """M0609 + RG2 + 랜덤 큐브 1개 및 Place 마커 2개 환경"""

    def set_up_scene(self, scene):
        super().set_up_scene(scene)

        # 파란 격자 바닥 대신 깔끔한 순백/밝은 회색 바닥만 사용 (카메라 오인식 방지)
        scene.add(
            FixedCuboid(
                prim_path="/World/WhiteFloor",
                name="white_floor",
                position=np.array([0.0, 0.0, -0.05]),
                scale=np.array([20.0, 20.0, 0.1]),
                size=1.0,
                color=np.array([0.9, 0.9, 0.9]),
            )
        )

        add_reference_to_stage(
            usd_path=str(ROBOT_USD),
            prim_path="/World/m0609_rg2_d455",
        )

        gripper = ParallelGripper(
            end_effector_prim_path="/World/m0609_rg2_d455/gripper_body",
            joint_prim_names=["finger_joint"],
            joint_opened_positions=np.array([0.0]),
            joint_closed_positions=np.array([1.0]),
            use_mimic_joints=True,
        )

        self._robot = scene.add(
            SingleManipulator(
                prim_path="/World/m0609_rg2_d455",
                name="m0609",
                end_effector_prim_path="/World/m0609_rg2_d455/gripper_body",
                gripper=gripper,
            )
        )

        # 큐브 1개만 생성 (Play 전에는 바닥 아래 숨겨두고, Play 시작 시 랜덤 색상/위치로 나타남)
        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/Cube",
                name="cube",
                position=np.array([PICK_RADIUS, 0.0, -10.0]),
                scale=np.array([CUBE_SIZE] * 3),
                size=1.0,
                color=np.array(BLUE_RGB),
            )
        )
        UsdGeom.Imageable(self._cube.prim).MakeInvisible()

        # Place 목표 마커 (바닥 패드 - 큐브와 동일한 순수 파랑/초록 색상)
        scene.add(
            VisualCuboid(
                prim_path="/World/BlueMarker",
                name="blue_marker",
                position=BLUE_MARKER_POS,
                scale=np.array([0.10, 0.10, 0.002]),
                size=1.0,
                color=np.array(BLUE_RGB),
            )
        )
        scene.add(
            VisualCuboid(
                prim_path="/World/GreenMarker",
                name="green_marker",
                position=GREEN_MARKER_POS,
                scale=np.array([0.10, 0.10, 0.002]),
                size=1.0,
                color=np.array(GREEN_RGB),
            )
        )

        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)
        self._robot.gripper.set_joint_positions(
            self._robot.gripper.joint_opened_positions
        )
        # 시작 전(Stop 상태)에는 큐브를 바닥 아래로 숨겨둠
        self._cube.set_world_pose(position=np.array([PICK_RADIUS, 0.0, -10.0]))
        UsdGeom.Imageable(self._cube.prim).MakeInvisible()

    def spawn_random_cube(self) -> float:
        """Play 시작 시 큐브 1개를 랜덤 색상(파랑/초록)과 랜덤 위치로 불러온다."""
        target = random.choice(["blue", "green"])
        rgb = BLUE_RGB if target == "blue" else GREEN_RGB

        # 색상 적용 (PreviewSurface 머티리얼 + DisplayColor)
        mat = self._cube.get_applied_visual_material()
        if mat is not None and hasattr(mat, "set_color"):
            mat.set_color(np.array(rgb))
        UsdGeom.Gprim(self._cube.prim).GetDisplayColorAttr().Set([rgb])

        # 랜덤 위치 계산 (로봇 정면 부채꼴 영역)
        yaw_deg = random.uniform(*PICK_YAW_RANGE_DEG)
        yaw_rad = np.radians(yaw_deg)
        pos = np.array([
            PICK_RADIUS * np.cos(yaw_rad),
            PICK_RADIUS * np.sin(yaw_rad),
            CUBE_SIZE / 2.0,
        ])
        self._cube.set_world_pose(position=pos, orientation=np.array([1.0, 0.0, 0.0, 0.0]))
        self._cube.set_linear_velocity(np.zeros(3))
        self._cube.set_angular_velocity(np.zeros(3))
        UsdGeom.Imageable(self._cube.prim).MakeVisible()

        print(f"[Task] 큐브 스폰 완료 -> 색상: {target}, 위치: x={pos[0]:.3f}, y={pos[1]:.3f} (yaw={yaw_deg:.1f}°)")
        return yaw_deg

    def get_observations(self):
        return {
            self._robot.name: {
                "joint_positions": self._robot.get_joint_positions(),
            },
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
        }


# ============================================================
# 6. FSM Controller: 색상 수신 -> Pick -> 색상별 Place
# ============================================================
class PickPlaceFSMController(BaseController):
    """WAIT_COLOR -> PICK -> PLACE -> RETURN_HOME 상태 머신"""

    def __init__(self, name, gripper, arm_indices):
        super().__init__(name)
        self._gripper = gripper
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self.state = "WAIT_COLOR"
        self._color_id = None
        self._frames = 0
        self._pick_yaw_deg = 0.0
        self._cmd_deg = np.array(HOME_DEG, dtype=float)
        self._at_observe_pose = False

    def set_pick_yaw(self, yaw_deg: float):
        self._pick_yaw_deg = yaw_deg

    def is_done(self):
        return self.state == "DONE"

    def set_color_id(self, color_id: int):
        if self.state == "WAIT_COLOR" and self._at_observe_pose and color_id in (1, 2):
            self._color_id = color_id
            color_name = "파랑(1)" if color_id == 1 else "초록(2)"
            print(f"[FSM] 색상 수신 완료: {color_name} -> PICK 시작")
            self.state = "PICK_APPROACH"
            self._frames = 0

    def _arm_action(self, current_arm, target_deg):
        target = np.array(target_deg, dtype=float)
        diff = target - self._cmd_deg
        step = np.clip(diff, -MAX_STEP_DEG, MAX_STEP_DEG)
        self._cmd_deg = self._cmd_deg + step

        action = ArticulationAction(
            joint_positions=np.radians(self._cmd_deg),
            joint_indices=self._arm_indices,
        )
        cmd_done = np.max(np.abs(self._cmd_deg - target)) < 0.01
        arrived = (
            np.max(np.abs(np.degrees(current_arm) - target)) < TOLERANCE_DEG
            or (cmd_done and self._frames >= ARM_SETTLE_FRAMES)
        )
        return action, arrived

    def _next_state(self, new_state: str):
        self.state = new_state
        self._frames = 0

    def _pick_pose(self, base_deg):
        pose = list(base_deg)
        pose[0] = self._pick_yaw_deg
        return pose

    def forward(self, current_arm):
        self._frames += 1

        if self.state == "WAIT_COLOR":
            # 큐브 위 관측 자세로 이동해 도착한 뒤부터 /color_id 수신
            action, arrived = self._arm_action(current_arm, self._pick_pose(ABOVE_PICK_DEG))
            self._at_observe_pose = arrived
            return action

        if self.state == "PICK_APPROACH":
            action, arrived = self._arm_action(current_arm, self._pick_pose(ABOVE_PICK_DEG))
            if arrived:
                self._next_state("PICK_DOWN")
            return action

        if self.state == "PICK_DOWN":
            action, arrived = self._arm_action(current_arm, self._pick_pose(PICK_DEG))
            if arrived:
                self._next_state("GRIP_CLOSE")
            return action

        if self.state == "GRIP_CLOSE":
            action = self._gripper.forward(action="close")
            if self._frames >= GRIPPER_FRAMES:
                self._next_state("PICK_LIFT")
            return action

        if self.state == "PICK_LIFT":
            action, arrived = self._arm_action(current_arm, self._pick_pose(ABOVE_PICK_DEG))
            if arrived:
                self._next_state("PLACE_APPROACH")
            return action

        if self.state == "PLACE_APPROACH":
            target = ABOVE_BLUE_DEG if self._color_id == 1 else ABOVE_GREEN_DEG
            action, arrived = self._arm_action(current_arm, target)
            if arrived:
                self._next_state("PLACE_DOWN")
            return action

        if self.state == "PLACE_DOWN":
            target = PLACE_BLUE_DEG if self._color_id == 1 else PLACE_GREEN_DEG
            action, arrived = self._arm_action(current_arm, target)
            if arrived:
                self._next_state("GRIP_OPEN")
            return action

        if self.state == "GRIP_OPEN":
            action = self._gripper.forward(action="open")
            if self._frames >= GRIPPER_FRAMES:
                self._next_state("PLACE_LIFT")
            return action

        if self.state == "PLACE_LIFT":
            target = ABOVE_BLUE_DEG if self._color_id == 1 else ABOVE_GREEN_DEG
            action, arrived = self._arm_action(current_arm, target)
            if arrived:
                self._next_state("RETURN_HOME")
            return action

        if self.state == "RETURN_HOME":
            action, arrived = self._arm_action(current_arm, HOME_DEG)
            if arrived:
                self._next_state("DONE")
                print("[FSM] Pick & Place 완료!")
            return action

        return None


# ============================================================
# 7. Wrist Camera 탐색/생성 및 Replicator RGB Annotator 연결
# ============================================================
def setup_wrist_camera_annotator():
    """USD 내부 D455 카메라를 찾거나 생성한 뒤, Replicator rgb annotator를 연결한다."""
    stage = omni.usd.get_context().get_stage()
    cam_path = None
    for prim in stage.Traverse():
        path_str = str(prim.GetPath())
        if path_str.startswith("/World/m0609_rg2_d455") and prim.IsA(UsdGeom.Camera):
            if "depth" not in path_str.lower():
                cam_path = path_str
                break

    if cam_path is None:
        cam_path = "/World/m0609_rg2_d455/gripper_body/wrist_camera"
        print(f"[Camera] 내장 카메라를 찾지 못해 새로 생성: {cam_path}")
        cam_prim = UsdGeom.Camera.Define(stage, cam_path)
        cam_prim.GetHorizontalApertureAttr().Set(21.0)
        cam_prim.GetVerticalApertureAttr().Set(16.0)
        cam_prim.GetProjectionAttr().Set("perspective")
        cam_prim.GetFocalLengthAttr().Set(24.0)
        cam_prim.GetFocusDistanceAttr().Set(400.0)
        UsdGeom.XformCommonAPI(cam_prim).SetTranslate((0.0, 0.0, 0.05))
    else:
        print(f"[Camera] 내장 Wrist Camera 사용: {cam_path}")

    render_product = rep.create.render_product(cam_path, (640, 480))
    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annotator.attach([render_product])

    # Isaac Sim 내부에 리얼센스 손목 카메라 뷰어 창 함께 띄우기
    create_viewport_window(
        name="RealSense Wrist Camera",
        width=480,
        height=360,
        position_x=800,
        position_y=100,
        camera_path=Sdf.Path(cam_path),
    )
    print("[Camera] Replicator RGB Annotator & 리얼센스 뷰포트 창 연결 완료")
    return rgb_annotator


# ============================================================
# 8. 메인 실행 준비
# ============================================================
rclpy.init()
ros_node = ColorSortingRosNode()

world = World(
    stage_units_in_meters=1.0,
    physics_dt=1.0 / 120.0,
    rendering_dt=1.0 / 60.0,
)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

task = ColorSortingTask(name="color_sorting")
world.add_task(task)
world.reset()

rgb_annotator = setup_wrist_camera_annotator()
world.stop()  # 시작 시 자동 Play 되지 않고 사용자가 Play를 누를 때까지 대기

robot_name = task.get_params()["robot_name"]["value"]
robot = world.scene.get_object(robot_name)
arm_indices = [robot.get_dof_index(name) for name in ARM_JOINTS]

controller = PickPlaceFSMController(
    "pick_place_fsm",
    gripper=robot.gripper,
    arm_indices=arm_indices,
)

# ============================================================
# 9. 메인 루프
# ============================================================
reset_needed = False
spawned_on_play = False
frame_count = 0

try:
    while simulation_app.is_running():
        world.step(render=True)
        rclpy.spin_once(ros_node, timeout_sec=0.0)
        ros_node.check_peer_connection()

        if world.is_stopped() and not reset_needed:
            reset_needed = True
            spawned_on_play = False

        if world.is_playing():
            if reset_needed:
                world.reset()
                controller.reset()
                ros_node.reset_color()
                reset_needed = False
                spawned_on_play = False
                frame_count = 0
                print("[Main] reset 완료: 처음부터 다시 시작")

            if not spawned_on_play:
                yaw_deg = task.spawn_random_cube()
                controller.set_pick_yaw(yaw_deg)
                spawned_on_play = True

            frame_count += 1

            # 1) Wrist Camera 영상을 /rgb 토픽으로 발행
            if frame_count % PUBLISH_EVERY_N_FRAMES == 0:
                rgb_data = rgb_annotator.get_data()
                ros_node.publish_rgb(rgb_data)

            # 2) /color_id 수신 확인 후 FSM에 전달
            if controller.state == "WAIT_COLOR" and ros_node.detected_color_id is not None:
                controller.set_color_id(ros_node.detected_color_id)

            # 3) 관측 -> FSM 계산 -> 로봇 제어
            observations = world.get_observations()
            current_arm = observations[robot_name]["joint_positions"][arm_indices]
            action = controller.forward(current_arm)
            if action is not None:
                robot.apply_action(action)

finally:
    ros_node.destroy_node()
    rclpy.shutdown()
    simulation_app.close()
