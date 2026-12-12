"""
M0609 모션 & 복합 툴(LiquidVacuum/HandleStop 및 단일 실린더) 1자 동축 체결 모듈 (V6)
- Stop -> Play 폭발 방지용 타임라인 STOP 자동 클린업 내장
- 초기 거치 위치 기억 및 원위치 반납/홀스터 잠금 복구 지원
"""
import asyncio
from pathlib import Path

import carb.events
import lula
import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.rotations import (
    euler_angles_to_quat,
    quat_to_rot_matrix,
    rot_matrix_to_quat,
)
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot_motion.motion_generation import (
    LulaCSpaceTrajectoryGenerator,
    LulaKinematicsSolver,
    LulaTaskSpaceTrajectoryGenerator,
)
from isaacsim.robot_motion.motion_generation.lula.utils import get_pose3

# 이전 실행에서 등록된 타임라인 구독 중복 방지용 전역 핸들
_STOP_SUB_HANDLE = None


def resolve_m0609_files():
    """m0609_rg2.urdf 및 m0609_robot_description.yaml 경로 탐색"""
    home = Path.home()
    candidates = [
        home / "cobot3_ws/isaacpjt/M0609",
        home / "A_2_Rokey/isaac_sim",
        home / "Videos/A_2_Rokey/isaac_sim",
        Path(__file__).resolve().parent,
        home / "cobot3_ws",
    ]
    for root in candidates:
        if not root.exists():
            continue
        urdfs = list(root.rglob("m0609_rg2*.urdf"))
        descs = list(root.rglob("m0609_robot_description.yaml"))
        if urdfs and descs:
            return str(urdfs[0]), str(descs[0])

    # 개별 탐색 폴백
    urdf_path, desc_path = None, None
    for root in candidates:
        if not root.exists():
            continue
        if urdf_path is None:
            u = list(root.rglob("m0609_rg2*.urdf"))
            if u:
                urdf_path = str(u[0])
        if desc_path is None:
            d = list(root.rglob("m0609*description*.yaml"))
            if d:
                desc_path = str(d[0])
        if urdf_path and desc_path:
            return urdf_path, desc_path

    raise FileNotFoundError(f"M0609 URDF/YAML을 찾을 수 없습니다: urdf={urdf_path}, desc={desc_path}")


def extract_clean_rot(mat4: Gf.Matrix4d) -> np.ndarray:
    """USD Matrix4d(스케일 포함 가능)에서 순수 직교 회전행렬(3x3, column-vector) 추출"""
    x_axis = np.array([mat4[0][0], mat4[0][1], mat4[0][2]], dtype=np.float64)
    z_axis = np.array([mat4[2][0], mat4[2][1], mat4[2][2]], dtype=np.float64)

    x_axis /= max(np.linalg.norm(x_axis), 1e-12)
    z_axis /= max(np.linalg.norm(z_axis), 1e-12)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= max(np.linalg.norm(y_axis), 1e-12)
    z_axis = np.cross(x_axis, y_axis)
    return np.column_stack([x_axis, y_axis, z_axis])


class M0609MotionController:
    ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
    ZERO_DEG = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    HOME_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]

    def __init__(
        self,
        robot_prim_path: str = "/ridgeback",
        arm_prefix: str = "m0609_rg2_d455",
        tcp_frame: str = "tool0",
        speed_scale: float = 0.30,
        dt: float = 1.0 / 60.0,
    ):
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.dt = dt
        self.arm_prefix = arm_prefix

        if self.stage.GetPrimAtPath(robot_prim_path).IsValid():
            self.robot_prim_path = robot_prim_path
        elif self.stage.GetPrimAtPath("/World/ridgeback").IsValid():
            self.robot_prim_path = "/World/ridgeback"
        else:
            raise RuntimeError(f"로봇 프림을 찾을 수 없습니다: {robot_prim_path}")

        arm_root = f"{self.robot_prim_path}/{self.arm_prefix}"
        self.base_link_prim = self.stage.GetPrimAtPath(f"{self.robot_prim_path}/base_link")
        self.arm_base_prim = self.stage.GetPrimAtPath(f"{arm_root}/base_link")
        self.link5_prim = self.stage.GetPrimAtPath(f"{arm_root}/link_5")
        self.link6_prim = self.stage.GetPrimAtPath(f"{arm_root}/link_6")
        self.tool0_prim = self.stage.GetPrimAtPath(f"{arm_root}/link_6/tool0")

        self._active_joint_path = f"{self.robot_prim_path}/cleaner_parts/active_tool_mount_joint"
        self._holster_lock_path = f"{self.robot_prim_path}/cleaner_parts/holster_lock_joint"

        # 초기화 시 혹시 남아있는 플랜지 마운트 조인트 선제거
        self._remove_prim_if_exists(self._active_joint_path)

        self.robot = SingleArticulation(prim_path=self.robot_prim_path, name="m0609")
        self.robot.initialize()
        self.arm_indices = [self.robot.get_dof_index(name) for name in self.ARM_JOINTS]

        urdf_path, desc_path = resolve_m0609_files()
        print(f"[Init V6] URDF : {urdf_path}")
        print(f"[Init V6] DESC : {desc_path}")

        self.ik_solver = LulaKinematicsSolver(robot_description_path=desc_path, urdf_path=urdf_path)
        self.task_generator = LulaTaskSpaceTrajectoryGenerator(robot_description_path=desc_path, urdf_path=urdf_path)
        self.cspace_generator = LulaCSpaceTrajectoryGenerator(robot_description_path=desc_path, urdf_path=urdf_path)

        valid_frames = self.ik_solver.get_all_frame_names()
        if tcp_frame in valid_frames:
            self.tcp_frame = tcp_frame
        elif "tool0" in valid_frames:
            self.tcp_frame = "tool0"
        else:
            self.tcp_frame = "link_6"

        self.tcp_prim = self.tool0_prim if (self.tcp_frame == "tool0" and self.tool0_prim.IsValid()) else self.link6_prim
        self._flange_out_axis_tcp = self._compute_flange_axis_in_tcp()
        print(
            f"[Init V6] TCP_FRAME='{self.tcp_frame}', "
            f"Flange Out Axis(TCP)={np.round(self._flange_out_axis_tcp, 3)}"
        )

        self._vel_limits = np.array(self.task_generator.get_c_space_velocity_limits(), dtype=np.float64)
        self._acc_limits = np.array(self.task_generator.get_c_space_acceleration_limits(), dtype=np.float64)
        self.set_speed_scale(speed_scale)

        # 홀스터 복구용 초기 base_link 대비 LiquidVacuum 상대 변환 백업
        self._dock_rel_cache = {}
        self._cache_initial_dock_pose("LiquidVacuum")

        # [폭발 방지 핵심] 정지(Stop) 버튼을 누르면 런타임 조인트를 즉시 삭제하고 홀스터 잠금을 복원하는 이벤트 등록
        self._register_stop_cleanup_hook()

    def _remove_prim_if_exists(self, path_str: str):
        p = self.stage.GetPrimAtPath(path_str)
        if p.IsValid():
            self.stage.RemovePrim(path_str)

    def _cache_initial_dock_pose(self, tool_name: str):
        tool_path = f"{self.robot_prim_path}/cleaner_parts/{tool_name}"
        tool_prim = self.stage.GetPrimAtPath(tool_path)
        if self.base_link_prim.IsValid() and tool_prim.IsValid():
            _, base_q_w, base_m_w = self.get_prim_world_pose(self.base_link_prim)
            _, tool_q_w, tool_m_w = self.get_prim_world_pose(tool_prim)
            p_loc = base_m_w.GetInverse().Transform(tool_m_w.ExtractTranslation())
            R_base = quat_to_rot_matrix(base_q_w)
            R_tool = quat_to_rot_matrix(tool_q_w)
            q_loc = rot_matrix_to_quat(R_base.T @ R_tool)
            self._dock_rel_cache[tool_path] = (p_loc, q_loc)

    def _register_stop_cleanup_hook(self):
        global _STOP_SUB_HANDLE
        stream = self.timeline.get_timeline_event_stream()

        def _on_timeline_event(e: carb.events.IEvent):
            if e.type == int(omni.timeline.TimelineEventType.STOP):
                st = omni.usd.get_context().get_stage()
                if st is None:
                    return
                # 1) 플랜지 체결 조인트 즉시 삭제 (다음 Play 시 폭발 원천 차단!)
                if st.GetPrimAtPath(self._active_joint_path).IsValid():
                    st.RemovePrim(self._active_joint_path)
                    print("[Auto-Clean] STOP 감지 -> active_tool_mount_joint 자동 제거 완료")
                # 2) 홀스터 잠금 조인트가 풀려 있었다면 초기 상대 좌표로 즉시 복원
                vac_path = f"{self.robot_prim_path}/cleaner_parts/LiquidVacuum"
                if vac_path in self._dock_rel_cache and not st.GetPrimAtPath(self._holster_lock_path).IsValid():
                    if st.GetPrimAtPath(vac_path).IsValid() and self.base_link_prim.IsValid():
                        p_loc, q_loc = self._dock_rel_cache[vac_path]
                        fj = UsdPhysics.FixedJoint.Define(st, self._holster_lock_path)
                        fj.CreateBody0Rel().SetTargets([self.base_link_prim.GetPath()])
                        fj.CreateBody1Rel().SetTargets([vac_path])
                        fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(p_loc[0]), float(p_loc[1]), float(p_loc[2])))
                        fj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q_loc[0]), float(q_loc[1]), float(q_loc[2]), float(q_loc[3])))
                        fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
                        fj.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
                        fj.CreateExcludeFromArticulationAttr().Set(True)

        _STOP_SUB_HANDLE = stream.create_subscription_to_pop(_on_timeline_event, name="m0609_stop_cleanup")

    # ------------------------------------------------------------------
    # 초기 관절 0도 정렬 및 기구학 도우미
    # ------------------------------------------------------------------
    async def reset_arm_to_zero(self, settle_frames: int = 15):
        """시작 시 로봇팔 6축을 정확히 [0, 0, 0, 0, 0, 0] 초기 상태로 정렬"""
        self.detach_tool()
        curr_deg = self.get_joints_deg()
        if np.max(np.abs(curr_deg)) > 1.5:
            await self.moveJ(target_deg=self.ZERO_DEG, speed_scale=0.30)
        else:
            zero_rad = np.zeros(6, dtype=np.float64)
            all_q = self.robot.get_joint_positions()
            all_q[self.arm_indices] = zero_rad
            self.robot.set_joint_positions(all_q)
            act = ArticulationAction(
                joint_positions=zero_rad,
                joint_velocities=np.zeros(6),
                joint_indices=self.arm_indices,
            )
            for _ in range(settle_frames):
                self.robot.apply_action(act)
                await omni.kit.app.get_app().next_update_async()
        print("[Reset] 로봇팔 초기 자세 [0, 0, 0, 0, 0, 0] deg 정렬 완료")

    def _compute_flange_axis_in_tcp(self) -> np.ndarray:
        q_a = np.radians(self.HOME_DEG)
        q_b = q_a.copy()
        q_b[5] += 0.5
        _, R_a = self.ik_solver.compute_forward_kinematics(self.tcp_frame, q_a)
        _, R_b = self.ik_solver.compute_forward_kinematics(self.tcp_frame, q_b)
        R_rel = R_a.T @ R_b
        axis = np.array([R_rel[2, 1] - R_rel[1, 2], R_rel[0, 2] - R_rel[2, 0], R_rel[1, 0] - R_rel[0, 1]], dtype=np.float64)
        n = np.linalg.norm(axis)
        axis = (axis / n) if n > 1e-6 else np.array([0.0, 0.0, 1.0], dtype=np.float64)

        if "link_5" in self.ik_solver.get_all_frame_names():
            p_5, _ = self.ik_solver.compute_forward_kinematics("link_5", q_a)
            p_tcp, _ = self.ik_solver.compute_forward_kinematics(self.tcp_frame, q_a)
            if np.linalg.norm(p_tcp - p_5) > 1e-5 and np.dot(R_a @ axis, p_tcp - p_5) < 0.0:
                axis = -axis
        return axis

    def get_flange_down_world_quat(self, yaw_deg: float = 0.0) -> np.ndarray:
        z_flange_w = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        yaw = np.radians(yaw_deg)
        x_flange_w = np.array([np.cos(yaw), np.sin(yaw), 0.0], dtype=np.float64)
        y_flange_w = np.cross(z_flange_w, x_flange_w)
        R_flange_w = np.column_stack([x_flange_w, y_flange_w, z_flange_w])

        z_tcp = self._flange_out_axis_tcp
        ref = np.array([1.0, 0.0, 0.0]) if abs(z_tcp[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        x_tcp = np.cross(ref, z_tcp)
        x_tcp /= np.linalg.norm(x_tcp)
        y_tcp = np.cross(z_tcp, x_tcp)
        R_flange_in_tcp = np.column_stack([x_tcp, y_tcp, z_tcp])
        return rot_matrix_to_quat(R_flange_w @ R_flange_in_tcp.T)

    def get_prim_world_pose(self, prim):
        mat = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        t = mat.ExtractTranslation()
        pos = np.array([t[0], t[1], t[2]], dtype=np.float64)
        R = extract_clean_rot(mat)
        return pos, rot_matrix_to_quat(R), mat

    def world_to_arm_base(self, world_pos, world_quat):
        _, base_quat_w, base_mat_w = self.get_prim_world_pose(self.arm_base_prim)
        p_local = base_mat_w.GetInverse().Transform(
            Gf.Vec3d(float(world_pos[0]), float(world_pos[1]), float(world_pos[2]))
        )
        local_pos = np.array([p_local[0], p_local[1], p_local[2]], dtype=np.float64)
        R_base = quat_to_rot_matrix(base_quat_w)
        R_target = quat_to_rot_matrix(np.array(world_quat, dtype=np.float64))
        return local_pos, rot_matrix_to_quat(R_base.T @ R_target)

    def get_tool_info(self, tool_name: str = "LiquidVacuum", sub_target: str = "HandleStop"):
        """
        복합 강체(LiquidVacuum + 자식 HandleStop) 및 단일 실린더(cleaner_dust) 모두 자동 판별:
        - body_prim : 실제 RigidBody가 걸린 루트 프림 (FixedJoint Body1 대상)
        - cap_prim  : 플랜지(tool0)가 맞닿을 실린더 프림 (HandleStop)
        """
        body_path = tool_name if tool_name.startswith("/") else f"{self.robot_prim_path}/cleaner_parts/{tool_name}"
        body_prim = self.stage.GetPrimAtPath(body_path)
        if not body_prim.IsValid():
            raise RuntimeError(f"툴 루트 프림을 찾을 수 없습니다: {body_path}")

        cap_prim = self.stage.GetPrimAtPath(f"{body_path}/{sub_target}") if sub_target else Usd.Prim()
        if not cap_prim.IsValid():
            cap_prim = body_prim

        if not cap_prim.IsA(UsdGeom.Cylinder):
            raise RuntimeError(f"체결 대상 프림이 Cylinder가 아닙니다: {cap_prim.GetPath()}")

        cyl = UsdGeom.Cylinder(cap_prim)
        raw_half_h = float(cyl.GetHeightAttr().Get()) * 0.5
        axis_name = str(cyl.GetAxisAttr().Get() or "Z").upper()
        loc_axis = {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0)}.get(axis_name, Gf.Vec3d(0, 0, 1))

        cap_pos_w, _, cap_mat_w = self.get_prim_world_pose(cap_prim)
        body_pos_w, body_quat_w, body_mat_w = self.get_prim_world_pose(body_prim)

        axis_w_gf = cap_mat_w.TransformDir(loc_axis)
        real_half_h = raw_half_h * float(axis_w_gf.GetLength())

        axis_w = np.array([axis_w_gf[0], axis_w_gf[1], axis_w_gf[2]], dtype=np.float64)
        axis_w /= max(np.linalg.norm(axis_w), 1e-12)
        if axis_w[2] < 0.0:
            axis_w = -axis_w

        top_center_w = cap_pos_w + axis_w * real_half_h
        return {
            "body_prim": body_prim,
            "cap_prim": cap_prim,
            "axis_name": axis_name,
            "real_half_h": real_half_h,
            "cap_center_w": cap_pos_w,
            "cap_mat_w": cap_mat_w,
            "body_center_w": body_pos_w,
            "body_quat_w": body_quat_w,
            "body_mat_w": body_mat_w,
            "top_center_w": top_center_w,
        }

    # ------------------------------------------------------------------
    # 모션 실행 (moveJ / moveL)
    # ------------------------------------------------------------------
    def set_speed_scale(self, scale: float):
        scale = float(np.clip(scale, 0.05, 1.0))
        for gen in (self.task_generator, self.cspace_generator):
            gen.set_c_space_velocity_limits(self._vel_limits * scale)
            gen.set_c_space_acceleration_limits(self._acc_limits * scale)

    def get_joints_rad(self) -> np.ndarray:
        return np.array(self.robot.get_joint_positions()[self.arm_indices], dtype=np.float64)

    def get_joints_deg(self) -> np.ndarray:
        return np.degrees(self.get_joints_rad())

    def solve_ik_world(self, world_pos, world_quat, warm_start_rad=None) -> np.ndarray:
        local_pos, local_quat = self.world_to_arm_base(world_pos, world_quat)
        seeds = []
        if warm_start_rad is not None:
            seeds.append(np.array(warm_start_rad, dtype=np.float64))
        seeds.extend([
            np.radians(self.HOME_DEG),
            self.get_joints_rad(),
            np.radians([-90.0, 15.0, 85.0, 0.0, 80.0, 0.0]),
            np.radians([90.0, 15.0, 85.0, 0.0, 80.0, 0.0]),
            np.radians([180.0, 15.0, 85.0, 0.0, 80.0, 0.0]),
        ])
        for seed in seeds:
            joints, ok = self.ik_solver.compute_inverse_kinematics(
                self.tcp_frame, local_pos, local_quat, warm_start=seed
            )
            if ok:
                return np.array(joints, dtype=np.float64)
        raise RuntimeError(f"[IK 실패] 도달 불가 위치/자세: world_pos={np.round(world_pos, 3)}")

    async def _execute_trajectory(self, trajectory, label="move"):
        times = np.arange(trajectory.start_time, trajectory.end_time, self.dt)
        times = np.append(times, trajectory.end_time)

        joint_list, vel_list = [], []
        for t in times:
            j, v = trajectory.get_joint_targets(float(t))
            joint_list.append(j)
            vel_list.append(v)

        print(f"[{label}] {len(joint_list)} steps ({times[-1]:.2f} s)")
        for j_cmd, v_cmd in zip(joint_list, vel_list):
            self.robot.apply_action(
                ArticulationAction(joint_positions=j_cmd, joint_velocities=v_cmd, joint_indices=self.arm_indices)
            )
            await omni.kit.app.get_app().next_update_async()

        hold = ArticulationAction(joint_positions=joint_list[-1], joint_velocities=np.zeros(6), joint_indices=self.arm_indices)
        for _ in range(15):
            self.robot.apply_action(hold)
            await omni.kit.app.get_app().next_update_async()

    async def moveJ(self, target_deg=None, target_world_pos=None, target_world_quat=None, speed_scale=None):
        if speed_scale is not None:
            self.set_speed_scale(speed_scale)
        start_q = self.get_joints_rad()
        if target_deg is not None:
            goal_q = np.radians(np.array(target_deg, dtype=np.float64))
        else:
            if target_world_quat is None:
                target_world_quat = self.get_flange_down_world_quat(yaw_deg=0.0)
            goal_q = self.solve_ik_world(target_world_pos, target_world_quat)

        if np.linalg.norm(goal_q - start_q) < 1e-3:
            return
        traj = self.cspace_generator.compute_c_space_trajectory(np.vstack([start_q, goal_q]))
        if traj is None:
            raise RuntimeError("[moveJ] C-space trajectory 생성 실패")
        await self._execute_trajectory(traj, label="moveJ")

    async def moveL(self, target_world_pos, target_world_quat=None, speed_scale=None):
        if speed_scale is not None:
            self.set_speed_scale(speed_scale)
        start_q = self.get_joints_rad()
        start_pos_loc, start_rot_loc = self.ik_solver.compute_forward_kinematics(self.tcp_frame, start_q)
        start_quat_loc = rot_matrix_to_quat(start_rot_loc)

        if target_world_quat is None:
            end_pos_loc, _ = self.world_to_arm_base(target_world_pos, np.array([1.0, 0.0, 0.0, 0.0]))
            end_quat_loc = start_quat_loc
        else:
            end_pos_loc, end_quat_loc = self.world_to_arm_base(target_world_pos, target_world_quat)

        if np.linalg.norm(end_pos_loc - start_pos_loc) < 1e-4:
            return

        line = lula.create_task_space_path_spec(get_pose3(start_pos_loc, rot_quat=start_quat_loc))
        line.add_linear_path(get_pose3(end_pos_loc, rot_quat=end_quat_loc))
        path = lula.create_composite_path_spec(start_q)
        path.add_task_space_path_spec(line, lula.CompositePathSpec.TransitionMode.SKIP)

        traj = self.task_generator.compute_task_space_trajectory_from_path_spec(path, self.tcp_frame)
        if traj is None:
            raise RuntimeError(f"[moveL] 직선 trajectory 생성 실패: {np.round(target_world_pos, 3)}")
        await self._execute_trajectory(traj, label="moveL")

    # ------------------------------------------------------------------
    # HandleStop <-> tool0 록맨 1자 동축 체결 & 홀스터 잠금/반납 제어
    # ------------------------------------------------------------------
    def unlock_holster(self):
        if self.stage.GetPrimAtPath(self._holster_lock_path).IsValid():
            self.stage.RemovePrim(self._holster_lock_path)
            print("[Holster] 거치대 잠금 해제 (인출 준비)")

    def lock_holster(self, tool_name: str = "LiquidVacuum"):
        """반납 완료된 현재 위치 그대로 base_link <-> LiquidVacuum 거치 잠금 조인트 재생성"""
        info = self.get_tool_info(tool_name)
        body_prim = info["body_prim"]
        if not self.base_link_prim.IsValid():
            return

        self._remove_prim_if_exists(self._holster_lock_path)
        _, base_q_w, base_m_w = self.get_prim_world_pose(self.base_link_prim)
        _, body_q_w, body_m_w = self.get_prim_world_pose(body_prim)

        p_loc = base_m_w.GetInverse().Transform(body_m_w.ExtractTranslation())
        q_loc = rot_matrix_to_quat(quat_to_rot_matrix(base_q_w).T @ quat_to_rot_matrix(body_q_w))

        fj = UsdPhysics.FixedJoint.Define(self.stage, self._holster_lock_path)
        fj.CreateBody0Rel().SetTargets([self.base_link_prim.GetPath()])
        fj.CreateBody1Rel().SetTargets([body_prim.GetPath()])
        fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(p_loc[0]), float(p_loc[1]), float(p_loc[2])))
        fj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q_loc[0]), float(q_loc[1]), float(q_loc[2]), float(q_loc[3])))
        fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        fj.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        fj.CreateExcludeFromArticulationAttr().Set(True)
        print(f"[Holster] '{body_prim.GetName()}' 거치대 재잠금 완료!")

    def attach_tool(
        self,
        tool_name: str = "LiquidVacuum",
        sub_target: str = "HandleStop",
        max_gap: float = 0.04,
        flush_depth: float = 0.001,
    ):
        """
        HandleStop 상단 원형 단면이 tool0 플랜지에 록맨처럼 1자 동축으로 밀착되도록
        부모 강체(LiquidVacuum) 전체의 목표 포즈를 역산하여 FixedJoint 체결
        """
        info = self.get_tool_info(tool_name, sub_target=sub_target)
        body_prim = info["body_prim"]
        cap_prim = info["cap_prim"]
        axis_name = info["axis_name"]
        real_half_h = info["real_half_h"]
        cap_top_w = info["top_center_w"]

        tcp_pos_w, tcp_quat_w, _ = self.get_prim_world_pose(self.tcp_prim)
        _, link6_quat_w, link6_mat_w = self.get_prim_world_pose(self.link6_prim)
        R_link6_w = quat_to_rot_matrix(link6_quat_w)

        gap = float(np.linalg.norm(tcp_pos_w - cap_top_w))
        if gap > max_gap:
            raise RuntimeError(
                f"[장착 차단] tool0와 {cap_prim.GetName()} 상단 거리가 너무 멉니다 ({gap*100:.1f} cm)"
            )

        # 1) 기존 툴 조인트 정리 및 거치대 잠금(holster_lock_joint) 해제
        self.detach_tool()
        self.unlock_holster()

        # 2) 로봇 링크들과 LiquidVacuum 강체 간 충돌 무시 보장
        for lp in (self.base_link_prim, self.link5_prim, self.link6_prim):
            if lp.IsValid():
                filt = UsdPhysics.FilteredPairsAPI.Apply(lp)
                rel = filt.GetFilteredPairsRel() or filt.CreateFilteredPairsRel()
                rel.AddTarget(body_prim.GetPath())

        # 3) tool0 플랜지 바깥 법선(out_dir_w) 계산
        R_tcp_w = quat_to_rot_matrix(tcp_quat_w)
        out_dir_w = R_tcp_w @ self._flange_out_axis_tcp
        out_dir_w /= np.linalg.norm(out_dir_w)

        # 4) HandleStop(cap)이 tool0에서 out_dir_w 방향으로 1자 동축 정렬될 때의 목표 월드 중심 & 회전
        #    (LiquidVacuum 헤드 앞뒤 방향이 갑자기 휙 돌아가지 않도록 현재 body 회전을 기준축으로 유지)
        R_cap_curr_w = extract_clean_rot(info["cap_mat_w"])
        R_body_curr_w = quat_to_rot_matrix(info["body_quat_w"])

        target_cap_center_w = tcp_pos_w + out_dir_w * (real_half_h - flush_depth)

        ref = R_cap_curr_w[:, 0]
        if abs(np.dot(out_dir_w, ref)) > 0.95:
            ref = R_cap_curr_w[:, 1]
        # out_dir_w에 수직이면서 기존 헤드 정면(X축) 방향을 최대한 보존
        o2 = np.cross(out_dir_w, ref)
        o2 /= np.linalg.norm(o2)
        o1 = np.cross(o2, out_dir_w)
        o1 /= np.linalg.norm(o1)

        if axis_name == "Z":
            R_cap_target_w = np.column_stack([o1, o2, out_dir_w])
        elif axis_name == "X":
            R_cap_target_w = np.column_stack([out_dir_w, o1, o2])
        else:
            R_cap_target_w = np.column_stack([o2, out_dir_w, o1])

        # 5) 자식(HandleStop) 목표 포즈로부터 부모 강체(LiquidVacuum)의 목표 월드 포즈 역산
        #    body_curr -> cap_curr 강체 오프셋 유지:
        #    R_body_target = R_cap_target @ (R_body_curr^T @ R_cap_curr)^T
        #    p_body_target = p_cap_target + R_body_target @ R_body_curr^T @ (p_body_curr - p_cap_curr)
        R_cap_in_body = R_body_curr_w.T @ R_cap_curr_w
        p_body_from_cap_local = R_body_curr_w.T @ (info["body_center_w"] - info["cap_center_w"])

        R_body_target_w = R_cap_target_w @ R_cap_in_body.T
        target_body_center_w = target_cap_center_w + R_body_target_w @ p_body_from_cap_local

        # 6) link_6 로컬 기준 Body1(LiquidVacuum 루트) 상대 위치/쿼터니언 산출 후 FixedJoint 생성
        p_local0 = link6_mat_w.GetInverse().Transform(
            Gf.Vec3d(
                float(target_body_center_w[0]),
                float(target_body_center_w[1]),
                float(target_body_center_w[2]),
            )
        )
        q_local0 = rot_matrix_to_quat(R_link6_w.T @ R_body_target_w)

        fj = UsdPhysics.FixedJoint.Define(self.stage, self._active_joint_path)
        fj.CreateBody0Rel().SetTargets([self.link6_prim.GetPath()])
        fj.CreateBody1Rel().SetTargets([body_prim.GetPath()])
        fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(p_local0[0]), float(p_local0[1]), float(p_local0[2])))
        fj.CreateLocalRot0Attr().Set(
            Gf.Quatf(float(q_local0[0]), float(q_local0[1]), float(q_local0[2]), float(q_local0[3]))
        )
        fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        fj.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        fj.CreateExcludeFromArticulationAttr().Set(True)

        print(
            f"[Attach V6 - ROCKMAN] '{body_prim.GetName()}/{cap_prim.GetName()}' <-> '{self.tcp_frame}' "
            f"1자 동축 체결 완료! (gap={gap*1000:.1f} mm)"
        )

    def detach_tool(self):
        if self.stage.GetPrimAtPath(self._active_joint_path).IsValid():
            self.stage.RemovePrim(self._active_joint_path)
            print("[Detach] 플랜지 툴 분리 완료.")