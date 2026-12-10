# ************************************************************
# ★ trajectory 영역 시작: 시작점 -> 끝점 직선 -> 시간별 팔 관절 6개 각도 목록
# ************************************************************

# (다) 계산기 두 개 (같은 파일 두 개로 만든다)
#   ik_solver : IK, FK 용 (L8 의 IK 계산기)
#   generator : trajectory 생성기
ik_solver = LulaKinematicsSolver(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
)
generator = LulaTaskSpaceTrajectoryGenerator(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
)

# 속도 조절: 원래 한계값에 SPEED_SCALE 을 곱해 다시 넣는다
velocity_limits = np.array(generator.get_c_space_velocity_limits())
acceleration_limits = np.array(generator.get_c_space_acceleration_limits())
generator.set_c_space_velocity_limits(velocity_limits * SPEED_SCALE)
generator.set_c_space_acceleration_limits(acceleration_limits * SPEED_SCALE)


# (라) 시작 관절값: 시작점의 IK (L8 과 같음)
#    start_joints : [41, 23, 67, 0, 89, 41] deg (rad 로 저장)
start_joints, success = ik_solver.compute_inverse_kinematics(
    TCP_FRAME, START_POS, DOWN_ORIENTATION, warm_start=np.radians(HOME_DEG)
)
if not success:
    raise RuntimeError("시작점의 IK 해가 없다")


# (마) 경로 만들기 (예제 값 기준으로 단계마다 만들어지는 것)

# ① 직선 경로 계획: 시작 자세 -> 끝 자세 직선
line = lula.create_task_space_path_spec(get_pose3(START_POS, rot_quat=DOWN_ORIENTATION))
line.add_linear_path(get_pose3(END_POS, rot_quat=DOWN_ORIENTATION))

# ② 묶음 경로 계획: 시작 관절값(팔 형태 유지) + ①
path = lula.create_composite_path_spec(start_joints)
path.add_task_space_path_spec(line, lula.CompositePathSpec.TransitionMode.SKIP)


# (바) trajectory: 직선 경로 계획 -> 시간에 따라 움직이는 관절값
#    trajectory : 0 ~ 2.89 s 동안의 관절값. 시각 t 를 넣으면 그때의 관절값과 속도가 나온다
trajectory = generator.compute_task_space_trajectory_from_path_spec(path, TCP_FRAME)
if trajectory is None:
    raise RuntimeError("trajectory 를 만들지 못했다: 팔이 닿지 않는 곳이 있다")


# (사) 관절값 목록: DT 간격의 시각마다 관절값과 관절 속도를 꺼낸다 (여기서 처음으로 세부 점이 생긴다)
#    times         : [0.000, 0.017, 0.033, ..., 2.89] s                            (175 개)
#    joint_list    : [[41, 23, 67, 0, 89, 41], ..., [-42, 23, 67, 0, 89, -42]] deg  (175 개, rad 로 저장)
#    velocity_list : 같은 시각의 관절 속도 (rad/s). 마지막은 0                       (175 개)
times = np.arange(trajectory.start_time, trajectory.end_time, DT)
times = np.append(times, trajectory.end_time)  # 마지막은 끝 시각 (멈춘 자세, 속도 0)

joint_list = []
velocity_list = []
for t in times:
    joints, velocities = trajectory.get_joint_targets(t)
    joint_list.append(joints)
    velocity_list.append(velocities)

# ************************************************************
# ★ trajectory 영역 끝
# ************************************************************