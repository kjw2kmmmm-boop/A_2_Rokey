"""
여러 노드가 같이 쓰는 토픽·프레임 이름. 같은 문자열을 여러 파일에 직접 쓰지 않는다.

⚠ 아래 이름은 임시다 (팀 확정 전). 바꾸면 frontend/js/config.js 도 같이 바꾼다.
"""

# 누출 알림 (std_msgs/String, JSON). 프론트엔드 누출 알림이 구독한다
LEAK_EVENT_TOPIC = '/leak_event'

# CV 누출 감지 노드
LEAK_DETECTIONS_TOPIC = '/leak_detector/detections'          # std_msgs/String (JSON), 카메라별 처리 결과
# sensor_msgs/CompressedImage (JPEG), 카메라별 분석 프레임
LEAK_SNAPSHOT_TOPIC_FORMAT = '/leak_detector/{camera_id}/snapshot'

MAP_FRAME = 'map'
ODOM_FRAME = 'odom'
BASE_FRAME = 'base_link'
WRIST_CAMERA_FRAME = 'wrist_camera_optical_frame'   # 광학 프레임 (z 앞, x 오른쪽, y 아래). arm_control 발행

# 로봇 (namespace 이름 = robot_id). frontend/js/config.js 의 robots[].id 와 같다
ROBOT_IDS = ('master', 'lift')
ROBOT_POSE_TOPIC_FORMAT = '/{robot_id}/robot_pose'      # geometry_msgs/PoseStamped (map 기준)
# PoseStamped (map). 지게차가 탱크를 들거나 내려놓는 칸 중심. 그동안만 온다
LIFT_LOAD_POSE_TOPIC = '/lift/load_pose'
# std_msgs/String (JSON, common.payloads.robot_state)
ROBOT_STATE_TOPIC_FORMAT = '/{robot_id}/robot_state'

# 탱크 상태 (std_msgs/String, JSON, common.payloads.tank_status)
TANK_STATUS_TOPIC = '/tank_status'

# 작업 관리 서비스 (std_srvs/Trigger). 프론트엔드 제어 탭이 부른다
TASK_START_SERVICE = '/task_manager/start'
TASK_STOP_SERVICE = '/task_manager/stop'
TASK_EMERGENCY_STOP_SERVICE = '/task_manager/emergency_stop'

# 이력 조회 (solvent_interfaces/srv/GetHistory). db_node 가 제공한다
DB_HISTORY_SERVICE = '/db/get_history'

# 팔·밸브 (amr_control_node ↔ Isaac Sim isaac_sim/scripts/valve_sim_setup.py)
CMD_VEL_TOPIC = '/cmd_vel'                         # geometry_msgs/Twist, 차체 속도 (ridgeback_drive 가 받음, 0.5 s 끊기면 멈춤)
ARM_JOINT_COMMAND_TOPIC = '/m0609/joint_command'   # sensor_msgs/JointState, 팔·그리퍼 관절 위치 목표 (rad)
ARM_JOINT_STATES_TOPIC = '/m0609/joint_states'     # sensor_msgs/JointState, 팔·그리퍼 관절 현재값
# sensor_msgs/JointState, name=밸브 ID, position=돌린 각도 (rad)
VALVE_STATES_TOPIC = '/valve_states'
# solvent_interfaces/action/CloseValve (task_manager 가 보냄)
CLOSE_VALVE_ACTION = '/amr_control/close_valve'
OPEN_VALVE_ACTION = '/amr_control/open_valve'      # 같은 CloseValve 형식, 여는 동작
# 지게차 전체 사이클 (fill_valve_coordinator_node): 주입 앞뒤로 위 밸브를 열고 잠근다.
# task_manager 의 /facility/operation 을 받아 FILL 이면 밸브를 다루고, 시설 동작은 isaac_bridge 의 이 이름으로 넘긴다
ISAAC_FACILITY_OPERATION_ACTION = '/facility/operation_isaac'
FACILITY_NOTICE_TOPIC = '/facility/notice'          # std_msgs/String: 화면에 띄울 시설 알림 (예: 위 밸브 열림, 현장 확인)
# solvent_interfaces/action/MoveArm (마스터 로봇 arm_control 이 받음): 누출 확인 자세, 접기
MOVE_ARM_ACTION = '/arm_control/move_arm'

# 누출 범위 (solvent_interfaces/msg/SpillDetection). leak_detector 가 확정된 바닥 누출을 주기적으로 보낸다
SPILL_DETECTION_TOPIC = '/leak_detector/spill'
# 손목 카메라 누출 확인 (solvent_interfaces/srv/VerifyArea). wrist_inspector 가 제공한다
VERIFY_AREA_SERVICE = '/vision/verify_area'

# 누출 대응 (leak_response_node 가 부른다)
# solvent_interfaces/action/NavigateToSpill: 누출 앞 접근·거리 조정. spill_approach_node 가 받는다
NAVIGATE_TO_SPILL_ACTION = '/spill_approach/navigate'
# solvent_interfaces/action/CleanArea: 바닥 닦기. arm_control_node 가 받는다
CLEAN_AREA_ACTION = '/arm_control/clean_area'

# 시험용 누출 만들기 (leak_scenario_node). 프론트엔드가 부른다
LEAK_INJECT_SERVICE = '/leak_scenario/inject'         # solvent_interfaces/srv/InjectLeak
LEAK_CLEAR_SERVICE = '/leak_scenario/clear'           # std_srvs/Trigger
LEAK_SCENARIO_STATE_TOPIC = '/leak_scenario/state'    # std_msgs/String (JSON): 고를 수 있는 탱크, 지금 누출
# leak_scenario_node ↔ Isaac isaac_sim/scripts/leak_scenario.py (std_msgs/String, JSON).
# Isaac 의 Python 은 solvent_interfaces 를 못 읽어서 표준 메시지를 쓴다
SIM_LEAK_COMMAND_TOPIC = '/sim/leak_command'
LEAK_CLEAN_PASSES_TOPIC = '/leak_response/clean_passes'  # std_msgs/UInt8: 1 = 첫 반만, 2 = 반씩 두 번 (화면)
SIM_LEAK_STATE_TOPIC = '/sim/leak_state'
# arm_control_node ↔ Isaac isaac_sim/scripts/leak_clean_bridge.py (같은 이유로 JSON)
SIM_CLEAN_COMMAND_TOPIC = '/sim/clean_command'
SIM_CLEAN_STATE_TOPIC = '/sim/clean_state'
# 다시 닦으러 갔는데 이미 다 닦여 있을 때 청소 결과에 들어가는 말 (leak_clean_bridge 와 같다)
NOTHING_TO_CLEAN = '닦을 누출이 없음'
