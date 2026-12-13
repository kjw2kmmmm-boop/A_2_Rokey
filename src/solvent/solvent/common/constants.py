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

# 로봇 (namespace 이름 = robot_id). frontend/js/config.js 의 robots[].id 와 같다
ROBOT_IDS = ('master', 'lift')
ROBOT_POSE_TOPIC_FORMAT = '/{robot_id}/robot_pose'      # geometry_msgs/PoseStamped (map 기준)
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
ARM_JOINT_COMMAND_TOPIC = '/m0609/joint_command'   # sensor_msgs/JointState, 팔·그리퍼 관절 위치 목표 (rad)
ARM_JOINT_STATES_TOPIC = '/m0609/joint_states'     # sensor_msgs/JointState, 팔·그리퍼 관절 현재값
# sensor_msgs/JointState, name=밸브 ID, position=돌린 각도 (rad)
VALVE_STATES_TOPIC = '/valve_states'
# solvent_interfaces/action/CloseValve (task_manager 가 보냄)
CLOSE_VALVE_ACTION = '/amr_control/close_valve'
# solvent_interfaces/action/MoveArm (마스터 로봇 arm_control 이 받음): 누출 확인 자세, 접기
MOVE_ARM_ACTION = '/arm_control/move_arm'

# 누출 범위 (solvent_interfaces/msg/SpillDetection). leak_detector 가 확정된 바닥 누출을 주기적으로 보낸다
SPILL_DETECTION_TOPIC = '/leak_detector/spill'
# 손목 카메라 누출 확인 (solvent_interfaces/srv/VerifyArea). wrist_inspector 가 제공한다
VERIFY_AREA_SERVICE = '/vision/verify_area'
