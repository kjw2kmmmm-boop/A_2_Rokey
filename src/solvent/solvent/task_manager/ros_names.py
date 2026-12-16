"""
Task Manager가 쓰는 토픽·서비스·액션 이름 (1차 결정, 2026-12-12).

AGENTS.md 5번은 공용 문자열을 common/constants.py에 두도록 한다. 그 파일은 팀원 브랜치
(feat/db-history)에 따로 있어 지금 만들면 merge 때 충돌하므로, 합쳐질 때 옮긴다.
"""

# Task Manager가 제공 (기존 이름 유지)
TASK_START_SERVICE = '/task_manager/start'
TASK_STOP_SERVICE = '/task_manager/stop'
TASK_EMERGENCY_STOP_SERVICE = '/task_manager/emergency_stop'
# Task Manager가 제공 (신규)
TASK_APPROVE_RECOVERY_SERVICE = '/task_manager/approve_recovery'
TASK_LEAK_REPORT_SERVICE = '/task_manager/leak_report'
TASK_RESET_SERVICE = '/task_manager/reset'
TASK_RELEASE_ESTOP_SERVICE = '/task_manager/release_estop'
TASK_RESUME_SERVICE = '/task_manager/resume'       # HOLD에서 같은 run 이어서 진행
TASK_CONFIRM_VALVE_SERVICE = '/task_manager/confirm_valve_closed'  # 운영자 IBC 밸브 현장 확인
TASK_CLOSE_INCIDENT_SERVICE = '/task_manager/close_incident'  # 운영자 사건 종료(이후 리셋만)
SAFETY_STATUS_TOPIC = '/task_manager/safety_status'
SAFETY_ACTION_TOPIC = '/task_manager/safety_actions'
HISTORY_EVENT_TOPIC = '/task_manager/history_event'

# 시설 (Isaac 또는 mock_world_node)
STATION_STATE_TOPIC = '/facility/station_state'
TANK_STATE_TOPIC = '/facility/tank_state'
CUTOFF_SUPPLY_SERVICE = '/facility/cutoff_supply'
FACILITY_OPERATION_ACTION = '/facility/operation'
FACILITY_RESET_SERVICE = '/facility/reset'          # std_srvs/Trigger, 초기 조건으로 복원

# 로봇. 기존 프런트 임시 namespace(/master, /lift)를 따른다.
MASTER_STATUS_TOPIC = '/master/status'
LIFT_STATUS_TOPIC = '/lift/status'
FORKLIFT_STEP_ACTION = '/lift/step'
CLOSE_VALVE_ACTION = '/amr_control/close_valve'   # feat/db-history amr_control_node

# CV (기존 팀원 노드의 JSON 이벤트)
LEAK_EVENT_TOPIC = '/leak_event'

# Mock 세계 전용
MOCK_INJECT_LEAK_SERVICE = '/mock_world/inject_leak'
