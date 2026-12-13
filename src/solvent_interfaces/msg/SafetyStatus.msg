# Task Manager 상태 (Task Manager → UI·DB). 주기 발행.
std_msgs/Header header
string run_id
string run_state            # INITIALIZING, READY, RUNNING, HOLD, COMPLETED, RESETTING
uint8 MODE_CLEAR=0
uint8 MODE_LEAK_RESPONSE=1
uint8 MODE_RECOVERING=2
uint8 MODE_HOLD=3
uint8 MODE_ESTOP=4
uint8 mode
string leak_phase           # ISOLATING, INSPECT_SOURCE, AWAIT_TOOL, CLEANING, DONE 또는 빈 값
string incident_id
bool dispatch_allowed       # 새 작업 배정 가능
bool safety_confirmed       # 공급·로봇 정지가 실제 관측으로 확인됨
bool tie_unresolved         # 두 작업장 모두 15초 이내 동률
string recovery_blocker     # 복구 승인을 막는 이유, 없으면 빈 값
string reason               # 마지막 상태 전이 사유
