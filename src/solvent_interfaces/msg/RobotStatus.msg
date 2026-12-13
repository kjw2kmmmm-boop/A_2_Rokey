# 로봇 실제 상태 (로봇 → Task Manager). 1차 Task Manager 요구 계약, 로봇 담당과 조정 예정.
std_msgs/Header header
string robot_id             # master, lift (common/constants.py ROBOT_IDS)
uint8 MOTION_UNKNOWN=0
uint8 MOTION_STOPPED=1
uint8 MOTION_MOVING=2
uint8 motion
uint8 FORKS_UNKNOWN=0       # 지게차가 아니면 UNKNOWN
uint8 FORKS_LOWERED=1
uint8 FORKS_RAISED=2
uint8 forks
string load_tank_id         # 싣고 있는 IBC, 없으면 빈 문자열
