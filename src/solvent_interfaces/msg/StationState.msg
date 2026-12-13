# 작업장 A/B의 실제 상태 (시설 → Task Manager). 명령 응답이 아니라 관측값이다.
std_msgs/Header header      # stamp: 관측 시각
string station_id           # A, B
uint8 FLOW_UNKNOWN=0
uint8 FLOW_STOPPED=1
uint8 FLOW_FLOWING=2
uint8 supply_flow           # 실제 공급 흐름
uint8 PIPE_UNKNOWN=0
uint8 PIPE_DISCONNECTED=1
uint8 PIPE_CONNECTED=2
uint8 pipe_state
string tank_id              # 연결된 IBC, 없으면 빈 문자열
float32 volume_l            # 연결된 IBC 실제량 (L), 모르면 NaN
float32 remaining_fill_sec  # 주입 종료까지 남은 시간 (s), 주입 중이 아니면 NaN
