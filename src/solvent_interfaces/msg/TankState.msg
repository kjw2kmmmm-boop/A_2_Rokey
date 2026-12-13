# IBC 한 기의 실제 상태 (시설·지게차 관측 → Task Manager)
std_msgs/Header header
string tank_id              # N_1 ~ N_3, S_1 ~ S_3
string location             # 저장 칸 이름, A, B, 또는 carrier(운반 중)
uint8 PHASE_UNKNOWN=0
uint8 PHASE_EMPTY=1
uint8 PHASE_IN_TRANSIT=2
uint8 PHASE_PLACED=3
uint8 PHASE_FULL=4
uint8 PHASE_DISCONNECTED=5
uint8 PHASE_RETURNED=6
uint8 phase
float32 volume_l            # L, 모르면 NaN
float32 mass_kg             # kg, 모르면 NaN
