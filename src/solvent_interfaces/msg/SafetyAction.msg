# Task Manager 안전 감독기가 요청한 동작. 로봇·CV·UI 어댑터가 구독한다.
# action_id는 실행 전체에서 고유하다. 완료는 이 토픽의 응답이 아니라 실제 관측으로 판단한다.
std_msgs/Header header
string action_id
uint8 KIND_SAFE_STOP_ROBOT=1       # 현재 단위 동작을 안전하게 끝내고 정지
uint8 KIND_EMERGENCY_STOP_ROBOT=2  # 즉시 정지
uint8 KIND_CUTOFF_SUPPLY=3         # 작업장 공급 차단 (CutoffSupply 서비스로도 호출)
uint8 KIND_LOWER_FORKS=4
uint8 KIND_ROLLBACK_PIPE=5         # 배관 롤백 (FacilityOperation 액션으로도 호출)
uint8 KIND_CLOSE_IBC_VALVE=6
uint8 KIND_START_CLEANING=7        # 마스터 로봇 청소 시작. 결과는 /task_manager/leak_report 로 보고
uint8 KIND_REQUEST_OPERATOR=8      # 운영자 확인 요청
uint8 kind
string target                      # 로봇 ID, 작업장 ID 또는 operator
string reason
string incident_id                 # 관련 유출 사건, 없으면 빈 문자열
SpillRegion[] regions              # START_CLEANING일 때 청소할 영역 (header.frame_id 기준)
