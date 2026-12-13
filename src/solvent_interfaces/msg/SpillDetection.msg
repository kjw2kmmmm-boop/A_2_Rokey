# CCTV 한 대가 확정한 바닥 누출 하나. 보이는 동안 주기적으로 다시 보낸다 (범위가 커지면 값도 커진다)
# 보내는 쪽: leak_detector (/leak_detector/spill)
std_msgs/Header header      # stamp: 영상 시각, frame_id: regions 의 좌표 기준 (map)
string event_id             # 같은 카메라의 같은 누출이면 그대로 (/leak_event 의 event_id 와 같다)
string camera_id
string zone                 # 'floor'
SpillRegion[] regions       # 오염 범위 (m)
