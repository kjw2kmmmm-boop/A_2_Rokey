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
