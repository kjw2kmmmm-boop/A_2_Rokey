// 프론트엔드 설정. 주소, 토픽 이름, 로봇·카메라 목록처럼 바뀔 수 있는 값은 모두 여기서만 고친다.
// ⚠ 손목 카메라(/rgb) 외의 토픽/서비스 이름과 메시지 형식은 "예시"다.
//   solvent_interfaces 와 로봇 namespace 가 확정되면 이 파일과 adapters.js 만 바꾼다.

const HOST = location.hostname || 'localhost';

export const CONFIG = {
  rosbridgeUrl: `ws://${HOST}:9090`, // rosbridge_server (상태·명령·알림)
  videoServerUrl: `http://${HOST}:8080`, // web_video_server (카메라 영상)
  // 카메라가 많으니 해상도를 낮춰 받는다.
  // qos_profile: best effort 로 나오는 영상은 기본값(reliable)으로 받으면 한 장도 안 온다
  videoQuery: 'type=mjpeg&qos_profile=sensor_data&width=640&height=480&quality=70',

  reconnectMs: 3000, // 연결이 끊기면 3초 후 재연결
  serviceTimeoutMs: 5000, // 서비스 응답 대기 한계
  staleSec: 3, // 이 시간(초) 넘게 새 데이터가 안 오면 '신호 끊김' 표시

  // 지도: 창고 도면은 js/facility_layout.js (Isaac Sim 씬에서 자동 생성, 12 x 7 m, map 프레임)
  map: {
    trailMaxPoints: 300, // 로봇 이동 경로로 남길 최대 점 수
    trailMinStepM: 0.05, // 이보다 적게 움직이면 경로 점을 추가하지 않음 (m)
    // 주입 위치: 씬의 배관(밸브 포함)이 N5·S5 칸 옆 동쪽 벽에서 끝나므로 이 두 칸으로 본다. 팀 확인 필요
    injectionBays: ['N5', 'S5'],
  },

  // 로봇 2대. namespace 는 팀 확정 전 임시값 (/master, /lift)
  robots: [
    {
      id: 'master', name: 'AMR + 로봇팔', role: '마스터 로봇', color: '#2563eb',
      poseTopic: { name: '/master/robot_pose', type: 'geometry_msgs/msg/PoseStamped' },
      stateTopic: { name: '/master/robot_state', type: 'std_msgs/msg/String' },
    },
    {
      id: 'lift', name: '지게차', role: '리프트 로봇', color: '#ea580c',
      poseTopic: { name: '/lift/robot_pose', type: 'geometry_msgs/msg/PoseStamped' },
      stateTopic: { name: '/lift/robot_state', type: 'std_msgs/msg/String' },
    },
  ],

  // 카메라 6대 = CCTV 4대 + 로봇 카메라 2대.
  // zones: 그 CCTV가 비추는 저장 칸 (누출 시 자동으로 띄움). pos: 지도에 그릴 CCTV 위치 (m). 배치·토픽은 가정값
  cameras: [
    { id: 'cctv1', name: 'CCTV 1 · 북서', kind: 'cctv', zones: ['N1', 'N2', 'N3'], pos: { x: 0.35, y: 6.65 }, topic: '/cctv/nw/image_raw' },
    { id: 'cctv2', name: 'CCTV 2 · 북동', kind: 'cctv', zones: ['N4', 'N5'], pos: { x: 11.65, y: 6.65 }, topic: '/cctv/ne/image_raw' },
    { id: 'cctv3', name: 'CCTV 3 · 남서', kind: 'cctv', zones: ['S1', 'S2', 'S3'], pos: { x: 0.35, y: 0.35 }, topic: '/cctv/sw/image_raw' },
    { id: 'cctv4', name: 'CCTV 4 · 남동', kind: 'cctv', zones: ['S4', 'S5'], pos: { x: 11.65, y: 0.35 }, topic: '/cctv/se/image_raw' },
    // 'arm' id 는 누출 재확인 단계에서 손목 카메라로 바꿀 때 쓴다 (leak.js)
    { id: 'arm', name: 'AMR 손목 카메라', kind: 'robot', robot: 'master', zones: [], topic: '/rgb' },
    { id: 'lift_cam', name: '지게차 전방 카메라', kind: 'robot', robot: 'lift', zones: [], topic: '/lift/camera/image_raw' },
  ],
  thumbQuery: 'type=mjpeg&qos_profile=sensor_data&width=320&height=240&quality=50', // 작은 화면(썸네일)은 더 낮은 화질로 받는다

  // 공용 구독 토픽. std_msgs/String 은 인터페이스 확정 전 임시 형식 (data 에 JSON 문자열).
  topics: {
    tankStatus: { name: '/tank_status', type: 'std_msgs/msg/String' },
    leakEvent: { name: '/leak_event', type: 'std_msgs/msg/String' },
    safetyStatus: { name: '/task_manager/safety_status', type: 'solvent_interfaces/msg/SafetyStatus' },
    facilityNotice: { name: '/facility/notice', type: 'std_msgs/msg/String' }, // 지게차 전체 사이클: 위 밸브 열림 등 시설 알림
    leakScenario: { name: '/leak_scenario/state', type: 'std_msgs/msg/String' }, // 누출 시험: 고를 수 있는 탱크, 지금 누출
    leakSeverity: { name: '/sim/leak_severity', type: 'std_msgs/msg/String' }, // 누출 속도(소·중·강) 전달
    cleanPasses: { name: '/leak_response/clean_passes', type: 'std_msgs/msg/UInt8' }, // 청소 횟수 1(첫 반만)·2(반씩 두 번)
  },

  // 호출 서비스. Trigger 응답은 { success, message }.
  services: {
    startTask: { name: '/task_manager/start', type: 'std_srvs/srv/Trigger' },
    stopTask: { name: '/task_manager/stop', type: 'std_srvs/srv/Trigger' },
    emergencyStop: { name: '/task_manager/emergency_stop', type: 'std_srvs/srv/Trigger' },
    approveRecovery: { name: '/task_manager/approve_recovery', type: 'std_srvs/srv/Trigger' },
    closeIncident: { name: '/task_manager/close_incident', type: 'std_srvs/srv/Trigger' },
    releaseEstop: { name: '/task_manager/release_estop', type: 'std_srvs/srv/Trigger' },
    resume: { name: '/task_manager/resume', type: 'std_srvs/srv/Trigger' },
    reset: { name: '/task_manager/reset', type: 'std_srvs/srv/Trigger' },
    injectLeak: { name: '/leak_scenario/inject', type: 'solvent_interfaces/srv/InjectLeak' },
    clearLeak: { name: '/leak_scenario/clear', type: 'std_srvs/srv/Trigger' },
    history: { name: '/db/get_history', type: 'solvent_interfaces/srv/GetHistory' },
  },
};
