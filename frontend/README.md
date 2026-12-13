# frontend — 유류창고 관리 로봇 대시보드

빌드 없이 실행되는 HTML/JS 웹 화면입니다(Node.js 불필요). rosbridge로 ROS에 연결하고, 카메라 영상은 web_video_server로 받습니다.

## 실행

```bash
# 1) ROS 쪽 (로봇 PC, 처음 한 번 설치)
sudo apt install ros-jazzy-rosbridge-suite ros-jazzy-web-video-server
ros2 launch rosbridge_server rosbridge_websocket_launch.xml   # ws://:9090
ros2 run web_video_server web_video_server                     # http://:8080

# 2) 프론트엔드 (저장소 루트에서)
python3 frontend/tools/serve.py          # 캐시를 끈 개발 서버 (python3 -m http.server 는 예전 JS가 남을 수 있음)
# 브라우저: http://localhost:8000          ← 실제 ROS 연결 (첫 화면: 현장)
#           http://localhost:8000/?mock=1   ← ROS 없이 가짜 데이터·가짜 카메라로 화면 확인 (위쪽 신호 끊기 버튼)
```

**ROS_DOMAIN_ID를 팀과 맞춘다.** 지금 팀 노드(손목 카메라 `/rgb`)는 도메인 108을 쓴다. rosbridge와 web_video_server를 띄우는 터미널에서 먼저 `export ROS_DOMAIN_ID=108` 한다. 다르면 "연결됨"인데 데이터가 안 온다.

`index.html`을 파일로 바로 열면(file://) 동작하지 않습니다. 반드시 위처럼 서버로 띄웁니다.

## 구조

```
frontend/
├── index.html            # 화면 뼈대: 왼쪽 메뉴 + 상단 바(연결 상태, 비상정지) + 화면 4개
├── flowchart.html        # 프론트엔드 동작 플로우차트 (PNG 저장 버튼)
├── css/style.css
├── tools/usd_to_layout.py  # Isaac Sim 씬(usda) → js/facility_layout.js 생성 (씬이 바뀌면 다시 실행)
└── js/
    ├── config.js         # ★ 주소, 로봇·토픽·서비스 이름, 카메라 목록 — 값은 여기서만 고친다
    ├── adapters.js       # ★ ROS 메시지 → 화면 데이터 변환 — 메시지 형식이 바뀌면 여기만 고친다
    ├── facility_layout.js  # 자동 생성: 창고 도면(12 x 7 m) 바닥선, 저장 칸 N1~N5/S1~S5, 밸브, 안전설비 위치
    ├── ros.js            # rosbridge 연결, 3초 자동 재연결, 재구독, 서비스 타임아웃
    ├── mock.js           # ?mock=1 일 때만 쓰는 가짜 ROS (화면 미리보기용)
    ├── dom.js            # DOM 헬퍼 (문자열은 항상 textContent)
    ├── app.js            # 진입점: 화면 전환, 연결 상태, 상단 비상정지, 구독 연결
    └── views/
        ├── site.js       # 현장: 지도 + 로봇 카드 2대 + 탱크·밸브 + 카메라 썸네일(클릭 시 카메라 탭에서 크게)
        ├── sitemap.js    # 현장 2D 지도 (로봇 위치·방향·이동 경로, 저장 칸 탱크 상태, 누출 위치)
        ├── camview.js    # 카메라: 6대(CCTV 4 + 로봇 2) 중 고른 것을 크게 + 작은 2D 지도 + 카메라 정보
        ├── control.js    # 작업 제어: 시작/정지(확인 창), 비상정지(바로 실행), 결과 기록
        ├── leaktest.js   # 작업 제어 탭의 작업 관리자 상태·복구 버튼 + 누출 시험(탱크 앞에 누출 만들기)
        ├── history.js    # 이력: 필터 → db_node 서비스 → 표
        ├── leak.js       # 누출 알림: 오른쪽 고정 패널, 경고음, 해당 칸 CCTV, 대응 단계
        └── cameras.js    # 카메라 영상 타일 (공용)
```

화면은 주소 뒤 `#site`, `#cameras`, `#control`, `#history`로 바로 열 수 있다.

카메라 탭에서 카메라를 고르는 방법: 오른쪽 썸네일 클릭, 숫자키 1~6, 아래 지도의 CCTV 아이콘(①~④)이나 로봇 클릭. 현장 탭의 카메라 썸네일이나 지도 CCTV 아이콘을 눌러도 카메라 탭으로 넘어가 크게 보인다.

## 동작 원칙
- 안전 판단(정지, 밸브 잠금, 청소)은 ROS 쪽이 한다. 프론트는 **표시와 요청만** 한다.
- 연결이 끊기면 배너를 띄우고 명령 버튼을 막는다. 3초마다 재연결한다.
- 로봇·탱크 데이터가 3초(`config.js`의 `staleSec`) 넘게 새로 안 오면 배지를 "신호 끊김"(빨강)으로 바꾸고 지도의 로봇 아이콘을 회색으로 한다. 화면에 남은 값은 마지막으로 받은 값이라 지금 상태와 다를 수 있다는 뜻이다.
- 비상정지는 확인 창 없이 바로 보낸다.
- 경고음은 브라우저 정책 때문에 **화면을 한 번 클릭한 뒤부터** 난다.

## 실제 토픽

| 토픽 | 타입 | 보내는 쪽 | 내용 |
|---|---|---|---|
| `/rgb` | `sensor_msgs/msg/Image` (rgb8) | Isaac Sim `pick_place_color.py` (PC A) | 손목 카메라 영상 → web_video_server로 표시 |

- 색상으로 관리하지 않기로 해서 `/color_id`(색상 분류 결과)는 화면에서 뺐다.

## ⚠ 아직 임시인 것 (팀과 맞춰야 함)
`/rgb` 외의 토픽/서비스 이름과 아래 메시지 형식은 **예시**입니다. 아직 ROS 쪽 노드가 없어서 실제 데이터는 오지 않습니다. `solvent_interfaces`가 확정되면 `config.js`와 `adapters.js`만 바꾸면 됩니다.

| 토픽/서비스 | 임시 타입 | 임시 내용 |
|---|---|---|
| `/master/robot_pose`, `/lift/robot_pose` | `geometry_msgs/msg/PoseStamped` | map 프레임 위치 (namespace 임시) |
| `/master/robot_state`, `/lift/robot_state` | `std_msgs/msg/String` (JSON) | `{"state","task","battery"}` |
| `/tank_status` | `std_msgs/msg/String` (JSON) | `{"tanks":[{"id","state","fill","valve","zone"}]}` zone = 저장 칸 id (N1~S5) |
| `/leak_event` | `std_msgs/msg/String` (JSON) | `{"event_id","zone","x","y","source","stage"}` stage: detected → valve_closed → approaching → checking → adjusting → cleaning → rechecking → done / rework / failed. `camera_id`, `message`는 선택 |
| `/task_manager/safety_status` | `solvent_interfaces/msg/SafetyStatus` | 매니저 모드, 누출 대응 단계, 이유 |
| `/leak_scenario/state` | `std_msgs/msg/String` (JSON) | 누출 시험에서 고를 탱크, 크기 범위, 지금 누출 |
| `/leak_scenario/inject`, `/leak_scenario/clear` | `solvent_interfaces/srv/InjectLeak`, `std_srvs/srv/Trigger` | 누출 발생, 치우기 (시험용) |
| `/task_manager/start`, `/stop`, `/emergency_stop` | `std_srvs/srv/Trigger` | 응답 `{success, message}` |
| `/db/get_history` | `solvent_interfaces/srv/GetHistory` (미정의) | 요청 `{from,to,zone,type}`, 응답 `{records:[{time,zone,type,result}]}` |
| CCTV 1~4, 지게차 전방 카메라 | `sensor_msgs/msg/Image` | `/cctv/nw\|ne\|sw\|se/image_raw`, `/lift/camera/image_raw` |

CCTV 위치(`config.js`의 `cameras[].pos`, 지금은 네 모서리), CCTV가 비추는 저장 칸(`cameras[].zones`)과 저장 칸 이름(N1~N5, S1~S5)도 가정값입니다. Isaac Sim 카메라 배치에 맞춰 바꿔 주세요.
