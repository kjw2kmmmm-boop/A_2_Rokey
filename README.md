# A_2_Rokey

ROS 2 Jazzy + Isaac Sim 기반 유류창고 자율 관리 로봇 (모바일 매니퓰레이터 + 리프트 로봇)

## 김창균_packages — CCTV 오염물 회피 주행 독립 테스트

이 브랜치는 Final 기반에 오염물 회피 시연 전용 코드를 추가한 브랜치입니다. 기존 통합 시스템(청소/밸브/Task Manager)은 변경하거나 함께 실행하지 않습니다. **Isaac Sim 전용**이며 실제 로봇에는 실행하지 마세요.

- **[오염물 회피 주행 실행 방법 및 검증 가이드](spill_avoidance_demo/README.md)**
- 자동 실행: `python3 spill_avoidance_demo/run_play_test.py baseline` 또는 `avoidance`로 Isaac Sim을 띄우고 Play를 누르면 센서/TF 검사 후 전체 테스트가 시작됩니다.
- 비교 모드: `baseline`(CCTV 검출만, 최초 경로 유지) / `avoidance`(기본값, CCTV 검출 → Global/Local Costmap 장애물 등록 → 동일 목적지 우회). 두 모드 모두 기존 LiDAR 장애물 처리를 유지합니다.
- RViz에서는 최초 경로(노랑), 우회 경로(초록), 실제 궤적(하늘색), 검출된 오염 영역(빨강)을 비교할 수 있습니다.
- 코드 배치는 `spill_avoidance_demo/`이며 원본 ROS 패키지 및 Nav2 YAML/RViz 설정은 Final 버전을 그대로 사용합니다.

```bash
git clone --branch '김창균_packages' --single-branch https://github.com/kjw2kmmmm-boop/A_2_Rokey.git "$HOME/ROKEY_spill_demo"
cd "$HOME/ROKEY_spill_demo"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select solvent_interfaces solvent
source install/setup.bash
```

Isaac 씬·브리지·CCTV·유출 생성 스크립트를 실행하고, 가이드에 따라 초기 위치 정합을 확인한 뒤 별도의 두 터미널에서 시작합니다. (아래 기존 프로젝트 문서는 참고용입니다.)


## SLAM / Navigation PPT 촬영 전용 독립 테스트

- **[6지점 순찰 및 RViz 촬영 실행 방법 (README.txt)](patrol_capture_demo/README.txt)**
- 새 `patrol_capture_demo/`는 SLAM과 AMCL Navigation을 분리하고, 5개 RViz 프리셋과 도착 상태 및 map TF 기반 누적 이동 궤적 시각화를 제공합니다.
- Play 자동 실행: `python3 patrol_capture_demo/run_play_test.py navigation --view patrol` → Isaac Sim Play → 센서/TF 확인 → Nav2/RViz → 6지점 순찰.
- `--view amcl|planner|costmap|patrol`로 촬영 화면을 선택하며, `slam --view slam`은 지도 생성과 RViz를 자동 시작하고 안전한 자유공간 목표를 수동 지정합니다.
- 기존 순찰 코드에서는 선택적 `--capture-status` 옵션만 추가했습니다. 원본 주행 알고리즘 및 오염물 회피 데모는 유지됩니다.
- Isaac Sim 전용이며, 기존 통합/오염물 테스트 Launch와 중복 실행하지 않습니다. ROS 패키지를 다시 빌드한 뒤 가이드대로 실행합니다.

## 구조

```
A_2_Rokey/
├── spill_avoidance_demo/    # 오염물 회피 독립 시연
├── patrol_capture_demo/    # SLAM / Navigation PPT 촬영
├── src/                     # ROS 2 패키지 (colcon 빌드)
│   ├── solvent_interfaces/  # msg / srv / action 정의
│   └── solvent/             # 노드 (Python)
│       ├── solvent/
│       │   ├── arm/          # 로봇팔
│       │   ├── nav/          # AMR 자율주행
│       │   ├── vision/       # 인식 (누출, 오염 감지)
│       │   ├── task_manager/ # 전체 작업 흐름 조율
│       │   └── common/       # 공통 함수/상수 (노드 X)
│       ├── launch/
│       └── config/          # 파라미터 yaml
├── frontend/                # 웹 UI
├── db/                      # DB 스키마 (DB 종류 미정)
└── isaac_sim/               # 시뮬레이션 씬, 에셋, 스크립트
```

## 왜 이렇게 나눴나

- **solvent_interfaces 분리**: msg/srv/action은 CMake 패키지에서만 생성되고, `solvent`는 Python 패키지라서 분리했습니다. 노드, 프론트, Isaac Sim이 같이 쓰는 공통 약속입니다.
- **frontend / db / isaac_sim은 src 밖**: ROS 패키지가 아니라서 src 밖에 뒀습니다. frontend는 npm으로 빌드하고, isaac_sim은 Isaac 전용 Python으로 실행합니다. src 안에 있으면 colcon이 불필요한 파일까지 탐색해서 빌드가 느려지거나 꼬일 수 있습니다.
  - frontend ↔ ROS: `rosbridge` (WebSocket)
  - isaac_sim ↔ ROS: Isaac Sim ROS 2 Bridge (토픽). `solvent` 노드는 상대가 시뮬레이션인지 실제 로봇인지 몰라도 되게 만듭니다.
- **common/**: 두 곳 이상에서 쓰는 함수만 넣습니다. 한 곳에서만 쓰면 해당 기능 폴더에 둡니다. 새 기능을 만들기 전에 먼저 여기서 찾습니다.
  - ROS 노드: `src/solvent/solvent/common/` — `constants`(토픽·서비스·프레임 이름), `geometry`(yaw↔쿼터니언, 각도 차이, 거리·방향, 속도 제한), `watchdog`(명령·센서 끊김 판정), `ros_msgs`(PoseStamped, JSON String, 파라미터 검증), `node_runner`(안전 종료 main), `state_machine`(상태 머신·재시도 제한), `async_call`(서비스·액션 타임아웃), `payloads`(프론트엔드와 주고받는 JSON 형식)
  - Isaac 스크립트: `isaac_sim/scripts/isaac_common/` — `usd_utils`(스테이지·prim·재질·도형), `physics_utils`(충돌·강체·고정 관절·관절 목표), `articulation_utils`(관절 찾기·읽기), `grasp`(잡기·놓기), `camera_utils`(카메라 값 → leak_detector.yaml), `ros2_bridge`(카메라·/clock ROS 그래프), `sim_loop`(매 프레임 콜백), `transform_utils`(4x4 자세·쿼터니언), `app`(standalone SimulationApp). Isaac Python 전용이라 ROS 노드에서는 import 하지 않습니다. 오프라인 테스트: `cd isaac_sim/scripts && python3 -m pytest tests -q`
  - 프론트엔드: `frontend/js/common/` — `dom`, `freshness`(신호 끊김 배지), `geometry`, `format`
- **DB (종류 미정: SQLite / MySQL 등 검토 중)**: 이력 기록용입니다. 로봇 제어는 ROS 토픽/액션으로 바로 하고, DB에는 `db_node`가 기록만 합니다.

## 규칙

- **인터페이스 추가**: `msg/`, `srv/`, `action/`에 파일만 넣으면 됩니다(CMake 수정 불필요). 파일 이름은 `LeakEvent.msg`처럼 CamelCase로 씁니다.
- **노드 추가**: 기능 폴더에 `*_node.py`를 만들고 `setup.py`의 `console_scripts`에 등록합니다.
  ```python
  'arm_controller = solvent.arm.arm_controller_node:main',
  ```
- **새 폴더**를 만들면 빈 `__init__.py`를 같이 만듭니다. 없으면 설치되지 않습니다.
- **수치(속도, 좌표, 임계값 등)는 코드 대신 `config/*.yaml`에** 둡니다. 노드에서는 `declare_parameter`로 읽습니다.
- **DB에 직접 쓰는 건 `db_node`만** 합니다. 다른 노드는 토픽이나 서비스로 요청합니다(DB 접근 창구를 하나로 모아 충돌과 중복 코드를 막음).

## .gitignore

자동으로 생성되는 것, 큰 파일, 비밀 정보는 올리지 않습니다.

- `build/ install/ log/`, `__pycache__/`, `node_modules/`, `frontend/dist/`: 빌드하면 다시 생깁니다.
- `*.mcap *.db3 *.pt`: rosbag과 모델 파일이라 용량이 큽니다.
- `*.sqlite`, `.env`: DB 데이터 파일과 비밀번호입니다.

GitHub은 100MB 넘는 파일을 받지 않습니다. 큰 에셋(USD, 모델)은 올리기 전에 용량을 확인하고, 50MB 이상이면 Git LFS를 검토합니다.

`.gitkeep`은 빈 폴더를 git에 올리기 위한 빈 파일입니다.

## 빌드

```bash
cd ~/project3/A_2_Rokey        # 반드시 루트에서
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

`requirements.txt`는 pip로만 설치할 수 있는 라이브러리 목록입니다. 아직 비어 있습니다.
Ubuntu 24.04는 그냥 `pip install`을 막아 두었기 때문에, 목록이 생기면 설치 방법을 팀에서 정해 여기에 적습니다.

## 누출 대응 실행

```bash
ros2 launch solvent leak_response.launch.py                # 가짜 로봇: Isaac 없이 흐름·화면 시험
ros2 launch solvent leak_response.launch.py robot:=real    # Isaac 로봇: Nav2 와 isaac_sim/scripts/leak_scenario.py 를 먼저 켠다
ros2 launch rosbridge_server rosbridge_websocket_launch.xml

ros2 launch solvent leak_response_isaac.launch.py          # Isaac 로봇 + Nav2·RViz·rosbridge·카메라 영상·화면까지 한 번에
```

화면(`frontend/README.md`)의 **작업 제어 → 작업 시작 → 누출 시험**에서 탱크를 골라 누출을 만듭니다. 흐름 설명은 `launch/leak_response.launch.py`와 `task_manager/leak_response_node.py` 맨 위에 있습니다.

---

## AI 작업 규칙

AI로 코드를 작성할 때 따라야 할 규칙은 **[AGENTS.md](AGENTS.md)**에 있습니다.

- 비슷한 기능이 `common/`이나 다른 폴더에 있으면 새로 만들기 전에 먼저 묻습니다.
- 바뀔 가능성이 높은 값은 `config/*.yaml`로 뺄지 제안합니다.
- 다른 사람의 코드, 인터페이스, 토픽에 영향이 있으면 수정하기 전에 묻습니다.
- 안전(fail-safe), 타임아웃, 로깅, 테스트 같은 현업 기준을 지킵니다.
- 작업 후에는 변경 파일, 영향 범위, 검증 결과, 놓친 부분을 보고합니다.

| AI 도구 | 적용 방법 |
|---|---|
| Claude Code | `CLAUDE.md`를 자동으로 읽습니다 (README와 AGENTS.md를 불러옴). |
| Codex, Cursor, Antigravity | `AGENTS.md`를 자동으로 읽습니다. (Antigravity는 최신 버전으로 업데이트) |
| ChatGPT 등 웹 채팅 | `AGENTS.md` 내용을 복사해서 첫 메시지에 붙여 넣습니다. |

저장소 **루트 폴더**(`A_2_Rokey/`)를 열고 작업해야 자동으로 읽습니다. 처음에 "이 프로젝트 규칙 요약해줘"라고 물어서 적용됐는지 확인하세요.
