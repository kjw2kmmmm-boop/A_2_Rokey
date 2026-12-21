# 유류창고 자율 관리 로봇 (A_2_Rokey)

> 최종 제출(final-last)에서 루트 `README.md`를 제출용으로 바꾸면서, 기존 README(팀 구조·규칙·빌드 안내)를 이 파일로 옮겼습니다.

폐유·유류 탱크(IBC) 창고에서 **탱크 운반과 주입을 자동으로 진행하고, 바닥에 누출이 생기면 스스로 멈춰 밸브를 잠그고 청소까지 하는** 다중 로봇 시스템입니다.
ROS 2 Jazzy와 Isaac Sim 5.1로 만든 디지털 트윈에서 동작합니다.

`ROS 2 Jazzy` `Isaac Sim 5.1` `Python 3.12` `Nav2` `OpenCV` `YOLO` `rosbridge`

## 왜 만들었나

유류창고에서 누출이 나면 사람이 직접 들어가 밸브를 잠그고 바닥을 닦아야 합니다. 미끄러짐, 유증기, 화재 위험이 있는 자리입니다.
이 프로젝트는 **감지 → 차단 → 확인 → 청소 → 재확인**을 로봇이 맡고, 사람은 화면에서 상황을 보고 재개를 승인하도록 만들었습니다.

## 주요 기능

| 기능 | 내용 |
|---|---|
| 탱크 운반 | 지게차가 저장 칸의 IBC 탱크를 작업장으로 옮기고, 주입이 끝나면 제자리로 돌려놓습니다. |
| 밸브 조작 | 모바일 매니퓰레이터가 탱크 위 밸브(주입)와 아래 밸브(배출)를 직접 돌립니다. |
| 누출 감지 | CCTV 4대의 영상에서 바닥 누출을 찾고, 같은 자리에 1.5초 이상 보이면 누출로 확정합니다. |
| 손목 카메라 확인 | 로봇이 다가가 손목의 RGB-D 카메라로 진짜 누출인지, 중심과 넓이가 얼마인지 다시 확인합니다. |
| 청소와 재확인 | 습식 흡입기와 대걸레로 닦은 뒤 다시 확인합니다. 남아 있으면 처음을 포함해 최대 3회까지 청소합니다. |
| 안전 관리 | 누출이 나면 공급을 끊고 로봇을 멈춥니다. 복구는 운영자가 승인해야 진행됩니다. |
| 관제 화면 | 지도, 로봇·탱크·밸브 상태, 카메라 영상, 작업 제어, 비상정지를 웹에서 다룹니다. |

## 동작 흐름

```mermaid
flowchart TD
    subgraph N["정상 운영"]
        A[지게차: 탱크를 작업장으로 운반] --> B[로봇: 위 밸브 열기]
        B --> C[900 L 주입]
        C --> D[공급 정지 확인 후 밸브 잠금]
        D --> E[지게차: 탱크를 제자리로]
    end
    subgraph L["누출 대응"]
        F[CCTV 누출 감지] --> G[공급 차단, 로봇 정지]
        G --> H[로봇: 누출 탱크 밸브 잠금]
        H --> I[누출 지점으로 접근]
        I --> J{손목 카메라 확인}
        J -- 누출 맞음 --> K[흡입, 닦기]
        K --> M{깨끗한가?}
        M -- "아니오 (최대 3회)" --> K
    end
    N -. 작업 중 누출 .-> F
    M -- 예 --> O[운영자 승인]
    O --> P[멈춘 작업 재개]
    M -- 3회 모두 실패 --> Q[HOLD: 정지하고 사람을 기다림]
```

시간 초과나 통신 끊김처럼 판단할 수 없는 상황에서는 로봇을 멈추는 쪽을 선택합니다.

## 시스템 구조

```mermaid
flowchart LR
    subgraph ISAAC["Isaac Sim"]
        W[창고, 탱크, 누출]
        R[마스터 로봇, 지게차]
        CAM[CCTV 4대, 손목 카메라, 라이다]
    end
    subgraph ROS["ROS 2 (src/solvent)"]
        V["vision<br/>누출 감지, 손목 확인"]
        T["task_manager<br/>작업 순서, 안전 단계, 누출 대응"]
        NAV["nav<br/>Nav2 주행, 누출 접근"]
        ARM["arm<br/>팔, 밸브, 청소"]
        FAC["facility<br/>작업장, 지게차, 공급"]
    end
    UI["관제 화면 (frontend)"]
    CAM -->|영상| V
    V -->|누출 위치| T
    T -->|이동 요청| NAV
    T -->|밸브, 청소 요청| ARM
    T -->|운반, 차단 요청| FAC
    NAV -->|속도 명령| R
    ARM -->|관절 목표| R
    FAC <-->|브리지| W
    UI <-->|rosbridge| T
    CAM -->|web_video_server| UI
```

ROS 노드는 Isaac Sim 코드를 직접 불러오지 않고 토픽, 서비스, 액션으로만 통신합니다.

| 폴더 | 대표 노드 | 역할 |
|---|---|---|
| `task_manager/` | `task_manager`, `leak_response` | 작업 배정과 안전 단계 관리, 누출 대응 순서 실행 |
| `vision/` | `leak_detector`, `wrist_inspector` | CCTV 누출 감지, 손목 카메라 확인 |
| `nav/` | `spill_approach`, `ridgeback_drive` | 누출 앞까지 주행, 차체 속도 제어 |
| `arm/` | `amr_control`, `arm_control` | 밸브 조작, 팔 자세와 청소 동작 |
| `facility/` | `isaac_bridge`, `fill_valve_coordinator` | 지게차·작업장 연결, 주입 밸브 순서 |

## 로봇과 환경

- **마스터 로봇**: Clearpath Ridgeback(전방향 이동 차체) + Doosan M0609(6축 팔) + OnRobot RG2(그리퍼) + RealSense D455(손목 카메라) + 2D 라이다. 습식 흡입기와 대걸레를 씁니다.
- **리프트 로봇**: NVIDIA ForkliftB
- **창고**: 12 × 7 m, IBC 탱크 8기, 주입 작업장 2곳(A, B), CCTV 4대
- 시연 씬: [`isaac_sim/scenes/demo_final.usda`](../isaac_sim/scenes/demo_final.usda)

## 폴더 구조

```
A_2_Rokey/
├── src/
│   ├── solvent_interfaces/     # msg / srv / action 정의
│   └── solvent/                # ROS 2 노드 (Python), launch, config, test
├── isaac_sim/
│   ├── scenes/  assets/        # 시뮬레이션 씬과 에셋
│   ├── scripts/                # Isaac Sim 안에서 도는 스크립트
│   └── tetete/                 # 전체 실행기 (start_all.py)
├── frontend/                   # 웹 관제 화면 (HTML/JS, 빌드 불필요)
├── db/                         # 이력 DB 스키마
├── yolo_spill_dataset_2000/    # YOLO 학습용 합성 데이터셋
└── docs/                       # 설계, 실행 문서
```

## 설치

Ubuntu 24.04와 ROS 2 Jazzy가 필요합니다. 로봇까지 움직이려면 Isaac Sim 5.1과 NVIDIA GPU가 있어야 합니다.

```bash
git clone https://github.com/kjw2kmmmm-boop/A_2_Rokey.git
cd A_2_Rokey
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-rosbridge-suite ros-jazzy-web-video-server
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install      # 반드시 저장소 루트에서
source install/setup.bash
```

## 실행

### 1. 화면만 보기 (ROS, Isaac Sim 불필요)

```bash
python3 frontend/tools/serve.py
```

브라우저에서 `http://localhost:8000/?mock=1`을 열면 가짜 데이터로 화면을 볼 수 있습니다.

### 2. 가짜 로봇으로 흐름 보기 (Isaac Sim 불필요)

터미널마다 `source install/setup.bash`를 먼저 실행합니다.

```bash
ros2 launch solvent leak_response.launch.py                      # 터미널 1
ros2 launch rosbridge_server rosbridge_websocket_launch.xml      # 터미널 2
python3 frontend/tools/serve.py                                  # 터미널 3 → http://localhost:8000
```

### 3. Isaac Sim으로 전체 실행 (PC 한 대)

1. Isaac Sim 5.1을 켜고 `Window → Extensions`에서 `isaacsim.code_editor.vscode`를 켭니다. 지게차 에셋을 내려받으므로 인터넷이 필요합니다.
2. 저장소 루트에서 실행합니다. 씬, Nav2, 노드, 화면이 함께 켜지며 `Ctrl+C`로 끝냅니다.

```bash
python3 isaac_sim/tetete/start_all.py --isaac 127.0.0.1 --forklift
```

PC 여러 대로 나눠 실행하려면 [노트북 3대 구성](three-laptop-setup.md)을 따릅니다.

### 누출 만들어 보기

2번이나 3번으로 켠 뒤 화면의 **작업 제어 → 작업 시작 → 누출 시험**에서 탱크를 고르면, 누출이 생기고 대응 과정이 화면에 표시됩니다.

## 테스트

```bash
colcon test --packages-select solvent && colcon test-result --verbose
cd isaac_sim/scripts && python3 -m pytest tests -q
```

## 개선 결과

모두 Isaac Sim 시뮬레이션 기준입니다.

| 항목 | 이전 | 이후 |
|---|---|---|
| 누출 확정에 필요한 시간 | 3.0초 | 1.5초 |
| 탱크를 내려놓는 위치 오차 | 약 10 cm | 0.9 cm 이내 |
| 저장 칸 정위치 안착 | 9회 중 0회 | 3회 중 3회 |
| 시뮬레이션 속도 | 17 FPS | 26.5 FPS |

## 현재 한계

- 실제 로봇이 아닌 시뮬레이션에서만 확인했습니다.
- 주입 배관 연결과 주입량은 물리 계산이 아니라 모의 신호입니다.
- 기본 누출 감지는 색을 기준으로 검은 누출을 찾습니다. 합성 이미지 2,000장으로 학습한 YOLO 분할 모델은 아직 기본 실행에 연결되어 있지 않습니다.
- 이력은 조회 기능과 DB 스키마까지 있으며, 운영 기록을 자동으로 저장하는 노드는 아직 포함되어 있지 않습니다.

## 문서

- [노트북 3대 구성 실행법](three-laptop-setup.md)
- [ROS 인터페이스 초안](ros-interface-draft.md)
- [관제 화면 안내](../frontend/README.md)
- [손목 카메라 누출 확인](../leak_inspect.md)
- [DB 요구사항](../db.md)
- [AI 작업 규칙](../AGENTS.md)

<details>
<summary>폴더를 나눈 이유, 노드·인터페이스 추가 방법, .gitignore, AI 작업 규칙</summary>

### 왜 이렇게 나눴나

- **solvent_interfaces 분리**: msg/srv/action은 CMake 패키지에서만 생성되고, `solvent`는 Python 패키지라서 분리했습니다. 노드, 프론트, Isaac Sim이 같이 쓰는 공통 약속입니다.
- **frontend / db / isaac_sim은 src 밖**: ROS 패키지가 아니라서 src 밖에 뒀습니다. frontend는 npm으로 빌드하고, isaac_sim은 Isaac 전용 Python으로 실행합니다. src 안에 있으면 colcon이 불필요한 파일까지 탐색해서 빌드가 느려지거나 꼬일 수 있습니다.
  - frontend ↔ ROS: `rosbridge` (WebSocket)
  - isaac_sim ↔ ROS: Isaac Sim ROS 2 Bridge (토픽). `solvent` 노드는 상대가 시뮬레이션인지 실제 로봇인지 몰라도 되게 만듭니다.
- **common/**: 두 곳 이상에서 쓰는 함수만 넣습니다. 한 곳에서만 쓰면 해당 기능 폴더에 둡니다. 새 기능을 만들기 전에 먼저 여기서 찾습니다.
  - ROS 노드: `src/solvent/solvent/common/` — `constants`(토픽·서비스·프레임 이름), `geometry`(yaw↔쿼터니언, 각도 차이, 거리·방향, 속도 제한), `watchdog`(명령·센서 끊김 판정), `ros_msgs`(PoseStamped, JSON String, 파라미터 검증), `node_runner`(안전 종료 main), `state_machine`(상태 머신·재시도 제한), `async_call`(서비스·액션 타임아웃), `payloads`(프론트엔드와 주고받는 JSON 형식)
  - Isaac 스크립트: `isaac_sim/scripts/isaac_common/` — `usd_utils`(스테이지·prim·재질·도형), `physics_utils`(충돌·강체·고정 관절·관절 목표), `articulation_utils`(관절 찾기·읽기), `grasp`(잡기·놓기), `camera_utils`(카메라 값 → leak_detector.yaml), `ros2_bridge`(카메라·/clock ROS 그래프), `sim_loop`(매 프레임 콜백), `transform_utils`(4x4 자세·쿼터니언), `app`(standalone SimulationApp). Isaac Python 전용이라 ROS 노드에서는 import 하지 않습니다. 오프라인 테스트: `cd isaac_sim/scripts && python3 -m pytest tests -q`
  - 프론트엔드: `frontend/js/common/` — `dom`, `freshness`(신호 끊김 배지), `geometry`, `format`
- **DB (종류 미정: SQLite / MySQL 등 검토 중)**: 이력 기록용입니다. 로봇 제어는 ROS 토픽/액션으로 바로 하고, DB에는 `db_node`가 기록만 합니다.

### 규칙

- **인터페이스 추가**: `msg/`, `srv/`, `action/`에 파일만 넣으면 됩니다(CMake 수정 불필요). 파일 이름은 `LeakEvent.msg`처럼 CamelCase로 씁니다.
- **노드 추가**: 기능 폴더에 `*_node.py`를 만들고 `setup.py`의 `console_scripts`에 등록합니다.
  ```python
  'arm_controller = solvent.arm.arm_controller_node:main',
  ```
- **새 폴더**를 만들면 빈 `__init__.py`를 같이 만듭니다. 없으면 설치되지 않습니다.
- **수치(속도, 좌표, 임계값 등)는 코드 대신 `config/*.yaml`에** 둡니다. 노드에서는 `declare_parameter`로 읽습니다.
- **DB에 직접 쓰는 건 `db_node`만** 합니다. 다른 노드는 토픽이나 서비스로 요청합니다(DB 접근 창구를 하나로 모아 충돌과 중복 코드를 막음).

### .gitignore

자동으로 생성되는 것, 큰 파일, 비밀 정보는 올리지 않습니다.

- `build/ install/ log/`, `__pycache__/`, `node_modules/`, `frontend/dist/`: 빌드하면 다시 생깁니다.
- `*.mcap *.db3 *.pt`: rosbag과 모델 파일이라 용량이 큽니다.
- `*.sqlite`, `.env`: DB 데이터 파일과 비밀번호입니다.

GitHub은 100MB 넘는 파일을 받지 않습니다. 큰 에셋(USD, 모델)은 올리기 전에 용량을 확인하고, 50MB 이상이면 Git LFS를 검토합니다.

`.gitkeep`은 빈 폴더를 git에 올리기 위한 빈 파일입니다.

</details>
