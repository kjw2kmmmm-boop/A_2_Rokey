# 🛢️ 유류창고 자율 관리 로봇 (A_2_Rokey) — ROS 2 Jazzy + Isaac Sim 5.1

폐유·유류 탱크(IBC) 창고에서 **탱크 운반과 주입을 자동으로 진행하고, 바닥에 누출이 생기면 스스로 멈춰 밸브를 잠그고 청소까지 하는** 다중 로봇 시스템입니다.
**ROS 2 Jazzy**와 **NVIDIA Isaac Sim 5.1**로 만든 디지털 트윈 창고에서 동작합니다.

유류창고에서 누출이 나면 사람이 직접 들어가 밸브를 잠그고 바닥을 닦아야 합니다. 그 자리에는 미끄러짐, 유증기, 화재 위험이 있습니다.
이 프로젝트는 **감지 → 차단 → 확인 → 청소 → 재확인**을 로봇이 맡습니다. 사람은 관제 화면에서 상황을 보고 작업 재개를 승인합니다.

`ROS 2 Jazzy` `Isaac Sim 5.1` `Python 3.12` `Nav2` `OpenCV` `rosbridge`

---

## 📌 주요 기능 (Key Features)

### 1. 탱크 운반과 주입 (Transport & Fill)
- **운반:** 지게차(리프트 로봇)가 저장 칸의 IBC 탱크를 주입 작업장(A, B)으로 옮기고, 주입이 끝나면 제자리로 돌려놓습니다.
- **밸브 조작:** 모바일 매니퓰레이터가 탱크 위 밸브(주입)를 열고, 공급 정지를 확인한 뒤 다시 잠급니다.
- **정위치:** 지게차는 차로 중심선에 맞춰 도킹해 탱크를 내려놓는 위치 오차를 0.9 cm 이내로 줄였습니다.

### 2. 누출 감지 (Leak Detection)
- **CCTV 감지:** CCTV 4대의 영상에서 바닥 누출을 찾고, 같은 자리에 **1.5초** 이상 보이면 누출로 확정합니다.
- **오탐 방지:** 움직이는 로봇과 배관은 위치 토픽으로 가려서 누출로 보지 않습니다.
- **손목 카메라 확인:** 로봇이 다가가 손목 RGB-D 카메라(D455)로 진짜 누출인지 다시 보고, 중심과 넓이를 잽니다.

### 3. 차단과 밸브 잠금 (Shut-off)
- **즉시 차단:** 누출이 확정되면 공급을 끊고 모든 로봇을 멈춥니다(안전 상태 `LEAK_RESPONSE`).
- **밸브 잠금:** 로봇이 누출 탱크의 아래 밸브로 가서 손목 카메라로 손잡이를 찾아 잡고 0°까지 돌립니다.
- **보정과 재시도:** 카메라로 잰 각도가 밸브 각도 토픽과 10° 넘게 다르면 토픽 각도를 씁니다. 팔이 닿지 않으면 잰 손잡이 위치에 맞춰 차체를 다시 세웁니다. 덜 잠기면 손을 놓은 뒤 최대 2번 다시 잠급니다.

### 4. 청소와 재확인 (Cleaning & Re-check)
- **두 도구 청소:** 습식 흡입기로 빨아들인 뒤 대걸레로 마무리합니다. 도구는 로봇 차체의 거치대에서 꺼내고 다시 꽂습니다.
- **재확인:** 청소 뒤 손목 카메라로 다시 봅니다. 남아 있으면 남은 자리로 옮겨 가서 다시 닦습니다(처음을 포함해 최대 3회).
- **2회차 이상:** 남은 작은 얼룩은 카메라를 1.2 m 이상 높이 들어 확인합니다. 낮게 보면 깊이 영상이 빠져 다 보이지 않기 때문입니다.

### 5. 안전 관리와 관제 (Safety & Monitoring)
- **Fail-safe:** 시간 초과, 통신 끊김, 판단할 수 없는 상황에서는 로봇을 멈추는 쪽을 선택합니다. 3회 청소가 모두 실패하면 `HOLD`로 멈추고 사람을 기다립니다.
- **명령 watchdog:** 차체는 속도 명령이 0.5초 끊기면 스스로 멈춥니다.
- **관제 화면:** 지도, 로봇·탱크·밸브 상태, 카메라 영상, 작업 제어, 비상정지, 복구 승인을 웹에서 다룹니다.

---

## 🛠️ 시스템 설계 (System Architecture)

### 전체 구조

> 시스템은 크게 **Perception(인식)**, **Decision(판단)**, **Control(제어)** 세 파트와, 시뮬레이터(Isaac Sim), 관제 화면으로 구성됩니다.

1. **Perception:** `leak_detector`가 CCTV 4대 영상에서 누출을 찾고, `wrist_inspector`가 손목 RGB-D 카메라로 누출의 위치와 넓이를 확인합니다.
2. **Decision:** `task_manager`가 작업 배정과 안전 단계를 관리하고, `leak_response`가 누출 대응 순서를 **상태 머신**으로 실행합니다.
3. **Control:** Nav2와 `spill_approach`가 차체를 움직이고, `amr_control`·`arm_control`이 팔로 밸브와 청소 도구를 다룹니다. 지게차와 작업장은 `facility` 노드가 맡습니다.

ROS 노드는 Isaac Sim 코드를 직접 불러오지 않고 **토픽, 서비스, 액션**으로만 통신합니다. 그래서 같은 노드가 시뮬레이션과 실제 로봇 모두에서 동작하도록 만들었습니다.

```mermaid
flowchart LR
    subgraph ISAAC["Isaac Sim 5.1"]
        W[창고, 탱크, 누출]
        R[마스터 로봇, 지게차]
        CAM[CCTV 4대, 손목 카메라, 라이다]
    end
    subgraph ROS["ROS 2 Jazzy (src/solvent)"]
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

### ROS 2 패키지와 노드

| 패키지 / 폴더 | 대표 노드 | 역할 |
|---|---|---|
| `solvent_interfaces` | (msg / srv / action) | 노드, 관제 화면, Isaac Sim이 같이 쓰는 인터페이스 정의 |
| `solvent/task_manager/` | `task_manager`, `leak_response` | 작업 배정과 안전 단계 관리, 누출 대응 순서 실행 |
| `solvent/vision/` | `leak_detector`, `wrist_inspector` | CCTV 누출 감지, 손목 카메라 확인 |
| `solvent/nav/` | `spill_approach`, `ridgeback_drive` | 누출 앞까지 주행, 차체 속도 제어 |
| `solvent/arm/` | `amr_control`, `arm_control` | 밸브 조작, 팔 자세와 청소 동작 |
| `solvent/facility/` | `isaac_bridge`, `fill_valve_coordinator` | 지게차·작업장 연결, 주입 밸브 순서 |

### 주요 인터페이스

| 종류 | 이름 | 용도 |
|---|---|---|
| Topic | `/leak_event` | 누출 대응 단계 알림 (감지, 밸브 잠금, 청소, 완료) |
| Action | `/amr_control/close_valve`, `/amr_control/open_valve` | 밸브 잠그기·열기 |
| Action | `/spill_approach/navigate` | 누출 앞으로 이동 |
| Action | `/arm_control/move_arm`, `/arm_control/clean_area` | 확인 자세, 청소 |
| Action | `/facility/operation_isaac` | 지게차 운반, 작업장 동작 |

---

## 🔄 알고리즘 플로우 차트 (Logic Flow)

### 전체 동작 흐름

```mermaid
flowchart TD
    S0([관제 화면: 작업 시작 버튼]) --> A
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

### 누출 대응 상세 (leak_response 상태 머신)

```mermaid
flowchart TD
    S([IDLE]) --> D{CCTV 누출 1.5초 이상?}
    D -- 아니오 --> S
    D -- 예 --> STOP[공급 차단, 모든 로봇 정지]
    STOP --> V1[밸브 앞으로 이동, 정밀 주차]
    V1 --> V2[손목 카메라로 손잡이 찾기]
    V2 --> V3{카메라 각도와 토픽 각도 차이 > 10°?}
    V3 -- 예 --> V4[토픽 각도로 다시 맞춤]
    V3 -- 아니오 --> V5[잡기 경로 계산]
    V4 --> V5
    V5 --> V6{팔이 닿는가?}
    V6 -- 아니오 --> V7[잰 손잡이 위치로 차체 다시 세움] --> V2
    V6 -- 예 --> V8[잡고 0°까지 돌리기, 놓기]
    V8 --> V9{밸브 각도 0° ± 10°?}
    V9 -- "아니오 (최대 2번)" --> V2
    V9 -- 예 --> AP[누출 앞으로 접근]
    V9 -- 재시도 모두 실패 --> FAIL[FAILED: 정지, 운영자 보고]
    AP --> LOOK[손목 카메라로 누출 확인, 청소 거리 조정]
    LOOK --> CL[N회차 청소: 흡입기 → 대걸레]
    CL --> RE{재확인: 깨끗한가?}
    RE -- 예 --> DONE([청소 완료, 운영자 복구 승인 대기])
    RE -- "아니오 (N < 3)" --> MV[남은 자리로 옮기고 카메라를 높이 들어 다시 확인] --> CL
    RE -- 3회 모두 실패 --> HOLD([HOLD: 정지하고 사람을 기다림])
```

---

## 💻 개발 환경 (Environment)

- **OS:** Ubuntu 24.04 LTS (Noble Numbat)
- **Middleware:** ROS 2 Jazzy Jalisco (RMW: `rmw_fastrtps_cpp`)
- **Simulator:** NVIDIA Isaac Sim 5.1.0
- **Language:** Python 3.12 (ROS 노드), Isaac Sim 내장 Python (시뮬레이션 스크립트), HTML/JavaScript (관제 화면)
- **Key Libraries:** `rclpy`, `nav2` (Navigation2 1.3), `slam_toolbox`, `cv_bridge`, `OpenCV 4.6`, `NumPy 1.26`, `SciPy 1.11`, `rosbridge_server`, `web_video_server`

---

## ⚙️ 사용 장비 (Hardware Setup)

**시연 PC:** MSI Vector 16 HX AI A2XWIG / CPU: Intel Core Ultra 9 275HX / GPU: NVIDIA GeForce RTX 5080 Laptop GPU (16 GB) / RAM: 64 GB

본 프로젝트는 Isaac Sim 안의 **마스터 로봇(모바일 매니퓰레이터)**과 **리프트 로봇(지게차)**을 기준으로 개발했습니다. 실제 하드웨어는 쓰지 않았습니다.

| Component | Type | Topic / Spec |
|---|---|---|
| **차체 (마스터)** | Clearpath Ridgeback (전방향 이동) | `/cmd_vel` (속도 명령), `/odom` |
| **로봇팔** | Doosan M0609 (6축) | `/m0609/joint_command`, `/m0609/joint_states` |
| **그리퍼** | OnRobot RG2 | `finger_joint` (팔 관절 명령에 함께 보냄) |
| **손목 카메라** | Intel RealSense D455 (Sim, RGB-D) | `/rgb`, `/depth`, `/camera_info` |
| **Lidar** | 2D LiDAR | `/scan` → `scan_adapter`가 보정해 `/scan_corrected` (Nav2 입력) |
| **CCTV** | 고정 카메라 4대 | `/cctv/nw/image_raw`, `/cctv/ne/image_raw`, `/cctv/sw/image_raw`, `/cctv/se/image_raw` |
| **밸브** | IBC 탱크 위·아래 밸브 16개 | `/valve_states` (밸브 각도, rad) |
| **청소 도구** | 습식 흡입기, 대걸레 (차체 거치대) | Isaac 청소 브리지 `/sim/clean_command`, `/sim/clean_state` |
| **리프트 로봇** | NVIDIA ForkliftB | `/lift/robot_pose`, `/lift/status`, `/lift/camera/image_raw` |

- **창고:** 12 × 7 m, IBC 탱크 8기, 주입 작업장 2곳(A, B), CCTV 4대
- **시연 씬(메인 실행 USD):** [`isaac_sim/scenes/demo_final.usda`](isaac_sim/scenes/demo_final.usda) (지게차 없이: `ridgeback_m0609_navigation.usda`)
- **로봇 에셋:** `isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd`, `isaac_sim/assets/robot/m0609_rg2.urdf`

---

## 📦 의존성 설치 (Installation)

### 1. Python 라이브러리 (`requirements.txt`)

필수 Python 라이브러리(numpy, opencv, scipy, pyyaml)는 Ubuntu 24.04의 apt 패키지로 설치합니다. 아래 2번의 `rosdep`이 `package.xml`을 읽어 자동으로 설치합니다.
pip로 numpy 2.x나 `opencv-python`을 따로 설치하면 apt로 빌드된 `cv_bridge`가 깨질 수 있습니다. 그래서 `requirements.txt`에는 시연 PC 버전 기록과 선택 라이브러리만 적었습니다.

```bash
# 선택: YOLO 분할 모델을 onnxruntime 으로 돌릴 때만 (requirements.txt 의 주석을 푼 뒤)
pip install -r requirements.txt
```

### 2. ROS 2 패키지 설치와 빌드

ROS 2 Jazzy가 설치되어 있어야 합니다. Nav2, rosbridge, web_video_server 등은 `rosdep`이 설치합니다.

```bash
cd A_2_Rokey                       # 반드시 워크스페이스 루트(src 가 있는 폴더)에서
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-rosbridge-suite ros-jazzy-web-video-server
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

### 3. Isaac Sim

- NVIDIA Isaac Sim **5.1**을 설치합니다 (NVIDIA GPU 필요).
- `Window → Extensions`에서 **`isaacsim.code_editor.vscode`**(포트 8226)와 **ROS 2 Bridge**를 켭니다.
- Isaac Sim을 켜는 터미널에도 `ROS_DOMAIN_ID`와 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`를 ROS 쪽과 같게 맞춥니다.
- 지게차 에셋(ForkliftB)을 NVIDIA 서버에서 받으므로 지게차 시연(`--forklift`)에는 인터넷이 필요합니다.

---

## 🚀 실행 순서 (How to Run)

전체 시스템은 **실행기 하나(`start_all.py`)**로 켭니다. 실행기는 아래 순서로 동작합니다.

1. Isaac Sim(포트 8226)에 접속해 씬, 로봇팔, CCTV, 누출, 청소 브리지를 준비시킵니다 (`isaac_sim/tetete/2_run_remotely.py` → `isaac_sim/scripts/*`).
2. `ros2 launch solvent leak_response_isaac.launch.py`를 실행합니다. 라이다 보정(scan adapter), 차체 구동, Nav2(지도와 시작 위치), Task Manager, 누출 대응, 비전, 팔·밸브 노드, rosbridge(9090), web_video_server(8080), 관제 화면(8000)이 켜집니다.
3. CCTV 4대가 배경을 학습할 때까지 기다립니다. 작업은 **자동으로 시작하지 않고** 관제 화면의 '작업 시작' 버튼을 기다립니다.
4. `===== 준비 끝 ... '작업 시작'을 누른 뒤 누출을 만드세요` 줄이 나오면 사용할 수 있습니다.

### 1. Isaac Sim 실행 (Simulation)

Isaac Sim 5.1을 켜고 **씬은 열지 않은 채** 기다립니다. 씬은 2번의 실행기가 보냅니다.

```bash
# 터미널 1
export ROS_DOMAIN_ID=108 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
~/isaacsim/isaac-sim.sh
```

- VS Code 연동 확장(`isaacsim.code_editor.vscode`, 포트 8226)과 ROS 2 Bridge가 켜져 있어야 합니다.

### 2. 전체 실행 (ROS 2 노드 + Nav2 + 관제 화면)

```bash
# 터미널 2 (워크스페이스 루트에서, source 는 실행기가 알아서 한다)
python3 isaac_sim/tetete/start_all.py --isaac 127.0.0.1 --forklift
```

- 기본은 관제 화면의 **'작업 시작' 버튼**을 눌러야 작업이 시작됩니다. 준비가 끝나자마자 바로 시작하려면 `--auto-start`를 붙입니다.
- `--forklift`: 지게차 운반과 주입 사이클까지 포함한 시연 (`demo_final.usda`). 빼면 지게차 없는 씬(`ridgeback_m0609_navigation.usda`)이 열립니다.
- PC 여러 대로 나눠 실행할 때: `--isaac <Isaac PC IP> --host <이 PC IP> --no-browser` ([노트북 3대 구성](docs/three-laptop-setup.md) 참고)
- 끝낼 때는 `Ctrl+C`를 누릅니다. 다시 할 때도 이 명령만 다시 실행합니다. 씬과 로봇은 처음 상태로 돌아갑니다. Isaac에서 Stop/Play는 누르지 않습니다.

### 3. 관제 화면 (Web UI)

브라우저에서 `http://localhost:8000/#control`을 엽니다(다른 PC에서는 `http://<실행 PC IP>:8000/#control`).
1. **작업 제어 → 작업 시작** 버튼을 누르고 확인 창에서 승인합니다. 이때부터 지게차 운반·주입 작업이 시작됩니다.
2. **누출 시험**에서 탱크를 고르면 누출이 생기고, 대응 과정이 화면에 표시됩니다.

### (선택) Isaac Sim 없이 흐름만 보기

```bash
# 화면만 보기 (ROS 불필요): http://localhost:8000/?mock=1
python3 frontend/tools/serve.py

# 가짜 로봇으로 누출 대응 흐름 보기 (터미널마다 source install/setup.bash)
ros2 launch solvent leak_response.launch.py                      # 터미널 1
ros2 launch rosbridge_server rosbridge_websocket_launch.xml      # 터미널 2
python3 frontend/tools/serve.py                                  # 터미널 3 → http://localhost:8000
```

---

## 🧪 테스트 (Test)

```bash
colcon test --packages-select solvent && colcon test-result --verbose    # ROS 노드 (pytest)
cd isaac_sim/scripts && python3 -m pytest tests -q                       # Isaac 스크립트 (Isaac 없이)
```

---

## 📁 폴더 구조

```
A_2_Rokey/
├── src/                        # ROS 2 워크스페이스 (colcon 빌드)
│   ├── solvent_interfaces/     # msg / srv / action 정의
│   └── solvent/                # ROS 2 노드 (Python), launch, config, test
├── isaac_sim/
│   ├── scenes/                 # 시뮬레이션 메인 씬 (demo_final.usda 등)
│   ├── assets/                 # 로봇·탱크·도구 에셋 (usd, urdf)
│   ├── scripts/                # Isaac Sim 안에서 도는 Python 스크립트
│   └── tetete/                 # 전체 실행기 (start_all.py)
├── frontend/                   # 웹 관제 화면 (HTML/JS, 빌드 불필요)
├── maps/                       # Nav2 지도
├── db/                         # 이력 DB 스키마
├── docs/                       # 설계, 실행 문서
└── requirements.txt            # Python 의존성
```

제출 zip에서는 용량 때문에 YOLO 학습용 합성 데이터셋(`yolo_spill_dataset_2000/`, 약 170 MB)과 에셋 검토용 사본(`isaac_sim/IBC_modified_review/`)을 뺐습니다. 두 폴더는 실행에 필요하지 않습니다(git 저장소에는 남아 있음).

---

## 📈 개선 결과

모두 Isaac Sim 시뮬레이션 기준입니다.

| 항목 | 이전 | 이후 |
|---|---|---|
| 누출 확정에 필요한 시간 | 3.0초 | 1.5초 |
| 탱크를 내려놓는 위치 오차 | 약 10 cm | 0.9 cm 이내 |
| 저장 칸 정위치 안착 | 9회 중 0회 | 3회 중 3회 |
| 시뮬레이션 속도 | 17 FPS | 26.5 FPS |
| 누출 밸브 잠금 성공 (12-21, 같은 PC) | 8회 중 2회 | 16회 중 14회 (실패 2회는 원인을 찾아 추가로 고침) |
| 1.0 m 누출 청소 (12-21) | 남은 가장자리를 강제로 지워 완료 처리 | 2회차 청소로 실제로 닦고 재확인 통과 |

---

## ⚠️ 현재 한계

- 실제 로봇이 아닌 시뮬레이션에서만 확인했습니다.
- 주입 배관 연결과 주입량은 물리 계산이 아니라 모의 신호입니다.
- 기본 누출 감지는 색을 기준으로 검은 누출을 찾습니다. 합성 이미지 2,000장으로 학습한 YOLO 분할 모델은 아직 기본 실행에 연결되어 있지 않습니다.
- 이력은 조회 기능과 DB 스키마까지 있으며, 운영 기록을 자동으로 저장하는 노드는 아직 포함되어 있지 않습니다.
- 지름 1.0 m를 넘는 누출(예: 1.2 m)은 로봇 차체 밑까지 퍼져 청소 위치로 접근하지 못합니다. 시연 누출의 최대 크기는 1.0 m입니다.
- Isaac Sim의 `odom` 좌표가 Nav2보다 늦게 나오면 Nav2 기동이 중단될 수 있습니다. 이때는 실행기를 다시 실행합니다.

---

## 📚 문서

- [노트북 3대 구성 실행법](docs/three-laptop-setup.md)
- [ROS 인터페이스 초안](docs/ros-interface-draft.md)
- [관제 화면 안내](frontend/README.md)
- [손목 카메라 누출 확인](leak_inspect.md)
- [DB 요구사항](db.md)
- [팀 구조·규칙·빌드 안내 (기존 README)](docs/team-rules.md)
- [팀 개발 규칙 (AI 작업 규칙)](AGENTS.md)
