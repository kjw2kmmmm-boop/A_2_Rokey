# ROS 2 인터페이스 초안 (팀 합의용)

> **상태: `GetHistory`와 `HistoryRecord` 구현 완료. 나머지 인터페이스는 초안이다.** 팀 합의 후 승인된 항목만 추가한다(AGENTS.md 2장).
> 근거: MODULE_INTERFACE_SPEC I02~I08, SYSTEM_ARCHITECTURE A02/A05/A06, 현재 Mock 구현(`task_manager/`, `facility/`, `vision/`, `history/`).

## 0. 원칙

1. **기존 이름과 타입을 먼저 쓴다.** 프런트(`frontend/js/config.js`)와 팀 계획에 있는 이름은 그대로 둔다.
2. 표준 메시지로 충분하면 새로 만들지 않는다(`std_srvs/Trigger`, `geometry_msgs/PoseStamped`, `geometry_msgs/Point`).
3. **명령 응답과 실제 관측을 분리한다.** 서비스·액션 응답의 `accepted`는 "요청을 받았다"는 뜻이고, 완료는 상태 토픽의 관측으로 판단한다(PKG-03 감독기 규칙).
4. **모르는 값을 표현할 수 있어야 한다.** ROS `bool`은 "모름"을 담지 못하므로 안전 판단에 쓰는 상태는 `uint8` 상수(`UNKNOWN=0`)로, 실수 값은 `NaN`을 "모름"으로 쓴다.
5. 위치·시간이 있는 메시지는 `std_msgs/Header`(stamp, frame_id)를 넣는다. 단위는 SI이며 필드 이름에 단위를 붙인다.
6. 명령에는 `CommandKey`(run/task/command ID)를 넣어 늦은·중복 결과를 거른다.
7. 서비스 응답과 액션 결과에는 `bool success`, `string message`(+ `string failure_code`)를 넣는다.
8. 로봇별 토픽은 namespace `/master`, `/lift`(프런트 임시값)로 구분한다. **namespace 확정 필요.**

## 1. 기존 이름 (유지)

| 이름 | 타입 | 비고 |
|---|---|---|
| `/task_manager/start` | `std_srvs/srv/Trigger` | 명시적 Start |
| `/task_manager/stop` | `std_srvs/srv/Trigger` | 일반 정지 → 감독기 `request_stop` |
| `/task_manager/emergency_stop` | `std_srvs/srv/Trigger` | 감독기 `emergency_stop`. 로컬 E-stop을 대체하지 않음 |
| `/{robot}/robot_pose` | `geometry_msgs/msg/PoseStamped` | |
| `/{robot}/robot_state` | `std_msgs/msg/String`(JSON) | 당분간 유지, §2의 `RobotStatus`와 병행 후 교체 검토 |
| `/tank_status` | `std_msgs/msg/String`(JSON) | 당분간 유지, `TankState[]` 교체 검토 |
| `/leak_event` | `std_msgs/msg/String`(JSON) | UI 단계 이벤트. 중앙 응답 분리(`/leak_response`) 여부 미정 |
| `/db/get_history` | `solvent_interfaces/srv/GetHistory` | 프런트가 이미 이 이름·타입을 기대함 → §3에 정의 |
| `/navigate_to_pose`, `/spin` | `nav2_msgs` | nav 노드가 사용 중 |

## 2. 메시지 (msg) 후보

### `CommandKey.msg`
```
string run_id      # 실행 ID
string task_id     # 작업 ID
string command_id  # 단위 명령 ID (지게차 단계는 <root>/a<시도>/s<순번>-<동작>)
```

### `StationState.msg` — 작업장 실제 상태 (`/facility/station_state`)
```
std_msgs/Header header      # stamp: 관측 시각
string station_id           # A, B
uint8 FLOW_UNKNOWN=0
uint8 FLOW_STOPPED=1
uint8 FLOW_FLOWING=2
uint8 supply_flow           # 실제 공급 흐름 관측 (명령 응답 아님)
uint8 PIPE_UNKNOWN=0
uint8 PIPE_DISCONNECTED=1
uint8 PIPE_CONNECTED=2
uint8 pipe_state
string tank_id              # 연결/위치한 IBC, 없으면 빈 문자열
float32 volume_l            # 현재 실제량 (L), 모르면 NaN
float32 remaining_fill_sec  # 종료까지 남은 시간 (s), 주입 중 아니면 NaN
```
→ 감독기 `StationObservation`에 전달한다. `UNKNOWN`은 관측 불가·누락·만료를 포함한다. 아래 공급 차단 판정은 합의되었으며 메시지 이름·형식은 후보다.

#### 합의된 A/B 공급 차단 판정

- 누출 사건이 접수되면 신규 배정을 차단하고, 누출 위치와 관계없이 A/B 모두에 IBC 주입 공급 차단을 요청한다. 90초는 모의 주입 시간이다. 차단 요청은 주입 완료를 기다리지 않으며, 청소 완료는 90초 경과로 판정하지 않는다.
- 차단 명령 응답은 요청 수락 여부를 나타낸다. 시설이 관측한 Isaac Sim 작업장별 실제 주입 공급 상태로 정지를 판정한다. 동일 실행·작업장의 차단 요청 이후 최신 관측이 `STOPPED`일 때만 해당 작업장의 정지를 확인한다. `FLOWING`, `UNKNOWN`, 이전 실행이나 요청 이전 관측은 정지 미확인으로 처리한다.
- 양쪽 공급 정지가 확인될 때까지 롤백을 시작하지 않는다. 이 시점까지 실제로 주입된 양은 보존한다. 누출원 상태와 청소 후 오염 상태는 별도로 확인하고, 기존 복구 조건이 충족된 경우에만 남은 양을 주입한다.
- Isaac의 상태 발행 주기와 실제 출처를 확인한 뒤 관측 유효 시간을 확정한다. 실행 ID의 전달 방식, 기존 토픽 재사용 여부, 차단 명령 ID 대조 가능 여부는 ROS 전송 계약에서 확인한다.
- 현재 창고 씬, 회전 배관 검토 씬과 V3 기준 소스에서 A/B 공급 흐름 발행 경로를 확인하지 못했다. `fill:volumeLiters`와 `fill:complete`는 IBC 주입량과 목표 도달 여부를 보여준다. 차단 상태의 출처는 Isaac 작업장별 공급 제어기의 실제 동작 상태로 정한다.
- `isaac_sim/scripts/fill_scene_bridge.py`는 창고 씬의 `station:id`로 A/B를 확인하고 `World.add_physics_callback`에 등록한다. 각 스텝에서 주입 제어기를 실행하고, 연결된 IBC의 `fill:volumeLiters`를 USD 세션 레이어에 반영한 뒤 동일 프로세스의 `SafetySupervisor.observe_station`에 실제 스텝 결과를 전달한다. 감독기가 받은 시각과 차단 명령에 사용한 시각은 같은 `world.current_time` 기준을 사용한다.
- Isaac 로더에서 `FillSceneBridge(world, stage, supervisor, pipe_joints=...)`를 생성한다. A/B별 `PipeJointBinding`의 값은 런타임 커플러 고정 관절과 배관 본체 프림 경로다. 관절의 양쪽 본체 관계를 읽어 실제 대상 IBC 루트를 찾는다. 명시적으로 비활성화된 관절은 해제, 관절이 없거나 파단 가능 상태를 관측할 별도 경로가 없으면 미확인이다. 창고 씬의 A/B는 빈 작업장으로 정의되어 있으므로 런타임 관절을 제공해야 한다. 감독기의 공급 차단 명령은 `apply_cutoffs()`에 전달하고 종료 시 `close()`로 콜백을 해제한다. 별도 ROS 프로세스 전송, Isaac 런타임 실행과 PhysX 질량 반영은 후속 검증 대상이다.
- 관절을 런타임에 만들 때는 `pipe_joints` 대신 `pipe_bodies={'A': 배관_강체_경로, 'B': 배관_강체_경로}`를 지정한다. 두 커플러가 씬에 배치된 뒤, 안착을 확인한 호출자가 `bridge.connect_coupler(station_id, tank_body_path, mating_point_path, seat_confirmed=True)`를 호출한다. 현재 자세의 같은 안착점을 양쪽 로컬 관절 프레임으로 변환한다. 작업장 프림 아래 `RuntimeCouplerJoint`가 세션 레이어에만 생성되며 A/B 관측 코드가 다음 스텝부터 읽는다. 관절 생성은 원본 씬을 저장하거나 주입을 시작하는 명령을 보내지 않는다.
- 회전 배관 검토 씬의 배관 강체는 A가 `/World/SwingFill/North/Coupler`, B가 `/World/SwingFill/South/Coupler`이며 안착점은 각각 그 아래 `MatingPoint`다. A/B 배치 프림은 `/World/IBC/Filling/North_4`와 `/World/IBC/Filling/South_4`이다. 배치 프림은 빈 작업장이므로 관절의 IBC 쪽에는 실제로 반입된 탱크의 강체 경로를 전달한다. 시간 샘플을 사용하는 검토 씬에서는 안착을 관측한 USD `time_code`를 함께 전달해 해당 자세로 로컬 프레임을 계산한다.
- 초기 주입 시나리오에서는 마스터 로봇의 정상 밸브 개방 동작 후 공급을 시작한다. 회전 배관 검토 씬을 열고 브리지에 `install_lever_valves=True`를 설정하면 A/B의 기존 밸브 위치에 `lever_valve.usda`를 세션 레이어에서 참조한다. PhysX에서 고정 몸체 대비 손잡이 회전이 90° ±2°인 경우를 열린 상태로 판단한다. 연결된 IBC, 중앙 작업 허가, 실제 밸브 열림이 모두 필요하다. 마스터의 파지·회전 모션과 씬 간섭은 Isaac에서 검증해야 한다.
- 기존 수평 배관의 중심 높이 1,700 mm와 배치 및 형상을 사용한다. 레버 밸브만 세션 레이어에서 A는 북쪽 벽에서 창고 안쪽(−Y), B는 남쪽 벽에서 창고 안쪽(+Y)으로 배치한다. 측면 간격은 고정관과 밸브 플랜지 반경을 합한 250 mm를 초기값으로 사용한다. 닫힌 손잡이는 월드 −Z를 향하고 열린 상태는 그 자세를 영점으로 삼아 조인트 각을 판정한다. 로봇팔의 실제 도달 및 충돌 여유는 Isaac에서 검증한다.
- 초기 시연은 브리지에 `automate_pipe_motion=True`를 설정한다. Task가 IBC 배치 완료를 받은 뒤 `deploy_pipe(station_id, tank_placed=True)`를 호출한다. 펼침은 90° 회전 10초 후 하강 1.5초이며, 커플러 연결은 이후에 가능하다. 감독기의 `ROLLBACK_PIPE`를 `apply_facility_actions()`에 전달하면 A/B 공급 정지 상태에서 관절을 해제하고, 1.5초 상승 후 10초에 걸쳐 접는다. 접힘이 적용되기 전까지 중앙에는 배관 해제 완료를 보고하지 않는다. 초기 시연에서는 감독기 생성 시 `rollback_timeout_sec=14.0`처럼 11.5초보다 긴 롤백 전용 기한을 지정한다. 이 동작은 시뮬레이션의 배관 자세 제어이며 마스터의 기계적 배관 조작은 후속 범위다.

### `RobotStatus.msg` — 로봇 실제 상태 (`/{robot}/status`)
```
std_msgs/Header header
string robot_id             # master, lift
uint8 MOTION_UNKNOWN=0
uint8 MOTION_STOPPED=1
uint8 MOTION_MOVING=2
uint8 motion
uint8 FORKS_UNKNOWN=0       # 지게차 외에는 UNKNOWN 고정
uint8 FORKS_LOWERED=1
uint8 FORKS_RAISED=2
uint8 forks
string load_tank_id         # 적재 중인 IBC, 없으면 빈 문자열
CommandKey current_command  # 수행 중인 명령, 없으면 빈 값
```
→ 감독기 `RobotObservation`. 기존 JSON `robot_state`와 병행.

### `TankState.msg`
```
std_msgs/Header header
string tank_id              # N_1 ~ S_3
string location             # 저장 칸 이름, A, B, 또는 carrier
uint8 PHASE_UNKNOWN=0       # normal_scheduler.TankPhase + 모름
uint8 PHASE_EMPTY=1
uint8 PHASE_IN_TRANSIT=2
uint8 PHASE_PLACED=3
uint8 PHASE_FULL=4
uint8 PHASE_DISCONNECTED=5
uint8 PHASE_RETURNED=6
uint8 phase
float32 volume_l            # L
float32 mass_kg             # kg
```

### `PreLiftCheck.msg` — 인양 직전 확인 (`/lift/pre_lift_check`)
```
std_msgs/Header header
CommandKey step             # 인양 단계의 step_key
string tank_id              # 인식한 IBC
string location             # 인식한 위치 이름
uint8 PIPE_UNKNOWN=0
uint8 PIPE_DISCONNECTED=1
uint8 PIPE_CONNECTED=2
uint8 pipe_state
```
**보고 주체(지게차 인식/시설) 확정 필요.**

### `SpillRegion.msg` / `SpillDetection.msg` — CV 감지 (`/leak_detector/spill`)
```
# SpillRegion.msg : header.frame_id 기준 축 정렬 사각형 (m)
float64 x_min_m
float64 y_min_m
float64 x_max_m
float64 y_max_m
```
```
# SpillDetection.msg
std_msgs/Header header      # frame_id 필수 (map 권장)
string event_id             # 기존 형식 cv-{camera}-{zone}-{region}-{first_seen}
string camera_id
string zone
SpillRegion[] regions
```
**CV 영역 형식(사각형/다각형/격자) 확정 필요.** 기존 `/leak_detector/detections`(JSON)는 유지.

### `SafetyStatus.msg` — 감독기 상태 (`/task_manager/safety_status`)
```
std_msgs/Header header
uint8 MODE_CLEAR=0
uint8 MODE_LEAK_RESPONSE=1
uint8 MODE_RECOVERING=2
uint8 MODE_HOLD=3
uint8 MODE_ESTOP=4
uint8 mode
string leak_phase           # ISOLATING / INSPECT_SOURCE / AWAIT_TOOL / CLEANING / DONE / 빈 값
string incident_id
bool dispatch_allowed
bool safety_confirmed       # 공급·로봇 정지가 실제 관측으로 확인됨
uint8 cleaning_attempt
bool tie_unresolved         # 양쪽 15초 이내 동률
string reason               # 마지막 전이 사유
```
→ 프런트 상태 표시와 DB 기록 원천.

## 3. 서비스 (srv) 후보

| 이름 | 파일 | 요청 → 응답 | 메모 |
|---|---|---|---|
| `/facility/cutoff_supply` | `CutoffSupply.srv` | `CommandKey command, string station_id, string reason` → `bool accepted, string message` | **응답은 정지가 아님.** 정지는 `StationState.supply_flow`로 확인 |
| `/{robot}/stop` | `StopRobot.srv` | `CommandKey command, uint8 mode(SAFE=0, EMERGENCY=1)` → `bool accepted, string message` | 실제 정지는 `RobotStatus.motion` |
| `/vision/verify_area` | `VerifyArea.srv` | `string incident_id, uint8 attempt` → `bool success, string message, uint8 verdict(UNKNOWN=0, CLEAN=1, REMAIN=2), SpillRegion[] remaining, std_msgs/Header header` | 임계값 미정. `apply_clean_verdict`로 적용 |
| `/db/get_history` | `GetHistory.srv` | `string from_time, string to, string zone, string type` → `bool success, string message, HistoryRecord[<=100] records` | ROS Python 예약어 때문에 시작일 필드는 `from_time`. 최신순 최대 100건 |

`HistoryRecord.msg` 후보 필드는 `time`(UTC ISO-8601), `zone`, `type`, `result`다. 기존 UI의 `누출·주입·청소·적재` 필터를 유지하고 밸브·에러는 `전체`에서 표시한다. 조회 조건을 먼저 적용한 뒤 최신순 최대 100건을 반환한다. 현재 조회 코드는 UTC 날짜 경계와 누출 행의 구역 필터를 사용한다. 주입·청소·적재의 실제 `task_type` 값은 팀 확인 후 연결한다.

이력 조회 노드는 `history_store.handle_history_request`를 호출한다. 빌드 환경을 적용한 뒤 `python3 -m solvent.history.history_query_node --ros-args -p db_path:=/절대경로/history.sqlite`로 실행한다. 노드는 기존 SQLite 파일을 읽기 전용으로 연다.

사용자가 `GetHistory` 계약과 구현 진행을 승인했다. 기존 화면 필터와 최대 100건 규칙을 적용하며, `주입·청소·적재`의 실제 작업 코드와 DB 쓰기 이벤트는 담당 코드와 대조해 매핑한다.

## 4. 액션 (action) 후보

### `ForkliftStep.action` — 지게차 단위 동작 (`/lift/step`)
```
# goal
CommandKey step             # step_key
string action               # drive, align_pickup, insert_forks, lift, drive, align_dropoff, lower, withdraw_forks
string target               # 저장 칸 또는 A/B
geometry_msgs/PoseStamped target_pose  # facility_slots.yaml 기준(map 정합 확정 후)
---
# result
bool success
string failure_code
string message
---
# feedback
float32 progress            # 0~1
```
중앙(`ForkliftSequence`)이 단계를 하나씩 보내고, 인양 전에는 `PreLiftCheck`를 기다린다. 기존 Isaac `forklift_workflow.py`의 이중 스케줄링 방지 협의 필요.

### `FacilityOperation.action` — 배관·주입 (`/facility/operation`)
```
# goal
CommandKey command
uint8 OP_CONNECT=0
uint8 OP_DISCONNECT=1
uint8 OP_ROLLBACK=2
uint8 OP_FILL=3
uint8 operation
string station_id
string tank_id
float32 target_l            # FILL만, L (잔량 재주입은 ResumePlan.remaining_l 기준 목표)
---
# result
bool success
string failure_code
string message
float32 final_volume_l      # L
---
# feedback
float32 volume_l
```
주입 중단은 액션 취소가 아니라 `CutoffSupply` + `StationState` 관측으로 확인한다(취소 응답 ≠ 공급 정지).

### `CleanArea.action` — 마스터 청소 (`/master/clean`)
```
# goal
string incident_id
uint8 attempt
geometry_msgs/Point[] nozzle_targets   # cleaning_targets() 결과, frame은 header 기준
float32 nozzle_radius_m
std_msgs/Header header
---
# result
bool success                # 수행 완료일 뿐 CLEAN 아님. 판정은 VerifyArea
string failure_code
string message
---
# feedback
uint32 completed_targets
```
툴 장착, 실제 노즐 위치 연동, 흡입/닦기 방식 확정 필요.

### 흡입 후 손목 RealSense와 Task 검사

흡입 완료를 받은 Task가 `request_post_clean()`으로 해당 사건과 시도의 오염 영역을 고정한다. 손목 카메라는 그 구역을 바라본 정지 자세에서 RGB와 `distance_to_image_plane`을 같은 촬영 시각으로 넘긴다. Isaac에서는 `wrist_frame_from_isaac()`으로 깊이·내부 파라미터·촬영 시각의 카메라 자세를 묶는다.

공용 `VerifyArea.srv`가 정의되기 전에는 `/vision/post_clean_result`에서 `std_msgs/msg/String`의 JSON으로 결과를 전송한다. CV 노드의 `PostCleanRosPublisher.publish_frame(request, frame)`이 실행·사건·시도 ID, 검사 좌표계, 촬영 시각, 잔류 면적, 관측 비율과 잔류 사각형을 발행한다. Task 노드의 `PostCleanRosReceiver.expect(request)`가 현재 요청을 등록하고, 수신기는 동일 시도와 같은 ROS 시계를 확인한 뒤 Task의 감독기·추적기에 결과를 적용한다. Task는 `on_report`에서 다음 안전 동작을 전달한다. `UNKNOWN` 보고에는 같은 요청으로 새 프레임을 제출할 수 있다.

Isaac 실행 경로에서는 `start_cleaning_with_recheck(CleanFloorDemo, capture, on_completed, spill=spill)`로 기존 흡입 데모를 시작한다. 정상 종료 콜백에서 Task가 `request_post_clean()`과 수신기의 `expect()`를 호출한 뒤 그 요청을 돌려준다. `IsaacPostCleanCapture`에는 초기화한 손목 카메라, 팔의 검사 자세 이동·정지 확인 콜백, 검사 좌표계 기준 USD 카메라 자세 조회, 촬영 실패 처리 콜백을 전달한다. 검사 자세에서 기존 렌더 프레임을 버리고 흡입 종료 이후 새 RGB-D를 받아 한 번 발행한다. 카메라와 Task는 같은 시뮬레이션 시계를 사용한다. 원격으로 Task와 Isaac을 분리해 운영할 때는 흡입 완료 이벤트와 검사 요청도 별도 전송 경로에 연결한다.

결과는 잔류 면적(m²), 검사 구역의 가시 면적 비율, 잔류 영역, `CLEAN / REMAIN / UNKNOWN`을 포함한다. 첫 구현은 20 mm 바닥 격자를 사용하며 격자에서 가림 또는 깊이 결측이 있으면 `UNKNOWN`으로 보고해 재촬영한다. `CLEAN` 면적 상한과 프레임 유효 시간은 호출자가 지정한다. 흡입과 재촬영 시간은 감독기의 `cleaning_timeout_sec`로 다른 정지 기한과 독립적으로 설정한다.

### Isaac 시설·지게차 ↔ Task ROS 브리지

ROS Jazzy 쪽은 `python3 -m solvent.facility.isaac_bridge_node --ros-args -p use_sim_time:=true`로 실행한다. 기존 Task와 동일한 `/facility/cutoff_supply`, `/facility/operation`, `/lift/step`, `/facility/reset`을 제공하고 `/facility/station_state`, `/facility/tank_state`, `/lift/status`를 발행한다. 실제 연동 중 `mock_world`는 함께 실행하지 않는다. `/master/status`는 마스터 실행기가 발행한다.

Isaac 쪽은 `isaac_sim/scripts/task_ros_bridge.py`의 `IsaacTaskEndpoint`를 사용한다. `/isaac_bridge/command`, `/isaac_bridge/observation`은 두 Python 환경 사이의 전용 표준 `std_msgs/String` 전송이다. Isaac에서 Python 3.11용 ROS 2 Bridge·`rclpy`를 사용하고, Jazzy Python 3.12용 생성 모듈은 ROS 쪽에서만 사용한다. Isaac의 `/clock`과 DDS 환경은 Task와 맞춘다.

1. 배관·지게차가 함께 들어 있는 실행 씬에서 `task_scene_binding.attach_task_scene()`을 호출한다. 초기화된 `IsaacForklift`, 기존 `Waypoint`, `facility_slots.yaml` 경로, Task와 동일한 실행 ID, 배치·포크 허용값을 전달한다. 장거리 경유점은 호출자가 현재 위치부터 슬롯의 도킹 전 정렬점까지 제공한다. 장애물 관측은 기존 지게차의 `set_obstacle()`에 연결한다.
2. 슬롯 좌표와 현재 IBC 강체의 위치·높이·방향을 대조한다. 배치가 확인되고 상부 연결 목이 커플러 치수와 호환될 때만 배관을 전개한다. 펼친 상태에서 네 개의 `SeatContact` 검사 프레임과 주입구 립의 기하 정렬이 확인되면 동일한 물리 자세로 세션 레이어에 관절을 만든다.
3. 지게차는 정렬, 포크 삽입, 인양, 운반, 하역, 포크 인출의 단계별 결과를 반환한다. 인양은 IBC가 포크와 같이 상승했을 때, 하역과 포크 인출은 IBC가 목적 위치에 남았을 때 성공한다. 작업장 진입과 반출에는 배관 해제·접힘 및 공급 정지 관측이 필요하다. 주행 중 IBC가 미끄러지면 정지하고 실패를 보낸다.
4. 기존 `/facility/tank_state`, `/facility/station_state`, `/lift/status`에 현재 위치·적재·관절 상태를 발행한다. 빈 IBC로 시작하는 검증 씬에서만 `empty_start=True`를 사용한다. 종료할 때 반환된 엔드포인트와 시설 브리지의 `close()`를 차례로 호출한다. 씬 리셋과 비상 안전 하강 실행기는 별도 연동이 필요하다.

A/B 안착 기준은 `ibc_tank/TopValve/OutletNeck`의 Ø50 목 상단이다. 팔레트 기준 높이는 1.267 m이고, 원본 배관 안착점은 1.390 m에서 123 mm 내려와 같은 높이에 도달한다. 회전은 10초, 상승·하강은 각각 1.5초다. 하부 `FillNeck`의 Ø150 목과 캡은 기존 위치에 둔다. 별도 캡 검토가 필요할 때만 `open_ibc_lids=True`로 세션 레이어에서 캡을 비활성화할 수 있다. 슬리브 내측 메시의 벽면을 기준으로 편심·기울기에 따른 간섭 여유를 평가한다. 실제 접촉과 주변 간섭은 Isaac PhysX에서 검증해야 한다. 검토 씬 두 개는 배관과 지게차를 각각 배치하므로 통합 실행에서는 둘을 포함하는 스테이지를 준비한다.

대역 시험에서 배치와 안착 판정 및 지게차 8단계의 관측 기반 완료 조건을 검증했다. 기존 ROS 시험은 실제 Task의 메시지 수신을 확인한다. Isaac Sim에서 물리 안착, 지게차 동적 간섭과 실주행 경유점은 미검증 상태다.

#### 주입 시각화

`attach_task_scene()`은 고정 관절의 IBC 로컬 안착점과 공급 흐름 관측을 사용한다. 흐르는 동안에만 오염 에셋의 방울 프로토타입과 재질을 참조해 IBC 안으로 입자를 표시한다. 방울은 액면에서 끝나고, 액면은 현재 주입량에 비례해 하부부터 상승한다. 공급 정지·연결 해제 때 방울을 지우고, 채워진 색은 반출 중에도 IBC에 남긴다. 시각 형상은 세션 레이어에만 생성한다.

#### Isaac Sim 5.1 A/B 안착 시험

Isaac의 타임라인을 정지한 뒤 Script Editor에서 실행한다. 저장소가 다른 경로에 있으면 첫 경로를 바꾼다. ROS 노드는 필요 없다.

```python
import asyncio
import sys

repo = "/home/sohojin/cobot3_ws/A_2_Rokey"
sys.path[:0] = [repo, repo + "/src/solvent"]
from isaac_sim.scripts.verify_coupler_seating import verify_ab

coupler_review = asyncio.ensure_future(verify_ab())
```

임시 씬에 N_1을 A, S_1을 B에 놓고 기존 배관 동작을 순차 실행한다. 배관 회전과 하강 중 충돌 프림 쌍과 최소 분리 거리를 기록한다. 작업장 배관 조립체 내부 접촉은 별도로 표시하며, 주변 충돌체 관통은 실패로 처리한다. 최종 Ø50 목과 안착면에서 PhysX 접촉이 없으면 기하 정렬만으로 통과시키지 않는다. 접촉과 정렬을 모두 확인한 뒤에만 관절을 생성하고 연결 대상과 IBC 자세 유지 여부를 확인한다. 결과는 기본적으로 `/tmp/rokey-ab-coupler-verification.json`에 남으며 실행 뒤 이전 스테이지로 돌아간다. 시험 범위는 검토 씬에 충돌체가 있는 프림에 한정한다.

## 5. 팀에서 결정할 것

| # | 질문 | 추천 | 이유 |
|---|---|---|---|
| 1 | 로봇 namespace | `/master`, `/lift` (프런트 임시값 그대로) | 이미 UI가 사용 |
| 2 | JSON 토픽(`robot_state`, `tank_status`, `leak_event`)을 타입 메시지로 교체할지 | 병행 → 단계적 교체 | UI·DB 깨짐 방지 |
| 3 | "모름" 표현 | `uint8` 상수 + `NaN` | 안전 판단에 필수 |
| 4 | CV 영역 형식 | 1차는 사각형 목록 | Mock과 동일, 다각형은 확장 |
| 5 | 인양 전 확인 보고 주체 | 지게차 인식 + 시설 배관 상태 결합 | 배관 해제는 시설이 실제로 앎 |
| 6 | 독립 공급 차단 경로 | 시설 노드가 로봇과 무관하게 `CutoffSupply` 처리 | A05 "안전 차단 독립" |
| 7 | 중앙 누출 응답 토픽 | `/leak_event`와 분리한 `/leak_response` | 자체 이벤트 재구독 방지 |
| 8 | `GetHistory` 작업 코드 매핑 | 주입·청소·적재에 대응하는 실제 `task_type` 값 확인 | UI 분류 유지 및 최신순 최대 100건 합의, 현재 누출 필터 연결 |

합의되면 `solvent_interfaces`에 승인된 파일만 추가하고, `solvent_interfaces`를 쓰는 노드·프런트(`config.js`, `adapters.js`)를 다시 빌드한다.
