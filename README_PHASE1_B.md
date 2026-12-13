# A_2_Rokey — 시나리오 B 독립 통합 V3

**2026-12-13 | Isaac Sim 5.1 / ROS 2 Jazzy | GPU 실제 구동 미검증**

V2의 순차 제어·ROS Action·Control Gate를 유지하고, Ryu 브랜치의 청소 장비/경로 계획을 최신 Navigation 로봇에 이식하는 실행 후보. 이 ZIP은 전체 Git 저장소/바이너리 USD를 포함한 파일이 아니라, 고정 원본 커밋과 동봉 overlay로 독립 작업공간을 생성하는 **빌더**입니다. 직접 Git clone은 현재 분석 환경에서 DNS 실패하므로 사용자 PC에서 실행해야 합니다. 기존 팀 저장소/브랜치/원본 USD를 수정하거나 Push하지 않습니다. 실제 로봇에 사용하지 마십시오.

## 1. 적용 범위 및 원본

사용자 제공 두 SVG를 `reference/` 및 생성본 `docs/phase1_b_reference/`에 보존합니다.

| 출처 | 고정 SHA | 반영 |
|---|---|---|
| packages | `829f6dc5ba88374921b235ce417703522e398ecc` | V2 기준 창고, 최신 통합 로봇, 지도, Nav V4.1 및 공용 구조 |
| feat/tm-phase1 | `24e105ce146b5c6af72ecdc02ee320811628d94b` | 기존 중앙 제어 및 공용 인터페이스 보존 |
| feat/db-history | `71cb2352733d9331eb859320f949ce983524f05a` | CCTV, D455, Arm, 공용 헬퍼/설정 |
| ryu_packages | `513b7ce62bef504cbd020426c0bdb117a4c2f6e7` | 실제 청소 데모, 플래너, isaac_common, V-홈 원본 |

최신 packages `a0e2866`과 V2 기준 `829f6dc`의 `ridgeback_m0609.usd`, `ridgeback_m0609_navigation.usda`, `spill_navigation.yaml`, `Viscous_Spill.usda`가 동일 Git blob임을 확인했습니다. 신규 packages 전체를 섞지 않아 V2 기반을 유지합니다. Ryu의 `main_robot_with_rg2.usd`는 참고용이며 실행 모델로 교체하지 않습니다. Ryu 최신 Git 코드에는 14절 시각적 호스 및 FixedJoint 파지가 존재합니다. 비교 문서의 24절 물리 호스, 100% 청소율 등을 검증·재현했다고 주장하지 않습니다. 원본 스크립트와 비교 문서는 생성본 `docs/upstream_reference/`에 보존합니다.

시나리오 A, 지게차, 밸브 조작, 충전, 별도의 청소 가능 위치 판단, 청소 후 재검사, 반복 청소는 실행하지 않습니다. 내부 주행 안전 자세 및 구동 오류 처리만 추가. 단일 사건·마스터 한 대·유출 중단 후의 정적 오염을 가정합니다. 여러 카메라의 중복 ID 융합은 이번 범위 밖이며 단일 사건 ID가 보장되지 않으면 HOLD합니다.

## 2. 생성 및 빌드

압축 해제 후 다음을 실행합니다. 기존 디렉터리에 덮어쓰지 않습니다. GitHub 인증이 필요한 경우 기존 로그인된 로컬 Git 저장소를 사용합니다.

```bash
cd ~/Downloads/A_2_Rokey_phase1B_v3
python3 build_workspace.py --output ~/A_2_Rokey_phase1B_v3_ws
# 기존 팀 저장소를 읽기 전용 원본으로 사용할 경우 (필요한 4개 커밋 확보 후)
# python3 build_workspace.py --repo /home/rokey/A_2_Rokey --output ~/A_2_Rokey_phase1B_v3_ws
```

빌더는 임시 Git 저장소에서 지정 커밋을 읽고 필요한 파일을 선택한 후 원본/overlay 결합, 문법 검사 및 LFS 포인터 검사를 수행합니다. 원본 커밋을 가져오지 못하거나 공통 IDL 충돌이 있으면 중단합니다. 생성본에는 `.git`이 없으며 원격 push하지 않습니다.

```bash
cd ~/A_2_Rokey_phase1B_v3_ws
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=109
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

109는 기존 Nav 시험값이며 모든 ROS 및 Isaac 실행 환경에서 동일한 도메인/DDS를 사용합니다. 타 워크스페이스를 중복 source하지 마세요. 실제 전체 빌드는 아직 미검증입니다.

## 3. V3 구성

```text
isaac_sim/scenes/phase1_b_warehouse.usda       # 기존 Nav 씬을 sublayer로 구성
isaac_sim/scripts/phase1_b_setup.py             # 검사, 세션 레이어에 Spill·장비·V홈 설치
isaac_sim/scripts/phase1_b_cleaning.py          # 지속 장착 및 CleanSpill backend
isaac_sim/scripts/phase1_b_isaac.py             # 표준 ROS JSON bridge, 장비 readiness, 선택적 TF
isaac_sim/scripts/clean_floor_plan.py           # Ryu의 실제 IK/경로 계획
isaac_sim/scripts/clean_floor_demo.py           # 기존 형상 생성 함수 재사용
src/solvent/solvent/phase1_b/                  # Supervisor, Action 서버, Gate, TF 검사
src/solvent_interfaces/action/{SpillNavigation,CleanSpill}.action
src/solvent/launch/phase1_b.launch.py
frontend/phase1_b.html
```

### 장비 이식

- 기존 Ridgeback, M0609, RG2, D455, LiDAR, Odometry, ROS Graph는 유지. Ryu 스크립트의 Allegro 제거/카메라 복구 부분 실행 금지. V-홈 패드 형상과 재질만 선택 적용하며 기존 finger drive 설정 보존.
- 거치대·폐수통 포트는 실제 AMR rigid body 자식 collider/geometry로 구성. 흡입기는 별도 강체로 `/World/CleanDemo/LiquidVacuum`에 만들고, `DockJoint`로 AMR에 고정. 호스는 기존 14절 시각적 호스로 AMR을 따라 갱신. 물리 호스가 아님.
- 최신 USD의 joint_1~joint_6 및 팔 장착 FixedJoint에서 기구학을 읽음. RG2 TCP offset, 상판 및 장착 위치는 사용자가 실제 최신 USD에서 측정·확인해야 함. 기본 참고값을 측정값으로 취급하지 않음.
- CLEAN 단계에서만 D455 정밀 Map 영역을 최종 AMR Base 영역으로 변환하고 현재 실측 관절각으로 재계획. 별도 worker는 순수 계산만 수행; USD 명령은 Kit callback에서 수행. 경로·간섭/호스 계산 실패 시 HOLD.
- 파지 시 실제 hand/tool pose를 확인하고 DockJoint 해제→GraspJoint 연결. 복귀 시 실제 도킹 위치를 확인하고 DockJoint 재연결→GraspJoint 해제. 흡입 중 실제 툴 높이가 바닥 근처일 때 기존 spill 모델에 노즐 위치 전달. 정상 경로·도킹·최종 관절 자세가 확인되면 완료를 반환하고 `spill.reset()`으로 오염 제거 가정을 표현. 카메라 재검사하지 않음.
- 모든 신규 장착은 session layer에 작성되므로 원본 USD 저장/덮어쓰기가 필요 없습니다. 오류 후에는 씬을 새로 열고 설정을 재확인해야 합니다. 저장된 USD에 영구 이식된 모델이 아니라 **실행 시 조립하는 구조**입니다.

## 4. ROS 계약 (첨부 통신 구조도 기준)

| 단계/데이터 | 이름 | 방식 |
|---|---|---|
| CCTV 검출 영역 | `/leak_detector/spill` | SpillDetection Topic (map, event_id) |
| 관제 알림 | `/leak_event` | String JSON Topic |
| 1차 이동 | `/master/spill_navigation` | SpillNavigation Action / APPROACH |
| 관측 자세 | `/arm_control/move_arm` | MoveArm Action / POSE_LOOK_DOWN |
| D455 정밀 검출 | `/vision/verify_area` | VerifyArea Service |
| 정밀 영역 전달/표시 | `/phase1_b/fine_detection` | SpillDetection Topic (관측 시각 유지) |
| 주행 안전 자세 | `/arm_control/move_arm` | MoveArm Action / POSE_HOME |
| 2차 이동 | `/master/spill_navigation` | SpillNavigation Action / ADJUST |
| 청소 | `/master/clean_spill` | CleanSpill Action (정밀 영역, 최종 Pose) |
| 청소 내부 통신 | `/phase1_b/clean_command`, `/phase1_b/clean_status` | 표준 String JSON, request_id/session/heartbeat |
| 장비 준비/장애 | `/phase1_b/clean_readiness` | String JSON |
| 완료 상태 | `/phase1_b/status` | String JSON |
| 안전 복귀 | `/arm_control/move_arm` | MoveArm Action / POSE_HOME |
| 제어권 | `/phase1_b/control_request`, `/phase1_b/control_state` | String JSON heartbeat |
| 시작/중단 | `/phase1_b/start`, `/phase1_b/stop` | Trigger Service |

기존 센서: `/rgb`, `/depth`, `/camera_info`, `/cctv/{nw,ne,sw,se}/image_raw`, `/scan`, `/scan_corrected`, `/odom`, `/clock`, `/tf`. 기존 관제 `/task_manager/start`, `/task_manager/stop`, `/task_manager/emergency_stop`는 호환 별칭(물리 정지 보장 아님).

`/cmd_vel` → Gate → `/phase1_b/authorized_cmd_vel` → Ridgeback Drive. `/phase1_b/arm_raw` → Gate → `/m0609/joint_command` → Isaac. CLEAN 직접 관절 drive는 승인된 CLEAN session에서만 실행. 다른 drive/arm/teleop/원본 TM/독립 청소 데모를 동시에 실행하지 않습니다. 이전 Action terminal 확인 후 다음 owner. heartbeat 0.15 s, lease 1 s, Nav 명령 0.3 s 감시. 장비 readiness 상실 시 Supervisor 중단. 소프트웨어 제어권 관리이며 실제 안전 인증·하드웨어 E-stop이 아닙니다.

D455는 기존 VerifyArea로 이미지 시간의 TF를 사용하고 map 좌표로 반환. 로봇암이 접힌 뒤에도 원래 관측 시각과 map 영역을 유지합니다. Nav의 최신 map→base_link로 2차 이동하고, 정지 실제 Pose를 사용해 청소 영역을 Base로 변환합니다. Map/Isaac World 정합 오차가 0.05 m 또는 0.07 rad를 초과하면 청소 실패. 등록된 RGB/Depth/CameraInfo optical frame과 동적 TF가 필요한 경우 선택 TF 발행 기능을 사용하되 중복 TF 금지. V3의 선택 TF는 카메라 rigid-body 조상과 고정 장착 변환을 찾고 PhysX body pose를 사용합니다. 실제 카메라 구조 및 TF timestamp 정확도는 검증 필요.

Navigation V4.1 설정 불변: approach 0.95 m / adjust 0.88 m, 외접 반경 0.68 m, 오염 여유 0.10 m, fine buffer 0.025 m, 정밀 속도 0.03 m/s. 추가 관측 padding 0.01 m(V2). 중심이 같은 오염의 명목 최대 외접원 반경은 fine buffer 적용 시 0.065 m 미만. 오차와 coarse hazard에 따라 더 제한될 수 있습니다. 큰 오염 대응을 위해 안전 여유를 임의 변경하지 않았습니다. 신규 장비와 접은 팔이 실제 Nav Footprint 내인지 확인해야 합니다.

## 5. GPU PC 실행 순서

### 5.1 Isaac 씬 준비 (정지 상태)

동일 도메인/DDS로 Isaac Sim을 실행하고 ROS2 Bridge를 활성화합니다. 생성 작업공간의 `isaac_sim/scenes/phase1_b_warehouse.usda`를 File > Open 합니다. Play 전 Script Editor:

```python
import sys
from pathlib import Path
root = Path.home() / 'A_2_Rokey_phase1B_v3_ws'
sys.path.insert(0, str(root/'isaac_sim/scripts'))
import phase1_b_setup as setup
setup.inspect_robot()
```

Inspector와 출력에서 실제 rigid body, 팔 장착 변환, RG2 finger 및 D455 prim을 확인합니다. `deck_top_m`, `deck_half_m`, `tcp_z_m` (link_6 +Z, 회전 동일이라는 기존 RG2 가정 포함)을 최신 USD 기준으로 확인합니다. TCP 축이 다르면 `phase1_b_cleaning.py`의 `tcp_pose`를 실제 6D 장착변환으로 바꿔야 합니다. 예시 아래 값들은 **기존 Ryu 코드의 참고값**이며 최신 모델의 측정값이 아닙니다. 실제 측정/확인한 뒤만 `geometry_confirmed=True`로 변경합니다. 유출 위치 `(3.25,5.15,0.35)`도 기존 Vision 시험 위치 근처의 예시이며 바닥/IBC/카메라 및 Nav 접근 가능 여부를 확인해 수정합니다.

```python
spill, mounted = setup.prepare_scene(
    root,
    spill_xyz=(3.25, 5.15, 0.35),
    deck_top_m=0.716, deck_half_m=(0.466, 0.395), tcp_z_m=0.15,
    holster_xy_m=(-0.21, 0.30), inlet_xy_m=(0.30, 0.30),
    geometry_confirmed=False,  # 실제 치수 및 장착 검토 후 True
    vgroove=True,
    setup_cctv=False, setup_arm=False,
)
```

CCTV 4대 영상 Graph 및 Arm joint command/state Graph가 없는 것을 확인한 경우에만 각각 `setup_cctv=True`, `setup_arm=True`로 지정합니다. 이미 같은 Topic을 쓰는 Graph가 있으면 중복 생성하지 않습니다. 기존 홀더와 새 거치대 겹침, 장비 외접 반경 초과, 필요한 Prim 없음 등은 중단 조건입니다. 오류 후 씬을 다시 열고 값 수정. 원본 USD는 저장하지 마세요.

Play 후 다음을 실행합니다.

```python
bridge = setup.start_bridge(spill, mounted)
```

이미 검증된 D455 optical TF가 없는 경우에는 실제 카메라 Prim과 `/rgb`의 실제 header.frame_id를 확인하고, 위 대신 `setup.start_bridge(spill, mounted, camera_prim='실제 Prim', camera_frame='실제 optical frame')`를 사용합니다. 카메라 rigid body 조상을 확인하지 못하면 자동 추측하지 않습니다. 외부 검증된 TF를 사용하거나 장착 구조를 수정하세요.

### 5.2 ROS 노드 및 Nav2

새 터미널마다 동일 환경과 생성 workspace를 source. 처음에는 자동 동작 비활성:

```bash
ros2 launch solvent phase1_b.launch.py
```

별도 터미널:

```bash
cd ~/A_2_Rokey_phase1B_v3_ws
ros2 launch nav2_bringup bringup_launch.py \
  map:="$(pwd)/maps/solvent_facility/solvent_facility_v2.yaml" \
  params_file:="$(pwd)/src/solvent/config/ridgeback_nav2_spill_test.yaml" \
  use_sim_time:=true autostart:=true slam:=false
```

RViz에서 2D Pose Estimate를 설정하고 지도와 실제 씬 일치를 확인합니다. B launch에 Drive/Scan Adapter가 포함되어 있어 별도 실행하지 않습니다.

```bash
ros2 run rviz2 rviz2 -d rviz/ridgeback_navigation.rviz --ros-args -p use_sim_time:=true
ros2 topic list -t
ros2 action list -t
ros2 service list -t
ros2 topic hz /rgb
ros2 topic hz /depth
ros2 topic hz /m0609/joint_states
ros2 topic echo /clock --once
ros2 topic echo /phase1_b/clean_readiness --once
ros2 run tf2_ros tf2_echo map base_link
ros2 run solvent phase1_b_tf_check --ros-args -p use_sim_time:=true
```

시뮬레이션 전용 preflight: 지도/World 정합, TF 5 프레임 검사, 실제 RGB-D 등록, CCTV 카메라 캘리브레이션/배경 학습, AMR 이동 중 거치대와 흡입기 동행, 도킹·호스·팔 간섭, 안전 자세·Footprint, 주행 중 Arm hold, 관절명/상태 및 Gate 확인. readiness는 설치/피드백/도킹 체크일 뿐 모션의 성공 인증이 아닙니다. 독립적으로 저속 기능을 확인한 뒤에만 실행을 활성화합니다.

### 5.3 시나리오 B

B launch를 종료하고 다음으로 재실행(기존 Nav2와 Isaac 유지, ROS 설정 동일):

```bash
ros2 launch solvent phase1_b.launch.py enable_motion:=true simulation_preflight_confirmed:=true
```

CCTV 배경 학습 이후 Script Editor에서 기존 오염 기능으로 작은 유출을 발생시킵니다.

```python
spill.start('Medium')
# 작은 검출 가능 영역이 형성된 후, 수동으로 새 유출 중단
spill.resolve()
```

유출원 자동 차단은 이번 범위가 아니므로 새 방울을 수동 중단하고 낙하 중 방울이 바닥에 도달한 것을 확인합니다. 단일 오염 영역/단일 event_id, Nav 안전 조건에 맞는 범위에서만 시험합니다. 새 유출 중단 전/여러 사건이 동시 검출된 경우 실행하지 않습니다.

```bash
ros2 topic echo /leak_detector/spill --once
ros2 service call /phase1_b/start std_srvs/srv/Trigger '{}'
ros2 topic echo /phase1_b/status
# 이상 시 (정지 요청이며 물리 정지를 보증하지 않음)
ros2 service call /phase1_b/stop std_srvs/srv/Trigger '{}'
```

정상 흐름: WAIT_DETECTION → INITIAL_SAFE → APPROACH → LOOK_DOWN → DETECT_FINE → TRAVEL_POSE → ADJUST → CLEANING(파지, 청소, 거치대 복귀) → CLEANING_FINISHED_ASSUMED_REMOVED → RETURN_SAFE → COMPLETED. 실패하면 HOLD_OPERATOR_CHECK. 실제 시뮬레이션 중 정지 불확실시 Isaac Pause 후 검사. 재시연 시 씬·Bridge·ROS 노드를 초기화합니다.

관제 화면은 `frontend/phase1_b.html`을 기존 웹 서버/rosbridge/web_video_server로 제공. 필수 구동 조건은 아닙니다.

## 6. 검증 및 제한

`python3 -m unittest discover -s tests -v` / `PYTHONPATH=overlay/src/solvent python3 -m solvent.phase1_b.mock` 실행 결과는 VALIDATION.txt에 기록합니다. 오프라인 테스트는 ROS/Isaac, 실제 소스 전체 결합 또는 물리 동작 검증이 아닙니다. 신규 장착·도킹·파지·IK·TF·장비 주행 안정성은 GPU에서 확인해야 합니다. 기존 Ryu 호스는 시각적 형태로만 유지하며 물리 호스 충돌 검증을 대체하지 않습니다. 최종 모델의 관절/카메라/장착 치수 및 전체 충돌 회피·파지력은 확인되지 않았습니다. 통합 후보에서 IK/간섭/도킹 실패를 성공 처리하지 않습니다. 시뮬레이션 전용 제어권 관리이며 물리 안전 정지 시스템이 아닙니다.
