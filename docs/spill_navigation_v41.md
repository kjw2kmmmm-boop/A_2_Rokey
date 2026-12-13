# 폐액 대응 Navigation V4.1 — 개인 V4 시험 개선 반영

기준: packages `3933cbc36aa1b408061ea351a122e80755a42f14`, 기존 V4,
phase1_integration_summary.md (2026-12-12). 기존 SLAM/AMCL/Nav2/Drive/Scan Adapter 유지.
2026-12-13 개인 V4 시험 개선 반영 (기준 브랜치 커밋 `3bfb32d`).
개인 RViz 클릭/단계 관리/Bringup은 포함하지 않는다. 통합 실행 승인본이 아니다.

## 범위 및 계약

- `approach`: map 기준 목표 XY 주변 0.95m 반경 후보 72개, Costmap/Planner 검사, Nav2 이동 및 실제 도착 위치에서 목표 방향 정렬. 최초 접근 상한 1.0m.
- `adjust`: 상세 map XY 기준 회전 후 0.03m/s 전진/후진, 목표 거리 0.88m, 거리·방향 검증. 직선 이동 전 0.025m 추가 clearance 검사.
- `return_home`: 명시적으로 설정한 map x/y/yaw로 복귀. 자동 복귀 없음.
- `run_operation(operation, target, hazards)`는 로컬 Python 호출 계약이다. `MotionResult(success, stopped, message, actual_pose)` 반환. executor가 별도로 이 노드를 spin하지 않는 단일 호출 스레드에서만 사용한다. 통합 어댑터는 별도 개발 필요.
- 입력 목표는 폐액 중심 또는 CV/Task가 선정한 외곽 작업점. `hazards`는 모든 알려진 오염 영역을 덮는 map 기준 외접원 `Disk(x,y,radius)` 목록. 면적만으로 실제 외접 반경을 알 수 없으므로 임의 추정하지 않는다. 관측 불확실성 포함. 동일 폐액을 재검출했음이 확인되고 새 경계가 충분할 때 호출자가 기존 경계를 갱신한다. 독립 폐액과 불확실한 기존 경계는 유지한다. Navigation은 전달된 목록을 임의 삭제하거나 가상 폐액을 생성하지 않는다. CLI는 수동 입력이며 타임스탬프 검증을 대신하지 않는다. 통합 시 촬영 시각/좌표계/사건 ID 검증은 호출자 책임.
- 신규 Action/Message/Topic, Task Manager, CV, Arm, Velocity Gate, 주행 허가, heartbeat, 청소 FSM, 자동 Reset을 추가하지 않는다. `/dock_to_station`은 명세상 예정이며 IDL 미합의로 구현하지 않는다.
- 기존 상대 이름 `navigate_to_pose`, `compute_path_to_pose`, `spin`, `drive_on_heading`, `backup`, `odom`, `scan_corrected`, `global_costmap/costmap_raw` 사용. 기존 단일 로봇 root 환경에서 해당 절대 이름과 일치한다. Namespace/TF 최종 합의 전 기존 설정 변경 금지.
- `/scan_filtered`는 실제 필터 노드가 제공할 때만 양쪽 설정을 함께 변경한다. 메타데이터 보정은 자기 몸체 필터가 아니다.

## 적용 및 설정

기존 개인 개발 브랜치에 개선 패치를 적용한 뒤 빌드한다. `setup.py`, `package.xml`,
IDL, 원본 Nav2 YAML, 지도/에셋/Bringup은 변경하지 않는다. 이전 `tools/apply_spill_v41.py`는
초기 V4.1 등록용이므로 이 업데이트에는 실행하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to solvent
source install/setup.bash
colcon test --packages-select solvent
colcon test-result --verbose
```

`spill_navigation.yaml`은 기존 `radius_m`을 상세 작업 거리로 유지하고 `approach_radius_m`,
`approach_max_distance_m`, `fine_clearance_buffer_m`을 추가한다. 상세 거리 오차 0.02m,
센서 미래 시각 0.1s, TF 미래 시각 1.0s, 시계 정체 1.0s, Spin 최대 3회 및
잔여 각도 최소 진전 0.005rad. TF 시각 허용은 AMCL transform tolerance와 별도이며
센서 수신 wall-time 및 timestamp 최신성 검사도 유지한다. 이미 있는 rclpy TimeSource의
ROS 시계를 샘플링해 정체/역행을 확인한다(개인 V4의 별도 Clock 구독은 이식하지 않음).
관측 사이의 모든 시간 점프를 검출한다고 보장하지 않는다.

기존 별도 `ridgeback_nav2_spill_test.yaml`에서 goal checker 0.025m/0.07rad,
DWB 위치 오차 0.025m·회전 속도 상한 0.3rad/s, progress radius 0.05m,
Behavior 20Hz·회전 속도 0.025~0.2rad/s·가속도 0.5rad/s²,
Global Costmap update/publish 2Hz만 변경한다. 기존 map filename 빈 문자열 및
scan/TF/토픽/Collision Monitor/footprint/Planner 0.04m 설정 유지.
실제 통합 실행 담당자가 이 별도 YAML을 선택해야 적용된다.

## GPU PC 독립 시험

기존 README.txt의 Isaac Sim, Drive, Scan Adapter, Nav2 실행 절차를 사용하되 Nav2 params_file만 `src/solvent/config/ridgeback_nav2_spill_test.yaml`로 지정. 실제 지도/씬 일치 및 RViz 초기 자세 설정 확인. 순찰, 수동 주행, Task, Arm의 직접 Nav2 명령 등 다른 주행 발행자 중지. 팔과 도구를 주행 안전 자세에 두고 운영자가 확인한다. 시뮬레이션 전용 시험, 물리 안전 인증 아님.

```bash
CFG=src/solvent/config/spill_navigation.yaml
ros2 run solvent spill_navigation --ros-args --params-file "$CFG"
```

기본 execute=false: 이동하지 않음(경로 계산도 하지 않는 무구동 확인 모드). 아래 값은 예시로 실제 맵의 장애물 없는 위치 및 알려진 폐액 경계로 바꿔야 한다. 각 명령은 독립 실행하고 이전 명령 성공/정지 확인 뒤 다음 명령을 실행한다.

```bash
# 최초 접근
ros2 run solvent spill_navigation --ros-args --params-file "$CFG" \
  -p execute:=true -p operation:=approach -p target_configured:=true \
  -p 'target_xy:=[3.0,2.0]' -p hazards_configured:=true \
  -p 'hazard_disks:=[3.0,2.0,0.05]'
# 상세 좌표 보정: 동일 사건 및 갱신 경계 확인 후 전체 hazard 목록 전달
ros2 run solvent spill_navigation --ros-args --params-file "$CFG" \
  -p execute:=true -p operation:=adjust -p target_configured:=true \
  -p 'target_xy:=[3.02,2.01]' -p hazards_configured:=true \
  -p 'hazard_disks:=[3.02,2.01,0.05]'
# 홈 복귀: 잔존 오염 영역이 있다면 반드시 포함. 아래는 갱신한 잔존 영역 예시.
ros2 run solvent spill_navigation --ros-args --params-file "$CFG" \
  -p execute:=true -p operation:=return_home -p home_configured:=true \
  -p 'home_pose:=[1.0,1.0,0.0]' -p hazards_configured:=true \
  -p 'hazard_disks:=[3.02,2.01,0.05]'
```

## TF

`Buffer(node=self)` / `TransformListener(buffer,self)`는 기존 TF를 구독하는 로컬 캐시이며 TF 발행자가 아니다. Navigation은 `lookup_transform(map_frame, base_frame, Time())`로 최신 AMR 자세 조회. Vision은 별도 Buffer를 만들고 영상의 header.frame_id 및 촬영 시각(Time.from_msg)을 사용한다. AMCL/SLAM map→odom, Isaac/odometry odom→base_link, Arm/Isaac base_link→arm links→camera optical frame 연결이 필요. TF 발행자는 edge마다 하나만. use_sim_time 및 /clock 일치. Isaac World와 map 동일하다고 가정하지 않는다.

```bash
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
ros2 run tf2_tools view_frames --ros-args -p use_sim_time:=true
ros2 topic echo /odom --once
ros2 topic echo /tf_static --qos-durability transient_local --once
```

## 안전 및 한계

- 기존 Drive의 명령/odom watchdog 유지. Nav2 목표 취소 및 종결 확인, 신규 odom 샘플 연속 정지 확인. 구동 후 실패/정지 불확실/시계 역행 시 fault latch. 구동 전 입력·준비·경로 거부에 한해 실제 정지 및 취소 확인 후 재요청 가능. 재기동이 자동 안전 복구는 아님. STOP UNCONFIRMED 시 시뮬레이션 정지 및 운영자 확인. 프로세스 강제 종료/하위 서버 단절 시 취소 보장 없음. 다른 클라이언트의 Nav2/cmd_vel 제어권 차단은 통합 담당 합의 필요.
- 폐액 외접원 및 보수적 차체 외접원으로 경로 사전 검사, 현재 위치 주행 중 감시. Nav2 동적 재계획/제동거리/방류턱 Keepout 미완성. 실제 오염 영역 진입 방지를 보장하지 않는다. 이 기능은 기존 Nav2 장애물 회피를 대체하지 않는다.
- 최초 0.95m(상한 1.0m), 상세 0.88m(상한 0.9m)는 시험값. 0.83m 최소 거리는 반경 0.05m인 가상 폐액 예시에서만 성립하며 실제 최소 거리 = 차체 반경 + 실제 폐액 반경 + 안전 여유다. 실제 도달거리 기준, 장착 도구, 차체 footprint 확정 필요. 큰 웅덩이는 외곽 목표점과 별도 위험 경계를 제공하면 접근 후보를 검토할 수 있으나 실제 IK 보장 없음.
- 0.2m 방류턱 지도 반영과 센서 필터는 최종 시설/센서 확정 이후 검증. 기존 Nav2 설정의 footprint 기준만 사용.
- TF 최신성/센서 시각 확인 및 실제 ROS 2 Jazzy Action API/취소/정지 시험 필요. 로컬 검증은 Python 문법, 순수 계산/시간/설정 회귀 pytest 및 패치 적용 검사만. 개인 V4의 시뮬레이션 성공과 팀 이식본의 실제 통합 성공은 구분한다. 전체 lint 및 실제 ROS 빌드/Isaac 미검증.

## PR 협의 사항 (통합 단계)

정밀 정차 `/dock_to_station` 실제 IDL/Task 어댑터, 입력 map 좌표 및 오염 경계/촬영 시각, AMR 주행 허가와 팔/도구 안전 자세, 단일 제어권, namespace/TF/clock, 최종 로봇/시설/지도 및 Keepout. 이번 변경은 이 계약을 독자적으로 구현하지 않는다.
