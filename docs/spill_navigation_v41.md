# 폐액 대응 Navigation V4.1 (담당 범위 한정)

기준: packages `3933cbc36aa1b408061ea351a122e80755a42f14`, 기존 V4,
phase1_integration_summary.md (2026-12-12). 기존 SLAM/AMCL/Nav2/Drive/Scan Adapter 유지.
이 변경은 독립 기능 개발본이며 통합 실행 승인본이 아니다.

## 범위 및 계약

- `approach`: map 기준 목표 XY 주변 후보 72개, Costmap/Planner 검사, Nav2 이동 및 목표 방향 정렬.
- `adjust`: 상세 map XY 기준 회전 후 전진/후진, 거리 및 방향 검증.
- `return_home`: 명시적으로 설정한 map x/y/yaw로 복귀. 자동 복귀 없음.
- `run_operation(operation, target, hazards)`는 로컬 Python 호출 계약이다. `MotionResult(success, stopped, message, actual_pose)` 반환. executor가 별도로 이 노드를 spin하지 않는 단일 호출 스레드에서만 사용한다. 통합 어댑터는 별도 개발 필요.
- 입력 목표는 폐액 중심 또는 CV/Task가 선정한 외곽 작업점. `hazards`는 모든 알려진 오염 영역을 덮는 map 기준 외접원 `Disk(x,y,radius)` 목록. 면적만으로 실제 외접 반경을 알 수 없으므로 임의 추정하지 않는다. 관측 불확실성 포함. CLI는 수동 입력이며 타임스탬프 검증을 대신하지 않는다. 통합 시 촬영 시각/좌표계/사건 ID 검증은 호출자 책임.
- 신규 Action/Message/Topic, Task Manager, CV, Arm, Velocity Gate, 주행 허가, heartbeat, 청소 FSM, 자동 Reset을 추가하지 않는다. `/dock_to_station`은 명세상 예정이며 IDL 미합의로 구현하지 않는다.
- 기존 상대 이름 `navigate_to_pose`, `compute_path_to_pose`, `spin`, `drive_on_heading`, `backup`, `odom`, `scan_corrected`, `global_costmap/costmap_raw` 사용. 기존 단일 로봇 root 환경에서 해당 절대 이름과 일치한다. Namespace/TF 최종 합의 전 기존 설정 변경 금지.
- `/scan_filtered`는 실제 필터 노드가 제공할 때만 양쪽 설정을 함께 변경한다. 메타데이터 보정은 자기 몸체 필터가 아니다.

## 적용

최신 packages로부터 새 브랜치 생성, 기존 작업 트리 clean 확인. 기존 V4가 설치되지 않은 새 브랜치에 적용한다. ZIP에는 기존 파일 전체, 에셋, build/install/log가 없다.

```bash
git fetch origin
git switch -c feat/navigation-phase1 origin/packages
unzip -n ~/Downloads/spill_navigation_v41.zip -d .
python3 tools/apply_spill_v41.py
python3 tools/apply_spill_v41.py --apply
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to solvent
source install/setup.bash
colcon test --packages-select solvent
colcon test-result --verbose
```

스크립트는 setup.py에 console script 한 줄 추가 및 별도 `ridgeback_nav2_spill_test.yaml` 생성. 원본 Nav2 YAML 유지. 원본 0.25m 목표 오차와 Planner 0.5m 허용 오차를 시험용 0.04m로 조정한다. 실제 성능 검증 전 공용 설정 변경 금지. 실제 `/scan_filtered` 출력이 준비된 경우에만 `--scan-topic /scan_filtered` 옵션 사용(기존 시험 YAML이 다르면 스크립트가 변경 거부). 노드의 `scan_topic`도 같이 변경.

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
# 상세 좌표 보정: 최초/상세 관측을 모두 포함하는 안전한 경계 입력
ros2 run solvent spill_navigation --ros-args --params-file "$CFG" \
  -p execute:=true -p operation:=adjust -p target_configured:=true \
  -p 'target_xy:=[3.02,2.01]' -p hazards_configured:=true \
  -p 'hazard_disks:=[3.0,2.0,0.05,3.02,2.01,0.05]'
# 홈 복귀: 잔존 오염 영역이 있다면 반드시 포함. 아래는 잔존 영역 예시.
ros2 run solvent spill_navigation --ros-args --params-file "$CFG" \
  -p execute:=true -p operation:=return_home -p home_configured:=true \
  -p 'home_pose:=[1.0,1.0,0.0]' -p hazards_configured:=true \
  -p 'hazard_disks:=[3.0,2.0,0.05]'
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

- 기존 Drive의 명령/odom watchdog 유지. Nav2 목표 취소 및 종결 확인, 신규 odom 샘플 연속 정지 확인. 실패 시 현재 객체 fault latch; 재기동이 자동 안전 복구는 아님. STOP UNCONFIRMED 시 시뮬레이션 정지 및 운영자 확인. 프로세스 강제 종료/하위 서버 단절 시 취소 보장 없음. 다른 클라이언트의 Nav2/cmd_vel 제어권 차단은 통합 담당 합의 필요.
- 폐액 외접원 및 보수적 차체 외접원으로 경로 사전 검사, 현재 위치 주행 중 감시. Nav2 동적 재계획/제동거리/방류턱 Keepout 미완성. 실제 오염 영역 진입 방지를 보장하지 않는다. 이 기능은 기존 Nav2 장애물 회피를 대체하지 않는다.
- 0.85m 중심 거리 및 0.9m 제한은 시험값. 실제 도달거리 기준, 장착 도구, 차체 footprint 확정 필요. 큰 웅덩이는 외곽 목표점과 별도 위험 경계를 제공하면 접근 후보를 검토할 수 있으나 실제 IK 보장 없음.
- 0.2m 방류턱 지도 반영과 센서 필터는 최종 시설/센서 확정 이후 검증. 기존 Nav2 설정의 footprint 기준만 사용.
- TF 최신성/센서 시각 확인 및 실제 ROS 2 Jazzy Action API/취소/정지 시험 필요. 로컬 검증은 Python 문법과 순수 계산 pytest, 설정 생성 시험만. 전체 lint 및 실제 ROS 빌드/Isaac 미검증.

## PR 협의 사항 (통합 단계)

정밀 정차 `/dock_to_station` 실제 IDL/Task 어댑터, 입력 map 좌표 및 오염 경계/촬영 시각, AMR 주행 허가와 팔/도구 안전 자세, 단일 제어권, namespace/TF/clock, 최종 로봇/시설/지도 및 Keepout. 이번 변경은 이 계약을 독자적으로 구현하지 않는다.
