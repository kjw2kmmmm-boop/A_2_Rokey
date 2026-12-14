# 마스터 로봇 C안 · Isaac Sim 5.1 인계

1차 시험 에셋은 **앞 왼쪽 호스 가이드 C안**입니다. `spill_response.py`가 `isaac_sim/assets/hose_guide/hose_guide.usda`의 `FrontLeftGuide`를 정지한 베이스 위치에 배치합니다. 출구는 `base_link` 기준 (0.49, 0.36, 0.77) m입니다. 호스와 가이드는 시각 모델이며, 가이드의 상판 앞선 기준 돌출 약 50 mm는 씬에서 범퍼 외곽과 대조합니다.

대상은 통합 PR #22의 `feat/first-integration`입니다. `spill_response`는 파지·인출·흡입·반납에 검증한 물리 파지 모듈(`spill_physical_clean.py`, `spill_physical_plan.py`)을 사용합니다. 두 모듈은 기존 청소 데모의 물리 파지 버전(`1b97d44` 계열)에서 가져왔습니다. 실행기는 `base_link`의 거치대 중심을 (0.035, -0.28) m로 둡니다.

108번 Isaac Sim에서 A 작업장 단독 시험으로 파지부터 자동 반납·잠금 및 후진·90° 회전·직진까지 확인했습니다. 오염 셀은 610개에서 101개로 줄었습니다. 청소 중 차체 위치를 유지하기 위해 시험 씬에서만 베이스 드라이브에 위치 유지를 적용했습니다. 팀 씬에서도 팔을 뻗는 동안 베이스 정지를 확인하세요. 시험에서 차체와 흡입기의 접촉이 관측됐으므로 해당 주행은 팀 씬에서 접촉을 확인하는 조건으로 시연합니다. 손목 CV와 Task Manager 결과 수신은 아래 절차로 별도 검증합니다.

## 1. 창고 씬과 ROS 준비

1. Isaac Sim 5.1에서 ROS 2 Bridge를 활성화하고 `isaac_sim/scenes/ridgeback_m0609_navigation.usda`를 엽니다. Jazzy 환경과 워크스페이스 overlay를 적용한 터미널에서 Isaac Sim을 시작하세요. Isaac과 모든 ROS 터미널의 `ROS_DOMAIN_ID`와 `RMW_IMPLEMENTATION`을 팀 시험 도메인에 맞춥니다.
2. 저장소 루트에서 아래 환경을 적용합니다. overlay가 없다면 먼저 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select solvent_interfaces solvent
source install/setup.bash
```

3. Isaac에서 Play를 누릅니다. 저장소 루트의 터미널 네 개에서 각 명령을 하나씩 실행합니다. 모든 터미널에서 위 `source` 두 줄을 적용합니다.

```bash
ros2 run solvent ridgeback_scan_adapter --ros-args -p use_sim_time:=true
```

```bash
ros2 run solvent ridgeback_drive --ros-args \
  --params-file "$PWD/src/solvent/config/ridgeback_drive.yaml" -p use_sim_time:=true
```

```bash
ros2 launch nav2_bringup bringup_launch.py \
  map:="$PWD/maps/solvent_facility/solvent_facility_v2.yaml" \
  params_file:="$PWD/src/solvent/config/ridgeback_nav2.yaml" \
  use_sim_time:=true autostart:=true slam:=False
```

```bash
ros2 run rviz2 rviz2 -d rviz/ridgeback_navigation.rviz --ros-args -p use_sim_time:=true
```

4. RViz에서 **2D Pose Estimate**로 실제 시작 위치를 지정합니다. `/clock`, `/odom`, `/scan_corrected`와 `map → base_link` TF를 확인합니다. 단건 시험 동안 순찰과 별도 Nav2 목표를 중지하고, 베이스의 제어권을 시험 실행기에 둡니다.
5. 씬에서 `/m0609/joint_command` 구독과 `/m0609/joint_states` 발행을 확인합니다. 팔 그래프가 없는 씬은 `isaac_sim/scripts/valve_sim_setup.py`의 `ValveSim._make_arm_graph` 구성을 참고해 현재 M0609 articulation에 연결합니다. 같은 팔을 제어하는 `amr_control`은 별도로 띄우지 않습니다. 기존 손목 카메라 그래프에서 `/rgb`, `/depth`, `/camera_info`와 촬영 시각의 `map → 손목 카메라 optical frame` TF를 확인합니다.

```bash
ros2 launch solvent arm_control.launch.py
```

별도 터미널에서 손목 검사를 실행합니다. 토픽이 다른 씬에서는 `color_topic`, `depth_topic`, `info_topic`을 실제 이름으로 지정합니다. 바닥 높이가 0이 아닌 지도에서는 `floor_z_m`에 map 기준 높이를 지정합니다.

```bash
ros2 run solvent wrist_inspector --ros-args -p use_sim_time:=true
```

```bash
ros2 topic echo /m0609/joint_states --once
ros2 topic echo /camera_info --once --qos-reliability best_effort
ros2 action info /arm_control/move_arm
ros2 service type /vision/verify_area
```

## 2. Script Editor에서 시험 오염 배치

`repo`와 `world_x, world_y`를 현재 씬에 맞춥니다. 예시 좌표 (4.8, 3.6)는 기존 손목 검사 테스트의 통로 위치입니다. RViz의 map 좌표와 Isaac 월드 좌표가 동일한 지점인지 확인하고, 이벤트에는 **map 좌표**를 넣습니다.

```python
import sys
from pathlib import Path

import omni.usd
import rclpy
from pxr import Gf, UsdGeom

repo = Path("/absolute/path/to/A_2_Rokey")
sys.path[:0] = [
    str(repo / "isaac_sim/scripts"),
    str(repo / "isaac_sim/assets/contamination"),
]

import spill_live
import spill_response

# Isaac 내부에서 ROS 노드를 띄우기 전에 이 셀을 실행합니다.
if not rclpy.ok():
    rclpy.init(args=[
        "--ros-args",
        "--params-file", str(repo / "src/solvent/config/spill_navigation.yaml"),
        "-p", "spill_navigation_node:use_sim_time:=true",
        "-p", "spill_navigation_node:execute:=true",
    ])

stage = omni.usd.get_context().get_stage()
floor_path = "/World/Floor/Slab"
floor = spill_live.FloorSurface(stage.GetPrimAtPath(floor_path))
world_x, world_y = 4.8, 3.6
spill_path = "/World/CGuideTrialSpill"
prim = stage.DefinePrim(spill_path, "Xform")
prim.GetReferences().AddReference(
    str(repo / "isaac_sim/assets/contamination/Viscous_Spill.usda")
)
UsdGeom.XformCommonAPI(prim).SetTranslate(
    Gf.Vec3d(world_x, world_y, floor.z + 0.35)
)
spill = spill_live.install(spill_path, floor_path=floor_path)
spill.start("Strong")
```

Play 상태에서 작은 웅덩이가 보이면 Script Editor에서 `spill.resolve()`를 실행하고 마지막 방울이 바닥에 닿을 때까지 기다립니다. 이미 준비한 오염 컨트롤러가 있으면 해당 `spill` 객체를 사용합니다. `rclpy`가 먼저 초기화되었다면 기존 초기화에 위 Navigation 인자가 적용돼 있어야 합니다. 누락된 경우 기존 ROS 브리지 작업을 종료한 뒤 새 시험 세션에서 먼저 초기화합니다.

## 3. 마스터 단독 시험

Script Editor에서 다음을 실행합니다.

```python
task = spill_response.start("c-guide-01", spill)
```

별도 ROS 터미널에서 오염 이벤트를 한 번 발행합니다. 예시 범위는 map 기준 (4.8, 3.6) 부근입니다. 실제 웅덩이 범위로 바꾸세요. `stamp: now`와 `--use-sim-time`을 함께 사용합니다.

```bash
ros2 topic pub --once --use-sim-time /leak_detector/spill solvent_interfaces/msg/SpillDetection \
  '{header: {stamp: now, frame_id: map}, event_id: c-guide-01, camera_id: c-guide-test, zone: floor, regions: [{x_min_m: 4.70, y_min_m: 3.50, x_max_m: 4.90, y_max_m: 3.70}]}'
```

Isaac 로그에서 `APPROACH → INSPECT → CLEAN → VERIFY → DONE`을 확인합니다. 베이스 정지, 손목 CV의 `REMAIN` 검출, 도구 파지·인출, C안 출구와 도구 연결구 사이 호스 추종, 노즐 아래 오염 감소를 화면에서 확인합니다. `DONE`은 재촬영에서 `CLEAN`을 받았다는 뜻입니다. `FAILED`이면 마지막 상태와 원인 로그를 남깁니다.

## 4. 1차 Task Manager 통합

1. 창고 씬을 다시 열고 1~2단계를 준비합니다. 팀의 Isaac 시설 브리지와 작업장·탱크·리프트 상태를 연결하고, **마스터의 실제 시뮬레이션 상태가 `/master/status`에 발행되는지** 확인합니다. 이 checkout의 시설 브리지는 일반 모드에서 마스터 상태를 발행하지 않습니다. 팀 씬의 마스터 상태 발행 경로가 추가로 필요합니다. `phase1_mock.launch.py`의 자동 청소 응답은 이 시험에서 실행하지 않습니다.
2. 저장소 루트의 별도 ROS 터미널에서 Task Manager를 실행합니다.

```bash
ros2 run solvent task_manager --ros-args \
  --params-file "$PWD/src/solvent/config/task_manager.yaml" \
  -p use_sim_time:=true -p run_id:=master-c-guide
```

3. Script Editor에서 실행기를 먼저 대기시킵니다. Task Manager는 `/leak_detector/spill` 대신 CCTV가 보내는 `/leak_event` JSON으로 사건을 등록합니다. 팀 CCTV가 같은 오염을 등록하는지 확인하거나, 샌드박스 시험에서만 아래 예시로 단건 이벤트를 발행합니다.

```python
task = spill_response.start_managed(spill)
```

```bash
ros2 topic pub --once /leak_event std_msgs/msg/String \
  "{data: '{\"event_id\":\"c-guide-tm-01\",\"zone\":\"floor\",\"stage\":\"detected\",\"source\":\"cv\",\"x\":4.8,\"y\":3.6}'}"
```

4. 기존 격리 절차를 거쳐 실제 공급 차단·정지·누출원 해결을 확인합니다. 담당 장치 또는 시험 운영자가 `AWAIT_TOOL`의 `TOOL_READY` 선행 보고를 처리하면 Task Manager가 `START_CLEANING`을 보냅니다. `SpillResponse`의 도구 파지는 이 청소 요청 이후에 수행되며, 선행 보고를 자동 생성하지 않습니다.

```bash
ros2 topic echo /task_manager/safety_actions
ros2 topic echo /task_manager/safety_status
ros2 service type /task_manager/leak_report
```

Task Manager 로그의 같은 `incident_id`와 청소 시도 번호에 `CLEAN_RESULT`가 반영됐는지 확인합니다. `CLEAN`은 `RECOVERING` 전이까지 확인합니다. `REMAIN`은 잔류 영역을 포함하고, 접근·파지·영상 실패는 `UNKNOWN`으로 보고합니다. 이 단건 실행기는 실패 후 자동으로 다시 움직이지 않습니다. Task Manager의 후속 재시도에도 `UNKNOWN`을 응답하며, 재시도 한도를 소진하면 `HOLD`를 확인합니다.

오염 대응 후 재실행할 때는 씬을 새로 엽니다. 이 PR의 로컬 테스트는 청소 경로 계산과 기존 ROS 요청·결과 계약을 확인합니다. 팀 씬의 관절 브리지, 손목 optical TF, Task Manager 결과 수신은 Isaac 통합 시험에서 확인합니다.

거치대 충돌체와 C안 시각 호스는 베이스 링크의 자식 프림에 배치합니다. 청소기는 독립 강체이며 거치 상태에서는 베이스와 고정 관절로 연결합니다. 파지가 확인되면 거치 잠금을 풀고, 반납 위치·각도가 허용 범위에 있는 경우 현재 자세에서 잠급니다. 반납 위치 허용치는 기존 쟁반 여유를 사용하고 각도 허용치는 5도입니다. 잠금이 확인되지 않으면 실행기는 청소 작업을 실패로 처리합니다. 이 실행기는 반납 후 베이스 주행을 직접 지시하지 않으므로 Isaac 재시험에서 별도 이동 요청 전 거치 상태를 확인합니다.
