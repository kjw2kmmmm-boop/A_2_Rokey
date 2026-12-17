# Warehouse v2 — SLAM & Navigation (sohojin 전용)
기준: sohojin e4e35543516a43416bddb29945b4a3e7398e4dca. 14 x 9 m 창고의 씬과 환경 좌표만 분리한다.
원본 씬, 기존 지도, Drive/Scan/SLAM/Nav2 파라미터, 청소/비전/TM 및 ROS 인터페이스를 변경하지 않는다.
이 실행은 마스터 단독 시뮬레이션용이며 지게차 동시 운행 또는 통합 누출 대응을 시작하지 않는다.

## 1. 준비
저장소 루트에서 기존 ROS Jazzy 환경을 사용한다.
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to solvent
source install/setup.bash
```
Isaac Sim 5.1에서 `isaac_sim/scenes/ridgeback_m0609_navigation_v2.usda`를 열고
참조 에셋/물리/센서/차체 외곽 및 거치 상태를 확인한다. 기존 로봇을 그대로 참조한다.
시작 후보는 팀 문서의 MasterWait_A (13.25, 8.0) m, yaw 0 rad이며 기존 Z=0.026 m 유지.
실제 충돌·자세·여유가 맞지 않으면 이동 전에 수정하고 기록한다.
다른 Drive, SLAM, AMCL, Nav2, TM 및 teleop 발행자는 동시에 실행하지 않는다.
Isaac과 ROS의 ROS_DOMAIN_ID를 맞춘다. 움직이는 지게차/오염 없이 지도 생성한다.

## 2. SLAM 지도 생성
```bash
ros2 launch solvent warehouse_v2_navigation.launch.py mode:=mapping
```
별도 ROS 터미널에서 다음 확인:
```bash
ros2 topic hz /scan_corrected
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo map base_link
```
정상적인 /clock, /scan_corrected, odom 및 TF를 확인한다. RViz에서 기존 지도 대신 SLAM map을
관찰하며 안전한 수동 조작으로 전체 벽/통로/장애물을 스캔한다. 기존 drive 제한을 유지하고
한 번에 한 명령 발행자만 사용한다. Isaac Pause 또는 정지 수단을 확보한다.
창고 밖으로 나가지 말고 모든 필요한 통로를 관측한다. 정지한 뒤 별도 이름으로 저장:
```bash
mkdir -p maps/solvent_facility
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/solvent_facility/warehouse_v2_raw" --fmt png --ros-args -p use_sim_time:=true -p save_map_timeout:=30.0
```
기존 solvent_facility_v2.yaml/png는 12 x 7 m 시설용이므로 덮어쓰거나 확대하지 않는다.

## 3. World/map 좌표 정합
SLAM map은 자동으로 USD World 원점이 되지 않는다. RViz와 실제 씬에서 두 개 이상의 떨어진
고정 기준점(벽 모서리 등)을 대응시켜 +X/+Y 방향, 해상도 및 일관된 이동량을 확인한다.
축 방향이 다르거나 위치별 오차가 큰 경우 지도를 다시 생성/정합한다. 회전된 map origin을
임의로 적용하지 않는다. 축이 일치할 경우에만 delta_x = world_x - raw_map_x,
delta_y = world_y - raw_map_y 를 실측한다. 초기 로봇 좌표를 무조건 더하지 않는다.
아래 명령은 실제 측정된 이동량으로 이미지 복사 및 YAML origin 이동만 수행한다.
이미 존재하는 결과는 덮어쓰지 않는다.
```bash
python3 - <<'PY'
from pathlib import Path
import math
import shutil
import yaml
p = Path("maps/solvent_facility")
raw = p / "warehouse_v2_raw.yaml"
out = p / "warehouse_v2_lidar.yaml"
img = p / "warehouse_v2_lidar.png"
d = yaml.safe_load(raw.read_text())
with open("/dev/tty", "r") as terminal:
    print("Measured world_x - raw_map_x (m): ", end="", flush=True)
    dx = float(terminal.readline())
    print("Measured world_y - raw_map_y (m): ", end="", flush=True)
    dy = float(terminal.readline())
x, y, yaw = map(float, d["origin"])
assert all(map(math.isfinite, (dx, dy, x, y, yaw)))
assert abs(yaw) < 1e-6 and math.isclose(float(d["resolution"]), 0.05)
assert not out.exists() and not img.exists(), "Back up existing output first"
source = raw.parent / d["image"]
assert source.suffix.lower() == ".png"
shutil.copyfile(source, img)
d.update(image=img.name, origin=[x+dx, y+dy, 0.0])
out.write_text(yaml.safe_dump(d, sort_keys=False))
PY
```
결과: warehouse_v2_lidar.yaml/png. 지도 여유·전체 영역·LiDAR 중첩과 기준점 오차를 확인한다.
Launch는 50 mm 해상도, PNG 헤더 및 지도 범위만 검사하며 정합 정확도를 자동 증명하지 않는다.

## 4. Nav2 및 순찰
mapping launch와 수동 조작을 완전히 종료한 뒤 실행:
```bash
ros2 launch solvent warehouse_v2_navigation.launch.py mode:=navigation map_aligned:=true
```
map_aligned는 작업자의 정합 확인을 의미한다. RViz 2D Pose Estimate로 실제 현재 위치/방향을
설정한다. 초기 시작 위치와 현재 위치는 다를 수 있다. LiDAR/지도 중첩 및 AMCL/TF,
global/local costmap, footprint를 확인한다. 첫 목표는 충분히 여유 있는 가까운 지점으로 한다.
```bash
ros2 run solvent ridgeback_patrol --points src/solvent/config/patrol_points_warehouse_v2.yaml --limit 8
# 위는 preview only. 단독 시험에서 첫 경로 확인 후에만:
ros2 run solvent ridgeback_patrol --points src/solvent/config/patrol_points_warehouse_v2.yaml --limit 1 --execute
```
순찰 후보는 기존 탱크 중심과의 1.5 m 간격을 유지하여 북쪽 y=6.5, 남쪽 y=2.5로 설정,
N_4/S_4를 추가했다. 밸브 작업점이 아니라 관측 후보이므로 실제 안전 경로를 확인해야 한다.

## 5. 팀 연동 시 남은 사항 (이번 변경 범위 밖)
- 기존 leak_response_isaac.launch.py는 v1 지도/시작점 및 기존 팀 실행 경로를 유지한다.
- 이미 있는 valves_v2.yaml, facility_slots_v2.yaml, leak_detector_v2.yaml을 관련 담당자가
  실제 v2 통합 실행에 연결해야 한다. facility_slots_v2의 N_4/S_4 및 TM 계약은 별도 합의.
- WAREHOUSE_V2.md의 A/B 상부 밸브 정지점, 동쪽 통로, 공유 구역 예약 규칙을 검증해야 한다.
  본 패치는 공유 구역 통행 허가 또는 이동 제한 구현을 추가하지 않는다.
- 기존 home_configured=false를 유지한다. 자동 복귀 위치를 임의로 활성화하지 않는다.
- 실제 LiDAR 지도는 GPU에서 생성 후 검증하고 두 파일을 별도 커밋한다.
- ROS2 빌드, Isaac 씬 로딩, 지도 생성, 실제 주행은 원격 편집 환경에서 실행하지 않았다.
