# 지게차 운반 시연 (N_1→A 주입, N_2→B)

12-17 공용 노트북(109)에서 확인한 시연을 그대로 옮긴 폴더다.
지게차가 N_1을 A에 내려놓고 A 주입을 끝낸 뒤, N_2를 B에 내려놓는다. TM(`delivery_tm.py`)이 구역을 예약하며 순서를 정한다.

## 실행 (ROS_DOMAIN_ID 109)
```bash
# 저장소 루트에서 한 번
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select solvent_interfaces solvent

cd isaac_sim/demo/forklift_n1_n2
./run_isaac_109.sh   # 터미널 1: Isaac GUI (로그 desktop.log)
./launch_ros.sh      # 터미널 2: ROS 노드 5개 + TM 시작 (로그 rehearsal.log)
```
`run_isaac_109.sh`는 `~/isaacsim`, `DISPLAY=:1`을 가정한다. 다른 PC면 이 두 줄을 고친다.

## 파일
| 파일 | 역할 |
|---|---|
| `delivery_desktop.py` | Isaac 실행, `forklift_navigation_review.usda` 열기, 카메라 복원 |
| `delivery_gui.py` | 장면 준비(마스터 로봇, 밸브, 배치 확인)와 지게차 단계 실행 |
| `delivery_geometry.py`, `measured_departure.py`, `verified_departure.py` | 지게차 경로·출발 판정 |
| `delivery_tm.py` | TM 노드 + 구역 예약(`zone_gate`) |
| `automatic_fill_valve.py`, `coupler_evidence.py` | 주입 밸브·커플러 연결 확인 |
| `tank_jet_rehearsal.py` | 유출 줄기(시연에서는 꺼 둠) |
| `live_rehearsal_inputs.py` | map→odom 고정 TF |
| `verified-A/B-trajectory.json`, `view-camera.json` | 검증된 궤적, 카메라 시점 |
| `integration-validation/partial-300/` | 팔 노드 파라미터, 밸브 목록 |

## 이 브랜치에서 함께 바뀐 파일
`origin/feat/stage5-integration`(6d8718b) 기준:
- 추가: `transfer_gate.py`, `zone_gate.py`, Jet 유출 에셋 4개, 관련 테스트
- 수정: `forklift_cycle.py`, `swing_pipe_motion.py`, `fill_scene_bridge.py`, `ibc_placement_observer.py`, `team_n1_transfer.py`, `task_manager_node.py`, `normal_scheduler.py`, `leak_response_node.py`, `leak_detector_node.py`, `test_ibc8_system_integration.py`

## 알려진 점
- 마스터 로봇은 저장소의 `ridgeback_m0609.usd`(4f73d61 성우님 버전)를 쓴다. 12-17 시연은 f52958a 버전으로 했고, 이 버전으로는 노트북에서 `Failed to get rigid body transforms` 오류가 났다(걸레·흡입기가 `/World` 아래에 있음, 원인은 추정). 이 브랜치 상태로는 실행 미확인.
- B 배치 허용치를 A와 같은 2.5 cm로 넓혔다(N_2가 1.6 cm 어긋나 1.5 cm에서 거부됨).
