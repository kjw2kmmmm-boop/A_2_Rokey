# 1차 통합 지게차 주행 (N_1 → A, Task Manager 지시)

Task Manager(TM)가 `/lift/step` 단계를 하나씩 보내고, Isaac의 지게차가 검증된 고정 경로로
실행한다. 장착 카메라는 노란 중심선 관측을 **기록만** 한다(주행 판단에 끼지 않음).

```
TM ──/lift/step──> isaac_bridge_node ──/isaac_bridge/command(JSON)──> Isaac(forklift_final_drive)
TM <──/lift/status, /facility/tank_state── isaac_bridge_node <──/isaac_bridge/observation── Isaac
                                                                    └─ /clock 발행(use_sim_time)
```

## 기준 에셋 (packages 브랜치, PR #15)
- 씬: `isaac_sim/scenes/forklift_navigation_review.usda` (창고 + ForkliftB + 카메라 3대)
- 지게차 모델은 NVIDIA 원격 USD라 **인터넷이 필요**하다.
- 좌표(`isaac_usd_world`): N_1 (3.1, 6.0), A (10.4, 6.0), 중앙 점선 y = 3.5
- 시험 좌표 파일: `src/solvent/config/facility_slots_team_trial.yaml`

## 단계 순서 (TM이 보냄)
| # | action | target | Isaac 동작 |
|---|---|---|---|
| 1 | drive | N_1 | N_1 앞으로 이동 |
| 2 | align_pickup | N_1 | IBC 위치 확인, 포크 정렬 높이 |
| 3 | insert_forks | N_1 | 팔레트에 포크 삽입(도킹) |
| 4 | lift | N_1 | 인양, 적재 상대위치 기억 |
| 5 | drive | A | 통로로 후진 → A 앞으로 이동 |
| 6 | align_dropoff | A | A 도킹 |
| 7 | lower | A | 하역, 착지 확인 |
| 8 | withdraw_forks | A | 통로로 후진, IBC 움직임 확인 |

4~5단계 중 적재 관측을 잃거나 A/B 배관이 접힘이 아니면 즉시 정지한다.
실패하면 TM은 HOLD로 가고 추가 지시를 하지 않는다.

## 실행

같은 `ROS_DOMAIN_ID`를 쓴다. 다른 PC면 같은 네트워크에 있어야 한다.

**터미널 1 — TM** (ROS Jazzy)
```bash
cd ~/cobot3_ws/A_2_Rokey && source install/setup.bash
ros2 run solvent task_manager --ros-args -p use_sim_time:=true \
  -p n1_delivery_trial:=true -p run_id:=team-n1
```

**터미널 2 — 브리지**
```bash
cd ~/cobot3_ws/A_2_Rokey && source install/setup.bash
python3 -m solvent.facility.isaac_bridge_node --ros-args \
  -p use_sim_time:=true -p n1_delivery_trial:=true
```

**Isaac Sim 5.1** (새 세션, 내장 ROS 2 브리지 사용)
1. `isaac_sim/scenes/forklift_navigation_review.usda`를 연다. A/B 배관 `PipePose`가 `Folded`인지 본다.
2. Play.
3. Script Editor:
```python
import sys
REPO = "/저장소/경로/A_2_Rokey"      # packages 브랜치를 체크아웃한 경로
sys.path[:0] = [REPO, REPO + "/src/solvent"]
from isaac_sim.scripts.forklift_final_drive import start
drive = start(REPO)
```
콘솔에 `카메라 기록: /tmp/forklift-camera-*.jsonl` 경로가 나온다.

**터미널 3 — 시작**
```bash
ros2 service call /task_manager/start std_srvs/srv/Trigger '{}'
ros2 topic echo /lift/status          # 지게차 상태
ros2 topic echo /task_manager/safety_status  # 안전 모드(CLEAR 유지가 정상)
```

**정지·종료**
- 비상: `ros2 service call /task_manager/emergency_stop std_srvs/srv/Trigger '{}'`
- Isaac: `drive.close()` 또는 타임라인 Stop. 다시 할 때는 씬을 다시 연다(저장하지 않는다).

## 결과 확인
- 성공: TM 로그에 `COMPLETED`, N_1 IBC가 A에 놓이고 포크가 빠짐.
- 실패하면 아래 세 가지를 모아 주면 바로 고친다.
  1. TM 로그의 마지막 단계와 실패 메시지(`[task=…] … 실패`)
  2. Isaac 콘솔 메시지와 `/tmp/team-n1-ros-*.jsonl`(주행 단계·자세 기록)
  3. 카메라 기록 `/tmp/forklift-camera-*.jsonl`
- 카메라 기록은 한 줄에 한 카메라 한 프레임이다. `line`이 null이면 선 미검출,
  `aligned`가 false면 선은 보이지만 보정값(`near_x`, `far_x` = 0.5)과 어긋난 것이다.
  통로 직진 구간(`drive:A`)에서 `upper_front` 또는 `rear`가 선을 보는지가 첫 확인 대상이다.

## 알려진 위험 (INTEGRATION.md)
- N_2 인출에서 IBC가 바닥에 남은 기록이 있다. N_1에서도 **3~5단계(삽입·인양·초반 후진)**를 먼저 본다.
- 기본 자세(rotateZ -90)에서 출발한다. 자세를 바꾸지 않는다(고정 경로가 이 자세를 전제로 한다).
- 무작위 시작 위치(±10 cm, ±3°) 시험은 수정 후 아직 돌리지 않았다. 인양 직전 정렬 확인·후진 재시도는 오프라인 흐름 시험으로만 확인했다.
- 포크가 팔레트에 닿는 거리(`DOCK_FORK_CONTACT_REMAINING_M` = 1.0 m)는 추정값이다.
- 카메라 노란선 기록은 로그 전용이며 현재 검출률이 0이다(점선 중심선과 실선이 함께 보여 한 줄 검출 조건에 맞지 않음). 주행 판단에 쓰지 않는다.

## 2026-12-13 주행 정밀도 수정 (1차 통합용)

수정 전 반복 시험 9회에서 하역이 매번 서쪽 약 10 cm, 8.5° 돌아간 채 놓였다(칸 안 0회).

| 원인 (측정) | 수정 (`isaac_sim/robot/forklift/forklift_cycle.py`) |
|---|---|
| 제자리 회전이 허용치 3°에서 멈춰 늘 2.9° 치우침 | 허용치 1°, 마지막 5°는 저속, 지나치면 같은 조향각으로 후진해 되돌림 |
| 도킹이 점 하나를 따라가 끝 방향을 맞추지 않음(+8.5°) | 분기 점선(x=3.1/10.4)을 따라가는 차로 도킹. 인양은 실제 IBC 중심선 기준. 포크 접촉 구간 전에 옆 2 cm·방향 1.5° 확인, 안 맞으면 후진 후 재시도(최대 3회), 실패 시 정지 |
| 회전 뒤 통로 중심선에서 0.39 m 남쪽으로 주행 | 주 통로 중심선(y=3.5) 따라가기, 최대 8°로 합류 |

제어 계산은 `isaac_sim/robot/forklift/forklift_lane.py`(순수 함수)에 있다.

결과(IsaacSim08, 기준 위치 3회): 3/3 완료, 모두 적재 칸 안, IBC 위치 오차 0.5~0.9 cm, 회전 -0.6~-0.8°, 도킹 재시도 0회. 시험 1회 시뮬 시간은 약 107 s → 119~126 s.

## 반복 시험

Isaac에서 팀 씬을 열 수 있는 상태(ROS 2 Bridge 활성, 코드 실행 포트 8226)에서 노트북 터미널로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
cd isaac_sim/scripts
python3 forklift_trial_runner.py --out /tmp/fd_runs --baseline 2 --randomized 8
```

- 회차마다 씬을 다시 열고 Play·연결·TM 시작까지 자동으로 한다. 회차 폴더에 카메라 이미지(`frames/`), 정답 자세(`meta.jsonl`), 지게차 단계 로그(`cycle.jsonl`), 결과(`summary.json`)가 남는다.
- `--turn-speed-far`: 회전 속도와 축 이동 관계를 재는 측정용 옵션(그 회차에만 적용).

오프라인 시험: `cd isaac_sim/scripts && python3 -m pytest tests/test_forklift_lane.py tests/test_forklift_dock_flow.py -q`
