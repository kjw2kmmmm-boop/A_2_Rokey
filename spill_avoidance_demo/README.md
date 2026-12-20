# ROKEY Final - CCTV 오염물 회피 적용/미적용 비교 데모

기준: kjw2kmmmm-boop/A_2_Rokey / Final, 조회 tree 5d668700a3dbccf276c093753e2ca2c6dd085184.
ROS 2 Jazzy, Isaac Sim 5.x. 테스트 코드만 저장소 루트의 spill_avoidance_demo/에 분리하였다. Final의 팀 소스/원본 YAML/RViz는 수정하지 않는다.
**Isaac 테스트 전용. 실제 로봇에서 실행하지 말 것.** 실제 하드웨어/다른 ROS 그래프와 ROS_DOMAIN_ID를 분리한다.

## 자동 실행: Play 한 번으로 테스트 (IsaacSim07 권장)

기존 Isaac Sim, Nav2, Drive, RViz 및 다른 108 도메인 시뮬레이션을
먼저 종료한다. 최초 clone 및 ROS 패키지 빌드는 기존 가이드를 참고한다.
이미 빌드했다면 다시 빌드할 필요가 없다.

```bash
cd ~/ROKEY_spill_demo
git pull --ff-only
python3 spill_avoidance_demo/run_play_test.py baseline
```

실행기는 Isaac Sim 5.1 설치 경로를 자동 탐색한다. 설치가 여러 개이거나
자동 탐색에 실패하면 다음처럼 한 번 경로를 지정할 수 있다.

```bash
python3 spill_avoidance_demo/run_play_test.py baseline --isaac /실제/isaac-sim.sh
```

Isaac 창고 씬이 자동으로 열리고 터미널에 `Scene ready. Press Play`가
표시되면 **Play 버튼만 누른다.** Script Editor, ROS 환경 source, 별도
Launch 또는 run_demo 실행, 2D Pose Estimate는 기본 초기 위치(1,6,0)에서
필요하지 않다. 초기 정합은 RViz에서 반드시 확인할 수 있어야 한다.

- Isaac과 ROS 프로세스의 ROS_DOMAIN_ID=108 및 rmw_fastrtps_cpp 자동 적용.
  ~/.ros/fastdds_whitelist.xml 이 있으면 양쪽 모두 사용한다.
- Isaac 5.1 내부 ROS 라이브러리와 외부 Jazzy ROS 환경을 분리한다.
- 기존 씬을 열고 청소기/대걸레 및 연결 관절을 비활성화, 팔을 팀의 HOME 자세로 설정한다.
- 기존 AMR ROS 그래프의 Context를 108로 설정하고 CCTV 및 유출 스크립트를 시작한다.
  자동 청소는 비활성화한다. 원본 USD를 저장하지 않는다.
- Play 후 /odom, /clock, /scan, /sim/leak_state, CCTV 4대 영상과
  odom→base_link TF를 90초 내 확인한다. 실패하거나 중복 발행/주행 노드가
  발견되면 Nav2를 실행하지 않는다. 가짜 정적 TF를 발행하지 않는다.
- 검증 통과 시 RViz/Nav2/기존 run_demo.py를 자동 실행하고, 주행 결과를
  터미널에 표시한다. 두 모드에서 동일하게 기존 Instant 기능으로 유출 위치에
  실제 렌더링되는 웅덩이를 즉시 생성한다(성장 시간 차이를 제거하는 비교 조건).
  최초 경로와 오염물 통과/우회 판정은 기존 로직을 유지한다.
- PASS/FAIL 이후 RViz는 열려 있으므로 캡처한다. Stop/Pause 또는 Ctrl+C
  하면 이번 시험의 모든 프로세스를 종료한다. 새 시험은 새 실행기로 시작한다.

회피 적용 시험은 기존 실행기를 완전히 종료한 다음 다음 명령으로 진행한다.

```bash
python3 spill_avoidance_demo/run_play_test.py avoidance
```

두 시험 모두 동일한 깨끗한 씬과 위치로 새로 실행한다.
로그는 `log/spill_play_날짜_시간/`의 preflight.log, navigation.log,
demo.log로 각각 저장된다. Isaac의 ROS 그래프가 실제로 데이터를 전송하지
않는 경우에는 preflight.log에 누락된 토픽과 TF가 표시된다.
Isaac/ROS 실제 연동은 현장 검증이 필요하다. 아래 기존 수동 실행 방법은
독립 문제 분석이 필요할 때 사용할 수 있다.

## Local Costmap 등록 오류 수정 (실제 시험 로그 기반)

실제 시험에서 CCTV 검출, 유출 안정화, Global 등록은 성공했지만
`COSTMAP CHECK: global=True, local=False, visible=49`가 반복되어 재계획
이전에 중단됐다. Nav2 Jazzy ObstacleLayer는 관측 원점이 Costmap 범위
밖이면 그 관측을 건너뛴다. 기존 가상 점군의 header.frame_id=map과
비어 있는 sensor_frame 설정은 (map 원점이 로봇 주변 6 m rolling
window 밖으로 나갈 때) Local 장애물 등록을 막을 수 있다.

- CCTV 검출 및 경로 안전성 판단은 이전과 같이 map 좌표를 사용한다.
- 매 발행 시 실제 최신 공통 TF로 점군을 base_link 좌표로 변환하고,
  그 TF의 동일한 타임스탬프를 PointCloud2에 사용한다. 위치나 크기를 줄이지 않는다.
- 두 ObstacleLayer의 sensor_frame을 명시적으로 base_link로 설정한다.
  이 원점은 로봇 중심이므로 rolling window 내부에 있게 된다.
- local spill layer만 combination_method=1 (Max)을 사용하여 미확인
  셀에도 검출된 lethal 장애물을 표시한다. marking=true, clearing=false,
  footprint_clearing_enabled=false를 유지하며 다른 레이어는 변경하지 않는다.
  Global의 기존 unknown 영역 보호 및 플래너의 unknown 통과 금지는 그대로다.
- TF가 오래됐거나 점군을 발행할 수 없으면 경고하고 주행을 진행하지
  않는다. 두 Costmap의 실제 lethal 등록 검사는 생략하지 않는다.
- 시작 시 실제 sensor_frame/combination_method 파라미터를 확인한다.
  `CLOUD MARKING: frame=base_link`, `COSTMAP CHECK`에서 양쪽 샘플별
  비용값 분포(254=lethal, 255=unknown)를 기록한다.
- 오프라인 회귀 검증: 지도 원점이 rolling window 밖이고 오염 영역은
  내부인 사례, 회전·이동 포함한 map↔base_link 점군 왕복 변환, 기존
  기본 설정 및 baseline 모드 유지. 실제 Isaac Sim 재시험이 필요하다.

## 회피 테스트 재계획 개선

- 유출 크기(기본 1.0 m), 검출 영역의 0.10 m 패딩, 보수적 차체
  반경(0.68 m + 격자 여유 0.025 m), 기존 Nav2 footprint 및 inflation은 유지한다.
- 먼저 동일 목적지 Global Planner 경로를 검증한다. 실패하거나 검출된
  영역을 너무 가까이 지나면 오염 영역 외곽에서 네 가지 우회 후보
  (양쪽 통로, 각각 추가 여유 0.20/0.40 m)를 생성한다.
  각 후보는 두 경유점을 포함하되, 실제 주행 경로는 Nav2가 구간별로
  계산한 연속된 경로만 사용한다. 검출 영역과 보수적 차체 간섭,
  Global Costmap의 lethal/inscribed/unknown 셀을 검사하고 승인된 경로만 실행한다.
  기존 지도에서 N_3 유출 주변의 아래쪽 통로에 후보가 존재하는 것을
  오프라인 확인했다(실제 주행은 별도 검증 필요).
- Local Costmap은 6 m 이동형 영역이므로 정지 위치에서 오염물이 범위
  밖일 수 있다. Global 등록을 먼저 확인하고 Local에 보이는 부분은
  즉시 확인하며, 이동 중 Local에 들어오는 시점에 재확인한다.
  최종 PASS에는 Local 등록 확인과 원래 목적지 도착이 모두 필요하다.
- CCTV에서 한 번 확인된 같은 시험의 오염 영역은 일시 가림에도 유지한다.
  Isaac 유출 상태는 계속 수신되고 유출 성장 종료가 확인되어야 한다.
  오래된 유출 상태, 오염 영역 침범, 검증되지 않은 경로는 실패 처리한다.
- FollowPath가 종료 상태로 실패하면 정지를 확인하고 우회 후보를 우선한
  재계획을 한 번만 추가 시도한다. 안전 검사 실패 시에는 재시도하지 않는다.
- `SPILL CHECK`, `SPILL STABLE`, `COSTMAP CHECK`, `REPLAN REJECTED`,
  `REPLAN ACCEPTED`, `DETOUR` 로그로 실패 단계를 구분할 수 있다.

자동 실행 방식은 동일하다:
```bash
cd ~/ROKEY_spill_demo
git pull --ff-only
python3 spill_avoidance_demo/run_play_test.py avoidance
```
씬이 준비되면 Play를 누른다. 기존 시험은 먼저 종료한다.

## 비교 시험 (동일한 조건으로 2회 실행)

| 항목 | 미적용 (baseline) | 적용 (avoidance, 기본값) |
|---|---|---|
| 출발/목적지, 속도, 유출 탱크/크기/시점 | 동일 | 동일 |
| 실제 Isaac 유출 및 CCTV 검출 | 사용 | 사용 |
| RViz 붉은 CCTV 검출 영역 | 표시 | 표시 |
| 기존 LiDAR 장애물/정적 지도/팽창 레이어 | 유지 | 유지 |
| CCTV 오염물 장애물 레이어/가상 PointCloud2 | 미등록/미발행 | Global·Local 등록 |
| 검출 후 주행 | 최초 FollowPath 유지 | 정지 → 재계획 → 우회 |
| PASS 기준 | 실시간 CCTV 검출 범위에 map 추정 로봇 중심 진입 + 목적지 도착 | 기존 회피 검증 PASS |

baseline은 실제 로봇용 설정이 아니며 오염물 전용 장애물 등록 및
오염물로 인한 정지/재계획만 제외한 시뮬레이션 대조군이다.
일반적인 장애물 회피와 액션 실패/타임아웃/취소/odom stale 검사는
유지한다. LiDAR가 유출 영역을 장애물로 직접 인식하면 기존 Nav2도
회피하거나 실패할 수 있다. 이 경우 억지로 통과시키지 않는다.

## 회피 적용 데모 순서

1. 준비 위치 (3.1, 4.5, 0 rad)까지 기존 Nav2로 이동. 깨끗한 바닥에서 경로 계산.
2. 목적지 (8.2, 4.5, 0 rad)로 이동. 최초 경로는 노란색으로 보존.
3. N_3 탱크 앞 (6.5, 4.30) 2.9 m 이내에서 기존 /leak_scenario/inject 를 호출하여 실제 Isaac 유출을 발생시킨다.
4. CCTV가 /leak_detector/spill 로 확인한 좌표만 가상 PointCloud2(빨간색)로 변환하고, Global/Local Costmap 양쪽의 독립 spill_demo_layer에 표시한다.
5. CCTV 확인 또는 유출 위치에서 1.9m 이내로 접근했을 때 기존 FollowPath를 취소한다. 유출 진행 중이면 정지 상태에서 안정화 및 CCTV 범위 확정을 기다린다.
6. 두 Costmap에서 치명 장애물(254) 반영 및 최초 경로와 오염 영역 간 충돌 여부를 확인한다. ComputePathToPose로 동일한 목적지까지 새 경로를 계산한다. 셀 여유를 포함한 보수적 차체 반경 검사에 통과할 때만 새 경로를 실행한다.
7. 도착 검증 후 경로와 장애물이 RViz에 계속 남는다. 정지 상태에서 화면을 캡처한다.

자동 재계획은 BT recovery에 맡기지 않고, ComputePathToPose + FollowPath 액션을 명시적으로 분리해 시연한다. 최초 경로/변경 경로를 비교하기 위함이다. 오염물이 CCTV에 확인되지 않거나 새 경로가 없으면 FAIL/STOP하고 성공으로 치지 않는다. 오염 탐지 실패를 GPS/Isaac 유출 실제 좌표로 대체하지 않는다. 예상 좌표는 누출 서비스 요청 타이밍과 지연 보호에만 쓴다.

오염물이 자라면서 여러 CCTV 메시지를 받으면 event_id별 외곽을 합집합으로 유지한다. 임시 데모이므로 자동 해제/전체 costmap 초기화는 하지 않는다. 경로가 변경된 후 위험 범위가 경로를 침범하면 정지하며, 안전 검사 실패는 재시도하지 않는다. 이 테스트는 하드웨어 안전 인증 시스템이 아니다.

## 사전 준비

- Final 브랜치를 빌드하고 Isaac에서 해당 창고 씬, Ridgeback/M0609, ROS 2 브리지(/clock, /odom, /tf, /scan, CCTV 영상 및 주행 명령 수신)를 실행 중이어야 한다.
- Isaac 쪽에서 기존 leak_scenario.py 를 실행해야 한다: 창고+로봇 씬을 열고 Script Editor에서 `isaac_sim/scripts/leak_scenario.py` Run 후 Play. 이미 활성화되어 있으면 중복 실행하지 않는다.
- 기존 주행 구동기/센서 브리지는 Final 브랜치의 dummy joint 방식이다. 물리 4륜 별도 브랜치용 구동기에 대해서는 이 launch를 그대로 사용해서는 안 된다.
- 팀의 기존 `start_all.py`, `leak_response_isaac.launch.py`, Task Manager, 기존 Nav2/drive/vision/valve/cleaning 실행은 먼저 중지한다. 중복 노드 및 주행 명령을 금지한다.
- 오염물이 없는 초기 씬에서 시작하며 팔을 접은 정지 상태로 두고 지게차를 구동하지 않는다.
- ROS_DOMAIN_ID, DDS 설정은 Isaac과 ROS 측이 일치해야 한다. 다른 로봇과 분리된 시뮬레이션 도메인인지 확인한다.
- RViz에서 AMCL 위치와 실제 Isaac 로봇 위치, 스캔/맵 정합 확인. 기본 초기 위치 1.0, 6.0, yaw 0은 Final 원래 launch와 동일하지만, **실제 현재 map pose가 다르면 명령에서 초기 위치를 수정해야 한다.** 이 테스트는 초기 위치에 odom을 더하지 않는다.

## 실행

이 브랜치는 Final 기반의 독립 데모 브랜치이며 ZIP을 별도로 풀 필요가 없다. 기존 작업 디렉터리를 덮어쓰지 않도록 새 폴더에 복제한다.

```bash
git clone --branch '김창균_packages' --single-branch https://github.com/kjw2kmmmm-boop/A_2_Rokey.git "$HOME/ROKEY_spill_demo"
cd "$HOME/ROKEY_spill_demo"
source /opt/ros/jazzy/setup.bash
# 처음 빌드하거나 의존성이 변경된 경우 (필요 시 rosdep으로 누락 의존성 확인)
colcon build --symlink-install --packages-select solvent_interfaces solvent
source install/setup.bash
```

이미 이 브랜치를 별도 체크아웃했다면 저장소 루트에서 `git pull --ff-only` 후 위 빌드 명령을 실행한다. 다른 브랜치에서 만든 install을 재사용하지 않는다.

아래 REPO는 실제 복제한 경로에 맞춘다.
```bash
source /opt/ros/jazzy/setup.bash
export REPO="$HOME/ROKEY_spill_demo"
source "$REPO/install/setup.bash"
export DEMO="$REPO/spill_avoidance_demo"
```

터미널 1: 주행 시스템과 RViz만 실행
```bash
ros2 launch "$DEMO/spill_demo.launch.py" repo_dir:="$REPO" \
  initial_x:=1.0 initial_y:=6.0 initial_yaw:=0.0 speed:=0.15
```
- 별도 임시 Nav2 YAML과 RViz 설정을 생성한다.
- 기존 scan adapter, drive, Nav2, master_status, leak_detector, leak_scenario와 RViz만 실행.
- 전체 프로젝트와 동시 실행하지 않는다.
- RViz에서 지도, 로봇 위치, 라이다가 맞는지 먼저 확인한다.
- CCTV 로그가 정상 배경을 학습하고 모니터링을 시작할 때까지 기다린다.
- `ros2 topic echo /sim/leak_state --once` 에서 active:false 확인.

터미널 2: 위 환경 setup 명령을 반복 실행하고 이동 데모 시작
```bash
python3 "$DEMO/run_demo.py" --repo "$REPO" --execute
```
기본값이 맵 또는 실제 로봇 위치에 맞지 않으면 다음처럼 조정한다 (각 yaw 단위 rad).
```bash
python3 "$DEMO/run_demo.py" --repo "$REPO" --execute \
  --start 3.1 4.5 0.0 --goal 8.2 4.5 0.0 \
  --tank N_3 --diameter 1.0 \
  --trigger-distance 2.9 --guard-distance 1.9
```
기본 start/goal은 Final의 북쪽 순찰 라인에 맞춰 선정한 시연 후보 좌표이며 실제 지도에서 주행 가능성을 테스트해야 한다. 최초 경로에서 예상 유출 위치를 지나지 않으면 조건 변경 후 다시 실행한다. 시작 준비 이동은 실제 AMR이 시작점에 도달할 때까지 수행된다. 느린 시뮬레이션에서는 --motion-timeout, --detect-timeout을 늘린다.

## 적용 전후 비교 실행 및 촬영

브랜치에서 실행 시 압축 해제 대신 다음 경로를 사용한다.
```bash
cd ~/ROKEY_spill_demo
git switch 김창균_packages
git pull --ff-only
source /opt/ros/jazzy/setup.bash
export REPO="$PWD"
source "$REPO/install/setup.bash"
export DEMO="$REPO/spill_avoidance_demo"
```
각 터미널에서 위 환경 설정을 반복한다. 이번 비교 기능은 독립 Python/
Launch 파일만 수정했으므로 이미 최신 ROS 패키지를 빌드했다면 재빌드는
필요 없다.

### A. 미적용 (baseline)

터미널 1:
```bash
ros2 launch "$DEMO/spill_demo.launch.py" repo_dir:="$REPO" mode:=baseline \
  initial_x:=1.0 initial_y:=6.0 initial_yaw:=0.0 speed:=0.15
```
터미널 2 (정합, 정지, 정상 CCTV 배경 확인 후):
```bash
python3 "$DEMO/run_demo.py" --repo "$REPO" --mode baseline --execute
```

실제 유출 시 CCTV 검출 영역은 빨간색, 기존 경로는 노란색, 실제 map
추정 궤적은 하늘색으로 표시된다. 가상 장애물이나 초록색 우회 경로는
표시되지 않는다. 검출 후 경로를 취소하지 않고 최초 FollowPath를 유지한다.
주행 중 살아 있는 CCTV 검출 영역에 추정 AMR 중심이 들어갈 때
BASELINE CROSSING 로그가 출력된다. 목적지 도착까지 확인했을 때만
PASS BASELINE이 출력된다. 검출 전에 지나가거나 오염물을 지나지 않은
경우 완료 로그가 아니라 FAIL/STOP이 발생한다. 이는 로봇 중심의 map
추정치와 CCTV 검출 외곽 기준이며 실제 타이어 접촉을 검증한 것은 아니다.

### B. 적용 (avoidance)

A를 종료하고 아래 '종료 / 재시험' 절차로 오염물을 완전히 제거한 뒤
Isaac을 같은 최초 위치로 재설정한다. 두 터미널을 새로 실행한다.

터미널 1:
```bash
ros2 launch "$DEMO/spill_demo.launch.py" repo_dir:="$REPO" mode:=avoidance \
  initial_x:=1.0 initial_y:=6.0 initial_yaw:=0.0 speed:=0.15
```
터미널 2:
```bash
python3 "$DEMO/run_demo.py" --repo "$REPO" --mode avoidance --execute
```

Launch와 run_demo.py에서 같은 mode를 지정한다. 실행 전 양쪽 Costmap의
plugins 파라미터를 읽어 모드 불일치 시 주행하지 않는다. 모드를
생략하면 기존과 동일한 avoidance가 적용된다. 확인 명령:
```bash
ros2 param get /global_costmap/global_costmap plugins
ros2 param get /local_costmap/local_costmap plugins
```
baseline에는 spill_demo_layer가 없고 avoidance에는 있어야 한다.

촬영 권장: 동일한 TopDownOrtho 시점, 줌, 지도 표시 및 출발/목표 위치를
사용한다. A에서 CCTV 검출 및 최초 경로 유지, 오염물 통과, 최종 도착을
촬영한다. B에서 CCTV 검출 및 Costmap 장애물 등록, 초록색 우회 경로
생성, 최종 도착을 촬영한다. 두 시험에서 출발점/목적점/탱크/유출 크기/
trigger-distance/속도를 동일하게 맞춘다. 유출 성장 및 CCTV 지연은
매 시험 달라질 수 있으므로 실제 검출 및 도착 로그를 함께 확인한다.

## RViz 화면

| 표시 | 토픽 |
|---|---|
| 노란색 BEFORE (유출 전 전체 경로) | /spill_demo/before |
| 초록색 AFTER (우회 경로) | /spill_demo/after |
| 하늘색 ACTUAL (시연 구간 실제 map 위치 추적) | /spill_demo/actual |
| 붉은 영역 (CCTV 검출), 회피 모드에서만 안전 여유 | /spill_demo/markers |
| 가상 장애물 점구름 (avoidance만) | /spill_demo/obstacle_cloud |
| Global Costmap | /global_costmap/costmap |
| Local Costmap | /local_costmap/costmap |
| DWB local plan | /local_plan |

확인 명령:
```bash
ros2 topic echo /leak_detector/spill --once
ros2 topic info /spill_demo/obstacle_cloud
ros2 topic info /global_costmap/costmap_raw
ros2 topic info /local_costmap/costmap_raw
```
RViz에서 TopDownOrtho/Z축 상단 시점으로 보고, Global Costmap과 Local Costmap을 필요에 따라 토글한다. BEFORE와 AFTER를 동시에 켜면 같은 목적지로 우회한 것을 보여줄 수 있다. 기존 /plan은 새로 계산된 최근 Nav2 경로이며 저장된 경로와 겹칠 수 있어 화면 정리 시 끈다.

## 종료 / 재시험

1. PASS 또는 FAIL/STOP 로그 및 정지를 확인한다. 취소 실패 등 정지가 확인되지 않으면 즉시 Isaac을 Pause한다.
2. 터미널 2에서 Ctrl+C. 오염물 가상 장애물은 데모용 Costmap에 남을 수 있으므로 새 주행을 시작하지 않는다.
3. 실제 오염물 제거가 필요하면 주행이 완전히 정지하고 터미널 1이 살아 있는 상태에서 기존 시뮬레이션 서비스 사용:
```bash
ros2 service call /leak_scenario/clear std_srvs/srv/Trigger '{}'
```
4. 터미널 1 Ctrl+C로 모든 테스트 Nav2/감지 노드와 RViz를 종료한다. 깨끗한 초기 씬/위치에서 다시 시작한다. 팀 원본의 지도나 USD 씬에 저장하지 않는다.

## 검증 / 제한

- Python 구문 컴파일, 오프라인 기하·비교 설정·자동 실행기 테스트 19건 통과.
- 실제 Final YAML 및 RViz 설정을 읽어 두 costmap에 spill_demo_layer를 추가하고 RViz 디스플레이가 9→14개로 생성됨을 확인했다.
- ROS Jazzy 런타임, Isaac Sim, 실제 지도 주행 테스트는 이 작성 환경에 없어 아직 수행하지 못했다. action/QoS/장애물 송수신/유출 성장 시간/좌표 정합은 현장 시험이 필요하다.
- 기존 AMCL/NAV/drive/vision을 재사용하고 팀의 GitHub 파일은 변경하지 않았다.
- 0.10m 가상 장애물 여유, 0.15m/s 속도, 1.9m 가드 거리는 시뮬레이션 초기 튜닝값이며 실제 환경 안전거리 보증값이 아니다.
- Costmap 반영 확인은 global의 각 오염 영역 내부 샘플 및 local에서 확인 가능한 내부 샘플의 lethal 값 검사이다. 경로는 별도로 전체 구간과 패딩한 검출 영역 사이의 보수적인 원형 차체 간섭 검사를 수행한다.
- NavFn과 DWB를 그대로 쓰며 계획 실패, 시야 가림, 위치 오차, 감지 지연으로 데모 실패 가능성이 있다. 실패 시 허용치 완화나 오염 장애물 해제 대신 먼저 원인을 확인한다.
