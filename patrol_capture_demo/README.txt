ROKEY 협동3 - SLAM / Navigation PPT 촬영 전용 테스트
====================================================
브랜치: 김창균_packages (Final 기반)
환경: Ubuntu 24.04 / ROS 2 Jazzy / Isaac Sim 5.x
대상: 모의 환경 전용. 실제 로봇에서는 실행하지 말 것.

0-A. 물리 4륜 AMR 순찰 실험 (r7r5 공통 속도 보정)
----------------------------------------------------
  cd ~/ROKEY_spill_demo
  git switch 김창균_packages
  git pull --ff-only
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install --packages-select solvent_interfaces solvent
  source install/setup.bash
  python3 patrol_capture_demo/test_fourwheel.py
  python3 patrol_capture_demo/run_play_test.py navigation --view patrol --four-wheel

4륜 모드는 기존 Domain 108 대신 Domain 93 사용. 실행 전 5초 DDS
검색으로 다른 노드가 발견되면 차단한다. 필요 시 --domain-id 94 사용.
별도 terminal에서 ROS2 확인 시 export ROS_DOMAIN_ID=93 적용.
Collision Monitor 출력 /patrol_fourwheel/cmd_vel만 물리 구동에 연결;
/clock, /odom, /scan, /map 단일 publisher와 시간 역행 여부 검사.
Isaac Scene ready 후 Play. 15초 이상 시뮬레이션 정착/정지 및 하중/IMU
검사 후 센서/TF -> Nav2 readiness -> 원래 6지점 자동 순찰 순서.
기존 dummy 조인트와 ROS ridgeback_drive를 사용하지 않는다. 전방향 이동
대신 skid-steer, 전후진 0.05 m/s 및 회전 0.04 rad/s 제한, 좌우 대칭
gyro 제어, 0.003 m/s 공통 전진 보정(제자리 회전 근처만), S-curve 형태
가감속, 1.452 rad/s 바퀴 제한. 정지/통신 0.5s timeout 즉시 0 명령.
구동에는 native IMU 각속도 및 /cmd_vel만 사용; 중심 보정에 GT 미사용.
기존 장면 Compute Odometry/TF는 Nav2 통합 시험을 위해 유지한다.
순찰 목적에 맞게 AMCL differential model, vy=0, timeout 600초/action (Spin 자체 시뮬레이션 180초)
로 제한 조정. 기존 목표 좌표, 지도, costmap, 도착 조건은 동일하다.
AMR 단독: 팔/그리퍼/D455 및 청소 도구 비활성화, 기존 LiDAR 유지.
물리층은 r7r5 4륜 및 서스펜션, 보정 CoM, 마찰 0.1375, 120Hz PGS.
창고 바닥에 동일 물리 재질 적용; 별도 실험용 평면은 넣지 않는다.
일반 실행 슬램/더미와 spill 모드는 변경하지 않음. 수동 launch만
four_wheel:=true로 실행하면 물리 씬/구동기가 준비되지 않으므로
반드시 위 자동 실행 명령 사용. 다른 /cmd_vel 발행 실험 종료.
log/patrol_play_*/isaac.log의 FOURWHEEL cmd/target/encoder/imu_wz 및
domain.log, preflight.log, ready.log, navigation.log, patrol.log를 수집.
순찰 성공은 6/6 실제 목표 판정 및 무중단 시에만 인정한다.
이전 단독 테스트는 100mm 중심 이탈 guard에서 좌/우 회전 중단되었으며,
이 모델은 통합 검증 후보일 뿐 90도 제자리 회전 합격 모델이 아니다.
새 창고 6점 실주행/Isaac ROS 통합은 GPU PC에서 검증해야 한다.

0. 빠른 실행 — Isaac Play 자동 테스트 (권장)
------------------------------------------------
기존 spill_avoidance_demo 와 같은 실행 방식이다. 다른 Isaac Sim/ROS
테스트를 종료한 후 2절의 Git 갱신 및 빌드를 먼저 한 번 수행한다.

  cd ~/ROKEY_spill_demo
  python3 patrol_capture_demo/run_play_test.py navigation --view patrol

Isaac Sim이 자동으로 열리고 ridgeback_m0609_navigation.usda 씬을
로드한다. 터미널에 Scene ready 메시지가 나타나면 Isaac의 Play만
누른다. 청소 도구 및 연결 조인트 비활성화, 팔 홈 자세, ROS Bridge,
DDS 환경(Domain 108 / Fast DDS / 기존 whitelist 자동 적용), /clock을
자동 준비한다. 원본 USD는 저장하지 않는다. CCTV, 누출 시나리오,
청소 제어는 순찰 모드에서 시작하지 않는다.

Play 이후 순서:
  센서(/scan, /odom, /clock) 및 odom -> base_link TF 검사
  -> 기존 Nav2 / AMCL / RViz 시작
  -> map TF, 보정 스캔, 두 costmap, lifecycle 및 action 준비 검사
  -> 기존 6지점 순찰 자동 실행 (별도 터미널 명령 불필요).
초기 위치는 저장 지도 설정 (1.0, 6.0, 0 rad) 기준이며 TF 위치가
해당 설정 근처인지 확인한다. 이는 위치 추정 정확도의 실측 검증은
아니다. 실제 씬 시작 위치를 바꾸지 말고, 지도/스캔 정합을 확인한다.
준비 검사 실패 시 자동 목표를 보내지 않는다. RViz가 열려 있다면
상태를 확인하고 종료 후 다시 실행한다.

촬영 목적에 따라 아래 중 하나를 실행한다 (동시에 실행 금지):
  python3 patrol_capture_demo/run_play_test.py navigation --view amcl
  python3 patrol_capture_demo/run_play_test.py navigation --view planner
  python3 patrol_capture_demo/run_play_test.py navigation --view costmap
  python3 patrol_capture_demo/run_play_test.py navigation --view patrol
  python3 patrol_capture_demo/run_play_test.py slam --view slam

SLAM은 Play 후 SLAM Toolbox, Nav2, RViz를 자동 시작한다. 단, 새 지도
원점은 저장 지도와 다를 수 있으므로 기존 6지점 목표는 자동 발행하지
않는다. 준비 완료 후 RViz Nav2 Goal을 확인된 free-space에 지정한다.

--isaac /absolute/path/to/isaac-sim.sh 로 Isaac 설치 위치 지정 가능.
순찰 완료 또는 일부 스킵 시 RViz가 유지된다. 비정상 종료 시에는
자동 주행 스택을 종료한다. 완료 화면 촬영 후 Isaac Pause/Stop 또는
실행 터미널 Ctrl+C로 모두 종료한다. 재시험은 실행 명령부터 반복한다.
로그: log/patrol_play_YYYYMMDD_HHMMSS/
  preflight.log  : 센서 및 odom TF 검사
  navigation.log : Nav2/SLAM/RViz 및 임시 RViz 프리셋 경로
  ready.log      : Nav2 활성/scan/costmap/map TF 준비 검사
  patrol.log     : 순찰 성공/스킵/실패 (navigation 모드)
4~8절은 수동 실행 및 상세 촬영 방법으로, 자동 실행과 병행하지 않는다.

1. 변경 목적
-------------
기존 6지점 순찰 코드 (ridgeback_patrol)를 그대로 실행하면서 실제 RViz
화면을 발표 자료로 촬영한다. 5개의 RViz 프리셋(slam, amcl, planner,
costmap, patrol)을 제공한다. 기존 오염물 회피 테스트의 구동 방식은 유지하고 공통 준비 스크립트에
순찰 전용 프로필만 추가했다. 원본 Nav2 YAML, SLAM Toolbox YAML, 순찰 목표 YAML, navigation_client.py,
Drive 및 Scan Adapter 코드는 변경하지 않았다.

patrol_manager.py에는 --capture-status 옵션으로 사용할 수 있는 관측용
상태 발행만 추가했다. 기존 성공 기준(위치 오차 <= 0.35 m, yaw 오차
<= 15 deg), 복구, 정지 확인, 실패 시 재시도 및 순찰 알고리즘은 변경하지
않았다. 시각화 노드는 로봇 명령을 발행하지 않는다.

2. GitHub 받기 / 빌드
--------------------
이미 이전에 ~/ROKEY_spill_demo 로 다운로드한 경우:
  cd ~/ROKEY_spill_demo
  git status --short --branch
  git switch 김창균_packages
  git pull --ff-only

로컬 변경 또는 분기된 커밋 때문에 pull이 거절되면 강제 reset하지 말고
먼저 별도 백업 또는 새 클론을 사용한다.

처음 다운로드하면:
  git clone --branch 김창균_packages --single-branch https://github.com/kjw2kmmmm-boop/A_2_Rokey.git ~/ROKEY_spill_demo
  cd ~/ROKEY_spill_demo

  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install --packages-select solvent_interfaces solvent
  source install/setup.bash

반드시 업데이트 이후 다시 빌드한다. 기존 install 만 사용하면 새
--capture-status 옵션이 인식되지 않을 수 있다.

3. Isaac Sim 사전 준비 (수동 실행 시)
----------------------
- 창고 및 Ridgeback M0609 로봇 씬, 기존 ROS 브리지, LiDAR, Odometry,
  /clock, /tf를 활성화하고 Play한다. ROS_DOMAIN_ID / DDS 설정을 맞춘다.
- AMR이 Initial Pose에 있는지 확인하고 팔을 접은 상태에서 시작한다.
- 기존 start_all, leak_response, spill_avoidance_demo, Nav2, Drive,
  Scan Adapter 등의 중복 실행을 종료한다. 특히 주행 제어 중복 금지.
- 지게차/오염물/밸브/청소 및 Task Manager는 이번 촬영에 필요 없다.
- 촬영 Launch는 Final 의 기존 dummy joint 구동기를 사용한다.
  별도 물리 4륜 브랜치 환경과 그대로 혼용하면 안 된다.
- 기본 초기 위치 (1.0, 6.0, 0 rad)는 Final의 초기 설정이다.
  Isaac에서 로봇 실제 시작 위치(map)가 다른 경우 launch의 initial_x,
  initial_y, initial_yaw를 현재 위치로 수정한다. 위치를 확인할 수 없다면
  RViz의 2D Pose Estimate로 정합한 후 진행한다.
- 지도/스캔 정합, TF 및 행동 서버 활성화를 확인하기 전 이동하지 않는다.

각 새 터미널에서 공통 환경:
  cd ~/ROKEY_spill_demo
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  export REPO="$PWD"
  export CAP="$REPO/patrol_capture_demo"

필요 시 상태 점검 (별도 터미널):
  ros2 topic hz /scan_corrected
  ros2 topic hz /odom
  ros2 run tf2_ros tf2_echo map base_link
  ros2 action list
  ros2 lifecycle get /controller_server
  ros2 lifecycle get /planner_server

4. Mode A: 저장 지도 + AMCL + 6지점 순찰
-----------------------------------------
터미널 1 (RViz 및 Navigation):
  ros2 launch "$CAP/patrol_capture.launch.py" repo_dir:="$REPO" mode:=navigation view:=patrol initial_x:=1.0 initial_y:=6.0 initial_yaw:=0.0 speed:=0.15

view 는 amcl / planner / costmap / patrol 중 하나를 선택 가능하다.
실행 속도 기본값은 0.15 m/s, 범위 0.03~0.20 m/s. 실제 장면에 초기
위치가 맞아야 한다. 이 명령은 실행 환경만 시작하고 로봇을 이동시키지
않는다.

터미널 2 (위 공통 환경 설정 후):
  ros2 run solvent ridgeback_patrol --limit 6 --timeout 120

이 명령은 Preview 만 수행하므로 좌표 및 순서를 확인할 수 있다.
실제 시험은 RViz 정합을 확인하고 다음을 실행한다.

  ros2 run solvent ridgeback_patrol --mode navigation --limit 6 --timeout 120 --capture-status --execute

6개 목표 순서 (map, m / deg):
  North_1  (3.1, 4.5)   90
  North_2  (4.8, 4.5)   90
  North_3  (6.5, 4.5)   90
  South_3  (6.5, 2.5)  -90
  South_2  (4.8, 2.5)  -90
  South_1  (3.1, 2.5)  -90

--timeout 120은 각 Action의 wall time 제한이다. 느린 시뮬레이션
촬영을 위해 기본 25초보다 늘렸을 뿐 도착 판정 허용값을 변경하지 않는다.
필요시 --attempts, --max-recoveries는 기존 옵션 사용. 실패한 지점을
성공으로 표시하지 않는다.

사용자가 별도 순찰 YAML을 사용하는 경우 같은 파일을 Launch와 순찰
프로세스 양쪽에 지정한다:
  ros2 launch "$CAP/patrol_capture.launch.py" mode:=navigation view:=patrol points:="/absolute/points.yaml"
  ros2 run solvent ridgeback_patrol --points /absolute/points.yaml --limit 6 --timeout 120 --capture-status --execute

5. Mode B: 실시간 SLAM + Navigation (PPT 3페이지)
--------------------------------------------------
Mode A의 순찰을 종료하고 AMCL Navigation Launch를 완전히 종료한 후
새로 실행한다. AMCL/Map Server와 SLAM Toolbox를 동시에 실행하지 않는다.

터미널 1:
  ros2 launch "$CAP/patrol_capture.launch.py" repo_dir:="$REPO" mode:=slam view:=slam speed:=0.15

이 모드는 기존 slam_toolbox.yaml의 후보 매핑 설정을 사용한다.
Nav2는 navigation_launch.py만 실행하고 /map 및 map->odom은
SLAM Toolbox가 맡는다. RViz에서 /map, /scan_corrected를 확인한다.

처음부터 기존 지도 좌표의 6개 순찰점을 사용하지 말 것.
새 SLAM 지도는 원점/방향이 다를 수 있고 미탐색 구역은 계획에 실패할 수
있다. 안전하게 확인된 free-space 영역에 RViz 2D Goal Pose를 지정해
짧게 이동하는 식으로 지도가 생성되는 모습을 촬영한다. 필요한 경우
전체 지도가 생성된 후 새 map 기준으로 좌표 YAML을 작성하고 다음처럼
별도 순찰을 실행할 수 있다 (검증된 새 좌표 파일 필수).

  ros2 run solvent ridgeback_patrol --mode slam --points /absolute/slam_points.yaml --limit 6 --timeout 120 --capture-status --execute

기본 map 프레임을 변경하지 않는다. SLAM 뷰는 초기 위치부터 TF 추정
이동 궤적을 기록하며, 수동 2D Goal을 사용하는 동안 계속 기록한다.
순찰 상태가 실제 발행되면 그때부터 새 순찰 트랙으로 초기화된다.

별도 테스트 지도 저장 (선택, 팀 지도 파일 덮어쓰기 금지):
  mkdir -p ~/rokey_capture_maps
  ros2 run nav2_map_server map_saver_cli -f ~/rokey_capture_maps/slam_test

6. RViz 프리셋 / 촬영 순서
--------------------------
패키지에는 5개 RViz 파일을 제공한다. 런타임 Launch는 원본 RViz를 읽어
임시 디렉터리에 전용 5개 프리셋을 생성하며, 경로를 콘솔에 출력한다.
동일 모드에서 뷰만 바꾸려면 기존 RViz의 File -> Open Config로 해당
임시 프리셋 또는 아래 체크인 파일을 열면 된다. 이미 실행 중인
Nav2를 두 번째로 Launch하지 않는다. 필요 시 아래와 같이 RViz만
추가 실행할 수 있으나 렌더링 부하를 고려한다.

  ros2 run rviz2 rviz2 -d "$CAP/rviz/amcl.rviz" --ros-args -p use_sim_time:=true
  ros2 run rviz2 rviz2 -d "$CAP/rviz/planner.rviz" --ros-args -p use_sim_time:=true
  ros2 run rviz2 rviz2 -d "$CAP/rviz/costmap.rviz" --ros-args -p use_sim_time:=true
  ros2 run rviz2 rviz2 -d "$CAP/rviz/patrol.rviz" --ros-args -p use_sim_time:=true

프리셋 자동 재생성 방법 (원본 설정을 수정하지 않음):
  python3 "$CAP/configure.py" --repo "$REPO" --out "$CAP/rviz"

[촬영 A - SLAM / PPT 3페이지]
  view:=slam, mode:=slam
  - 초기 부분 map, 주행 중 지도 확장, 최종 map 3장.
  - Map /map, LaserScan /scan_corrected, 실제 map TF 추정 궤적.
  - 저장 지도 + AMCL 화면을 SLAM 지도 생성 화면으로 표기하지 않는다.
  - SLAM map이 달라도 순찰 지점이 겹치도록 억지로 원점을 바꾸지 않는다.

[촬영 B - AMCL / PPT 3페이지]
  view:=amcl, mode:=navigation
  - 2D Pose Estimate 직후의 분산된 Particle Cloud, 주행 후 수렴 모습.
  - Map, /particle_cloud, /scan_corrected 모두 잘 보이도록 확대.
  - TF 표시가 필요하면 Displays에서 TF 활성화.
  - 단일 화면은 위치 추정 동작의 예이며 정확도 검증 수치가 아니다.

[촬영 C - Global Planner, DWB / PPT 4페이지]
  view:=planner, mode:=navigation
  - Global Plan 주황색 /plan, Local Plan 파란색 /local_plan.
  - DWB 후보 궤적 /marker의 Trajectories 활성화.
  - Global/Local Costmap의 투명도를 조절하거나 필요한 것만 표시.
  - 전역 경로: North_1 접근 또는 North_3 -> South_3 이동 중 전체 맵.
  - 지역 경로: 이동 구간에서 AMR 주변을 확대하고 후보 궤적 표시.
  - 순찰의 정지/Spin 구간에는 DWB 지역 경로가 없거나 갱신이 정지할 수
    있으므로 실제 FollowPath 진행 중에 캡처한다.
  - 후보 궤적이 많아 프레임이 느려지면 Trajectories 표시를 끄고
    /local_plan에 집중한다. debug 설정으로 주행 성능을 변경하지 않는다.

[촬영 D - Costmap / PPT 5페이지]
  view:=costmap, mode:=navigation
  - Global /global_costmap/costmap 및 Local /local_costmap/costmap.
  - /scan_corrected, Robot Footprint, /plan 반영.
  - 지도상 고정 장애물 및 팽창 영역을 한 장, 로봇 주변을 확대하여 한 장.
  - 추가 장애물 배치를 원하면 로봇을 완전히 정지한 상태에서 Isaac
    씬의 안전한 위치에 배치한 후 라이다/Costmap 인식부터 확인한다.
  - CCTV 오염물 회피 장면은 기존 spill_avoidance_demo를 별도 실행하여
    촬영한다. 순찰 캡처와 오염물 회피 Launch를 동시에 실행 금지.

[촬영 E - 6지점 순찰 / PPT 6페이지]
  view:=patrol, mode:=navigation
  - 회색: 미방문, 파란색: 현재 목표, 노란색: 재시도,
    초록색: 기존 순찰 코드의 실제 도착 성공, 빨간색: 스킵/중단.
  - 화살표: 목표 자세(북쪽 90도 / 남쪽 -90도).
  - 하늘색: map->base_link TF 위치 추정값을 누적한 실제 주행 추정 궤적.
  - 시작, 중간, 완료 화면을 각각 캡처.
  - 실제 순찰 프로세스 종료 후에도 Visualizer가 살아 있으므로
    상태와 경로가 유지된다. 미도착 지점을 성공으로 칠하지 않는다.
  - 각 지도 및 RViz 창의 원본 해상도(가능하면 1920x1080 이상)로 촬영.
    성능/정확도 수치가 필요하면 종료 로그와 함께 보관한다.
  - 실제 이동 궤적은 시점별 위치 추정값이며 Ground Truth나 SLAM
    루프 클로저 이후 과거 경로의 재최적화 데이터가 아니다.

7. 상태 및 촬영 토픽
---------------------
  /patrol_capture/status      std_msgs/String (전체 JSON 상태 snapshot)
  /patrol_capture/waypoints   visualization_msgs/MarkerArray
  /patrol_capture/actual_path nav_msgs/Path
  /patrol_capture/target      geometry_msgs/PoseStamped

STATUS는 순찰의 --capture-status 옵션에서 발행한다. Visualizer는
새 mission_id에서 경로를 초기화하고 terminal 상태 수신 시 기록을
멈춘다. 대상 PoseStamped는 활성 목표가 있을 때 발행되며 종료 후 가장
최근 목표가 유지될 수 있으므로 활성 여부는 status/markers로 확인한다.
Path와 Markers는 Visualizer가 종료되지 않는 동안 transient-local로
보존된다. 순찰 프로세스 종료 후에는 status publisher 자체가 사라지므로
재확인은 Visualizer 화면과 순찰 로그를 활용한다.

  ros2 topic echo /patrol_capture/status --once
  ros2 topic info /patrol_capture/waypoints
  ros2 topic info /patrol_capture/actual_path
  ros2 topic info /plan
  ros2 topic info /local_plan
  ros2 topic info /marker

8. 종료 / 재실행
-----------------
- 순찰을 중단하려면 순찰 터미널 Ctrl+C. 실제 정지를 확인한다.
- 취소/정지가 확인되지 않으면 Isaac을 즉시 Pause한다.
- 순찰이 완료/중단되더라도 먼저 RViz 화면을 촬영한다.
- 촬영 완료 후 Capture Launch 터미널 Ctrl+C.
- 새 순찰 실행 전 로봇 위치/스캔 정합, 중복 실행이 없는지 다시 확인.
- 모드 전환 시 기존 Launch 종료 필수. 다른 모드가 /map 또는 TF를
  동시에 발행하지 않게 한다.
- 이 시각화 노드는 안전 기능이나 충돌 방지 로직을 대체하지 않는다.

9. 테스트 및 알려진 제한
-----------------------
오프라인 검증:
  cd ~/ROKEY_spill_demo/patrol_capture_demo
  python3 -m unittest -v
  python3 -m py_compile *.py
  python3 -m py_compile ../src/solvent/solvent/nav/patrol_manager.py ../src/solvent/solvent/nav/patrol_capture_status.py

- 상태 발생 및 순찰 완료/스킵/중단 분류, 좌표 검증, 궤적 샘플링,
  기존 6점, 원본 설정 비변경, SLAM/AMCL 설정 분리와 5개 RViz 프리셋
  생성·일치 테스트 10건 및 자동 실행 설정 테스트 5건을 통과했다.
- 기존 오염물 회피 테스트는 별도로 유지된다.
- 작성 환경에는 ROS 2 Jazzy / Isaac Sim 실행 환경이 없어 실제
  colcon build, 노드 기동, SLAM 지도 정합, Nav2 주행 및 RViz 렌더링은
  확인하지 못했다. 최초 실행 시 3~7단계에 따라 검증한다.
- 속도/시각화 파라미터는 임시 파일 및 config/capture.yaml에서만
  적용된다. 기본 0.15 m/s는 촬영용 튜닝값이며 실제 장비 안전속도가 아니다.
- 실제 6개 지점 완주 여부는 실행 로그에서 reached=6, skipped=0을
  확인한 경우에만 완주로 발표할 수 있다.

