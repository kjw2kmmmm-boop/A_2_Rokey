SLAM & Navigation
=================

환경
- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3.12
- Isaac Sim 5.1.0 기준 개발

구성
- navigation_client.py: Nav2 이동, 회전, 결과 확인 및 취소
- patrol_manager.py: 순찰 좌표 기반 자동 이동
- ridgeback_drive_node.py: Ridgeback 전용 구동 변환
- scan_adapter_node.py: LaserScan 메타데이터 보정
- scan_geometry.py: LiDAR 보정 알고리즘

설정 파일
- config/ridgeback_nav2.yaml
- config/ridgeback_drive.yaml
- config/slam_toolbox.yaml
- config/patrol_points.yaml

지도 및 시각화
- maps/solvent_facility/
- rviz/ridgeback_navigation.rviz

빌드
  source /opt/ros/jazzy/setup.bash
  rosdep install --from-paths src --ignore-src -y
  colcon build --symlink-install
  source install/setup.bash

LiDAR 보정 노드
  ros2 run solvent ridgeback_scan_adapter --ros-args \
    -p use_sim_time:=true

Ridgeback 구동 노드
  ros2 run solvent ridgeback_drive --ros-args \
    --params-file src/solvent/config/ridgeback_drive.yaml \
    -p use_sim_time:=true

SLAM
  ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:="$(pwd)/src/solvent/config/slam_toolbox.yaml" \
    use_sim_time:=true

SLAM 지도 기반 Nav2
  ros2 launch nav2_bringup navigation_launch.py \
    params_file:="$(pwd)/src/solvent/config/ridgeback_nav2.yaml" \
    use_sim_time:=true autostart:=true

기존 지도 기반 Navigation
  ros2 launch nav2_bringup bringup_launch.py \
    map:="$(pwd)/maps/solvent_facility/solvent_facility_v2.yaml" \
    params_file:="$(pwd)/src/solvent/config/ridgeback_nav2.yaml" \
    use_sim_time:=true autostart:=true slam:=false

RViz
  ros2 run rviz2 rviz2 \
    -d rviz/ridgeback_navigation.rviz \
    --ros-args -p use_sim_time:=true

순찰 좌표 확인
  ros2 run solvent ridgeback_patrol --limit 6

순찰 실행
  ros2 run solvent ridgeback_patrol --execute --limit 1

별도 순찰 좌표 사용
  ros2 run solvent ridgeback_patrol \
    --points /path/to/patrol_points.yaml --limit 1

주의사항
- 각 실행 명령은 환경을 source한 별도 터미널에서 실행한다.
- 팀에서 정한 Isaac Sim 로봇 및 시설 에셋을 사용한다.
- Ridgeback 전용 Drive는 다른 로봇에 그대로 적용하지 않는다.
- 현재 설정은 /scan_corrected를 사용한다.
- Scan Adapter는 검증된 LiDAR 오류가 있을 때만 사용한다.
- 기존 지도 기반 Navigation은 초기 위치 설정이 필요하다.
- 지도 변경 시 순찰 좌표도 변경해야 한다.
- 실제 이동 전 TF, 센서, Costmap, Action 연결을 확인한다.
- 동시에 여러 목표 제어 프로그램을 실행하지 않는다.
- 통신 단절 및 비정상 동작 시 주행을 중단한다.
- 전체 시스템 Bringup과 Namespace는 팀 통합 시 협의한다.

검증
- 기존 V3.1 환경에서 SLAM, Navigation, 순찰 동작 확인.
- Bringup 제거 후 독립 실행 방식은 재검증 필요.
- 전체 lint 및 센서 단절 안전 정지 검증은 별도 수행.
