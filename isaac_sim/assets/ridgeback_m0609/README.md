# Ridgeback + M0609 + RG2 + D455 통합 개발 에셋

Ubuntu 24.04 / ROS 2 Jazzy / Isaac Sim 5.1.0. 단일 로봇 개발 기준.

- `ridgeback_m0609.usd`: 통합 모델(기존 레이어 및 geometry를 합성한 단일 USD). `resources/`와 함께 사용한다. 원본 개발용 레이어 및 별도 flat 복사본은 배포하지 않는다.
- `../../scenes/ridgeback_m0609_navigation.usda`: 창고 + 통합 로봇을 조합한 개발 씬. `File > Open`으로 연다. 로봇만 Reference하면 `/ROS2` 및 `/World/Graph/camera_graph`가 누락될 수 있으므로 전체 레이어를 sublayer로 포함한다.
- OmniPBR/OmniGlass는 Isaac Sim 내장 MDL을 사용한다. NVIDIA 및 기존 외부 에셋 재배포 조건은 팀에서 확인한다.

## 시작

Isaac Sim에서 ROS 2 Bridge 활성화 후 씬을 열고 Play한다. 모든 ROS/Isaac 프로세스에서 팀이 정한 ROS_DOMAIN_ID와 RMW_IMPLEMENTATION을 동일하게 설정한다(기존 테스트: 109, rmw_fastrtps_cpp). 다른 로봇과 동일한 절대 토픽을 쓰므로 한 도메인에서 중복 실행하지 않는다. 팀 다중 로봇 namespace는 별도 합의 대상이다.

저장소 루트에서:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## 센서 및 비전

| 토픽 | 타입/역할 |
| --- | --- |
| /rgb | sensor_msgs/Image, RGB |
| /depth | sensor_msgs/Image, 깊이 |
| /camera_info | sensor_msgs/CameraInfo |
| /scan | sensor_msgs/LaserScan, LiDAR 원본 |
| /scan_corrected | sensor_msgs/LaserScan, 기존 adapter 보정 결과 |
| /odom | nav_msgs/Odometry |
| /tf | TF |
| /clock | 시뮬레이션 시간 |
| /ridgeback/joint_command | sensor_msgs/JointState, AMR dummy joint 속도 |
| /cmd_vel | geometry_msgs/Twist, AMR 이동 입력 |

```bash
ros2 topic list
ros2 topic hz /rgb
ros2 topic hz /depth
ros2 topic echo /camera_info --once --qos-reliability best_effort
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo base_link lidar_2d
ros2 run rqt_image_view rqt_image_view
```

센서 구독 QoS는 실제 publisher와 맞춘다. `rqt_image_view`는 설치되어 있는 경우 사용한다. 이미지의 `header.frame_id`, 깊이 encoding/단위, RGB-D 정합 및 카메라 optical TF를 확인한다. 카메라 TF 전체 체인은 미검증이며 3D 좌표 변환 전에 확인/구현해야 한다. 팀원은 기존 vision 폴더에 인식 알고리즘을 개발하면 된다. 예전 색상 분류 실습/별도 모델은 불필요하여 배포하지 않는다.

## AMR / SLAM & Nav2 (수동 실행, Startup Manager 없음)

각 터미널에서 ROS 환경과 workspace를 source하고 아래 노드를 실행한다. 기존 Drive/Scan Adapter/지도/순찰 코드를 그대로 사용한다. 기존 RViz 설정도 유지한다. 동시에 여러 Drive를 실행하지 않는다.

```bash
ros2 run solvent ridgeback_scan_adapter --ros-args -p use_sim_time:=true
```
```bash
ros2 run solvent ridgeback_drive --ros-args --params-file "$(pwd)/src/solvent/config/ridgeback_drive.yaml" -p use_sim_time:=true
```

SLAM 모드 (각각 별도 터미널):
```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$(pwd)/src/solvent/config/slam_toolbox.yaml" use_sim_time:=true
```
```bash
ros2 launch nav2_bringup navigation_launch.py params_file:="$(pwd)/src/solvent/config/ridgeback_nav2.yaml" use_sim_time:=true autostart:=true
```
지도 저장(새 이름 사용):
```bash
mkdir -p ~/cobot3_maps
ros2 run nav2_map_server map_saver_cli -f ~/cobot3_maps/ridgeback_m0609_test --ros-args -p use_sim_time:=true -p save_map_timeout:=30.0 -p map_subscribe_transient_local:=true
```

기존 지도 기반 Navigation 모드 (위 SLAM 및 navigation_launch 종료 후 Drive/Adapter 하나씩만 유지):
```bash
ros2 launch nav2_bringup bringup_launch.py map:="$(pwd)/maps/solvent_facility/solvent_facility_v2.yaml" params_file:="$(pwd)/src/solvent/config/ridgeback_nav2.yaml" use_sim_time:=true autostart:=true slam:=false
```
RViz:
```bash
ros2 run rviz2 rviz2 -d rviz/ridgeback_navigation.rviz --ros-args -p use_sim_time:=true
```
Navigation에서 2D Pose Estimate로 초기 위치 지정. 지도/TF, scan 정합, Footprint/Costmap 및 Nav2 활성화 확인 후 가까운 목표부터 시험한다. `/scan_corrected` 사용을 유지한다. 기존 1.00 × 0.86m footprint는 재측정 전 기준값이며 LiDAR/팔 돌출을 검증하기 전 좁은 통로를 주행하지 않는다. 팔은 운반 자세에서 고정한다. SLAM/Navigation을 동시에 실행하지 않는다.

```bash
ros2 run solvent ridgeback_patrol --limit 6
# 지도/경로/정지 검증 후에만 실행
ros2 run solvent ridgeback_patrol --execute --limit 1
```

## 로봇팔 / 그리퍼 개발

전체 단일 Articulation은 `/ridgeback`, M0609 모델은 `/ridgeback/m0609_rg2_d455`다. Isaac Sim Physics Inspector로 실제 DOF 이름과 범위를 확인한다. 기존 AMR 3개 dummy joint는 arm/gripper 코드로 제어하지 않는다. 팔의 joint_1~joint_6 및 RG2 finger_joint 명칭은 실제 stage에서 확인 후 사용한다. ROS 2 팔/그리퍼 명령 토픽이나 trajectory controller, IK, 충돌 회피는 아직 제공되지 않으며 팀 협의 후 구현할 대상이다. AMR 정지 후 팔을 조작하고 self-collision 검증 전 위험 자세를 피한다. 기존 arm URDF/mesh는 다른 팀원의 모델링/플래닝 개발용이므로 보존한다.

## 검증 상태

원본 개발 환경에서 AMR 수동 주행, TF, LiDAR, SLAM 지도 저장 확인. Flatten 구성에서 외부 USD 레이어 없음, Self Collision=False, 두 Graph 존재 확인(사용자가 제공한 Isaac 검사). 이 배포용 모델 및 합성 씬의 실제 실행, RGB-D 영상/TF, Nav2 목표 추종, arm 동작은 별도 검증 필요. Self Collision=False는 정지 드리프트를 줄이기 위한 임시 조치이며 자체 충돌을 무시한다. 자동 시작 관리자, 별도 시뮬레이션 실행기, 개발용 중복 USD, 임시 로그/빌드 산출물은 제외한다.
