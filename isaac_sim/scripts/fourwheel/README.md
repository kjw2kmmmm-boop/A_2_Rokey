# Ridgeback M0609 four-wheel integration candidate (V0.6.4)

기준: docs/integration-standard `fad455be3779bb45ad1ec2f52ff2e47b6722f007`.
기존 팀 에셋/launch/config/TM/지게차/로봇암/지도는 변경하지 않는다. 신규 4륜 구동 시험 경로만 추가한다. **운영 시연 승인 또는 전체 Nav2 교체가 아니다.**

## 실행

Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1 GPU PC. 같은 GPU PC에서 Isaac 전용 Python과 시스템 ROS Python을 분리한다. 기존 ROS/Isaac 프로세스를 종료한 후 저장소 루트에서 실행한다. 의존성은 설치하지 않는다. 기존 `nav2_bringup`, `nav2_amcl`, `nav2_planner`, `nav2_map_server`, `slam_toolbox`, `rclcpp`, `tf2_msgs`, `ament_cmake`, CMake, Python yaml 사용. 원격 branch가 다른 팀 변경을 포함하면 보수적 preflight가 HOLD한다.

```bash
python3 -B isaac_sim/scripts/fourwheel/offline_test.py
bash isaac_sim/scripts/fourwheel/run.sh nav
# explicit solo motion regression only (500 mm then +90 degrees)
CONFIRM_SOLO_MOTION=YES bash isaac_sim/scripts/fourwheel/run.sh motion
# SLAM sensor/map smoke: no movement, no AMCL or saved map server
bash isaac_sim/scripts/fourwheel/run.sh slam
```

`ISAAC_PYTHON` 기본 `$HOME/isaacsim/python.sh`, `LAB_ROOT` 기본 `$HOME/ROKEY/fourwheel_v051_lab`. 모드별 격리 ROS_DOMAIN_ID=90(nav)/93(motion)/94(slam), localhost 및 UDP 46303/46304. 같은 GPU PC에 동시에 실행하지 않는다. 결과는 `$LAB_ROOT/results/fourwheel_<mode>.*.tar.gz`에 보존하고 다운로드 폴더가 있으면 복사한다. `run.sh`는 자신의 프로세스 그룹만 종료한다. 

## 구성 및 팀 규약

- USD: `isaac_sim/assets/ridgeback_m0609/fourwheel/`의 V0600r2 및 V0601r1 레이어. 원본 대비 sublayer 경로 문자열만 상대 경로로 변경. 기존 로봇 USD와 원래 창고 씬을 reference/sublayer로 재사용한다. `isaac_sim/scenes/ridgeback_m0609_fourwheel_navigation.usda`는 **정적 검사 전용** 미리보기이며 단독 Play 시 새 구동기가 실행되는 것은 아니다. `run.sh`는 소스 무결성 검사 후 결과 폴더에 별도 씬을 합성하고 기존 그래프를 필터링한다.
- ENV-01/P-01: 기존 초기 위치 (1,6,0.026)m, Z-up, metre, 지도 원점(-0.5,-0.5), 0.05m/pixel, 기존 LiDAR/scan_adapter 재사용. World-map 독립 3점 검증 미완료. 기존 지도 PNG 변경 없음.
- P-02/P-05: 도구 제외 정적 collision AABB 0.93655 × 0.83210 m, 외곽 회전 반경 0.64206m. 시험용 capsule 반경 0.75m는 운영 footprint나 정식 구역 안전 여유가 아니다. 지게차 보조 충돌체는 특정되지 않았으므로 제외하지 않는다. 기존 도구의 LockToBaseJoint anchor 불일치 때문에 격리 진단에서만 mop/wet_extractor 및 불필요 카메라/구동 그래프 비활성화; 원본은 보존한다.
- B-01/B-03: 기존 `/scan`, `/scan_corrected`, `/clock`, `/odom`, `/tf`, `/phase1_b/authorized_cmd_vel`, `/phase1_b/control_state`, `/phase1_b/control_request`, `/cmd_vel` 재사용. 기존 truth odom 및 odom->base_link writer 비활성화; fused odometry/TF는 원본 native clock stamp로 함께 발행. C++ GID 감사로 required edge 중복 검출. `/tf` 전체 writer 개수를 1개로 제한하지 않는다.
- B-05/P-04: `motion`은 실제 Nav2의 단일 직선 계획 + 90° 회전의 isolated regression이다. 정지 확인 1초, command watchdog 0.5초, max v=0.05m/s, max w=0.07rad/s, 곡선 및 횡이동 차단, 지도/costmap/scan 검사, 실제 Gate를 사용한다. 다중 구간 경로·재계획·TM permission·회피 및 forklift 동시 운행은 미구현/미검증; traffic_permission=false. 경로 불가/오래된 데이터/권한 오류는 HOLD.
- NAV: 기존 `ridgeback_nav2_spill_test.yaml`의 planner/map/AMCL 설정을 임시 복제하고 DifferentialMotionModel, 초기 자세, resample_interval=1만 적용. 기존 DWB/BT/controller/behavior server는 실행하지 않는다. `nav`는 정지 위치 추정·ComputePathToPose, `motion`은 기존 시험의 실제 순차 구동이다. 새 일반 NavigateToPose 서버나 기존 팀 leak_response 자동운전 연결은 아직 제공하지 않는다.
- SLAM: `ridgeback_fourwheel_slam.yaml`은 기존 팀 SLAM Toolbox 설정 재사용. SLAM Toolbox만 map->odom 및 /map 발행. 새 지도는 진단 PGM으로 결과 폴더에만 기록. 이동하면서 지도 생성/루프 폐쇄 및 완전한 mapping 미검증. AMCL과 SLAM을 동시에 실행하지 않는다.
- `src/solvent/launch/ridgeback_fourwheel_sensors.launch.py`: 독립적인 **비구동** 센서 스택 선택 launch. 별도의 실제 fused odom/clock/scan producer가 먼저 필요. 완전 실행은 `run.sh` 사용. 두 경로를 동시에 실행하지 않는다. `setup.py` 기존 glob이 launch/config를 설치하므로 기존 등록 변경 불필요.

## 검증 및 미해결

`evidence/`는 V0600r2/0601r1/0602d/0603cr3/0603dr3 결과. 기본 물리/센서/Gate/정지 interlock 및 정지 AMCL·Nav2 경로 검증 성공 범위를 보존한다. r3 `FAIL_OR_HOLD` 최종 map 위치 오차 134.10mm, 실제 직선 457.86mm/500mm, 회전 89.88°/90°, 회전 중심 최대 27.68mm. AMCL 정지 후 보정은 진단에만 남겨 재현한다. AMCL alpha, sigma_hit, LiDAR odom/EKF 고도화는 별도 작업. 위치 추정 목표 기준을 완화하지 않는다. 회전 중심 보정은 시뮬레이션 실제 자세(Ground Truth) 사용, 공개 /odom은 Encoder+IMU만 사용. 도구 장착 후 안정성, 로봇암 구동, 구역 예약, 실제 TM/누출 시나리오, 일반 Nav2 액션, moving SLAM, GPU 재검증은 모두 미완료이다. 신규 코드는 본 체크아웃에서 Python/Bash 문법 및 순수 로직을 검사했으며 ROS/Isaac 런타임 및 C++ 재빌드는 GPU PC에서 필요하다.
