# 잔류 오염 재작업 시퀀스

기준: main 9127809. 최초 감지, 누출원 확인, 청소 준비 및 정상 완료는 기존 동작을 유지한다.

- REMAIN: 기존 LeakReport 결과 보고 → 중앙의 다음 START_CLEANING 지시 대기 → 잔류 위치 기준 거리 확인 → 필요 시 FOLD_ADJUST / ADJUST → LOOK_AGAIN / CHECK_DISTANCE → CLEAN → RECHECK.
- 이미 거리와 방향이 맞으면 AMR 이동을 생략하되 새로운 손목 카메라 관측은 반드시 한다.
- UNKNOWN: 마지막 검사 영역 재관측. 위치를 추정해 이동하거나 청소하지 않는다. 관측 한도 소진 시 UNKNOWN을 해당 회차 결과로 보고한다.
- 재관측에서 충분한 범위의 CLEAN이 확인되면 흡입을 생략하고 현재 회차의 CLEAN을 보고한다. 도구의 '닦을 누출이 없음' 응답이 비전 REMAIN을 덮어쓰지는 않는다.
- 재작업마다 기존 max_adjustments(2) 초기화. 재작업 거리 한도 초과, 이동 실패, 통신 단절은 기존 정지 경로를 따른다. 중앙 최대 청소 회차(3)는 변경하지 않는다.
- 다음 회차 지시는 별도로 저장해 이전 결과의 재전송 번호를 보존한다. 최초 TOOL_READY 보고는 재작업에서 반복하지 않는다.
- 중앙의 재작업 기한은 기존 cleaning_timeout_sec + tool_ready_timeout_sec로 제한한다. 최초 청소, 액션별 제한, 안전 watchdog 및 격리 판단은 그대로다. 실제 시뮬레이션 속도에 따른 기한 검증이 필요하다.

## ROS 인터페이스
새 노드, topic, service, action, msg/srv/action 정의, 의존성, launch 등록 없음.
기존 /spill_approach/navigate (MODE_ADJUST), /arm_control/move_arm (POSE_HOME / POSE_LOOK_DOWN), /vision/verify_area, /arm_control/clean_area, /task_manager/leak_report, /task_manager/safety_actions, /task_manager/safety_status 및 /leak_event를 그대로 사용한다. /leak_event에는 기존 rework/adjusting/checking/cleaning/rechecking 상태가 반복될 수 있다.

## 검증 방법
```bash
cd ~/cobot3_ws
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD/src/A_2_Rokey/src/solvent:$PYTHONPATH" python3 -m pytest -q src/A_2_Rokey/src/solvent/test/test_leak_response_flow.py
colcon build --symlink-install --packages-up-to solvent
source install/setup.bash
ros2 launch solvent leak_response.launch.py robot:=mock
```
Mock의 residue_attempts 기본값은 1이다. 실제 Isaac에서는 잔류 오염의 위치 이동, 재관측, 재청소, 차단/충돌 및 3회 실패 시 HOLD를 검증한다. 다수의 분리된 잔류 영역과 큰 영역은 기존 cleanable / 접근 계획의 제약을 받는다. AMR 대기 위치 복귀는 이 변경의 범위 밖이다.

## 경계 기반 접근/정밀 이동 (후속 변경)

- 기존 main의 72개 접근 방향, 현재 위치 우선 순위, 접근 반경 계산식, 청소 중심 거리 0.80 m를 유지한다.
- 같은 오염 영역들의 외접 사각형에 대해 중심에서 로봇 방향으로 나가는 선과 경계의 교점을 기준으로 삼는다. 경계 목표 = 기존 중심 목표 - 방향별 중심~경계 거리. 예: 0.30 m 정사각형 정면은 접근 0.88 m, 청소 0.65 m; 0.10 m 잔류의 청소 경계 목표는 0.75 m이다. 새 0.85 m 고정값이나 V5의 후보 순위는 도입하지 않는다.
- 경계 좌표로 회전/이동량 및 도착 거리를 계산하되, 기존 중심 기준 허용 오차와 목표 위치를 보존하도록 환산한다. 따라서 기존 정상 입력에서는 의도적으로 동등한 정지 위치를 만든다. 오염 경계는 다수 영역의 외접 사각형이며 최단 경계 거리가 아닌 접근 방향의 교점이다.
- 최초 접근, 최초 정밀 이동, 잔류 오염 정밀 이동과 이동 생략 판단에 동일하게 적용한다. 기존 검사 대상 축소(cleanable), 충돌 검사의 대표 원/차체 사각형, 0.10/0.05 m 여유, 속도, 시간 제한, ROS 인터페이스는 바꾸지 않는다. 실제 로봇 또는 계산된 작업 위치가 사각형 내부인 경우 거부한다.
- NavigateToSpill.distance_m 요청/응답은 여전히 중심 거리이다. 단독 spill_navigation 및 Phase1 B의 기존 호출은 경계가 전달되지 않으므로 종전대로 동작한다. /leak_event 형식 변경 없음.
- 독립 기하 테스트: PYTHONPATH=src/solvent python3 -m pytest -q src/solvent/test/test_spill_boundary.py src/solvent/test/test_leak_response_flow.py (저장소 루트).
- 오염 사각형의 모서리를 대표 원이 완전히 덮지 못하는 기존 충돌 모델의 한계는 이번 변경에서 유지한다. 실제 Isaac에서 접근 후보, 거리, 정지, 잔류 처리 검증 필요.
