# 마스터 로봇 구조 (누출 대응·청소)

작성 2026-12-14. 기준 코드: `packages`(9eb06b1~d534261) + 성우 님 `feat/leak-response-flow`(224365d + 커밋 안 한 패치).
표시: **[확인]** 코드·로그·계산으로 확인, **[추정]** 문서나 추론, **[미검증]** Isaac에서 실행해 보지 않음.

## 1. 구성

- 로봇 에셋: `isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd` (Ridgeback + M0609 + RG2 + 손목 D455). 1차 통합 기준으로 고정한다.
  - `Collected_main_robot/main_robot.usd` 도 있으나 청소 데모·밸브 시험·Lula 백업 전용이다. 섞어 쓰지 않는다.
  - 자체 충돌(Self Collision)이 꺼져 있다 [확인: 에셋 README]. 팔이 몸체를 뚫어도 물리 엔진이 막지 않으므로 경로 계산의 충돌 검사가 유일한 보호다.
- 팔 경로 계산: 팀 IK(`solvent.arm.m0609_kinematics`, `valve_close_plan`). Lula(`m0609_motion.py`)는 Isaac 전용이고 필요한 `m0609_robot_description.yaml` 이 git 에 없다 [확인].

## 2. 연결도 (ROS)

```
Task Manager ── /task_manager/safety_status, safety_actions ──▶ leak_response_node (성우, 상태 머신)
                                                                  │
   /spill_approach/navigate (NavigateToSpill) ◀──────────────────┤  접근 0.95 m → 청소 거리 맞추기(ADJUST)
     spill_approach_node(성우) → SpillNavigationNode(창균) → Nav2 → ridgeback_drive → /cmd_vel
                                                                  │
   /arm_control/move_arm (MoveArm: LOOK_DOWN, HOME) ◀────────────┤
   /amr_control/close_valve (CloseValve) ◀───────────────────────┤  arm_control_node → /m0609/joint_command
   /arm_control/clean_area (CleanArea) ◀─────────────────────────┤  ← 1차: 수직 흡입 서버로 교체 (4절)
   /vision/verify_area (VerifyArea) ◀────────────────────────────┤  wrist_inspector (손목 RGB-D + TF)
   /task_manager/leak_report (LeakReport) ◀──────────────────────┘
```

- `leak_response_node` 상태: 접기 → 접근 → 확인 자세 → 손목 확인 → (커짐 관찰) → 거리 맞추기 → 청소 → 재확인 → 접기 [확인: `leak_response_flow.py`].
- 이 흐름은 성우 님 브랜치에만 있다. `packages` 의 `spill_navigation` 은 ROS 인터페이스가 없는 명령줄 도구다 [확인].
- Isaac 에서 된 것: CCTV 감지, 팔 접기, 이동, 확인 자세. 된 적 없는 것: 손목 확인, 0.80 m 맞추기, 청소, 재확인 [확인: 2026-12-13 실패 묶음].

## 3. 청소 자리 (어디에 서는가)

오염은 높이가 거의 없어 LiDAR·costmap 에 잡히지 않는다. 오염 위치·크기는 카메라로만 알 수 있다.

| 입력 | 1차 통합 | 메인 통합 |
|---|---|---|
| 오염 중심·반지름 | 시나리오 값 | 손목 CV (`spill_from_region`) |
| IBC·스테이션 | `facility_slots.yaml` | 같음 |
| 벽·바닥 장애물 | Nav2 costmap | 같음 |
| 배관(높은 물체) | `obstacles` 로 직접 넣어야 함 (LiDAR 가 못 봄) | 같음 |

계산: `solvent/nav/clean_work_pose.py` (`plan_work_poses`), 설정 `config/clean_work_pose.yaml`.
- 오염을 차체 정면 0.675 m 에 두는 자세를 오염 둘레 72방향으로 만들고, 차체–오염 간격 5 cm, 차체–물체 15 cm, 팔 구역–물체 5 cm 로 거른 뒤 여유·이동 거리로 점수를 매긴다.
- 차체가 오염을 밟지 않는 최대 오염 반지름 0.159 m (지름 약 0.32 m) [확인: 계산]. 더 크면 이유와 함께 거절한다.
- 스테이션 A 앞 (10.4, 5.0~5.15), N_3 앞 (6.5, 5.0) 에서 자리가 나온다 [확인: 오프라인 계산, IBC 크기 1.2 × 1.0 m 는 추정].
- 이동 자체는 창고 주행 코드(Nav2 + 정밀 보정 2 cm, 2°)를 그대로 쓴다.

## 4. 수직 흡입 (팔이 어떻게 움직이는가)

계산: `solvent/arm/suction_arm_plan.py` (`plan_suction`), 설정 `config/suction_arm.yaml`.
순서: 현재 자세 → 대기(오염 위 0.12 m) → 수직 하강(바닥 위 0.04 m) → 수직 상승 → 접는 자세. 모든 구간을 몸체·바닥 충돌로 검사한다.

| 항목 | 값 | 근거 |
|---|---|---|
| 팔이 닿는 범위 (차체 중심 → 오염 중심) | 앞 0.65~0.70 m (좌우 0), 앞 0.675 m 에서 좌우 ±0.10 m | [확인: 오프라인 IK] |
| 흡입 높이 | 바닥 위 0.04 m | 바닥이 base_link 기준 -0.026 이면 0.03 이하로는 풀리지 않음 [확인] |
| 상판 여유 | 흡입 구간만 0.055 m (팀 기본 0.06) | 0.06 이면 자세가 없음, 최소 침범 0.4~1.7 cm [확인] |
| 팀 IK 시작값 | 추가 시작값 4개 필요 (`SUCTION_SEEDS_RAD`) | 팀 시작값만으로는 안 풀림 [확인] |
| 그리퍼 끝 위치 `tcp_offset_m` 0.19 | Isaac 실측 필요 | 설정 파일에 ⚠ 표시 [확인] [미검증] |

검사하지 않는 것: 팔 자기충돌, 카메라 하우징, 팔이 카메라를 가리는지(성우 님 패치에 `arm_blocks_view` 추가, 미검증), 시설 배관(청소 자리 계산의 팔 구역으로만 피함).

실행 노드: `solvent/arm/suction_clean_node.py` (`ros2 run solvent suction_clean`). `/arm_control/clean_area`(CleanArea)를 받아
TF map→base_link 로 오염 중심을 로봇 기준으로 바꾸고 `plan_suction` 경로를 `/m0609/joint_command` 로 보낸다
(성우 님 `amr_control_node` 의 관절 명령·정지·관절 상태 감시를 상속). 흡입 뒤 `/leak_scenario/clear` 로 시험 누출을 지운다(선택).
- Isaac 안에서 팔을 직접 움직이는 방식은 쓰지 않는다: 씬의 관절 명령 그래프가 같은 팔을 계속 덮어쓸 수 있다 [추정].
- 이 노드를 켤 때 `arm_control` 의 청소 서버는 끈다(`clean_server_enabled: false`). 같은 이름 서버가 둘이면 어느 쪽이 받을지 정해지지 않는다.

## 5. 1차 통합 판정

분기 이벤트(오염 탐지, 청소 결과, 배관 연결)는 합격 처리하고, **각 단계의 모션이 끝났는지**만 본다.

| 단계 | 완료 조건 |
|---|---|
| 이동 | 청소 자리에 도착해 정지 확인 (정밀 보정 허용 오차 안) |
| 팔 확인 자세 | 목표 관절에 도달 (`joint_tolerance_rad`) |
| 손목 확인 | 대역이 응답 (청소 전 REMAIN, 흡입 끝난 사건은 CLEAN). `suction_clean` 안의 `verify_stub_enabled` |
| 흡입 | 대기 → 하강 → 상승 → 접기까지 끝, 액션 success |
| 복귀 | 접는 자세 도달 |

1차 설정은 `config/leak_response_suction.yaml` 로 덮어쓴다 (`clean_distance_m` 0.675, `distance_tolerance_m` 0.025, `max_clean_diameter_m` 0.30). 기존 `leak_response.yaml` 은 그대로다.

실행 (노트북, Isaac 을 먼저 켠다):

```
ros2 launch solvent leak_response_isaac.launch.py clean:=suction verify:=stub
ros2 run solvent phase1_judge        # 다른 터미널. 흐름이 done/failed 가 되면 판정표를 찍고 ~/phase1_judge/ 에 JSON 저장
ros2 run solvent phase1_leak         # 다른 터미널. 주입 A 앞 (10.4, 5.0) 에 지름 0.24 m 시험 누출. --tank N_3, --clear
```

- 시험 누출은 Isaac 에서 `isaac_sim/scripts/leak_scenario.py` 가 돌고 있어야 생긴다.
- `phase1_leak` 은 만들기 전에 청소 자리를 미리 계산해 로그로 알려 준다 (주입 A: (9.77, 4.77) m 등). 실제 정지 자리는 `spill_approach` 가 정한다.
- 수직 흡입일 때 시험 누출 지름은 `leak_scenario_suction.yaml` 로 기본 0.24, 최대 0.26 m 다.

- `clean:=tool verify:=wrist` (기본) 은 기존 동작 그대로다. `verify:=stub` 은 `clean:=suction` 과 같이만 쓴다.
- 판정: 이동(`/spill_approach/navigate`), 팔 자세(`/arm_control/move_arm`), 흡입(`/arm_control/clean_area`) 액션이 각각 하나 이상 성공하고 마지막 목표도 성공, 그리고 `/leak_event` 가 `done` 이면 합격.

## 6. 기존 문서와 맞지 않는 점

| 문서 | 적힌 내용 | 실제 |
|---|---|---|
| `leak_inspect.md` | ROS 노드 없음 | `arm_control_node`(MoveArm), `wrist_inspector`(VerifyArea) 있음 |
| `isaac_sim/assets/ridgeback_m0609/README.md` | 팔 명령·IK 없음 | `arm_control_node`, 팀 IK 있음 |
| `docs/ros-interface-draft.md` | 청소 `/master/clean`, `nozzle_targets` | `/arm_control/clean_area`, `regions` |
| `leak_response.yaml` | 청소 거리 0.80 m | 청소기 방식 기준. 수직 흡입은 0.675 m |

## 7. 알려진 위험

- 시작 위치: launch 가 AMCL 에 항상 (1, 6) 을 넣는다. 씬을 다시 열지 않으면 위치가 어긋난다 [확인: launch 기본값]. 시험마다 씬을 초기화하거나 실제 위치를 넣는다.
- 손목 카메라 TF: 2026-12-13 Isaac 에서 `Camera` 프레임이 없어 확인 3회 실패 [확인]. 성우 님 패치가 TF 를 발행하도록 고쳤다 [미검증].
- 손목 CV 는 색 기준이라 조명·바닥색이 바뀌면 깨질 수 있다 [추정]. 메인 통합 자동화에서 다시 본다.
