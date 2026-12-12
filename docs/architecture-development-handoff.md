# 아키텍처 개발 인수인계

- 초기 기준은 `packages`의 `17fae69c0db70de1e9e7ebd8ae3e558238a9c78b`입니다. 중앙 제어 Mock 기준은 PR #7의 `6f3b49f`이고, 이후 연동 작업의 최신 상태는 문서 마지막 절에 있습니다.
- PKG-00~02는 Codex 스레드 `01a26903-83a1-70f3-9d7d-fcf90990c0f4`에서 진행했습니다. Codex 세션 한도 이후 PKG-03~08은 Claude Code가 이어받았습니다.
- 실행 관리는 Orca Run `run_bcf28d768c41`(PKG-00~10 Task와 선행 관계 등록)입니다.
- 2026-12-12 기준 상태 요약과 다음 담당자가 볼 내용은 문서 끝의 [현재 상태](#현재-상태-2026-12-12)에 있습니다.

## PKG-00에서 PKG-01로

Task Manager가 배정·예약·복구 결정을 담당합니다. 로봇과 시설이 실제 상태 및 로컬 정지 권한을 보유합니다. 상태 스트림, 장시간 명령, 이력 저장은 각각 ROS 통신, 작업 어댑터, 단일 DB writer를 통해 연결합니다. 현재 기준에는 Ridgeback 주행과 시뮬레이션 자산이 있습니다. 공통 FSM·CV·DB·UI 소스 후보는 `origin/feat/db-history`의 `f92921f`입니다.

## PKG-01에서 PKG-02로

- 내부 계약은 `src/solvent/solvent/task_manager/command_contract.py`에 있습니다. 단위 명령은 run/task/command ID로 대조합니다. 호출자 시계의 절대 마감 시각을 초 단위로 입력합니다. 실제 정지는 취소 응답과 구분합니다.
- 정상 배정 후보 계산은 `src/solvent/solvent/task_manager/normal_scheduler.py`에 있습니다. IBC 6기 처리 순서, 가용 A/B 배정, 빈 IBC 우선 반입, 주입과 별도 작업장 이송 병행을 다룹니다. 입력은 검증된 관측과 작업별 상위 허가입니다.
- `world_state.py`는 동일 실행에 속한 최신 IBC 관측을 보관합니다. 6기 관측이 모두 유효할 때만 배정 입력을 제공합니다.
- OpenCode가 분리 Worktree에서 작성한 `reservations.py`를 반영했습니다. 정상 배정 후보는 장부 스냅샷을 사용하고, 실행 전 소유자 단위의 원자적 예약에 필요한 자원을 제공합니다.
- Claude Code의 통합 검토에서 발견한 수락 후 실패, 정지 확인 기한, 운반 중 병행 배정 문제를 수정하고 관련 시험을 통과했습니다. 실제 정지 이벤트를 현재 명령에 연결하는 어댑터는 후속 범위입니다.
- 승인 후 `f92921f`의 `common/state_machine.py`를 원본 그대로 추가하고 `normal_controller.py`에 연결했습니다. 정상 실행의 준비, 명시적 Start, 배정·예약, 결과 수신, HOLD·COMPLETED를 모의 검증했습니다.
- 팀 공용 ROS 타입·토픽·액션과 실제 정지·완료 관측은 별도 확인이 필요합니다. 주입 종료 간격은 실측과 시설 계약에 의존합니다. 작업장별 연결·주입·해제 전이, 상태 어댑터와 실제 ROS/Isaac 테스트는 후속 범위입니다.
- 검증 명령은 아래와 같습니다. 모의 관측을 사용하며 물리 완료를 검증하지 않습니다.

```bash
PYTHONPATH=src/solvent python3 -B -m pytest -q -p no:cacheprovider \
  src/solvent/test/test_normal_controller.py \
  src/solvent/test/test_task_manager_core.py src/solvent/test/test_task_reservations.py \
  src/solvent/test/test_scan_geometry.py
```

## PKG-04 시설·주입 (Mock)

- `src/solvent/solvent/facility/fill_model.py`: 900 L/90 s(10 L/s), 0 L=60 kg~900 L=1032 kg, 목표량 상한. 모의 명세 상수입니다.
- `src/solvent/solvent/facility/mock_facility.py`: A/B 독립 연결·해제, IBC가 작업장에 도착한 뒤에만 연결, 연결 중 이동 금지(`can_move_tank`), 주입 시작/재개, 가상 시간 진행.
- 공급 차단은 **요청(`request_stop`)과 실제 정지 관측(`observe_supply_stopped`)을 분리**했습니다. 관측 전에는 해제·재개가 거부되고 주입량은 계속 흐릅니다.
- 미확정: rollback_pipe·emergency_cutoff 실제 계약, Isaac/PhysX 밸브 피드백, 1500/1700 mm 배관 높이.

## PKG-05 지게차 (Mock)

- `task_manager/forklift_adapter.py`: 중앙 명령 키를 보존하고 단계별 `step_key`(`<root>/a<시도>/s<순번>-<동작>`)를 부여합니다. 이전 단계·시도의 늦은 완료는 무시합니다.
- 인양 직전 `confirm_pre_lift`로 IBC ID·위치·배관 해제를 확인합니다. 불일치는 FAULT, 배관 해제 미확인은 인양·이동 보류입니다.
- 저장 칸 좌표는 `src/solvent/config/facility_slots.yaml`(USD `solvent_warehouse.usda` 원본 값, frame `isaac_usd_world`)에서 읽습니다. `load_facility_slots()`가 누락·중복·비숫자를 거부합니다.
- 미확정: USD /World ↔ ROS map 정합, 접근·정렬 경유점, 인양 전 확인 메시지와 보고 주체.

## PKG-03 안전·인터럽트·복구 (Mock, EPKG-03 감사 반영)

- `task_manager/safety_policy.py`: 잔량 재주입 `max(0, 900 − V_cutoff)`, 15초 우선순위, 종료 시각 충돌, 재시도 한도.
- `task_manager/safety_supervisor.py`: CLEAR / LEAK_RESPONSE / RECOVERING / HOLD / ESTOP. 판단만 하고 `SafetyAction`을 반환하며 로컬 안전(L0)을 대체하지 않습니다.
  - 비상정지 우선, 해제 후 자동 재가동 없이 HOLD. 정지하지 않는 로봇은 비상정지로 격상.
  - 차단·정지·하강·롤백·IBC 밸브 폐쇄는 **요청 시각보다 늦은 신선한 관측**으로만 완료 처리.
  - 격리 이후 공급 정지·배관 해제 유지를 계속 확인하고, 깨지면 HOLD. 기한 지난 늦은 결과는 거부.
  - 청소 최대 3회, UNKNOWN은 CLEAN 아님. HOLD/ESTOP에서도 차단 재요청·경보.
  - HOLD는 종료 상태이며 재가동은 Reset(PKG-09)에서 새 인스턴스로 합니다.
- **결정됨**: 15초 우선순위는 "A/B 모두 즉시 차단 → 롤백 처리 순서"로 해석(사용자 승인).
- 팀 확인 필요: 양쪽 15초 이내 동률 정책(현재 `tie_unresolved`로 표시), 정지 실패 시 비상정지 격상 정책.
- 노드 연결 지점: `dispatch_allowed(now)`를 `NormalController.dispatch` 앞에서 확인. `NormalController`는 수정하지 않았습니다.

## PKG-06 유출·청소 (Mock, EPKG-03 2차 감사 반영)

- `vision/spill_tracker.py`: CCTV 감지를 사건으로 묶음(열린 사건 영역 겹침, (카메라, event_id) 중복). 영역은 누적하고 CV 전체 갱신·REMAIN에서만 축소, CLEAN으로만 삭제. 모든 열린 사건 영역 + 0.1 m(최소값 강제)로 진입 판정, 오래되면 UNKNOWN(진입 금지). 시뮬레이터 참값은 기록 전용.
- `task_manager/cleaning_plan.py`: 영역별·경계 우선(외곽→안쪽) 노즐 목표점. `apply_clean_verdict`(추적기·감독기 양쪽이 받아들일 때만 판정 적용), `approve_recovery_with_tracker`(추적기 CLEAN 확인 시에만 복구, 직후 사건 종료).
- 미확정: CV 영역 형식·판정 임계값(현재 축 정렬 사각형), 노즐·툴·로봇팔, Navigation 오염 장애물 연동.

## PKG-07/08 DB·UI (기존 코드 재사용)

- `origin/feat/db-history` `f92921f`의 `db.md`, `db/schema.sql`, `frontend/` 26개 파일을 **바이트 동일**로 가져왔습니다(브랜치 병합 아님, 스키마·UI 디자인 무변경).
- 신규 연결 코드: `history/history_store.py`(재사용 스키마용 SQLite 어댑터), `frontend/js/history_bridge.js`, 각 시험. 기존 `history/mock_history.py` 유지.
- 미확정: `GetHistory` srv와 쓰기 토픽, UI 필터(누출/주입/청소/적재)와 DB 분류(누출/작업/밸브/에러) 매핑, `julianday`의 SQLite 의존, 스키마 설치 경로.

## 독립 감사 이력

| 감사 | 대상 | 발견(Critical/Major) | 처리 |
|---|---|---|---|
| EPKG-02 | PKG-04·05 | 0 / 5 | 승인 범위 반영(단계 ID·인양 게이트·연결 위치·차단 분리·좌표) |
| EPKG-03 1차 | PKG-03 | 2 / 9 | 전부 반영, 회귀 21건 |
| EPKG-03 2차 | PKG-06 | 2 / 9 | 전부 반영, 재현 22건 중 21건 해소(1건은 타당 동작) |

## 현재 상태 (2026-12-12)

| 단계 | 완료 |
|---|---|
| 설계·계약 PKG-00/01 | 2/2 |
| Mock 구현·단위 검증 | 9/11 (PKG-00~08) |
| 실제 ROS 2·Isaac 통합 | 0/7 |
| 통합·평가 PKG-09/10 | 0/2 (계약 대기) |

- 자동 시험 212개 통과, 신규·변경 파일 `ament_flake8`·`ament_pep257` 통과. `colcon build`는 PKG-05 yaml 설치 확인 때 마지막으로 실행했습니다.
- 실제 통합을 막는 계약: ① `solvent_interfaces` msg/srv/action(현재 비어 있음, 초안은 [ros-interface-draft.md](ros-interface-draft.md), 팀 공유용 페이지는 [ROS 인터페이스 초안](https://claude.ai/artifact/J36NUYt54b3dBokENqvBa2) — 2026-12-12 기준 사본이라 `.md`를 고치면 다시 게시해야 함) ② 독립 공급 차단·실제 정지 피드백 ③ CV 영역·판정 ④ 노즐·툴·로봇팔 ⑤ Navigation 오염 장애물·USD↔map 정합 ⑥ `GetHistory`·UI 분류.
- 다음 순서 추천: 인터페이스 초안 팀 합의 → `solvent_interfaces` 생성 → 감독기·시설·지게차 어댑터 노드(main 형태, watchdog, config yaml 파라미터화) → PKG-09 통합·Reset.
- 노드화할 때 yaml로 옮길 값: 관측 유효기간, 차단 기한·재시도, 단계 기한, 15초 우선 기준, 차체 여유, 영역 유효기간, 미래 시각 여유.

전체 Mock 검증 명령:

```bash
cd src/solvent && source /opt/ros/jazzy/setup.bash
PYTHONPATH=. python3 -B -m pytest -q -p no:cacheprovider test/ \
  --ignore=test/test_copyright.py --ignore=test/test_flake8.py --ignore=test/test_pep257.py
```

## 오늘 마무리 상태 (2026-12-12 저녁)

**올린 것**
- 커밋 `6f3b49f` `feat: 중앙 제어 Mock 구현(PKG-01~08)과 ROS 인터페이스 초안 추가`(새 파일 58개, 기존 파일 수정 없음, pytest 215 passed).
- 원격 브랜치 `feat/task-manager-20261212`로 push했습니다. 로컬 브랜치 `development/hojin`이 이 브랜치를 추적합니다.
- PR [#7](https://github.com/kjw2kmmmm-boop/A_2_Rokey/pull/7) `feat/task-manager-20261212` → `packages`가 merge 대기 중입니다. 팀 기준 브랜치는 `packages`이고, `main`은 `packages`를 merge만 받습니다.
- 이 브랜치는 `packages`의 `17fae69`에서 시작했습니다. 이후 `packages`에 들어온 `3933cbc`(Isaac 에셋 3개)와 겹치는 파일이 없어 rebase하지 않았습니다. 이미 push했으므로 rebase/force push는 하지 않습니다.
- push 직전 `ament_flake8`·`ament_pep257`은 다시 돌리지 않았습니다(이전 실행 때는 통과).

**PR에 포함되지 않은 작업 폴더 변경 (Codex 작업, 미커밋)**
- 수정: `docs/ros-interface-draft.md`(GetHistory·HistoryRecord 구현 완료 표기, `from` → `from_time`, `HistoryRecord[<=100]`, Isaac 주입 브리지 설명), `frontend/js/views/history.js`.
- 신규: `src/solvent_interfaces/msg/HistoryRecord.msg`, `src/solvent_interfaces/srv/GetHistory.srv`, `src/solvent/solvent/history/history_query_node.py`, `isaac_sim/scripts/`의 `fill_scene_bridge.py`·`fill_supply_controller.py`·`scene_pipe_observation.py`와 테스트 2개.
- 주의할 점
  - `solvent_interfaces` 추가는 AGENTS.md 2장에 따라 팀 승인이 필요합니다.
  - `from_time`으로 바꾸면 프런트 요청 필드도 같이 바뀌어야 합니다.
  - 이 변경은 PR #7에 넣지 말고 별도 커밋·브랜치·PR로 올립니다.
  - 새 노드를 `ros2 run`으로 실행하려면 `setup.py` 등록이 필요합니다(공용 설정이라 사전 확인).

**내일 할 일**
- 남은 계약 6가지를 확정합니다(내일 결정 예정). 그다음 승인 항목만 `solvent_interfaces`에 반영하고 노드화합니다(main 형태, watchdog, yaml 파라미터).
- 프런트 담당은 이 브랜치의 이력 조회 계약을 따라오기로 했습니다.
- `vision/spill_tracker.py`는 팀원이 만든 `vision/` 폴더에 추가했습니다. 위치(`vision/` 유지 또는 `task_manager/` 이동)를 CV 담당자와 확인합니다.
- 공유 페이지는 아직 비공개입니다. 팀에 공유하려면 claude.ai에서 공유 설정이 필요하고, 초안 `.md`가 바뀌면 다시 게시해야 합니다.
- Orca Run `run_bcf28d768c41` 상태: PKG-00~02 완료, PKG-03~08 차단(Mock 완료, 실제 계약 대기), PKG-09·10 대기. 인터페이스 초안 기록은 `task_3df0510fe62c`입니다.

## ROS·Isaac 후속 연동 상태와 노드 구성

팀 통합 대상은 `packages`입니다. 이 후속 작업은 PR #7의 `6f3b49f`에 의존하며, 검토 범위가 섞이지 않도록 `feat/isaac-ros-integration`으로 분리합니다. 팀이 승인하기 전에는 공용 ROS 계약을 확정하거나 통합 완료로 표시하지 않습니다.

| 기능 | 현재 코드 및 검증 경계 | 실행 노드에서 연결할 역할 |
|---|---|---|
| **Task 중앙 제어** | 정상 배정·예약·명령 수명·안전 감독기와 청소 결과 수신 모듈이 있습니다. 청소 결과의 ROS 송수신은 두 노드로 검증했습니다. | 단일 직렬 이벤트 처리기로 `NormalController`, `SafetySupervisor`, `SpillTracker`를 소유합니다. 시작·정지, 상태 구독, 명령 발행, 검사 요청, Reset을 연결하고 같은 실행·작업·단계의 최신 결과만 반영합니다. |
| **시설 A/B** | 시뮬레이션 스텝 기반 주입, A/B 커플러, 레버 밸브 관측, Task 요청에 따른 배관 펼침·접기 코드가 있습니다. 배관은 90° 회전 10초와 상승·하강 1.5초를 사용합니다. | Task의 정상 배관·주입 및 독립 차단 명령을 Isaac 실행기로 전달합니다. 작업장, IBC, 공급 흐름, 주입량, 배관 해제·접힘의 관측 시각을 Task로 돌려줍니다. `접힘 완료`는 실제 씬 동작과 함께 검증합니다. |
| **지게차** | 단계별 명령 ID와 인양 전 확인 어댑터가 있습니다. | Task에서 IBC ID, 작업 내용, 출발지·목적지 좌표를 받아 자율주행에 넘깁니다. 장애물 대응은 주행 시스템이 맡고, 지게차가 실제 IBC와 위치·배치 결과를 보고합니다. 시설 배관 해제·접힘 확인 후 인양합니다. DB 좌표의 프레임과 주행 프레임 정합을 확인합니다. |
| **마스터 로봇** | `feat/slam-navigation`의 PR #6에는 Ridgeback·M0609·RG2·D455 모델과 주행 기반이 있습니다. 별도 브랜치에 흡입·밸브 조작 데모가 있습니다. | 도착·정지 후 A/B 레버 조작과 흡입 작업을 실행하고 Task에 완료·실패를 반환합니다. 주입은 커플러 연결과 레버 열림 관측 이후 시작합니다. 초기 시연은 Task가 배관을 움직이며, 손목 카메라를 이용한 주입구 정렬 및 로봇의 배관 구동은 후속 범위입니다. |
| **CCTV·손목 RealSense** | CCTV 감지는 팀 브랜치에 있습니다. 손목 바닥 판정은 `feat/db-history`의 `64ab993`을 재사용했습니다. 흡입 정상 종료 이후의 촬영 훅, 잔류 영역 및 `/vision/post_clean_result` 연결이 있습니다. | 최초 누출 위치는 CCTV에서 받고, 흡입 후 손목 RGB-D가 잔류 면적·관측 범위를 보고합니다. 흡입 완료 이벤트·검사 요청의 ROS 경로와 실제 Isaac 카메라·팔 자세 제어를 붙입니다. `UNKNOWN`이면 검사 구역을 유지하고 재촬영합니다. |
| **DB·이력 UI** | `GetHistory.srv`, `HistoryRecord.msg`와 읽기 전용 조회 노드를 추가했습니다. 기존 `/db/get_history`에서 실제 ROS 조회와 최대 100건 반환을 검증했습니다. | 승인된 이벤트를 기록하는 DB writer를 연결합니다. `주입·청소·적재`의 실제 작업 코드 매핑, 브라우저 연동, 실행 명령 등록은 팀과 확인합니다. |
| **전체 통합·Reset** | 합성 프레임, 물리 콜백 대역, 개별 ROS 호출로 검증했습니다. | A 한 곳 정상 반입·주입 → A/B 차단·롤백 → 흡입·RealSense 재검사 → 복구·Reset 순으로 Isaac에서 검증합니다. 이후 B 정상운전과 IBC 6기 반복으로 확장합니다. |

- 실제 씬의 레버 밸브는 기존 1,700 mm 수평 배관을 유지하고 A/B 각각 통로 쪽에 배치합니다. [최종 밸브 배치 개념도](valve-side-placement.png)를 사용합니다. [초기 배관 비교도](ab-piping-comparison.png)는 최종 배치 결정 이전의 시안입니다.
- 이 환경에서는 Isaac Sim과 `pxr`이 없어 실제 USD 조립 및 PhysX 검증을 수행하지 못했습니다. 작업 장비의 팔 파지·회전, A/B 배관 간섭, IBC 질량 반영, D455 촬영과 시뮬레이터 ROS 시각을 대상 환경에서 검증해야 합니다.
- [ROS 인터페이스 초안](ros-interface-draft.md)에 제안 타입 및 테스트에 사용한 임시 ROS 경로를 기록했습니다. Task·시설·지게차·마스터의 실제 명령 형식과 ROS 설치 등록은 팀 동일 환경에서 확인 후 적용합니다.
- 브랜치 반영 전 ROS Jazzy의 `solvent_interfaces`·`solvent` 빌드와 기능 테스트 231개를 통과했습니다. `pxr`이 필요한 USD 테스트 3개는 건너뛰었으며, 저장소 전체 린트에서는 기존 파일 오류가 나왔습니다. 이번에 변경한 Python 21개 파일의 `ament_flake8`·`ament_pep257`과 변경한 프런트 모듈의 구문 검사는 통과했습니다.
