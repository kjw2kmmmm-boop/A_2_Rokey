# 아키텍처 개발 인수인계

- 기준 브랜치와 SHA는 `development/hojin`, `17fae69c0db70de1e9e7ebd8ae3e558238a9c78b`입니다. 이후 작업은 모두 **미커밋** 상태입니다.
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
