# 팀 병합 전달 메모와 PR 본문

## 팀 채팅에 보낼 문안

오늘 통합 기준은 `packages`입니다. 병합 담당자에게는 앞 PR의 병합을 확인한 뒤 다음 브랜치를 하나씩 전달하겠습니다.

**첫 요청** [PR #7 중앙 제어 Mock](https://github.com/kjw2kmmmm-boop/A_2_Rokey/pull/7)을 먼저 확인해 주세요. 이후 순서는 다음과 같습니다.

1. `ASSET/2026-12-12` · 최신 창고 및 지게차 시험 씬
2. `김창균_packages` · Nav2 및 접근·정렬
3. `feat/db-history` 충돌 정리 PR → `ryu_packages`의 CCTV·마스터 변경 정리 PR. 담당자 간 청소 실행 코드, 마스터·오염 에셋, `setup.py` 기준을 먼저 맞춥니다.
4. 우리 쪽 `feat/tm-phase1` → `feat/isaac-facility-bridge` → `integration/n1-team-transfer`
5. 1차 단건 시험 뒤 `feat/forklift-camera-navigation` → `feat/post-clean-realsense` → `feat/history-query-ui`. 청소 결과와 이력 조회 계약은 각 담당자 확인 후 해당 PR을 전달합니다.

[PR #8](https://github.com/kjw2kmmmm-boop/A_2_Rokey/pull/8)은 #7 작업 브랜치를 대상으로 한 초안입니다. 시설·청소 후 검사·이력 변경은 각각 해당 후속 PR에서 검토합니다. 마지막 1차 통합 시험은 **Task → ROS → N_1 인양 → A 하역·포크 인출** 한 건입니다.

## 우리 쪽 PR에 붙일 문안

모든 후속 PR의 대상은 `packages`입니다. 각 브랜치에 변경을 넣기 전에 앞 PR이 반영된 `packages`를 기준으로 잡고, 해당 묶음만 적용한 상태에서 빌드와 시험을 기록합니다.

### 1. 기존 `feat/task-manager-20261212` · PR #7

**제목**  
feat: 중앙 제어 Mock 및 초기 DB·UI 기반 통합

**본문**  
초기 정상 운영, 지게차 단계 계약, 시설·안전 Mock과 DB/UI 기반을 `packages`에 반영합니다. 현재 원격 PR과 `packages`의 병합 예상 상태에서 기능 시험 215건이 통과했습니다. 최신 TM 노드와 안전 보완은 후속 `feat/tm-phase1`에서 반영합니다.

### 2. `feat/tm-phase1`

**제목**  
feat: 1차 통합 Task Manager ROS 노드와 안전·복구 제어

**본문**  
1차 통합에 필요한 Task Manager 구현과 변경을 함께 반영합니다. Task가 기존 ROS 인터페이스로 지게차와 시설에 명령을 보내고, 상태 관측으로 단계 완료를 확인합니다. 인양 전 확인, 정지·취소·시계 감시, 누출 대응·복구, Mock 실행 및 회귀 시험을 포함합니다. 공용 ROS 타입의 팀 승인과 이 PR 단독 빌드를 확인한 뒤 병합합니다. Isaac 장치 어댑터와 N_1 단건 시험은 후속 PR에서 반영합니다.

### 3. `feat/isaac-facility-bridge`

**제목**  
feat: Isaac 시설·지게차 관측을 공통 ROS 브리지에 연결

**본문**  
Isaac과 ROS Jazzy 사이에 시설 상태, 지게차 상태와 명령 결과를 연결합니다. A/B 커플러는 Ø50 mm 상부 목과 123 mm 하강을 기준으로 하고, 승인된 연결 뒤 주입 파티클과 IBC 액면을 표현합니다. 팀 시험 씬의 관측 경로를 확인하고, 가상 주행·CCTV 복귀와 이력 조회 계약은 각 후속 검토에서 다룹니다. Isaac PhysX 안착·간섭 결과는 별도 기록합니다.

### 4. `integration/n1-team-transfer`

**제목**  
[1차 통합 테스트] 팀 Isaac 씬 기준 N_1 → A 단건 이송

**본문**  
팀 시험 씬 기준으로 N_1 (3.1, 6.0) m에서 A (10.4, 6.0) m까지 이송합니다. 기존 `/lift/step`으로 접근·정렬·인양·이동·하역·포크 인출을 요청합니다. N_1이 A에 놓이고 포크가 빠졌을 때 `COMPLETED`로 끝납니다. 실제 ROS Task·브리지와 지게차 대역의 여덟 단계 시험을 포함합니다. Isaac에서의 물리 이송과 LAN 실행은 후속 현장 검증 범위입니다.

### 5. `feat/forklift-camera-navigation`

**제목**  
feat: 지게차 노란선 주행 판정과 CCTV 기반 복귀 검증

**본문**  
노란선 기반 전·후진 판정, 적재 90° 회전, CCTV와 오도메트리를 이용한 경로 복귀를 추가합니다. 가상 시험과 평가 보고서를 포함합니다. 오프라인 독립 평가 평균 85.5점을 기록했으며, Isaac 카메라와 실제 구동 연동은 검증 범위에 남아 있습니다.

### 6. `feat/post-clean-realsense`

**제목**  
feat: 흡입 청소 후 손목 RealSense 잔류 오염 검사 연동

**본문**  
흡입 완료 뒤 손목 카메라의 RGB·깊이 영상으로 잔류 오염을 판정하고 Task에 결과를 전달하는 연동을 추가합니다. 청소 결과 전달 경로는 마스터 담당과 기존 `LeakReport` 계약을 맞춘 뒤 확정합니다.

### 7. `feat/history-query-ui`

**제목**  
feat: 기존 DB 이력을 ROS 조회와 화면에 연결

**본문**  
기존 DB 스키마와 이력 화면을 재사용하고, 최대 100건을 반환하는 `GetHistory` 조회를 연결합니다. ROS 필드, 실행 등록 및 화면 요청 형식은 DB·UI 담당자 확인 후 반영합니다.

## 분리할 때 확인할 파일

- `normal_controller.py`, `task_manager_core.py`, `task_manager_node.py`는 1차 TM 변경과 `n1_delivery_trial` 변경을 나눕니다.
- `isaac_bridge_node.py`는 공통 브리지와 N_1 시험 전용 마스터 상태 발행을 나눕니다.
- `setup.py`의 Task·Mock 실행 등록과 이력 조회 등록을 각각 검토합니다. PR #8의 `GetHistory` 타입과 프런트 요청 필드는 DB/UI 담당자와 확인 후 반영합니다.
- 카메라 노란선 추종·CCTV 복귀와 평가 보고서는 N_1 좌표 기반 시험과 별도 PR로 검토합니다.
