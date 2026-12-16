# ROS 2 통신 규약 · 검토안

[전체 규약](INTEGRATION_STANDARD.md) · [점유 판정](PHYSICAL_ENVIRONMENT_STANDARD.md) · [확인표](INTEGRATION_CHECKLIST.md)

## B-01 · 기존 경로 우선

| 발행·요청 → 수신·실행 | 이름과 형식 | 쓰임 |
|---|---|---|
| 마스터 → TM | /master/status · RobotStatus | 움직임 관측. 정지는 이탈을 의미하지 않는다 |
| 마스터 → 위치 소비자 | /master/robot_pose · PoseStamped | map에서 본 base_link. TF 원래 시각 보존 |
| TM → 지게차 | /lift/step · ForkliftStep | 단계 키, 동작, 대상 슬롯과 자세 |
| 지게차 → TM | /lift/status · RobotStatus | 포크·적재·움직임. 작업 영역 점유는 별도 판정 |
| TM ↔ 시설 | /facility/operation · FacilityOperation | 연결·주입·해체. 목표 최종량과 현재량 단위 L |
| TM → 시설 | /facility/cutoff_supply · CutoffSupply | 요청 접수 후 새 흐름 정지 관측 필요 |
| 시설 → TM | /facility/station_state · StationState, /facility/tank_state · TankState | 작업장·대상·실측량. 미확인 수량을 0으로 대체하지 않음 |
| 브릿지 ↔ Isaac | /isaac_bridge/command, /isaac_bridge/observation · String JSON | 명령과 관측 전달 |
| CV·대응 노드 → TM 등 | /leak_event · String JSON | 감지와 후속 진행 단계를 분리. 같은 사건의 진행 보고로 재기동하지 않음 |
| CV → 대응 노드 | /leak_detector/spill · SpillDetection | 촬영 시각과 map의 실제 오염 범위 |
| 대응 노드 → 마스터·CV | /spill_approach/navigate · NavigateToSpill, /arm_control/clean_area · CleanArea, /vision/verify_area · VerifyArea | 접근·도구 동작·청결 확인을 각각 판정 |
| 팔 제어 ↔ 청소 브릿지 | /sim/clean_command, /sim/clean_state · String JSON | 같은 작업 ID로 완료·실패·이동 가능 여부 대조 |
| TM → 이력 저장 | /task_manager/history_event · String JSON | 5단계 브랜치 경로. run_id와 task_id로 연결 |

## B-02 · 점유 정보 전달 계약안

로봇별 판정을 기존 경로로 전달할 수 있는지 먼저 확인한다. 아래는 의미상 필요한 정보이며 새 토픽명이나 ROS 메시지 정의를 확정하지 않는다.

- 입력은 로봇·작업·영역 ID, 관측 시각과 프레임, 실제 자세, 팔·도구 또는 포크·적재 상태다. 경로 허가에는 구간 또는 계획을 식별할 근거가 필요하다.
- 출력은 점유·이탈·미확인 중 하나와 사유다. 현재 작업 영역 이탈과 다음 경로 사용 가능은 독립적으로 보고한다. 요청 접수, 정지, 성공 응답만으로 이탈을 만들어 내지 않는다.
- TM은 현재 작업과 대상·시각·경로가 일치하는 최신 결과만 채택한다. 승인 근거를 잃으면 새 진입을 보류하고, 진행 중인 동작은 정지 요청 후 실제 정지를 확인한다. 시간 초과만으로 구역을 반환하지 않는다.

## B-03 · 시간과 통신 확인

관측에는 원 관측 시각을 유지한다. 시뮬레이션 시간과 실제 경과시간 감시용 단조 시계는 따로 비교한다. /clock 발행 주체를 하나로 지정한다. 시계 초기화 후에는 이전 허가를 무효화한다.

기존 설정 참고값은 마스터 상태 발행 0.2초, 센서 단절 1초, TM 관측 유효 2초다. 공간 점유 신호에 그대로 적용하지 않는다. 실제 실행에서 송수신 타입, QoS 신뢰성·내구성·큐 깊이, 주기와 지연을 기록한다. 큐 깊이는 발행 주기가 아니다.

CV 감지 즉시 정지 경로를 유지한다. 접근과 청소 계획에는 동일 사건의 최신 영상 범위를 사용하도록 검토한다. TM의 수신 시각과 기본 사각형은 촬영 시각·실측 범위와 구분한다.

## B-04 · 공통 한 줄 로그 예시

```text
run=demo task=move02 cmd=17 robot=lift target=B stage=drive result=HOLD reason=path_unknown expected=clear actual=unknown age_ms=NA next=wait
```

상태 변화·거부·실패 시 작업 단위로 기록한다. 실제 관측이 없으면 NA로 표기한다.

## B-05 · 마스터 Nav2 경로 변경과 구간 인계

[기존 사전 검사](../src/solvent/solvent/nav/spill_navigation_node.py#L344-L359)는 ComputePathToPose 결과를 확인하고 [실제 이동](../src/solvent/solvent/nav/spill_navigation_node.py#L387-L396)은 NavigateToPose에 목표를 전달한다. 두 경로가 계속 같다고 가정하지 않는다. 아래는 구현할 계약이며 현재 발행 중인 토픽을 추가로 선언하지 않는다.

1. **주행 담당** — 실행 중인 목표와 연계된 최신 유효 경로를 확인한다. 실행 환경에서 실제 경로 제공 지점과 갱신 시각을 확인하고, 다른 목표·이전 경로·프레임 불일치는 제외한다. 제자리 회전·후진·국부 회피까지 포함한 허용 범위를 감시한다.
2. **로봇 → TM** — 작업 ID, 구간 또는 경로 버전, 프레임, 관측 시각, 점유 구역, 다음에 필요한 구역과 분리 판정 근거를 전달한다. 경쟁 구역이 없는 경우에도 근거 누락과 빈 목록을 구분한다. 기존 인터페이스를 먼저 대조하고 전달 수단은 담당자와 결정한다.
3. **TM → 로봇** — 해당 작업과 경로 버전에만 유효한 구간 허가를 반환한다. 빈 구간 경합은 마스터 우선, 이미 진입한 적재 지게차 구간은 보호한다. 두 경로 분리가 확인되면 병행한다.
4. **경로 변경** — 새 경로로 진입하기 전에 이전 허가를 무효화하고 기존 점유는 유지한다. 새 범위가 보호 구역과 겹치면 마스터는 밖에서 대기하거나 우회 후 재요청한다. 지게차가 다음 구간을 선점해 마스터를 막지 않도록 한다.
5. **감시 실패** — 경로 갱신과 무관하게 관측 생존 여부를 확인한다. 경로 추적 불가, 기한 초과, 허용 범위 이탈 우려 또는 통신 단절 시 영향받는 이동을 정지·보류한다. 단순 취소 접수로 구역을 반환하지 않는다. 정지 후 최신 관측으로 재판정한다.

주행 담당자가 경합 구역 진입 전에 멈출 수 있음을 확인하기 전에는 사전 경로 한 번이나 위치 토픽만으로 동시 주행을 허가하지 않는다. 기존 Nav2 경로 계산은 유지하며 비용지도 수정과 신규 노드 도입은 이번 문서의 필수 조건에 포함하지 않는다.
