# 시스템 통합 0~2단계 기록

- 통합 브랜치는 `feat/system-integration`, 기준은 `ae72c1dc89641a54bdf2341bdba8ed1a52361c89`(`packages`)입니다. OpenCode 1이 구현했고 OpenCode 2가 시험을 작성했습니다. Codex가 변경을 비교하고 재시험했습니다.
- 제품 변경은 `src/solvent/config/facility_slots.yaml`, `facility_slots_team_trial.yaml`와 `src/solvent/solvent/task_manager/`의 `normal_scheduler.py`, `normal_controller.py`, `world_state.py`, `task_manager_core.py`입니다. 시험은 `src/solvent/test/test_ibc8_system_integration.py`입니다.
- 반입 순서는 N_1 → N_2 → N_3 → N_4 → S_1 → S_2 → S_3 → S_4입니다. 모의 시설에서 각 900 L를 채우고 원래 칸에 복귀해 `COMPLETED`에 도달했습니다. N_1 단건 시험도 통과했습니다.
- 모의 시각 16.5초에 N_1 포크 인출 결과가 도착했습니다. 17.0초에 N_2 저장 칸 접근(`2/a1/s0-drive`)과 A 배관 연결(`3/a1/s0-connect`)이 시작됐습니다. 연결은 18.0초, 접근은 19.0초에 끝났고, B로 향하는 이동은 후속 단계였습니다.
- OpenCode 2의 추가 작업은 통합 폴더의 시험 파일에 직접 반영됐습니다. 기존 시험 7개를 보존했고, 추가 시험이 확인한 관측 단절·결과 누락·명령 시간·공급 상태·슬롯 설정을 유지했습니다. 8기 설정 시험은 일반 시험으로 실행해 통과했으며, 시험 파일의 린트 지적은 정리했습니다.
- Codex 재시험에서 통합 12개, 관련 163개가 통과했습니다. ROS 경로 없이 실행 가능한 시험은 708개 통과·3개 건너뜀이었고, ROS 인터페이스를 요구하는 별도 모듈 2개도 컬렉션에서 건너뛰었습니다. ROS 경로를 제거하면 `ament_copyright`, `ament_flake8`, `ament_pep257`, `geometry_msgs`, `rclpy` 누락으로 지정한 5개 모듈의 컬렉션이 실패합니다. Jazzy와 빌드된 인터페이스를 불러오면 컬렉션 오류가 해소됩니다.
- 메모리 SQLite 이력을 검증했습니다. 실제 ROS DB 기록, 독립적인 작업 영역 이탈, IBC 상부 밸브 개폐는 미검증입니다. 3단계에서는 모의 기능을 격리해 검증하고, 실제 개폐·이탈 신호는 담당자 간 합의 뒤 연동합니다.
- 검토 반영 후 `colcon test`는 748개 통과, 2개 실패, 3개 건너뜀이었습니다. 실패는 기준 커밋에도 있던 저장소 전체 `flake8`·`pep257` 검사입니다. 이번 통합 시험 파일만 검사하면 두 린터를 모두 통과합니다.
- 복구 패치는 `../A_2_Rokey-recovery/stage0-2-reviewed-ae72c1d.patch`에 보관했습니다. Git 미추적 시험 파일을 포함하며, 기준 SHA의 임시 인덱스에서 적용 가능 여부를 확인했습니다. 원격과 기존 작업 폴더는 수정하지 않았습니다.
