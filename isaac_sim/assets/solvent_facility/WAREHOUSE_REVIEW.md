# 창고 에셋 검토본

Isaac Sim 5.1에서 `isaac_sim/scenes/solvent_warehouse.usda`를 열어 창고만 확인하거나,
`isaac_sim/scenes/forklift_navigation_review.usda`로 지게차 통합 씬을 엽니다.

- 보관 IBC 8기와 공석 A/B가 있습니다. 이동한 중심은 A (10.4, 6.0) m, B (10.4, 1.0) m입니다.
- 신규 배관은 `/World/SwingFillA`와 `/World/SwingFillB`입니다. `PipePose` 속성은 `Folded`,
  `Extended`, `Connected`이며 기본값은 `Folded`입니다. 전환 전에는 Stop 상태로 둡니다.
  기존 A/B 고정 배관과 밸브는 중복 충돌을 피하기 위해 비활성화했습니다.
- A 배관 고정 인입은 X=9.4 m, 상부 중심 Z=2.7 m, 밸브 중심 X=9.7 m, Z=1.7 m입니다.
  기존 검토용 회전 배관 형상과 충돌 모델을 재사용하고 주요 중심 좌표를 DWG v2에 맞췄습니다.
- 상부 주입구는 수직 방향을 유지합니다. 레버와 `TopValve/RobotApproach`,
  `TopValve/LeverGrip`은 통로를 향합니다. 마커는 로봇 접근 확인용이며 물리 밸브 구동이나
  접근 경로 계획은 포함하지 않습니다.
- OpenUSD에서 전체 보관 IBC의 접근 방향과 A/B의 접힘 및 연결점을 확인했습니다.
  실제 PhysX 접촉, 로봇 작업 거리와 구동은 Isaac Sim에서 추가 확인해야 합니다.
