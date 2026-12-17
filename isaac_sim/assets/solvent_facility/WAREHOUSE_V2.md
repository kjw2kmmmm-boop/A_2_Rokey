# 창고 v2 (2D도면 V2)

기존 창고(12 m × 7 m)는 그대로 두고, 새 도면 기준 창고를 별도 파일로 만들었다.
Isaac Sim 5.1에서 `isaac_sim/scenes/solvent_warehouse_v2.usda`를 연다.

| 파일 | 내용 |
|---|---|
| `solvent_floor_scene_v2.usda` | 바닥 14 m × 9 m, 벽, 서쪽 문(y 4.5 m, 폭 2.5 m), 조명, CCTV, 안전 설비, 대기 구역, 기준 위치(`/World/Zones`) |
| `assets/floor_markings_v2.usda` | 안전선(높이 0.0005 m, 광택 없음). 노랑 = 안전선·중심선·지게차 보관소, 주황 = 정리·대기 구역, 흰색 = IBC 자리. `build_floor_markings_v2.py`로 다시 만든다 |
| `../../scenes/solvent_warehouse_v2.usda` | IBC 8기, 작업장 a/b, 회전 배관, 상태 LED |

## 좌표 (원점 남서쪽 바닥 모서리, +X 동쪽, +Y 북쪽, m)

- 보관 IBC 중심: x = 3.1, 4.8, 6.5, 8.2 / 북쪽 줄 y = 8.0, 남쪽 줄 y = 1.0 (남쪽 줄은 180° 회전, 하부 밸브가 통로 쪽)
- 작업장: a = `/World/IBC/Filling/North_4` (11.2, 8.0), b = `/World/IBC/Filling/South_4` (11.2, 1.0)
- 주 통로: y 3.8 ~ 5.2, 중심선 y 4.5
- 회전점: 칸 5곳 (3.1, 4.5), (4.8, 4.5), (6.5, 4.5), (8.2, 4.5), (11.2, 4.5)와 보관소 통로 (1.3, 4.5) → `/World/Zones/TurnPoints`
- 지게차 보관소: x 0 ~ 2, y 6 ~ 9 (노란 경계선과 지게차 바닥 그림) → `/World/Zones/ForkliftParking`
  - 보관소 통로: x 0.6 ~ 2.0, 중심선 x 1.3
- 중심선(주 통로, 칸, 보관소 통로)은 모두 노란 점선이다.
- 지게차 시작 자세: (1.8, 4.5), 동쪽을 봄. 보관소 통로 회전점에서 동쪽으로 0.5 m → `/World/Zones/ForkliftStart`
- 마스터 로봇 대기: a 옆 (13.25, 8.0), b 옆 (13.25, 1.0). b 옆은 b 작업 중 대기 장소
- 지게차 4단계 대기 자세: n_4 회전점 (8.2, 4.5), 동쪽을 봄 → `/World/Zones/ForkliftWait`

## a/b 열 공유 규칙 (지게차·마스터)

a/b 열(x 10.5 ~ 11.9)은 지게차 도킹·회전과 마스터 상부 밸브 작업이 겹치는 곳이다. 가상 측정(2026-12-17) 기준이다.

- 지게차 실측: 길이 2.43 m, 폭 0.90 m, 높이 2.38 m. 제자리 회전 반지름 약 1.43 m(포크 쪽 바퀴축 중심 추정), 회전 중 밀림 최대 0.36 m를 더하면 약 1.8 m.
- a/b 회전점 (11.2, 4.5)에서 회전하면 y 3.1 ~ 5.9, x 9.8 ~ 12.6을 쓴다(밀림 포함 y 2.7 ~ 6.3, x 9.4 ~ 13.0).
- 마스터 상부 밸브 정지점: A (11.24, 6.80), B (11.16, 2.20). 몸체 반 크기 0.466 m × 0.395 m.
- TM 구역 예약(한 구역에는 한 대만): `A 앞`(y 5.2 ~ 8.6), `B 앞`(y 0.4 ~ 3.8), `a/b 회전점`(위 회전 범위).
  - 지게차가 a/b 회전점에서 회전할 때 마스터는 B 정지점에 **서서 작업하는 것은 된다**(회전 범위와 약 0.4 m 떨어짐). 다만 밀림이 크면 약 4 cm까지 좁아지므로 B 정지점은 회전점 쪽으로 더 다가가지 않는다.
  - 회전 중에는 마스터가 A ↔ B로 **이동하지 않는다**.
- 마스터의 A ↔ B 이동은 동쪽 통로(x 11.9 ~ 14)로만 한다. x 11.2를 따라 곧게 가지 않는다.
- 지게차는 4단계에서 a/b 열에 머물지 않고 `ForkliftWait`에서 기다리며, a 인양 때만 들어간다. 마스터가 A 정지점을 떠난 뒤에 출발한다.
- 배관: 펼친 커플러 아래 끝 z 1.37 m(연결 1.247 m), IBC 윗면 1.267 m. IBC를 들 때는 배관이 접혀 있어야 한다(접힌 배관은 IBC에서 0.25 m 떨어짐).

## 설정 파일 (v2용 사본)

`src/solvent/config/`의 `valves_v2.yaml`, `facility_slots_v2.yaml`, `leak_detector_v2.yaml`은 성우님 `shin_cleaning`(12-17) 설정에서 좌표만 v2로 옮긴 사본이다. 기존 창고(v1)는 원본 파일을 그대로 쓴다.

- `valves_v2.yaml`: 북쪽 줄 밸브 8개의 탱크 위치·회전축·정지점 y +2 m, 작업장 A (11.2, 8.0)·B (11.2, 1.0). 남쪽 줄은 그대로.
- `facility_slots_v2.yaml`: 북쪽 줄 y 8.0, A (11.2, 8.0), B (11.2, 1.0).
- `leak_detector_v2.yaml`: 탱크 감시 중심, CCTV 위치(북서 y +2, 북동 x·y +2, 남동 x +2).
- 쓰는 방법: `amr_control_node`는 `valves_file` 파라미터로 `valves_v2.yaml`을 준다. 지게차 어댑터는 `load_facility_slots()`에 `facility_slots_v2.yaml` 경로를 넘긴다. leak detector는 launch에서 `leak_detector_v2.yaml`을 넘긴다.
- Isaac `valve_sim_setup.py`는 `valves.yaml` 경로가 코드에 고정돼 있어 v2에서는 경로를 바꿔야 한다(성우님 파일).
- 확인: `shin_cleaning`의 `load_operate_specs`, `load_tank_places`, `load_facility_slots`로 읽힘(밸브 16개). 원본과 같은 결과다.
- 정리 구역: x 0 ~ 2, y 0 ~ 2 (빈 팔레트, 유출 대응 키트만 배치)

기존 창고와 비교하면 남쪽 줄 IBC는 위치가 같고, 북쪽 줄은 +2 m, 통로 중심은 +1 m, a/b는 x +0.8 m 옮겨졌다.

## 시작 상태

- 900 L: n_1(`Storage/North_1`), s_1 ~ s_4(`Storage/South_1~4`). `Base/Fill`에 주입 에셋과 같은 이름의 값(`fill:volumeLiters` = 900, `fill:complete` = true)과 질량 1031.73 kg만 둔다. 탱크가 불투명해 액면이 보이지 않으므로 20 MB 주입 애니메이션(`IBC_Fill_900L_90s.usda`)은 참조하지 않는다.
- 빈 통: n_2 ~ n_4. 작업장 a, b는 비어 있다.
- 배관은 `PipePose = Folded`.

## 상태 LED

배관의 수동 밸브(`ValveBody`, `ValveHandle`, `ValveMount`)는 비활성화하고, 같은 자리 배관 위에 붉은 LED를 달았다.

- 경로: `/World/IBC/Filling/{North_4|South_4}/SwingFill/StatusLed`
- 켜짐 = 주입 중, 꺼짐 = 정지. 켤 때 `led:on`을 true로 바꾸고 `LensOn`의 visibility를 `inherited`로 바꾼다.
- 주입 마무리 순서(인터록): 목표 수위 → LED 꺼짐 → 마스터 상부 밸브 잠금 → 커플러 올라감 → 배관 접힘 → 지게차 포크 투입

## 확인한 것과 못 한 것

- 확인: Isaac Sim 5.1 Python으로 열어 참조 파일 미해결 0건(`UsdUtils.ComputeAllDependencies`), 물리 300 스텝 재생 시 IBC 이동·NaN 없음, 위 좌표, IBC 외형이 도면 칸(1.2 m × 1.0 m)과 일치, 시작 수위.
- 미확인: Play 상태의 물리 접촉, 지게차·마스터 로봇 주행, LED 발광 렌더 모양.
- `scripts/lever_valve_scene.py`는 `ValveBody`/`ValveMount`를 찾으므로 v2 씬에는 쓰지 않는다.
