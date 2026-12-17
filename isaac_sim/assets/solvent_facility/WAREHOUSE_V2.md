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

- 확인: Isaac Sim 5.1 Python으로 열어 구성 오류 0건, 위 좌표, IBC 외형이 도면 칸(1.2 m × 1.0 m)과 일치, 시작 수위.
- 미확인: Play 상태의 물리 접촉, 지게차·마스터 로봇 주행, LED 발광 렌더 모양.
- `scripts/lever_valve_scene.py`는 `ValveBody`/`ValveMount`를 찾으므로 v2 씬에는 쓰지 않는다.
