# IBC 주입 / 수동 밸브 검토 에셋 (수정본)

이 패키지는 기존 원본 IBC 탱크와 팔레트의 외형을 보존하며 Stem 중심의 수동 밸브, 중공 배관 및 시간 기반 주입 표현을 추가한다. 원본 저장소를 덮어쓰지 말고 별도 폴더에서 먼저 검토한다.

## 실행

1. 압축을 풀고 `isaac_sim/assets` 이하 폴더 구조를 유지한다.
2. Isaac Sim 5.1에서 `isaac_sim/assets/ibc_fill/IBC_Fill_Review.usda`를 연다. 액체 애니메이션 `.usda`도 포함되어 있어 재생성은 필요 없다.
3. Stage에서 `/World/IBC`를 선택하고 F로 맞춘다. 타임라인 0에서 Play한다.
4. `/World`의 `IBC_View` Variant Set에서 Inspection(반투명, 내부 액면/파티클)과 Operation(불투명, 내부 표현 숨김)을 전환한다. 생성점이 배관 내부인 요구사항에 따라 Operation의 파티클은 배관 위가 아닌 상부 목 내부에 있다.
5. 생성 파일이 필요할 경우 `python3 build_fill.py`로 다시 생성할 수 있다. 표준 Python만 필요하며 Review 파일은 덮어쓰지 않는다.

## 구조 변경

- `/World/IBC/Base`: 탱크와 팔레트의 공통 강체 및 floating-base articulation root. 기존 본체 경로 변경에 주의한다.
- `/World/IBC/TopHandle`: 상부 Stem, Lever, LeverGrip을 하나의 가동 강체로 구성. Stem 로컬 X축, 조립체 좌표 (0,-0.035,1.224) m, 방향 -Y. 회전 후보 범위 0~90°.
- `/World/IBC/BottomHandle`: 하부 Stem, Lever, LeverGrip. Stem 로컬 Z축, 조립체 좌표 (0,-0.449,0.347) m, 방향 +Z. 회전 후보 범위 -90~0°.
- `/World/IBC/Joints`: 회전 관절. position drive 없음. 정지 마찰 1.0 N·m, 운동 마찰 0.6 N·m, 점성 마찰 0.01 N·m·s/deg, max joint velocity 90 deg/s. 그리퍼 접촉 재질은 정지/운동 계수 0.8/0.6. 실제 로봇 및 밸브의 실측값이 아닌 초기 튜닝값이다.
- 관절 마찰은 PhysxJointAxisAPI:angular 사용(Omni Physics 107.3 문서 기준). articulation 내부 충돌은 비활성화되어 있으며 외부 그리퍼와의 접촉은 충돌체로 처리하도록 작성했다. 회전 제한과 실제 접촉은 Isaac Sim에서 검증해야 한다.
- 원본 탱크 내부의 TopValve/Outlet 아래 Stem과 Lever는 조립체 가동 링크로 이동했다. 독립 `ibc_tank.usda` 대신 `ibc_pallet_preview.usda`를 조립 에셋으로 사용한다.

## 배관

- 상부 FillNeck, FillLid/Cap, TopValve/Adapter, Body, OutletNeck의 보어 Ø40 mm. 원본 외경과 길이 유지. FillNeck-입구 뚜껑 사이 원래 모델에 존재하던 2 mm 간격은 유지했다.
- 하부 Outlet/Flange, ValveBody, Cap의 보어 Ø56 mm. Cap도 사용자가 요청한 관통 형상으로 변경했다.
- 각 배관은 48분할 중공 렌더 메시와 16개의 분할 convexHull 벽 충돌체로 구성한다. 본체 탱크의 기존 convexHull 충돌체는 유지하며, 파티클은 물리 유체가 아니므로 탱크 내부 충돌과 무관하다. 하부 탱크 벽과 내부의 완전한 유체 통로/차단 기구는 구현 범위가 아니다.

## 주입

- 공칭 1000 L, 목표 900 L, 10 L/s, 90초 주입 + 2초 완료 유지.
- 생성점 `/World/IBC/Base/Fill/Emitter` : 조립체 (0,0,1.252) m, 상부 OutletNeck의 내부 중앙. -Z 낙하, 500개/s, 표시 반경 최대 13 mm, 입자 직경 6 mm. 액면에 닿으면 제거한다. 90초에는 표시 파티클도 종료한다.
- 액면은 실제 InnerBottle의 단면을 추출하고 2% 안쪽으로 축소한 근사 메시로 표현한다. 원본 형상에서 근사 내부 용량은 약 750.38 L이므로 공칭 용량과 기하학적 실체적은 다르다. 액면은 공칭 용량 비율(900/1000)에 대응하는 시각적 체적 기준이고 질량/표시량은 공칭 값 기준이다. 원본 IBC 외형의 스케일은 수정하지 않았다.
- `/World/IBC/Base/Fill`의 `fill:volumeLiters`, `fill:complete` : 0/45/90초 = 0/450/900 L.
- 액면·파티클은 시간 기반 애니메이션이며 출렁임, 실제 유체 충돌, 밸브 개폐 연동, 배출, ROS 2 연동은 미구현이다.

## 질량

손잡이 링크 0.15 kg 및 0.12 kg을 포함한 공칭 총질량 = 60 + 1.08 × L kg. Base는 59.73 kg에서 1031.73 kg으로 증가한다. 합계 0/45/90초 = 60/546/1032 kg. USD 질량 시간 샘플은 포함하되 PhysX live mass 적용은 기존과 같이 Play 전 Script Editor에서 수행한다.

```python
import sys
sys.path.insert(0, "/실제/압축해제/isaac_sim/assets/ibc_fill")
from ibc_live_mass import install
if "ibc_mass_link" in globals():
    ibc_mass_link.close()
ibc_mass_link = install()
```

Play 이후 `print(ibc_mass_link.get_mass_kg())`는 본체와 손잡이의 합계 질량을 반환한다. 실제 무게중심/관성의 주입량 연동은 기존 README와 같이 범위 밖이다.

## 검증 상태

파일 참조, 작성한 메시의 정점/면 인덱스, 입자 시계열, 원본 Stem 치수 및 joint anchor를 정적 검사하였다. 작업 환경에 pxr/Isaac Sim이 없어 USD 파서 검사, PhysX 관절·마찰·그리퍼 접촉, 라이브 질량 변경을 실행 검증하지 못했다. `validate_stage.py`를 Isaac Sim Script Editor에서 실행하여 composition/schema/anchor를 확인할 수 있다. 수치와 관절 제한은 초기 시험값이며 실제 시뮬레이션에서 확인 후 조정한다.
