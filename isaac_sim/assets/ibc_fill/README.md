# Isaac Sim IBC 주입 검토 에셋

Git 체크아웃에서는 먼저 이 디렉터리에서 OpenUSD Python(`pxr`)으로 `python build_fill.py`를 실행하여 주입 애니메이션 USD를 생성합니다.
## 실행

1. ZIP을 풀고 폴더 구조를 유지합니다.
2. Isaac Sim에서 `IBC_Fill_Review.usda`를 엽니다.
3. IBC가 화면 밖에 있으면 Stage에서 `/World/IBC`를 선택하고, 뷰포트에 포커스를 둔 뒤 **F**로 맞춥니다.
4. 타임라인을 0으로 돌리고 **Play**를 누릅니다. 충전 속도는 시뮬레이션 시간 기준입니다. 타임라인을 직접 이동해 중간 상태도 확인할 수 있습니다.
5. Stage에서 `/World`를 선택하고 Property의 Variant Sets에서 `IBC_View`를 바꿉니다.

| 보기 | 표시 |
| --- | --- |
| Inspection (기본) | 반투명 탱크, 내부 낙하 파티클, 상승하는 액면 |
| Operation | 불투명 탱크, 상부 유입구 위의 짧은 주입 흐름 |

## 주입 설정

| 항목 | 값 |
| --- | --- |
| IBC 공칭 용량 | 1,000 L |
| 목표 주입량 | 900 L |
| 소요 시간 | 90초, 이후 2초 동안 완료 장면 유지 |
| 가상 유량 | 10 L/s |
| 표시 파티클 | 초당 500개 생성, 액면에 닿으면 사라짐 |
| 중간 확인 | 45초 450 L, 90초 900 L |
| 용량 및 완료 상태 | `/World/IBC/Fill`의 `fill:volumeLiters`, `fill:complete` |

`IBC_Fill_900L_90s.usd`는 독립 유체 레이어입니다. IBC 팔레트 조립체 기준 원점에 붙여 사용하며, 주입구 중심은 조립체의 로컬 X=0, Y=0, Z=1.267 m에 맞췄습니다. 레이어에는 타임라인 애니메이션이 들어 있습니다. 설정값 변경이 필요하면 함께 제공한 `build_fill.py`에서 변경 후 OpenUSD Python(`pxr`)으로 다시 생성합니다. 생성 대상 USD가 이미 있는 경우 작업 브랜치에서 이 디렉터리로 이동해 실행합니다.

액면은 IBC 내부를 근사한 메시입니다. 주입량은 시간 기반으로 계산하며, 파티클은 시각 효과입니다. 출렁임, 실유량 센서, 밸브·ROS 2 시작/정지 연동은 추후 통합 항목입니다. 창고 외부 오염 에셋과 별개입니다.

## IBC와 팔레트의 강체 질량

`/World/IBC`가 팔레트와 IBC의 단일 강체입니다. 밀도는 1.08 kg/L이며
총질량은 60 kg + 주입량(L) × 1.08 kg/L입니다. USD 질량 샘플은
0초 60 kg, 45초 546 kg, 90초 이후 1,032 kg입니다. 장면에 검토용 바닥과 중력이 포함됩니다.

Isaac Sim 5.1에서 실행 중인 PhysX 강체에도 질량을 보내려면, 장면을 연 상태에서
Play 전에 Script Editor로 아래 코드를 한 번 실행합니다. 경로를 실제 압축 해제 위치로 바꿉니다.

```python
import sys
sys.path.insert(0, "/압축을/푼/실제/폴더")
from ibc_live_mass import install

if "ibc_mass_link" in globals():
    ibc_mass_link.close()
ibc_mass_link = install()
```

Play 후 질량 확인은 Script Editor에서 `print(ibc_mass_link.get_mass_kg())`를 실행합니다.
검토 씬에서 위 절차를 사용하며, 지게차 통합 씬에는 해당 IBC와 주입 레이어를 연결해야 합니다.
질량만 연동합니다. 액체의 무게중심 이동, 관성 변화, 출렁임은 모델링하지 않습니다.
