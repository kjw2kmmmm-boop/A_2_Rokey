# 점성 액체 오염 V2 · 지속 유출

약 1방울/초, 중 5방울/초, 강 50방울/초. 시작 신호 이후 시간 제한 없이 배출하며, 해결 신호가 들어오면 새 방울의 생성을 종료합니다. 떨어지는 중인 방울은 마저 도달하고 웅덩이는 바닥에 남습니다.

## Isaac Sim에서 검토

1. 압축을 풀어 `isaac_sim/assets/contamination/Contamination_Review.usda`를 엽니다.
2. Isaac Sim Script Editor에서 아래 코드를 한 번 실행합니다. 경로는 로컬에 압축을 푼 위치에 맞춥니다.
3. `ReviewCamera`로 장면을 확인합니다. USD 타임라인 대신 Kit 업데이트에서 동작하므로 Play 입력은 필요하지 않습니다.

```python
import sys
sys.path.insert(0, "/압축을/푼/위치/isaac_sim/assets/contamination")
from spill_live import install

spill = install()
spill.start("Medium")  # "Weak" / "Medium" / "Strong"
```

실행 중 Script Editor에서 명령을 추가로 입력할 수 있습니다.

```python
spill.resolve()  # 누출원 해결 신호. 새 방울만 중단
spill.reset()    # 테스트 초기화. 웅덩이와 남은 방울을 비움
spill.detach()   # 현재 제어기 업데이트 종료
```

## 창고 씬에 배치

`Viscous_Spill.usda`를 참조한 뒤 Stage에서 상위 `Spill`의 Translate X·Y·Z를 누출점에 맞춥니다. 현재 검토 씬은 바닥 위 0.35 m에 배치되어 있습니다. 설치 시 실제 경로와 바닥 프림을 지정할 수 있습니다.

```python
spill = install("/World/Spill", floor_path="/World/Floor/Slab")
spill.start("Strong")
```

기본 바닥은 창고의 `/World/Floor/Slab`을 사용하고, 검토 씬에서는 `/World/Floor`를 사용합니다. 다른 씬에서는 수평 USD Cube 바닥 프림을 직접 지정합니다. 씬은 Z-up에 1 unit = 1 m 기준입니다.

방울은 `Spill` 원점의 월드 좌표에서 생성되고, 지정 바닥 윗면에 닿을 때 그 위치에 웅덩이 메시가 형성됩니다. 바닥 표면보다 3 m 위에서 떨어지면 첫 방울은 **생성 후 약 0.78초**에 도착합니다. 방울이 지정 바닥 범위를 벗어나면 웅덩이가 생기지 않습니다. 중간의 IBC·배관과의 충돌은 후속 범위입니다.

`Spill`을 옮기면 이후 생성되는 방울만 새 위치에서 시작합니다. 이미 떨어지는 방울과 기존 웅덩이는 월드 좌표를 유지합니다. `reset()`은 누출을 멈추고 방울과 웅덩이를 비우며 원점의 위치와 높이를 유지합니다. 누출 발생과 해결 신호에는 `start(...)`와 `resolve()`를 연결합니다.

## 시간에 따른 국소 청소

웅덩이는 이어진 메시로 표시합니다. 청소를 켜면 노즐 범위 안의 셀에서 **청소가 작동한 시간만큼** 액체 깊이를 줄입니다. 깊이가 0에 도달한 셀은 오염 영역에서 빠집니다. X·Y와 반경은 월드 좌표계의 m 단위이며, `depth_rate`는 초당 제거 깊이(m/s)입니다.

```python
spill.resolve()  # 필요할 때 누출원을 먼저 차단
spill.begin_cleaning(x=4.0, y=2.0, radius=0.08, depth_rate=0.0005)
# 이 상태에서 청소가 계속됩니다. 이동하는 노즐은 좌표를 다시 넘깁니다.
```

청소를 멈출 때는 Script Editor에서 `spill.end_cleaning()`을 별도로 실행합니다.

예시 제거 속도는 0.5 mm/s입니다. 새 액체가 유입되지 않고 주변과의 액체 이동을 무시하면, 2 mm 깊이의 셀은 1초 후 1.5 mm, 2초 후 1.0 mm가 되고 약 4초 후 비게 됩니다. 인접 액체가 퍼지거나 누출이 계속되면 시간이 달라질 수 있습니다. 바닥의 표시 메시는 얇은 막 임계값에 도달하면 먼저 사라질 수 있습니다. 로봇 제어는 청소가 켜진 동안 노즐이 지나가는 월드 위치를 전달하고, 청소를 끌 때 `end_cleaning()`을 호출합니다. `reset()`은 청소도 중단하며 누출원 위치는 유지합니다.

## Isaac Sim UI 계획

Stage에서 `Spill`을 배치하고, 오염 제어 패널에서 **강도 선택 · 시작 · 누출 중단 · 리셋**을 조작하는 방식으로 계획합니다. 같은 위치에서 강도만 바꿔 반복 검토할 수 있도록 리셋은 원점 좌표를 유지합니다. 현재 조작은 Script Editor에서 실행합니다.

## 검증 범위

OpenUSD에서 3 m 낙하, 세 강도별 41초 방출, 해결 신호, 원점을 옮겨도 기존 웅덩이가 유지되는 동작, 리셋 후 좌표 유지, 바닥 외부에서의 메시 미생성을 확인했습니다. Isaac Sim 화면 및 외부 로봇 신호 연결은 별도 검증 대상입니다. 퍼짐과 점도는 시각 검토용입니다.

### 누출원 높이를 3 m로 바꾸는 예

창고 바닥 윗면의 월드 Z가 0 m라면, Stage에서 `/World/Spill`을 선택하고 Move 도구를 World 기준으로 설정해 원점의 월드 Z를 3 m로 맞춥니다. 부모 변환이 없는 경우 Property에서 Translate Z를 3으로 입력해도 됩니다. X·Y는 실제 배관 또는 IBC의 누출 위치에 맞추고, `floor_path`는 창고 바닥으로 지정합니다. `spill.reset()` 후 같은 원점에서 다시 시작할 수 있습니다.
