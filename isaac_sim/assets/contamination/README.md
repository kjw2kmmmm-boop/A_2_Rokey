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

## 창고 씬 연동

`Viscous_Spill.usda`를 바닥 기준 원점에 참조하고, 실제 프림 경로를 `install("/World/장면의/Spill")`에 넘깁니다. 이후 상태 머신에서 누출 발생 이벤트에 `start(...)`, 수리 성공 이벤트에 `resolve()`를 연결합니다. 제어기는 USD의 `spill:severity`와 `spill:leaking` 속성도 읽습니다. 식별이나 수리 판정은 상위 시스템에서 담당합니다.

방울 낙하 높이는 0.35 m이고, 퍼짐과 점도는 시각 검토용입니다. 바닥은 에셋 로컬 Z=0으로 가정합니다. 용량 증가에 대응해 웅덩이 격자가 확장되므로 장시간 강한 누출에서는 갱신 비용이 증가할 수 있습니다. 이 에셋은 Kit 스크립트 실행이 필요하며, USD를 여는 것만으로 누출이 시작되지는 않습니다.

OpenUSD로 세 강도를 각각 42초 동안 검증했습니다. 해결 후 방울 생성 중단, 웅덩이 잔존, 초기화를 확인했습니다. Isaac Sim UI에서의 재생과 상위 시스템 연동은 별도 검증 대상입니다.
