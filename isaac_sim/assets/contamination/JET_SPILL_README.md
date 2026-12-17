# 수평 포물선 유출 에셋 (`Jet_Spill`)

IBC 탱크 **바텀 레버(`BottomHandle`, `0° ~ -90°`)** 개도에 따라 지면과 수평으로 발사되어 포물선을 그리며 낙하하는 유출 에셋입니다.  
기존 `Viscous_Spill.usda` / `spill_live.py`와 충돌하지 않도록 별도 파일로 분리되어 있습니다.

## 파일 구성

- `Jet_Spill.usda`: 수평 분사용 USD 에셋 (`LiquidMaterial`, `Puddle` 메쉬, `Droplets` PointInstancer)
- `jet_spill_live.py`: 포물선 궤적·누적 바닥 오염 메쉬 계산 및 라이브 컨트롤러
- `horizn_spill_north1.py`: `ridgeback_m0609_navigation.usda`의 `North_1` IBC 하단 밸브(`BottomHandle`) 연동 실행 스크립트

## 바텀 레버 각도별 동작

분출은 개방각 12° 이하에서 멈추고 15° 이상에서 시작합니다. 그 사이에서는 직전 상태를 유지합니다. 이 값은 시각 효과 전용입니다. 실제 각도는 물리 관절에서 확인하세요.

| 바텀 레버 각도 | 사거리 | 파티클 오차 반경 |
|---|---|---|
| 0° | 신규 분출 정지 | 0 m |
| -45° | 0.5 m | 0.15 m |
| -90° | 1.0 m | 0.30 m |

기존 spill_live.py의 격자 모델로 착지 흔적을 누적합니다. 첫 착지부터 시뮬레이션 3초 후에는 기존 오염 셀에만 추가하며 표시 높이는 최대 2 mm입니다. 시연용 제한으로 유량 보존 계산에는 사용할 수 없습니다. 밸브를 닫으면 공중에 남은 방울은 착지하고 바닥 오염은 유지됩니다. 초기화하려면 reset()을 사용하세요.

## Isaac Sim 실행 방법 (`ridgeback_m0609_navigation` 기준)

`ridgeback_m0609_navigation.usda`를 연 상태에서 **Script Editor**에 아래 코드를 실행합니다.

```python
import sys
sys.path.insert(0, "/로컬/저장소/isaac_sim/assets/contamination")
import horizn_spill_north1

# North_1 검증 + /World/JetSpill 배치 + BottomHandle 자동 연동 시작
ctrl = horizn_spill_north1.run_demo(30)  # 인자 없이 run() 하면 현재 레버 각도 추종

# 테스트용 편의 함수
horizn_spill_north1.set_angle(-45.0)  # 0.5m 사거리 확인
horizn_spill_north1.set_angle(0.0)    # 신규 분출 정지 확인
horizn_spill_north1.stop()            # 누출 중단
horizn_spill_north1.reset()           # 초기화
```

## 일반 씬 배치 (`jet_spill_live.py` 직접 사용)

```python
import sys
sys.path.insert(0, "/로컬/저장소/isaac_sim/assets/contamination")
from jet_spill_live import install

jet = install("/World/JetSpill", floor_path="/World/Floor/Slab", bottom_handle_path="/World/IBC/Storage/North_1/BottomHandle")
jet.start()
```
