# 수평 포물선 유출 에셋 (`Jet_Spill`)

IBC 탱크 **바텀 레버(`BottomHandle`, `0° ~ -90°`)** 개도에 따라 지면과 수평으로 발사되어 포물선을 그리며 낙하하는 유출 에셋입니다.  
기존 `Viscous_Spill.usda` / `spill_live.py`와 충돌하지 않도록 별도 파일로 분리되어 있습니다.

## 파일 구성

- `Jet_Spill.usda`: 수평 분사용 USD 에셋 (`LiquidMaterial`, `Puddle` 메쉬, `Droplets` PointInstancer)
- `jet_spill_live.py`: 포물선 궤적·비누적 바닥 원형 메쉬 계산 및 라이브 컨트롤러
- `horizn_spill_north1.py`: `ridgeback_m0609_navigation.usda`의 `North_1` IBC 하단 밸브(`BottomHandle`) 연동 실행 스크립트

## 바텀 레버 각도별 동작

| 바텀 레버 각도 | 사거리 (`R`) | 파티클 오차 반경 | 바닥 원형 메쉬 반지름 |
|---|---|---|---|
| `0°` (닫힘/최소) | `0.0 m` (수직 낙하) | `0.0 m` | `0.015 m` |
| `-45°` | `0.5 m` | `0.15 m` | `0.10 m` |
| `-90°` (최대 개방) | `1.0 m` | `0.30 m` | `0.20 m` |

- 바닥 메쉬는 누적 성장하지 않으며, 파티클이 닿은 위치에 현재 레버 개도에 비례한 일정 반지름의 원형 메쉬가 생성됩니다(수명 `1.0 s`, 최대 `24`개 유지).

## Isaac Sim 실행 방법 (`ridgeback_m0609_navigation` 기준)

`ridgeback_m0609_navigation.usda`를 연 상태에서 **Script Editor**에 아래 코드를 실행합니다.

```python
import sys
sys.path.insert(0, "/로컬/저장소/isaac_sim/assets/contamination")
import horizn_spill_north1

# North_1 검증 + /World/JetSpill 배치 + BottomHandle 자동 연동 시작
ctrl = horizn_spill_north1.run(initial_angle_deg=-90.0)  # 인자 없이 run() 하면 현재 레버 각도 추종

# 테스트용 편의 함수
horizn_spill_north1.set_angle(-45.0)  # 0.5m 사거리 확인
horizn_spill_north1.set_angle(0.0)    # 0m 수직 낙하 확인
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
