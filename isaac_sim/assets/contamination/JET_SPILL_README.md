# 수평 포물선 유출 에셋 (`Jet_Spill`)

IBC 탱크 **바텀 레버(`BottomHandle`, `0° ~ -90°`)** 개도에 따라 지면과 수평으로 발사되어 포물선을 그리며 낙하하는 유출 에셋입니다.  
기존 `Viscous_Spill.usda` / `spill_live.py`와 충돌하지 않도록 별도 파일로 분리되어 있습니다.

## 파일 구성

- `Jet_Spill.usda`: 수평 분사용 USD 에셋 (`LiquidMaterial`, `Puddle` 메쉬, `Droplets` PointInstancer)
- `jet_spill_live.py`: 공용 수평 포물선 컨트롤러
- `horizn_spill_north1.py`: `ridgeback_m0609_navigation.usda`의 `South_2` IBC 하단 밸브(`BottomHandle`) 연동 실행 스크립트

## 현재 반영된 동작 규격 (`horizn_spill_north1.py`, `South_2` 기준)

- **대상 IBC**: `/World/IBC/Storage/South_2` (`(4.80, 1.00, 0)`, `rotateZ = 180°`)
- **분출구 위치 / 방향**: `(4.80, 1.52, 0.462)`, `rotateZ = +90°` (통로 `+Y` 방향)
- **누출 위치 및 크기 (팀원 규격 반영)**:
  - 누출 중심: `(4.80, 2.70)` (탱크 앞면 `y = 1.50`에서 통로 쪽 `1.2 m`)
  - `X` 폭: `0.40 m` (`4.60 ~ 5.00`, 로봇 주차 오차를 감안해 허용 상한 `0.46 m` 이내로 제한)
  - `Y` 길이: `1.00 m` (`2.20 ~ 3.20`)
  - 바닥 메쉬 높이: `Z = 0.0055 m` (`FloorMarkings` 윗면 `0.0045 m`를 덮도록 설정)
- **밸브 각도 연동**:
  - `0° ~ -32.9°`: 분출되지 않음 (닫힘 상태)
  - `-33° ~ -90°`: 포물선 분출 시작 (방울 반지름 `0.009 m`, `45 drops/s`), 중심에서 바깥으로 타원 형태로 점진 확산
  - 밸브를 다시 잠그면(`> -33°`) 새 분출만 중단되고 바닥 메쉬는 유지됨 (`reset()` 시에만 초기화)

## Isaac Sim 실행 방법 (`ridgeback_m0609_navigation` 기준)

`ridgeback_m0609_navigation.usda`를 연 상태에서 **Script Editor**에 아래 코드를 실행합니다.

```python
import sys
sys.path.insert(0, "/로컬/저장소/isaac_sim/assets/contamination")
import horizn_spill_north1

# South_2 검증 + /World/JetSpill 배치 + BottomHandle 자동 연동 시작 (기본 0도)
ctrl = horizn_spill_north1.run()

# 테스트용 편의 함수
horizn_spill_north1.set_angle(-90.0)  # 최대 개방 분출 확인
horizn_spill_north1.set_angle(0.0)    # 밸브 잠금 (새 분출 중단, 메쉬 유지)
horizn_spill_north1.stop()            # 누출 중단
horizn_spill_north1.reset()           # 초기화
```

## 팀원과 추가 연동 필요 사항

- 현재 `horizn_spill_north1.py`는 `South_2` 1대 기준 테스트/검증용 스크립트로 작성되어 있습니다.
- `isaac_sim/scripts/leak_scenario.py`의 `/sim/leak_command` 토픽(길쭉한 타원 크기 전달 방식, 북/남 전체 탱크 다중 배치 및 청소 연동)은 팀원 코드와 맞춰 추후 연결이 필요합니다.
