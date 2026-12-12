# IBC 탱크와 3스키드 철제 팔레트 V2

`ibc_pallet_preview.usda`를 열어 조립 상태를 확인합니다. `assets/ibc_tank.usda`와 `assets/ibc_pallet.usda`는 개별 참조할 수 있습니다. 탱크 에셋에서 `TopValve`와 `Outlet`을 각각 선택할 수 있습니다. 위쪽 축은 Z이며 길이 단위는 m입니다.

- [SCHÜTZ ECOBULK MX 1000 데이터시트](https://www.schuetz-packaging.net/downloads/datenblaetter-ibc/datenblatt-ecobulk-mx-1000/datasheet-schuetz-ecobulk-mx-en.pdf)를 참고해 둥근 어깨의 HDPE 본체, 아연도금 강관 케이지, 상부 나사식 캡과 정면 하단 배출구를 구성했습니다.
- 팔레트는 국내외 사용 제품 사례인 [SCHÜTZ 3스키드 철제 팔레트 자료](https://www.schuetz-packaging.net/downloads/datenblaetter-ibc/datenblatt-ecobulk-mx-1000-mit-3-kufen-stahlpalette/datasheet-schuetz-ecobulk-mx-3-skid-steel-pallet-en.pdf)의 구조를 참고한 시뮬레이션용 형상입니다.
- 상부 밸브는 사용자가 요청한 시뮬레이션 구성입니다. 밸브 포함 조립 외형은 1,200 × 1,000 × 1,267 mm입니다. 본체 곡면과 부품 치수는 제조사 세부 CAD를 확보하지 않아 근사했습니다.
- OpenUSD에서 상대 참조와 외형 치수를 확인했습니다. 렌더는 USD에서 읽은 형상으로 제작했습니다. Isaac Sim 동작과 창고 배치 간섭은 미검증입니다.
