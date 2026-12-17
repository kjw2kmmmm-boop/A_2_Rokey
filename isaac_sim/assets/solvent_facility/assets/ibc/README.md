# IBC pallet assembly
Open `ibc_pallet_preview.usda` as the complete dry IBC assembly. `Base` contains tank and pallet, `TopHandle` and `BottomHandle` are separate articulation links, and `Joints` contains the two Stem-based passive revolute joints. For animated fill open the sibling `ibc_fill/IBC_Fill_Review.usda` under `isaac_sim/assets`. See that README for migration paths, assumptions, and validation limitations.

## 2026-12-17 수정본 (하부 밸브 위치 반영)

- `assets/ibc_tank.usda`, `ibc_pallet_preview.usda`는 유출 에셋(`contamination/Jet_Spill`) 작업과 함께 만든 수정본이다. 하단 `Outlet`/`BottomHandle` 높이와 관절 앵커를 맞췄다.
  - 조립체 기준 하부 밸브(`BottomHandle`) 위치: (0, -0.49, 0.51) m. 이전 (0, -0.449, 0.347) m.
- `ibc_tank.usda`에서 Isaac 편집기가 함께 저장한 내용은 지웠다. 형상에는 영향이 없다.
  - 레이어 머리말의 카메라·렌더 설정(`customLayerData`)
  - 파일 끝의 `/Render` 블록(RenderProduct, RenderSettings)
  - 참조로 쓰일 때는 적용되지 않는 내용이라 동작은 같고, 파일만 가벼워진다.
- 창고 v2 배치는 `../../WAREHOUSE_V2.md`를 본다.
