"""
창고 씬의 탱크 4개를 불량 에셋으로 바꿔 보여 준다 (학습한 모델 확인용, Isaac Sim 5.x).

실행: tetete/6_ibc_defects_remotely.py 의 'show', 또는 solvent_warehouse.usda 를 열고 Script Editor → Run.
나머지 탱크는 멀쩡한 채로 두므로 '불량 없음'을 맞히는지도 같이 볼 수 있다.
세션 레이어만 바꾼다. 되돌리기: import ibc_defect_show; ibc_defect_show.restore()  (씬을 다시 열어도 된다)
"""
from pathlib import Path
import sys

STORAGE = '/World/IBC/Storage'
DEFECT_TANKS = {'North_2': 'ibc_stain', 'North_4': 'ibc_yellowing',
                'South_3': 'ibc_dent', 'South_1': 'ibc_all'}
DEFECT_FOLDER = 'assets/solvent_facility/assets/ibc/defects'


def _edit_references(change) -> None:
    from isaac_common import usd_utils
    from pxr import Usd
    stage = usd_utils.get_stage()
    prims = {name: stage.GetPrimAtPath(f'{STORAGE}/{name}') for name in DEFECT_TANKS}
    missing = [name for name, prim in prims.items() if not prim.IsValid()]
    if missing:
        raise RuntimeError(f'씬에 탱크가 없습니다: {missing}. solvent_warehouse.usda 를 열었는지 확인하세요')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for name, prim in prims.items():
            change(name, prim.GetReferences())


def make_bottles_opaque(stage, bottles) -> list:
    """
    통 재질을 불투명하게 바꾸고 바꾼 속성들을 돌려준다 (부르는 쪽이 세션 레이어를 고른다).

    에셋의 불투명도 0.92 그대로면 Isaac 이 통 바로 앞의 물체(얼룩·황변·배출구 레버)를 검게 그린다
    (2026-12-15 Isaac 5.1 RaytracedLighting 에서 확인). 학습과 확인 때 모두 같게 맞춘다.
    """
    changed = []
    for bottle in bottles:
        path = bottle.GetParent().GetPath().AppendPath('Looks/IBCWhite/Surface')
        attribute = stage.GetPrimAtPath(path).GetAttribute('inputs:opacity')
        if not attribute:
            raise RuntimeError(f'통 재질을 찾지 못했습니다: {path}')
        attribute.Set(1.0)
        changed.append(attribute)
    return changed


def _all_bottles(stage) -> list:
    from isaac_common import usd_utils
    return usd_utils.find_prims(stage, '/World', predicate=lambda p: p.GetName() == 'InnerBottle')


def show(isaac_sim_dir: Path) -> None:
    """DEFECT_TANKS 의 탱크를 불량 에셋으로 바꾼다."""
    from isaac_common import usd_utils
    from pxr import Sdf, Usd
    folder = Path(isaac_sim_dir) / DEFECT_FOLDER
    lost = [name for name in DEFECT_TANKS.values() if not (folder / f'{name}.usda').is_file()]
    if lost:
        raise RuntimeError(f'불량 에셋이 없습니다: {lost}. build_ibc_defects.py 를 먼저 실행하세요')
    _edit_references(lambda name, references: references.SetReferences(
        [Sdf.Reference(str(folder / f'{DEFECT_TANKS[name]}.usda'))]))
    stage = usd_utils.get_stage()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        make_bottles_opaque(stage, _all_bottles(stage))
    print(f'[ibc_defect_show] 바꾼 탱크: {DEFECT_TANKS}')


def restore() -> None:
    """원래 탱크로 되돌린다."""
    from isaac_common import usd_utils
    from pxr import Usd
    _edit_references(lambda _name, references: references.ClearReferences())
    stage = usd_utils.get_stage()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for attribute in make_bottles_opaque(stage, _all_bottles(stage)):
            attribute.Clear()
    print('[ibc_defect_show] 원래 탱크로 되돌림')


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, import 된 경우만 빼고 실행한다
if __name__ != 'ibc_defect_show' and 'omni.kit.app' in sys.modules:
    for _folder in (Path.home() / name for name in (
            'a2_merge', 'project3/A_2_Rokey', 'A_2_Rokey')):
        if (_folder / 'isaac_sim' / DEFECT_FOLDER).is_dir():
            sys.path.insert(0, str(_folder / 'isaac_sim' / 'scripts'))
            show(_folder / 'isaac_sim')
            break
    else:
        raise RuntimeError(f'{DEFECT_FOLDER} 가 있는 저장소를 찾지 못했습니다')
