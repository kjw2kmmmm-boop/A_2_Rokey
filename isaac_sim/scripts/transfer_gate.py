"""이송 실행기의 관측 계약. 시각 단위는 시뮬레이션 초."""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class TransferProof:
    """발행자는 현재 경로와 예약을 함께 확인하고 가장 오래된 근거 시각을 보낸다."""

    key: tuple
    stamp: float
    separated: bool
    reserved: bool
    stopped: bool = False
    lock_success: bool = False
    lock_finished: float | None = None
    closed: bool = False
    closed_stamp: float | None = None
    disconnected: bool = False
    master_clear: bool = False


def _finite(value):
    return type(value) in (int, float) and isfinite(value)


def proof_reason(proof, key, now, age):
    """현재 단계에 대한 단일 관측 묶음만 사용한다."""
    if not isinstance(proof, TransferProof) or proof.key != key:
        return '이송 단계 또는 관측 대상 불일치'
    if not (all(_finite(x) for x in (now, age, proof.stamp))
            and age > 0 and 0 <= proof.stamp <= now <= proof.stamp + age):
        return '경로 관측 시각 미확인 또는 만료'
    if proof.separated is not True or proof.reserved is not True:
        return '경로 분리 또는 예약 미확인'
    if key[-2] in ('A', 'B'):
        if not all(x is True for x in (proof.stopped, proof.lock_success, proof.closed,
                                       proof.disconnected, proof.master_clear)):
            return '반출 조건 미충족'
        if not (_finite(proof.lock_finished) and _finite(proof.closed_stamp)
                and 0 <= proof.lock_finished < proof.closed_stamp <= now
                and now - proof.closed_stamp <= age):
            return '잠금 완료 이후 최신 닫힘 관측 없음'
    return ''


def rigid_path(stage, root, api):
    """슬롯 기준점과 별개로 활성 강체 한 개만 추적한다."""
    paths = []
    for path in (root, root + '/Base'):
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsActive() and prim.IsLoaded() and prim.HasAPI(api):
            if api(prim).GetRigidBodyEnabledAttr().Get() is True:
                paths.append(path)
    if len(paths) != 1:
        raise ValueError(f'{root} IBC 활성 강체가 없거나 중복됩니다.')
    return paths[0]


def check_area(scene, sequence, alive, run_id=None, observations=None, clock=None, age=None):
    """실행 중에도 매번 다시 읽는다. 기존 대역은 run_id 없이만 사용한다."""
    try:
        if not alive():
            return '씬 재생 또는 관측이 없습니다.'
        if sequence is None or not sequence.active:
            return '' if run_id is None else '이송 단계 미확인'
        source, target = sequence.source, sequence.target
        for site in ('A', 'B'):
            folded = scene.folded(site)
            if type(folded) is not bool:
                return f'[station={site}] 배관 상태 미확인'
            if site in (source, target) and not folded:
                return f'[station={site}] 배관 미접힘'
        if run_id is not None:
            if not run_id or observations is None:
                return '명시적인 최신 경로 분리 관측이 없어 HOLD합니다.'
            key = (run_id, sequence.completed, sequence.index, sequence.tank_id,
                   source, target)
            proof = observations(key)
            return proof_reason(proof, key, clock(), age)
        if source in ('A', 'B'):
            clearance = scene.removal_ready(source)
            if clearance is None or clearance[0] is not True:
                return f'[station={source}] 반출 확인 신호 없음 또는 조건 미충족'
        if scene.area_separated(source, target) is not True:
            return '명시적인 최신 경로 분리 관측이 없어 HOLD합니다.'
        return ''
    except Exception as exc:
        # 관측 오류를 사유로 반환해야 이동 중에도 step()이 정지 처리를 수행한다.
        return f'이송 관측 오류 {type(exc).__name__}'
