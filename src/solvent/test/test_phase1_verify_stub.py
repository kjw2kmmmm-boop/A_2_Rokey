"""phase1_verify_stub (1차 손목 확인 대역) 시험."""
import pytest
from solvent.arm.phase1_verify_stub import Phase1VerifyStub, VERDICT_CLEAN, VERDICT_REMAIN


def test_before_cleaning_returns_spill_without_margin():
    """청소 전에는 '남음' 이고, leak_response 가 더한 여유를 뺀 범위를 돌려준다."""
    stub = Phase1VerifyStub(verify_margin_m=0.10)
    answer = stub.answer('leak-1', [(0.75, 4.75, 1.25, 5.25)])     # 반지름 0.15 + 여유 0.10
    assert answer.verdict == VERDICT_REMAIN
    assert answer.remaining[0] == pytest.approx((0.85, 4.85, 1.15, 5.15))
    assert answer.residual_area_m2 == pytest.approx(0.09)


def test_after_suction_the_same_incident_is_clean():
    """흡입이 끝난 사건만 '깨끗함' 이다."""
    stub = Phase1VerifyStub(verify_margin_m=0.10)
    stub.answer('leak-1', [(0.0, 0.0, 1.0, 1.0)])
    stub.mark_cleaned('leak-1')
    assert stub.answer('leak-1', [(0.0, 0.0, 1.0, 1.0)]).verdict == VERDICT_CLEAN
    assert stub.answer('leak-2', [(0.0, 0.0, 1.0, 1.0)]).verdict == VERDICT_REMAIN


def test_small_region_keeps_minimum_size_and_empty_is_rejected():
    """여유보다 작은 구역은 최소 크기를 남기고, 빈 요청은 거절한다."""
    stub = Phase1VerifyStub(verify_margin_m=0.10, min_half_m=0.02)
    box = stub.answer('leak-1', [(0.0, 0.0, 0.1, 0.1)]).remaining[0]
    assert box == pytest.approx((0.03, 0.03, 0.07, 0.07))
    with pytest.raises(ValueError):
        stub.answer('leak-1', [])
