"""lift_force_probe의 순수 함수: 힘 목록 파싱, 도달 판정, 정착 판정, 결과 기록 만들기 (Isaac 없이)."""
import math

import lift_force_probe as probe
import pytest


def test_parse_force_list_defaults_and_spaces():
    assert probe.parse_force_list('5000,10000,20000') == (5000.0, 10000.0, 20000.0)
    assert probe.parse_force_list(' 5000 , 20000 ') == (5000.0, 20000.0)
    assert probe.parse_force_list('5000,') == (5000.0,)


@pytest.mark.parametrize('text', ['', '0', '-100', '5000,abc', 'nan', 'inf'])
def test_parse_force_list_rejects_bad_values(text):
    with pytest.raises(ValueError):
        probe.parse_force_list(text)


def test_judge_reached_uses_tolerance():
    # 로그 실측: 목표 0.12 m, 실제 0.087 m면 허용오차 0.025 m 밖이라 미도달이다.
    assert probe.judge_reached(0.12, 0.12)
    assert probe.judge_reached(0.095, 0.12)
    assert not probe.judge_reached(0.087, 0.12)
    assert probe.judge_reached(0.09, 0.12, tolerance_m=0.03)


def test_judge_reached_rejects_nonfinite():
    with pytest.raises(ValueError):
        probe.judge_reached(float('nan'), 0.12)
    with pytest.raises(ValueError):
        probe.judge_reached(0.12, 0.12, tolerance_m=-0.1)


def test_lift_error_sign():
    assert probe.lift_error_m(0.087, 0.12) == pytest.approx(0.033)
    assert probe.lift_error_m(0.12, 0.12) == 0.0


def test_is_settled_needs_three_stable_samples():
    assert probe.is_settled([0.150, 0.151, 0.1505])
    assert not probe.is_settled([0.150, 0.160, 0.1505])
    assert not probe.is_settled([0.150, 0.151])


def test_make_trial_record_marks_unreached_lift():
    record = probe.make_trial_record(
        force_n=5000.0, trial_index=0, target_m=0.12, actual_lift_m=0.087,
        ibc_z_before_m=0.0, ibc_z_after_m=0.148,
        gain_method='articulation.set_max_efforts', gain_readback={'get_max_efforts': [5000.0]})
    assert record['reached'] is False
    assert record['lift_error_m'] == pytest.approx(0.033)
    assert record['ibc_rise_m'] == pytest.approx(0.148)
    assert record['force_n'] == 5000.0


def test_make_trial_record_reached_at_target():
    record = probe.make_trial_record(
        force_n=20000.0, trial_index=1, target_m=0.12, actual_lift_m=0.119,
        ibc_z_before_m=0.0, ibc_z_after_m=0.20)
    assert record['reached'] is True
    assert record['trial_index'] == 1


def test_build_mass_phases_original_then_fixed():
    assert probe.build_mass_phases(None) == (('original', None),)
    assert probe.build_mass_phases(60.0) == (('original', None), ('fixed_60kg', 60.0))
    assert probe.build_mass_phases(60) == (('original', None), ('fixed_60kg', 60.0))


@pytest.mark.parametrize('value', [0, -60.0, float('nan'), float('inf')])
def test_build_mass_phases_rejects_bad_fixed_mass(value):
    with pytest.raises(ValueError):
        probe.build_mass_phases(value)


def test_parser_fixed_ibc_mass_default_off():
    args = probe.build_arg_parser().parse_args([])
    assert args.fixed_ibc_mass_kg is None
    args = probe.build_arg_parser().parse_args(['--fixed-ibc-mass-kg', '60'])
    assert args.fixed_ibc_mass_kg == 60.0


def test_make_trial_record_mass_condition_fields():
    record = probe.make_trial_record(
        force_n=5000.0, trial_index=0, target_m=0.12, actual_lift_m=0.119,
        ibc_z_before_m=0.0, ibc_z_after_m=0.2,
        mass_condition='fixed_60kg', fixed_ibc_mass_kg=60.0)
    assert record['mass_condition'] == 'fixed_60kg'
    assert record['fixed_ibc_mass_kg'] == 60.0
    assert record['reached'] is True


def test_validate_config():
    probe.validate_config(repeats=2, settle_sec=2.0, target_m=0.12)
    with pytest.raises(ValueError):
        probe.validate_config(repeats=0, settle_sec=2.0, target_m=0.12)
    with pytest.raises(ValueError):
        probe.validate_config(repeats=1, settle_sec=-1.0, target_m=0.12)
    with pytest.raises(ValueError):
        probe.validate_config(repeats=1, settle_sec=2.0, target_m=0.12, stiffness_n_per_m=-1.0)
    assert math.isfinite(probe.DEFAULT_FORCES_N[0])
