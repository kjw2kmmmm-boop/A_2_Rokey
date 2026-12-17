"""넓은 범위 시험 실행기의 케이스 생성·2단계 촘촘히·결과 기록 (Isaac 없이)."""
import json
from pathlib import Path

import forklift_tolerance_sweep as sweep
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[2] / 'config/forklift_tolerances_sweep.yaml'


def test_real_sweep_config_builds_expected_cases():
    data = sweep.load_sweep_config(CONFIG)
    base = sweep.base_tolerances(data)
    assert base['robot_stop_m'] == 0.5 and base['robot_clear_m'] == 0.8
    cases = sweep.build_cases(data, base)
    assert len(cases) == 18  # 파라미터 6종 × 값 3개, 한 번에 하나씩 바꿈
    assert all(c['tolerances'][c['parameter']] == c['value'] for c in cases)
    planned = sweep.plan_cases(CONFIG)
    assert len(planned) * data['sweep']['repetitions'] == 90
    turned = {c['value'] for c in cases if c['parameter'] == 'turn_tolerance_deg'}
    assert turned == {2.0, 5.0, 10.0}


def test_dense_cases_only_around_failed_values():
    base = sweep.base_tolerances({'sweep': {}})
    data = {'sweep': {'parameters': {'turn_tolerance_deg': [2.0, 5.0, 10.0]}}}
    results = [
        {'parameter': 'turn_tolerance_deg', 'value': 5.0, 'success': False},
        {'parameter': 'turn_tolerance_deg', 'value': 2.0, 'success': True},
        {'parameter': 'turn_tolerance_deg', 'value': 10.0, 'success': True},
    ]
    cases = sweep.dense_cases(results, data, base)
    assert {c['value'] for c in cases} == {3.5, 7.5}
    assert all(c.get('stage') == 2 for c in cases)


def _write_config(tmp_path):
    path = tmp_path / 'sweep.yaml'
    path.write_text(yaml.safe_dump({
        'robot_stop_m': 0.5, 'robot_clear_m': 0.8,
        'sweep': {'repetitions': 2, 'parameters': {'turn_tolerance_deg': [2.0, 5.0]}},
    }), encoding='utf-8')
    return path


def test_run_sweep_with_fake_runner_writes_results_jsonl(tmp_path):
    out = tmp_path / 'results.jsonl'

    def fake(case, config_path, repetition):
        assert Path(config_path).is_file()
        return {'success': repetition == 1, 'failed_stage': None if repetition == 1 else 'align_pickup',
                'final_error': {'lateral_m': 0.03}, 'retries': 1, 'error': None}

    records = sweep.run_sweep(_write_config(tmp_path), out, run_one=fake)
    assert len(records) == 4  # 값 2개 × 2회
    lines = [json.loads(line) for line in out.read_text(encoding='utf-8').splitlines()]
    assert len(lines) == 4
    for record in lines:
        assert {'parameter', 'value', 'stage', 'repetition', 'success', 'failed_stage',
                'final_error', 'retries', 'duration_sec'} <= set(record)
    assert [r['success'] for r in lines] == [True, False, True, False]


def test_run_sweep_stage2_from_failed_results(tmp_path):
    stage1 = tmp_path / 'stage1.jsonl'
    stage1.write_text(json.dumps(
        {'parameter': 'turn_tolerance_deg', 'value': 5.0, 'success': False}) + '\n',
        encoding='utf-8')
    out = tmp_path / 'stage2.jsonl'

    def fake(case, config_path, repetition):
        return {'success': True, 'failed_stage': None, 'final_error': None, 'retries': 0}

    records = sweep.run_sweep(_write_config(tmp_path), out, run_one=fake,
                              stage2_from=stage1, repetitions=1)
    assert {r['value'] for r in records} == {3.5}  # 이웃 10.0 이 설정에 없어 아래쪽만 촘촘히
    assert all(r['stage'] == 2 for r in records)


def test_run_sweep_records_runner_exception_as_failure(tmp_path):
    def boom(case, config_path, repetition):
        raise RuntimeError('Isaac 없음')

    records = sweep.run_sweep(_write_config(tmp_path), tmp_path / 'r.jsonl',
                              run_one=boom, repetitions=1)
    assert len(records) == 2
    assert all(not r['success'] and 'Isaac 없음' in r['error'] for r in records)
