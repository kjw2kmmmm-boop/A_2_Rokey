"""지게차 허용오차 넓은 범위 시험 실행기 (Isaac 안에서 실행, 이 저장소에서는 미실행).

설정 파일 isaac_sim/config/forklift_tolerances_sweep.yaml 의 값 목록마다
(한 번에 한 파라미터씩) repetitions(기본 5)회 돌리고, 회차별 결과
(성공/실패 단계, 최종 오차, 재시도 횟수, 소요 시간)를 results.jsonl 로 모은다.

실행 방법 (Isaac Script Editor 또는 2_run_remotely 방식의 원격 실행에서):
    import forklift_tolerance_sweep
    forklift_tolerance_sweep.run()          # 기본 sweep 설정으로 실행
    forklift_tolerance_sweep.run(stage2_from='results.jsonl')  # 실패 구간 촘촘히 다시
계획만 확인하려면 (Isaac 없음):  --dry-run

주의: 케이스마다 허용오차 모듈을 다시 읽어야 해서 케이스 설정 파일 경로를
FORKLIFT_TOLERANCE_CONFIG 환경 변수로 넘기고 forklift_cycle 을 reload 한다.
standalone 모드는 forklift_cycle.Cycle 의 고정 경로 시험(test_complete/test_failed)을
한 회차로 쓴다. robot_stop_m 은 forklift_full_cycle(Task Manager 연동)에서만 실제로
작용하므로 standalone 회차에서는 설정값만 기록된다 (full_cycle 모드는 미구현).
"""
import argparse
import importlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time

REPO = Path(__file__).resolve().parents[2]
DEFAULT_SWEEP_CONFIG = REPO / 'isaac_sim/config/forklift_tolerances_sweep.yaml'
DEFAULT_BASE_CONFIG = REPO / 'isaac_sim/config/forklift_tolerances.yaml'
FORLIFT_DIR = REPO / 'isaac_sim/robot/forklift'


def _load_shared():
    if str(FORLIFT_DIR) not in sys.path:
        sys.path.insert(0, str(FORLIFT_DIR))
    import forklift_tolerances
    return forklift_tolerances


def load_sweep_config(path):
    """sweep yaml 전체(시험용 단일 설정 + sweep 목록)를 dict 로 읽는다. PyYAML 필요."""
    try:
        import yaml
    except ImportError as error:
        raise RuntimeError('넓은 범위 시험 실행기는 PyYAML 이 필요합니다') from error
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError(f'sweep 설정이 dict 가 아닙니다: {path}')
    return data


def base_tolerances(sweep_data, base_config=DEFAULT_BASE_CONFIG):
    """기본 설정 파일에 시험용 단일 설정(스칼라 항목)을 덮어 베이스 허용오차를 만든다."""
    tol = _load_shared()
    merged = tol.load_tolerances(base_config)
    for key, value in sweep_data.items():
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            merged[key] = value
    return tol.validate_tolerances(merged)


def _apply_case(base, parameter, value):
    """베이스에 파라미터 하나를 적용한 허용오차 dict 를 만든다.

    robot_stop_m 을 바꾸면 robot_clear_m 도 같은 여유(clear-stop)를 유지해
    히스테리시스가 깨지지 않게 함께 옮긴다.
    """
    tolerances = dict(base)
    tolerances[parameter] = value
    if parameter == 'robot_stop_m':
        tolerances['robot_clear_m'] = float(value) + (base['robot_clear_m'] - base['robot_stop_m'])
    return tolerances


def build_cases(sweep_data, base):
    """한 파라미터씩 바꾸는 시험 케이스 목록을 만든다 (OFAT).

    각 케이스: {'parameter', 'value', 'tolerances'}.
    recover>abort 같은 어긋난 조합이면 validate_tolerances 가 ValueError 를 낸다.
    """
    tol = _load_shared()
    sweep = sweep_data.get('sweep') or {}
    cases = []
    for parameter, values in (sweep.get('parameters') or {}).items():
        for value in values:
            tolerances = _apply_case(base, parameter, value)
            tol.validate_tolerances(tolerances)
            cases.append({'parameter': parameter, 'value': value, 'tolerances': tolerances})
    return cases


def dense_cases(results, sweep_data, base):
    """1단계 결과에서 실패가 있는 값 주변만 촘촘히 재시험할 케이스를 만든다 (2단계).

    실패한 (파라미터, 값)의 이웃 값과의 중간값을 새 값으로 제안한다.
    이미 시험한 값은 제외하고, 같은 값은 한 번만 낸다.
    """
    tested = {(r.get('parameter'), r.get('value')) for r in results}
    failed = {(r.get('parameter'), r.get('value')) for r in results if not r.get('success')}
    parameters = (sweep_data.get('sweep') or {}).get('parameters') or {}
    tol = _load_shared()
    cases, seen = [], set()
    for parameter, value in sorted(failed, key=lambda item: (str(item[0]), float(item[1] or 0))):
        values = sorted(float(v) for v in parameters.get(parameter, []))
        if value is None or value not in values:
            continue
        index = values.index(float(value))
        candidates = []
        if index > 0:
            candidates.append((values[index - 1] + float(value)) / 2.0)
        if index < len(values) - 1:
            candidates.append((float(value) + values[index + 1]) / 2.0)
        for candidate in candidates:
            key = (parameter, candidate)
            if key in seen or key in tested:
                continue
            seen.add(key)
            tolerances = _apply_case(base, parameter, candidate)
            tol.validate_tolerances(tolerances)
            cases.append({'parameter': parameter, 'value': candidate,
                          'tolerances': tolerances, 'stage': 2})
    return cases


def write_case_config(tolerances, path):
    """케이스 허용오차 dict 를 yaml 파일로 쓴다 (환경 변수로 가리킬 파일)."""
    try:
        import yaml
    except ImportError as error:
        raise RuntimeError('케이스 설정 파일 쓰기에 PyYAML 이 필요합니다') from error
    Path(path).write_text(yaml.safe_dump(dict(tolerances), allow_unicode=True, sort_keys=True),
                           encoding='utf-8')
    return Path(path)


def read_results(path):
    return [json.loads(line) for line in Path(path).read_text(encoding='utf-8').splitlines() if line.strip()]


async def _isaac_run_one(case, config_path, repetition):
    """Isaac 안에서 standalone Cycle 시험 한 회차를 돌리고 결과 dict 를 돌려준다 (미검증)."""
    import asyncio
    os.environ[_load_shared().CONFIG_ENV_VAR] = str(config_path)
    if str(FORLIFT_DIR) not in sys.path:
        sys.path.insert(0, str(FORLIFT_DIR))
    for name in ('forklift_tolerances', 'forklift_lane', 'forklift_cycle'):
        module = sys.modules.get(name)
        if module is not None:
            importlib.reload(module)
    import forklift_cycle
    cycle = forklift_cycle.start()
    loop = asyncio.get_running_loop()
    deadline = loop.time() + 1800.0
    while not cycle.task.done():
        if loop.time() > deadline:
            cycle.stop()
            raise TimeoutError('standalone 시험 시간 초과')
        await asyncio.sleep(1.0)
    records = []
    if cycle.log_path.is_file():
        records = [json.loads(line) for line in
                   cycle.log_path.read_text(encoding='utf-8').splitlines() if line.strip()]
    failed = next((r for r in reversed(records) if r.get('event') == 'test_failed'), None)
    completed = any(r.get('event') == 'test_complete' for r in records)
    last_error = None
    for record in reversed(records):
        for field in ('lateral_m', 'heading_deg', 'error_deg'):
            if field in record:
                last_error = {field: record[field]}
                break
        if last_error:
            break
    retries = sum(1 for r in records if r.get('event') in ('stage_retry', 'dock_retry'))
    return {
        'success': completed and failed is None,
        'failed_stage': (failed or {}).get('phase') if failed else None,
        'final_error': last_error,
        'retries': retries,
        'error': (failed or {}).get('error'),
    }


def run_sweep(sweep_config=DEFAULT_SWEEP_CONFIG, out_path='results.jsonl', *,
              run_one=None, stage2_from=None, repetitions=None):
    """케이스 × 회차만큼 실행하고 회차별 결과를 out_path(jsonl)에 한 줄씩 남긴다.

    run_one(case, config_path, repetition) -> 결과 dict 를 주면 Isaac 없이 시험할 수 있다
    (오프라인 테스트용). 기본값은 Isaac 안에서 도는 _isaac_run_one 을 쓴다.
    """
    sweep_data = load_sweep_config(sweep_config)
    base = base_tolerances(sweep_data)
    sweep = sweep_data.get('sweep') or {}
    repetitions = int(repetitions or sweep.get('repetitions', 5))
    if stage2_from:
        cases = dense_cases(read_results(stage2_from), sweep_data, base)
    else:
        cases = build_cases(sweep_data, base)
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    records = []
    with tempfile.TemporaryDirectory(prefix='forklift-sweep-') as folder:
        config_path = Path(folder) / 'case.yaml'
        for case in cases:
            write_case_config(case['tolerances'], config_path)
            for repetition in range(1, repetitions + 1):
                started = time.monotonic()
                try:
                    if run_one is not None:
                        result = run_one(case, config_path, repetition)
                    else:
                        import asyncio
                        result = asyncio.get_event_loop().run_until_complete(
                            _isaac_run_one(case, config_path, repetition))
                except Exception as error:  # 한 회차 실패가 전체를 멈추지 않게 기록만 남긴다
                    result = {'success': False, 'failed_stage': None, 'final_error': None,
                              'retries': 0, 'error': f'{type(error).__name__}: {error}'}
                record = {
                    'parameter': case['parameter'], 'value': case['value'],
                    'stage': int(case.get('stage', 1)), 'repetition': repetition,
                    'success': bool(result.get('success')),
                    'failed_stage': result.get('failed_stage'),
                    'final_error': result.get('final_error'),
                    'retries': int(result.get('retries', 0)),
                    'duration_sec': round(time.monotonic() - started, 3),
                    'error': result.get('error'),
                }
                records.append(record)
                with out_path.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(record, ensure_ascii=False) + '\n')
                print(f"[sweep] {record['parameter']}={record['value']} "
                      f"#{repetition} {'성공' if record['success'] else '실패'}")
    return records


def plan_cases(sweep_config=DEFAULT_SWEEP_CONFIG, stage2_from=None):
    """실행하지 않고 케이스 목록만 만든다 (--dry-run 및 오프라인 확인용)."""
    sweep_data = load_sweep_config(sweep_config)
    base = base_tolerances(sweep_data)
    if stage2_from:
        return dense_cases(read_results(stage2_from), sweep_data, base)
    return build_cases(sweep_data, base)


def main(argv=None):
    parser = argparse.ArgumentParser(description='지게차 허용오차 넓은 범위 시험 실행기')
    parser.add_argument('--config', default=str(DEFAULT_SWEEP_CONFIG), help='sweep 설정 yaml')
    parser.add_argument('--out', default='results.jsonl', help='결과 jsonl 경로')
    parser.add_argument('--repetitions', type=int, default=None, help='파라미터 값마다 회차 수 (기본 5)')
    parser.add_argument('--stage2-from', default=None,
                        help='1단계 results.jsonl: 실패 구간만 촘촘히 다시 돌린다')
    parser.add_argument('--dry-run', action='store_true', help='Isaac 없이 케이스 계획만 출력')
    args = parser.parse_args(argv)
    if args.dry_run:
        cases = plan_cases(args.config, stage2_from=args.stage2_from)
        repetitions = args.repetitions or 5
        print(json.dumps({'cases': [{'parameter': c['parameter'], 'value': c['value']}
                                     for c in cases],
                          'repetitions': repetitions, 'total_runs': len(cases) * repetitions},
                         ensure_ascii=False, indent=2))
        return 0
    try:
        import omni  # noqa: F401  Isaac 안에서만 실행된다
    except ImportError as error:
        raise SystemExit('이 실행기는 Isaac 안에서 실행해야 합니다 (--dry-run으로 계획만 확인 가능)') from error
    run_sweep(args.config, args.out, stage2_from=args.stage2_from, repetitions=args.repetitions)
    return 0


def run(**kwargs):
    """Isaac Script Editor에서 부르는 진입점 (2_run_remotely 방식)."""
    return main(['--config', str(kwargs.get('config', DEFAULT_SWEEP_CONFIG)),
                 '--out', str(kwargs.get('out', 'results.jsonl'))]
                + (['--stage2-from', str(kwargs['stage2_from'])] if kwargs.get('stage2_from') else []))


if __name__ == '__main__':
    raise SystemExit(main())
