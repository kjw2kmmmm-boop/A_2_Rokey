#!/usr/bin/env python3
"""Read-only worktree audit against the inspected team integration standard."""
import argparse
import json
import subprocess
from pathlib import Path

BASE = '5f38f811ef765931016310768b2f5f514474bc4d'
DOCS = {
    'docs/INTEGRATION_STANDARD.md': 'f0553e416f00731957b36c0730e340c16e36e80c',
    'docs/PHYSICAL_ENVIRONMENT_STANDARD.md': '81c1c70a5f022035639ebe0240079755348d588d',
    'docs/ROS_INTERFACE_STANDARD.md': 'e628f02728ebe76734a9fac4c6ecf3f9ce9cca42',
    'docs/INTEGRATION_CHECKLIST.md': '211d22d2841f94761ef01b5be1e89e49a097750f',
    'AGENTS.md': 'c67161f51a0645f25ee0e4b3ce29085069e99c00',
    'README.md': '53c9b57ba1832cfd0742870279ca1e696869f1da',
}
CODE = {
    'src/solvent/solvent/phase1_b/control_gate.py': '6c1b473a3df06e48909f820e54087359c493a95e',
    'src/solvent/solvent/phase1_b/contract.py': 'c28ee4a98a7e48a0b4a40caaef95169afc3ca746',
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    def git(*argv):
        return subprocess.check_output(['git', '-C', str(args.repo), *argv], text=True).strip()
    result = {'status': 'FAILED', 'checks': {}, 'documents': {}, 'gate_files': {}, 'pending': [
        'P-01 common three-point map/world calibration', 'P-02/P-05 measured footprints and swept bounds',
        'B-02/B-05 agreed zone and versioned path permission transport', 'P-04 shared traffic and stopping margins',
        'master_status with real map TF and arm feedback', 'ENV-03 supply cutoff/clean/verify/recovery']}
    try:
        result['head'] = git('rev-parse', 'HEAD')
        result['branch'] = git('branch', '--show-current')
        result['checks']['clean_worktree'] = not git('status', '--porcelain')
        result['standard_commit'] = git('rev-parse', 'HEAD')
        for path, expected in DOCS.items():
            observed = git('rev-parse', f'HEAD:{path}')
            result['documents'][path] = {'expected': expected, 'actual': observed, 'pass': observed == expected}
        for path, expected in CODE.items():
            observed = git('hash-object', path)
            result['gate_files'][path] = {'expected': expected, 'actual': observed, 'pass': observed == expected}
        result['checks']['standard_exact'] = all(x['pass'] for x in result['documents'].values())
        result['checks']['gate_exact'] = all(x['pass'] for x in result['gate_files'].values())
        changed = git('diff', '--name-only', BASE, 'HEAD', '--', 'src', 'isaac_sim').splitlines()
        allowed_prefixes = ('isaac_sim/scripts/fourwheel/', 'isaac_sim/assets/ridgeback_m0609/fourwheel/')
        allowed_files = {'isaac_sim/scenes/ridgeback_m0609_fourwheel_navigation.usda',
                         'src/solvent/config/ridgeback_fourwheel_slam.yaml',
                         'src/solvent/launch/ridgeback_fourwheel_sensors.launch.py'}
        result['checks']['runtime_changes_only_in_port'] = all(x.startswith(allowed_prefixes) or x in allowed_files for x in changed)
        if all(result['checks'].values()):
            result['status'] = 'ISOLATED_GATE_TEST_READY'
    except Exception as exc:
        result['error'] = repr(exc)
    finally:
        args.out.write_text(json.dumps(result, indent=2, ensure_ascii=False))
        print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result['status'] == 'ISOLATED_GATE_TEST_READY' else 1


if __name__ == '__main__':
    raise SystemExit(main())
