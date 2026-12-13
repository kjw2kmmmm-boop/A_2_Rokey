"""Register one Navigation entry point; generate an optional Nav2 test config.

Run from repository root. No changes to other team interfaces or original YAML.
"""
import argparse
import ast
from pathlib import Path

import yaml

ENTRY = 'spill_navigation = solvent.nav.spill_navigation_node:main'
ANCHOR = 'ridgeback_scan_adapter = solvent.nav.scan_adapter_node:main'


def updated_setup(source: str) -> str:
    """Insert one console script without overwriting other entries."""
    ast.parse(source)
    if ENTRY in source:
        return source
    lines = source.splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines) if ANCHOR in line]
    if len(matches) != 1:
        raise ValueError('Unexpected setup.py; insert entry manually')
    i = matches[0]
    indent = lines[i][:len(lines[i]) - len(lines[i].lstrip())]
    lines.insert(i + 1, f"{indent}'{ENTRY}',\n")
    result = ''.join(lines)
    ast.parse(result)
    return result


def precision_config(data: dict, scan_topic: str) -> dict:
    """Tune a separate copy for precision tests; never rename raw scan as filtered."""
    ctl = data['controller_server']['ros__parameters']
    ctl['general_goal_checker'].update(xy_goal_tolerance=.04, yaw_goal_tolerance=.08)
    ctl['FollowPath']['xy_goal_tolerance'] = .04
    data['planner_server']['ros__parameters']['GridBased']['tolerance'] = .04

    def replace_scan(obj):
        if isinstance(obj, dict):
            for key, value in obj.items():
                if value == '/scan_corrected':
                    obj[key] = scan_topic
                else:
                    replace_scan(value)
        elif isinstance(obj, list):
            for value in obj:
                replace_scan(value)

    replace_scan(data)
    return data


def main() -> None:
    """Default dry run; use --apply to write the two reviewed changes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--scan-topic', choices=['/scan_corrected', '/scan_filtered'],
                        default='/scan_corrected')
    args = parser.parse_args()
    root = Path.cwd()
    setup = root / 'src/solvent/setup.py'
    config = root / 'src/solvent/config/ridgeback_nav2.yaml'
    source = setup.read_text()
    new_source = updated_setup(source)
    out = config.with_name('ridgeback_nav2_spill_test.yaml')
    generated = yaml.safe_dump(precision_config(yaml.safe_load(config.read_text()),
                                                args.scan_topic), sort_keys=False)
    if out.exists() and out.read_text() != generated:
        raise RuntimeError('Different test YAML exists; review manually; nothing written')
    print('setup.py:', 'unchanged' if source == new_source else 'add one console script')
    print('Test YAML:', out.relative_to(root), 'scan:', args.scan_topic)
    if args.apply:
        if not out.exists():
            out.write_text(generated)
        if source != new_source:
            setup.write_text(new_source)
    else:
        print('Dry run only. Use --apply after review.')


if __name__ == '__main__':
    main()
