"""GPU 두 대 없이도 원격 실행기 전달 내용과 종료를 검사한다."""
from pathlib import Path
import subprocess
import sys
import threading
from xml.etree import ElementTree

import pytest

TETETE = Path(__file__).resolve().parents[2] / 'tetete'
sys.path.insert(0, str(TETETE))
from isaac_split import configure_local_dds, remote_script  # noqa: E402
from start_all import code_for_isaac  # noqa: E402
from start_split import wait_for_setup  # noqa: E402


def test_remote_script_preserves_paths_and_sets_dds(tmp_path):
    isaac = tmp_path / 'Isaac Sim 테스트'
    (isaac / 'exts/isaacsim.ros2.bridge/jazzy/lib').mkdir(parents=True)
    python = isaac / 'python.sh'
    python.write_text(
        '#!/bin/bash\n'
        'test "$ROS_DOMAIN_ID" = 88 && test "$ROS_DISTRO" = jazzy &&\n'
        'test "$RMW_IMPLEMENTATION" = rmw_fastrtps_cpp &&\n'
        'test "$ROS_AUTOMATIC_DISCOVERY_RANGE" = SUBNET &&\n'
        'test -s "$FASTRTPS_DEFAULT_PROFILES_FILE" &&\n'
        'test -s "$1" && test -s "$(dirname "$1")/scenario.py" &&\n'
        'grep -q "http://127.0.0.1:8765" "$(dirname "$1")/scenario.py" &&\n'
        'test -z "$PYTHONPATH" && test -z "$ROS_LOCALHOST_ONLY" &&\n'
        'printf "%s\\n%s\\n" "$ROKEY_CODE_URL" "$1"\n',
        encoding='utf-8')
    python.chmod(0o755)
    address = ('127.0.0.1', 8765)
    source = code_for_isaac(address)
    result = subprocess.run(
        ['bash', '-s', '--', str(python), '88', 'http://127.0.0.1:8765'],
        input=remote_script(source), capture_output=True, timeout=10, check=True,
        env={'PATH': '/usr/bin:/bin', 'PYTHONPATH': 'bad', 'ROS_LOCALHOST_ONLY': '1'})
    url, temporary_file = result.stdout.decode().splitlines()
    assert url == 'http://127.0.0.1:8765'
    assert not Path(temporary_file).parent.exists()


def test_local_dds_forces_udp(monkeypatch, tmp_path):
    import os

    keys = ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
            'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
            'ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER')
    for key in keys:
        monkeypatch.setenv(key, 'old')
    configure_local_dds(tmp_path, 88)
    assert os.environ['ROS_DOMAIN_ID'] == '88'
    assert os.environ['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    profile = ElementTree.parse(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
    assert profile.findtext('.//{*}transport_descriptor/{*}type') == 'UDPv4'
    assert profile.findtext('.//{*}useBuiltinTransports') == 'false'
    assert 'ROS_LOCALHOST_ONLY' not in os.environ
    assert 'ROS_STATIC_PEERS' not in os.environ
    assert 'ROS_DISCOVERY_SERVER' not in os.environ


def test_setup_requires_matching_domain():
    from types import SimpleNamespace

    setup = SimpleNamespace(done=threading.Event(), text='준비 완료', domain='88')
    setup.done.set()
    remote = SimpleNamespace(check=lambda: None, log='isaac.log')
    wait_for_setup(setup, remote, 88)
    with pytest.raises(RuntimeError, match='isaac.log'):
        wait_for_setup(setup, remote, 89)
