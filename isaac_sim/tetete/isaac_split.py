"""GPU PC 2에서 전용 Isaac 프로세스를 GPU PC 1에 띄우고 수명을 관리한다."""
import os
from pathlib import Path
import shlex
import subprocess


UDP_PROFILE = """<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>rokey_udp</transport_id>
      <type>UDPv4</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="rokey_udp_participant" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>rokey_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
"""
DDS_EXPORTS = """export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export FASTRTPS_DEFAULT_PROFILES_FILE="$run_dir/udp.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
"""


def configure_local_dds(directory: Path, domain: int) -> None:
    """PC 2의 rclpy와 자식 ROS launch가 동일한 UDP 참가자 프로파일을 사용한다."""
    profile = directory / 'udp.xml'
    profile.write_text(UDP_PROFILE, encoding='utf-8')
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER'):
        os.environ.pop(key, None)
    os.environ.update(
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        ROS_DOMAIN_ID=str(domain),
        ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET',
        FASTRTPS_DEFAULT_PROFILES_FILE=str(profile),
        FASTDDS_DEFAULT_PROFILES_FILE=str(profile),
    )


def remote_script(code: bytes) -> bytes:
    """SSH stdin으로 실행할 셸 스크립트. GPU PC 1에 별도 저장소 설치가 필요 없다."""
    bootstrap = Path(__file__).with_name('isaac_split_bootstrap.py').read_text(encoding='utf-8')
    return (r"""set -eu
umask 077
python_path=$1
export ROS_DOMAIN_ID="$2"
export ROKEY_CODE_URL="$3"
[[ -x "$python_path" ]] || { echo "Isaac python.sh is not executable: $python_path" >&2; exit 2; }
bridge_lib="$(dirname -- "$python_path")/exts/isaacsim.ros2.bridge/jazzy/lib"
[[ -d "$bridge_lib" ]] || { echo "Isaac Jazzy bridge libraries missing: $bridge_lib" >&2; exit 2; }
export LD_LIBRARY_PATH="$bridge_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
run_dir="$(mktemp -d)"
trap 'rm -rf -- "$run_dir"' EXIT
""" + DDS_EXPORTS + """cat > "$run_dir/udp.xml" <<'ROKEY_XML'
""" + UDP_PROFILE + """ROKEY_XML
cat > "$run_dir/bootstrap.py" <<'ROKEY_BOOTSTRAP'
""" + bootstrap + """ROKEY_BOOTSTRAP
cat > "$run_dir/scenario.py" <<'ROKEY_SCENARIO'
""" + code.decode('utf-8').rstrip() + """
ROKEY_SCENARIO
"$python_path" "$run_dir/bootstrap.py"
""").encode('utf-8')


class SshIsaac:
    """통합 실행기가 시작한 SSH 세션과 헤드리스 Isaac의 로그를 소유한다."""

    def __init__(self, target: str, python: Path, domain: int, address: tuple,
                 code: bytes, log: Path):
        self.log = log
        host, port = address
        command = shlex.join(['bash', '-s', '--', str(python), str(domain), f'http://{host}:{port}'])
        args = [
            'ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10',
            '-o', 'ExitOnForwardFailure=yes', '-o', 'ServerAliveInterval=5',
            '-o', 'ServerAliveCountMax=3',
            '-R', f'{host}:{port}:{host}:{port}', '--', target, command,
        ]
        with log.open('wb') as output:
            self.process = subprocess.Popen(
                args, stdin=subprocess.PIPE, stdout=output, stderr=subprocess.STDOUT,
                start_new_session=True)
        try:
            with self.process.stdin as stdin:
                stdin.write(remote_script(code))
        except OSError as error:
            self.close()
            raise RuntimeError(f'Isaac SSH 초기화 실패. 로그 {self.log}') from error
        except BaseException:
            self.close()
            raise

    def check(self) -> None:
        status = self.process.poll()
        if status is not None:
            raise RuntimeError(f'Isaac SSH 실행 종료 (코드 {status}). 로그 {self.log}')

    def close(self) -> None:
        """코드 서버가 닫힌 뒤 원격 앱의 자진 종료를 기다린다."""
        try:
            self.process.wait(timeout=25)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
