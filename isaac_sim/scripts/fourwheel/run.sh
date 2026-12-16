#!/usr/bin/env bash
set -euo pipefail
mode="${1:-nav}"
case "$mode" in nav|motion|slam) ;; *) echo 'usage: run.sh [nav|motion|slam]' >&2; exit 2;; esac
lab="${LAB_ROOT:-$HOME/ROKEY/fourwheel_v051_lab}"
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
if [[ -n "${TEAM_REPO:-}" && "$(realpath "$TEAM_REPO")" != "$repo" ]]; then
    echo 'TEAM_REPO must match this checkout' >&2; exit 2
fi
# Isolated regression only: never join a running team system or enable traffic.
if [[ "$mode" == motion && "${CONFIRM_SOLO_MOTION:-}" != YES ]]; then
    echo 'Set CONFIRM_SOLO_MOTION=YES only for the isolated, tool-free 500 mm + 90 degree regression.' >&2; exit 2
fi
isaac="${ISAAC_PYTHON:-$HOME/isaacsim/python.sh}"
code="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$lab/results"
out=$(mktemp -d "$lab/results/fourwheel_${mode}.XXXXXX")
mkdir -p "$out/sim" "$out/ros"
printf "%s\n" "$mode" > "$out/mode.txt"
pids=()
cleanup() {
    local rc=$?
    trap - EXIT INT TERM
    # Only process groups created by this runner, never other team processes.
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    sleep 2
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    sleep 1
    for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; done
    echo "$rc" > "$out/runner.exitcode"
    archive="$out.tar.gz"
    tar -czf "$archive" -C "$(dirname "$out")" "$(basename "$out")"
    if command -v xdg-user-dir >/dev/null; then
        download=$(xdg-user-dir DOWNLOAD)
        if [[ -d "$download" ]]; then cp -- "$archive" "$download/"; echo "DOWNLOAD: $download/$(basename "$archive")"; fi
    fi
    echo "RESULT: $archive"
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
cp "$code"/*.py "$code"/*.sh "$code"/*.md "$code"/*.json "$code"/*.cpp "$code"/CMakeLists.txt "$out/"
(cd "$out"; sha256sum ./*.py ./*.sh ./*.md ./*.json ./*.cpp ./CMakeLists.txt > script_sha256.txt)
test -x "$isaac"; test -f /opt/ros/jazzy/setup.bash
# Do not checkout, merge, or install dependencies.
python3 "$code/standard_preflight.py" --repo "$repo" --out "$out/standard_preflight.json" | tee "$out/preflight.log"
# Keep ROS environment outside Isaac's Python ABI. Dedicated domain and localhost.
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [[ "$mode" == nav ]]; then export ROS_DOMAIN_ID=90; fi
if [[ "$mode" == slam ]]; then export ROS_DOMAIN_ID=94; fi
export PYTHONDONTWRITEBYTECODE=1
# Strip system ROS/overlay paths from Isaac subprocess, not from parent shell.
ros_env() {
    set +u
    source /opt/ros/jazzy/setup.bash
    set -u
    export PYTHONPATH="$repo/src/solvent:${PYTHONPATH:-}"
}
(
    ros_env
    if [[ "$mode" == slam ]]; then
        ros2 pkg prefix slam_toolbox
    else
        for pkg in nav2_bringup nav2_amcl nav2_map_server nav2_planner; do ros2 pkg prefix "$pkg"; done
        /usr/bin/python3 "$code/prepare_params.py" --repo "$repo" --out "$out/nav2_diagnostic.yaml"
    fi
    /usr/bin/python3 -c 'import rclpy, tf2_ros, nav2_msgs.action, lifecycle_msgs.srv, yaml; from std_srvs.srv import Empty; from nav2_msgs.msg import Costmap; from solvent.nav.scan_adapter_node import ScanAdapter; from solvent.phase1_b.control_gate import Gate'
) > "$out/ros_preflight.log" 2>&1
# Fail on an already occupied domain. Do not kill or modify other processes.
(
    ros_env
    /usr/bin/python3 - <<'PY'
import time,rclpy
rclpy.init();n=rclpy.create_node('v0603c_domain_preflight');time.sleep(2)
others=[(name,ns) for name,ns in n.get_node_names_and_namespaces() if name!='v0603c_domain_preflight']
print('existing_nodes',others);n.destroy_node();rclpy.try_shutdown()
if others:raise SystemExit('ROS domain not empty')
PY
) > "$out/domain_preflight.log" 2>&1
# Compile read-only C++ audit using existing Jazzy development packages.
# Build outside results archive; install nothing. Capture compile diagnostics.
build=$(mktemp -d "$lab/results/.v0603d_tf_build.XXXXXX")
(
    ros_env
    cmake -S "$code" -B "$build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$build" --parallel 2
) > "$out/tf_audit_build.log" 2>&1
 test -x "$build/tf_gid_audit"
token=$(python3 -c 'import secrets;print(secrets.token_hex(16))')
# setsid for isolated cleanup; each ROS process sources only system Jazzy.
start_ros() {
    local logfile=$1; shift
    setsid bash -c 'set -e; source /opt/ros/jazzy/setup.bash; export PYTHONPATH="$1/src/solvent:${PYTHONPATH:-}"; shift; exec "$@"' _ "$repo" "$@" > "$logfile" 2>&1 &
    pids+=("$!")
}
start_ros "$out/tf_audit.log" "$build/tf_gid_audit" "$out/ros/tf_writer_evidence.tsv"
start_ros "$out/scan_adapter.log" /usr/bin/python3 -m solvent.nav.scan_adapter_node --ros-args -p use_sim_time:=true
if [[ "$mode" == slam ]]; then
    start_ros "$out/slam.log" ros2 launch slam_toolbox online_async_launch.py \
        slam_params_file:="$repo/src/solvent/config/ridgeback_fourwheel_slam.yaml" use_sim_time:=true
    sim_script=stationary_sim.py
    verify_script=verify_slam.py
    expected_status=STATIONARY_SENSOR_TEST_COMPLETE
    start_ros "$out/probe.log" /usr/bin/python3 "$code/slam_probe.py" --out "$out/ros" --tf-audit "$out/ros/tf_writer_evidence.tsv" --token "$token"
else
    start_ros "$out/localization.log" ros2 launch nav2_bringup localization_launch.py \
        map:="$repo/maps/solvent_facility/solvent_facility_v2.yaml" \
        params_file:="$out/nav2_diagnostic.yaml" use_sim_time:=true autostart:=true use_composition:=False
    start_ros "$out/planner.log" ros2 run nav2_planner planner_server --ros-args --params-file "$out/nav2_diagnostic.yaml"
    if [[ "$mode" == motion ]]; then
        sim_script=motion_sim.py
        verify_script=verify_motion.py
        expected_status=PLAN_MOTION_TEST_COMPLETE
        start_ros "$out/gate.log" /usr/bin/python3 "$code/gate_runner.py" --ros-args -p use_sim_time:=true
        start_ros "$out/probe.log" /usr/bin/python3 "$code/motion_probe.py" --out "$out/ros" --config "$code/trial_config.json" \
            --map-png "$repo/maps/solvent_facility/solvent_facility_v2.png" --tf-audit "$out/ros/tf_writer_evidence.tsv" --token "$token"
    else
        sim_script=stationary_sim.py
        verify_script=verify_localization.py
        expected_status=STATIONARY_SENSOR_TEST_COMPLETE
        start_ros "$out/probe.log" /usr/bin/python3 "$code/localization_probe.py" --out "$out/ros" \
            --map-png "$repo/maps/solvent_facility/solvent_facility_v2.png" --tf-audit "$out/ros/tf_writer_evidence.tsv" --token "$token"
    fi
fi
probe=${pids[-1]}
# Native ROS bridge uses bundled Jazzy library directory (5.1 installation layouts).
root=$(dirname "$(readlink -f "$isaac")")
lib=''
for candidate in "$root/exts/isaacsim.ros2.bridge/jazzy/lib" "$root/exts/isaacsim.ros2.core/jazzy/lib"; do
    if [[ -d "$candidate" ]]; then lib=$candidate; break; fi
done
if [[ -z "$lib" ]]; then echo 'Isaac bundled Jazzy libraries not found; see Isaac installation.' | tee "$out/isaac_environment_error.log"; exit 1; fi
printf 'ROS_DOMAIN_ID=%s\nROS_DISTRO=jazzy\nLIB=%s\n' "$ROS_DOMAIN_ID" "$lib" > "$out/isaac_environment.txt"
nvidia-smi > "$out/gpu_before.txt" 2>&1 || true
setsid timeout --foreground --signal=INT --kill-after=20s 1200s env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u ROS_PACKAGE_PATH -u ROS_VERSION -u ROS_PYTHON_VERSION \
    ROS_DISTRO=jazzy LD_LIBRARY_PATH="$lib" "$isaac" "$code/$sim_script" --repo "$repo" --out "$out/sim" --token "$token" > "$out/sim.log" 2>&1 &
sim=$!;pids+=("$sim")
# A probe failure before startup must not leave a simulator running for its entire timeout.
while kill -0 "$sim" 2>/dev/null && kill -0 "$probe" 2>/dev/null; do sleep 1; done
if ! kill -0 "$probe" 2>/dev/null && [[ ! -f "$out/ros/summary.json" ]]; then kill -INT -- "-$sim" 2>/dev/null || true; fi
if ! kill -0 "$sim" 2>/dev/null; then
    # Native exit code can be zero even if the Python result is FAILED.
    if ! python3 - "$out/sim/summary.json" "$expected_status" <<'CHECKSIM'
import json,sys
from pathlib import Path
try:
    ok=json.loads(Path(sys.argv[1]).read_text()).get('status')==sys.argv[2]
except (OSError,ValueError):
    ok=False
sys.exit(0 if ok else 1)
CHECKSIM
    then kill -INT -- "-$probe" 2>/dev/null || true; fi
fi
src=0; wait "$sim" || src=$?
prc=0; wait "$probe" || prc=$?
echo "$src" > "$out/sim.exitcode"; echo "$prc" > "$out/ros.exitcode"
# Preserve Python stack generated for this specific crash (if present).
python3 - "$out" <<'STACKPY'
import pathlib,re,sys,shutil
out=pathlib.Path(sys.argv[1])
text=(out/'sim.log').read_text(errors='replace')
for name in re.findall(r"'([^'\n]+\.py\.txt)'",text):
    p=pathlib.Path(name)
    if p.is_file() and p.stat().st_size < 2_000_000:
        shutil.copy2(p,out/'sim'/p.name)
STACKPY
nvidia-smi > "$out/gpu_after.txt" 2>&1 || true
vrc=0
python3 "$code/$verify_script" "$out" | tee "$out/verdict.txt" || vrc=$?
if (( src || prc || vrc )); then exit 1; fi
