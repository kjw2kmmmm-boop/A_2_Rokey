#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
ISAAC_PID=""

cleanup() {
    if [[ -n "$ISAAC_PID" ]] && kill -0 "$ISAAC_PID" 2>/dev/null; then
        kill "$ISAAC_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"

# Start Isaac Sim only if port 8226 is not already listening
if ! python3 -c "import socket; s=socket.socket(); s.settimeout(0.5); s.connect(('127.0.0.1', 8226)); s.close()" 2>/dev/null; then
    echo "[run_local_all] Isaac Sim 실행 중... (로그: $REPO_DIR/isaac.log)"
    "$HOME/isaacsim/isaac-sim.sh" --enable isaacsim.code_editor.vscode --enable isaacsim.ros2.bridge > "$REPO_DIR/isaac.log" 2>&1 &
    ISAAC_PID=$!
else
    echo "[run_local_all] 이미 켜진 Isaac Sim(127.0.0.1:8226)에 연결합니다."
fi

python3 "$REPO_DIR/isaac_sim/tetete/start_all.py" --isaac 127.0.0.1 --forklift "$@"
