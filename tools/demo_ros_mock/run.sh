#!/bin/bash
D=$(dirname "$(readlink -f "$0")"); R=${1:-run}; OUT=${OUT:-/tmp/demo_ros_mock}; rm -rf $OUT/$R; mkdir -p $OUT/$R
cd "$D/../.."
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export PYTHONUNBUFFERED=1 ROS_DOMAIN_ID=109 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
setsid ros2 launch solvent demo_sequence_mock.launch.py records_path:=$OUT/$R/records.jsonl > $OUT/$R/launch.log 2>&1 &
L=$!
[ -z "$NOSHIM" ] && setsid python3 $D/mock_shims.py > $OUT/$R/shims.log 2>&1 &
M=$!; [ -n "$NOSHIM" ] && M=
sleep 15
python3 $D/operator.py $OUT/$R/final.json ${LIMIT:-400} > $OUT/$R/operator.log 2>&1
kill -INT -$L ${M:+-$M} 2>/dev/null; sleep 5; kill -9 -$L ${M:+-$M} 2>/dev/null
echo finished
