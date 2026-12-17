#!/bin/bash
set -e
d="$(dirname "$(readlink -f "$0")")"
cd "$d/../../.."  # 저장소 루트
source /opt/ros/jazzy/setup.bash
source "$PWD/install/setup.bash"  # 저장소 루트에서 colcon build 한 결과
export ROS_DOMAIN_ID=109 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/solvent:$PYTHONPATH" ROS_LOG_DIR="$d/ros"
for i in {1..95}; do
    grep -q 'REHEARSAL_CAMERA_RESTORED' "$d/desktop.log" && grep -q '^GUI_READY' "$d/rehearsal.log" && break
    if test -s "$d/staged_gui_error.log"; then exit 1; fi
    sleep 1
done
grep -q 'REHEARSAL_CAMERA_RESTORED' "$d/desktop.log" && grep -q '^GUI_READY' "$d/rehearsal.log"
timeout --signal=INT 2400 python3 -u -c "from solvent.facility.isaac_bridge_node import main; main()" --ros-args -p use_sim_time:=true -p goal_timeout_sec:=360.0 -p run_id:=facility-observation-132 >> "$d/rehearsal.log" 2>&1 &
timeout --signal=INT 2400 python3 -u -c "from solvent.nav.master_status_node import main; main()" --ros-args -p use_sim_time:=true >> "$d/rehearsal.log" 2>&1 &
timeout --signal=INT 2400 python3 -u "$d/delivery_tm.py" --ros-args -p use_sim_time:=true -p run_id:=facility-observation-132 >> "$d/rehearsal.log" 2>&1 &
timeout --signal=INT 2400 python3 -u -c "from solvent.task_manager.leak_response_node import main; main()" --ros-args --params-file "$PWD/src/solvent/config/leak_response.yaml" -p use_sim_time:=true >> "$d/rehearsal.log" 2>&1 &
timeout --signal=INT 2400 python3 -u -c "from solvent.arm.arm_control_node import main; main()" --ros-args --params-file "$d/integration-validation/partial-300/arm.yaml" -p valves_file:="$d/integration-validation/partial-300/valves-A-N1.yaml" >> "$d/rehearsal.log" 2>&1 &
timeout 45 ros2 topic echo --once --filter "m.motion == 1" /master/status solvent_interfaces/msg/RobotStatus > "$d/start.log" 2>&1
if grep -q '^motion: 1$' "$d/start.log"; then
    timeout 30 ros2 topic echo --once --no-daemon /task_manager/safety_status solvent_interfaces/msg/SafetyStatus >> "$d/start.log" 2>&1
    timeout 15 ros2 service call /task_manager/start std_srvs/srv/Trigger '{}' >> "$d/start.log" 2>&1
fi
wait
