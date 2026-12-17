cd "$(dirname "$(readlink -f "$0")")"
export DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority
export ROS_DOMAIN_ID=109 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
exec $HOME/isaacsim/python.sh delivery_desktop.py > desktop.log 2>&1
