#!/usr/bin/env bash
# Save the map currently built by SLAM to <prefix>.yaml + <prefix>.pgm.
#
#   ./tools/save_map.sh ~/map          # -> ~/map.yaml + ~/map.pgm
#
# Run it while slam_toolbox (or cartographer) is still publishing /map.
set -eo pipefail

PREFIX="${1:-$HOME/map}"

source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/turtlebot3_ws/install/setup.bash" ]; then
  source "$HOME/turtlebot3_ws/install/setup.bash"
fi

echo "Saving /map to ${PREFIX}.yaml + ${PREFIX}.pgm ..."
ros2 run nav2_map_server map_saver_cli -f "$PREFIX" --ros-args \
  -p save_map_timeout:=15.0 -p free_thresh_default:=0.25

ls -lh "${PREFIX}.yaml" "${PREFIX}.pgm"
echo
echo "Next step:"
echo "  ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true \\"
echo "      map:=${PREFIX}.yaml initial_x:=0 initial_y:=0 initial_yaw:=0"
