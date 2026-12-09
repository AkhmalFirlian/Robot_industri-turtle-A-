#!/usr/bin/env bash
# Source this file in every new terminal before using the package:
#
#   source env.sh
#
# It loads ROS 2 Jazzy, the TurtleBot3 workspace, and this project's
# install/ overlay (so `ros2 run tb3_astar_nav ...` works).
#
# Optional: make it permanent for this project by adding this line to
# ~/.bashrc (adjust the path if you move the folder):
#   source "/home/akhmal/Documents/tugas robot/env.sh"

_this_file="${BASH_SOURCE[0]:-$0}"
_project_dir="$(cd "$(dirname "$_this_file")" && pwd)"

source /opt/ros/jazzy/setup.bash

if [ -f "$HOME/turtlebot3_ws/install/setup.bash" ]; then
  source "$HOME/turtlebot3_ws/install/setup.bash"
fi

if [ -f "$_project_dir/install/setup.bash" ]; then
  source "$_project_dir/install/setup.bash"
else
  echo "[env.sh] install/ belum ada. Jalankan dulu:" >&2
  echo "         colcon build --symlink-install" >&2
fi

if ros2 pkg prefix tb3_astar_nav >/dev/null 2>&1; then
  echo "[env.sh] siap: $(ros2 pkg prefix tb3_astar_nav)"
else
  echo "[env.sh] paket tb3_astar_nav belum terdeteksi; cek build." >&2
fi

unset _this_file _project_dir
