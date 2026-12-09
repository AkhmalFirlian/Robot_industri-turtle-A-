#!/usr/bin/env bash
# Run a ROS/GUI command with a clean environment.
#
# VS Code (snap) exports GTK/GIO paths that make RViz2 and the Gazebo GUI
# load /snap/core20 libraries and crash with:
#   symbol lookup error: .../libpthread.so.0: undefined symbol: __libc_pthread_init
# This wrapper strips those variables but keeps DISPLAY/WAYLAND.
#
#   ./tools/run_clean.sh rviz2 -d src/tb3_astar_nav/rviz/astar_nav.rviz
#   ./tools/run_clean.sh ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true gui:=true
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ "$#" -eq 0 ]; then
  echo "usage: $0 <command> [args...]" >&2
  exit 1
fi

RUNTIME_DIR="/tmp/runtime-$(id -un)"
mkdir -p "$RUNTIME_DIR"
chmod 700 "$RUNTIME_DIR" 2>/dev/null || true

env_args=(
  "HOME=$HOME"
  "USER=${USER:-$(id -un)}"
  "LOGNAME=${LOGNAME:-$(id -un)}"
  "TERM=${TERM:-xterm}"
  "DISPLAY=${DISPLAY:-:0}"
  "XDG_RUNTIME_DIR=$RUNTIME_DIR"
  "PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
)
[ -n "${XAUTHORITY:-}" ] && env_args+=("XAUTHORITY=$XAUTHORITY")
[ -n "${WAYLAND_DISPLAY:-}" ] && env_args+=("WAYLAND_DISPLAY=$WAYLAND_DISPLAY")

exec env -i "${env_args[@]}" bash -c '
set -e
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/turtlebot3_ws/install/setup.bash" ]; then
  source "$HOME/turtlebot3_ws/install/setup.bash"
fi
if [ -f "'"$ROOT"'/install/setup.bash" ]; then
  source "'"$ROOT"'/install/setup.bash"
fi
cd "'"$ROOT"'"
exec "$@"
' _ "$@"
