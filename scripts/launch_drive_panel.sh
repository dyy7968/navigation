#!/bin/bash
# Launcher for the graphical drive panel (used by the desktop .desktop icon).
# Keeps all ROS env setup out of the .desktop Exec string to avoid quoting issues.
# Locates drive_panel.py relative to this script so the repo stays portable.
LOG=/tmp/drive_panel.log
{
  echo "=== launch $(date '+%F %T') ==="
  echo "DISPLAY=$DISPLAY"
  export DISPLAY=${DISPLAY:-:0}
  export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export LIBGL_ALWAYS_SOFTWARE=1
  source /opt/ros/humble/setup.bash
  SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  if [ -f /home/dai/ros_ws/install/setup.bash ]; then
    source /home/dai/ros_ws/install/setup.bash
  fi
  echo "env ready, starting $SCRIPT_DIR/drive_panel.py"
  exec /usr/bin/python3 "$SCRIPT_DIR/drive_panel.py" \
    --namespace red_standard_robot1 --speed 0.3 --turn 0.5 --frame body
} >>"$LOG" 2>&1
