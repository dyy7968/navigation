#!/bin/bash
# Switch to manual-driving mode: stop the full nav stack, start Gazebo + robot_base
# + referee ONLY (no Nav2), and unpause. With Nav2 down, velocity_smoother no longer
# publishes zero Twist to /red_standard_robot1/cmd_vel, so the drive panel works.
#
# Run this in YOUR OWN interactive terminal so ROS 2 DDS discovery is shared with
# the drive panel. Then launch the graphical drive panel (desktop icon or drive_panel.py).

export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export PYTHONPATH=/home/dai/ros_ws/src/xmacro:/home/dai/ros_ws/src/sdformat_tools:$PYTHONPATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

SIM_LOG=/tmp/manual_sim.log
UNPAUSE_LOG=/tmp/manual_unpause.log

echo "[0/3] stopping full navigation stack ..."
/home/dai/navigation_task/scripts/start_task_new_stack.sh --stop
rm -f "$SIM_LOG" "$UNPAUSE_LOG" /tmp/manual_sim.pid

echo "[1/3] starting Gazebo simulation only (no Nav2) ..."
nohup ros2 launch rmu_gazebo_simulator bringup_sim.launch.py > "$SIM_LOG" 2>&1 &
echo $! > /tmp/manual_sim.pid

entity_ok=0
for _ in $(seq 1 60); do
  if grep -q 'Segmentation fault\|process has died' "$SIM_LOG" 2>/dev/null; then
    echo "[ERROR] Gazebo crashed during startup."
    tail -15 "$SIM_LOG"
    exit 1
  fi
  if grep -q 'OK creation of entity' "$SIM_LOG" 2>/dev/null; then
    entity_ok=1
    break
  fi
  sleep 1
done
if [ "$entity_ok" -ne 1 ]; then
  echo "[ERROR] robot entity not created."
  tail -15 "$SIM_LOG"
  exit 1
fi

sleep 8
echo "[2/3] unpausing world ..."
for _ in $(seq 1 10); do
  ign service -s /world/default/control \
    --reqtype ignition.msgs.WorldControl \
    --reptype ignition.msgs.Boolean \
    --timeout 30000 --req 'pause: false' > "$UNPAUSE_LOG" 2>&1 || true
  if grep -q 'data: true' "$UNPAUSE_LOG" 2>/dev/null; then
    break
  fi
  sleep 2
done

echo "[3/3] checking /clock ..."
/usr/bin/python3 /home/dai/navigation_task/scripts/check_sim_clock.py --timeout 15 || {
  echo "[ERROR] /clock not advancing."
  tail -10 "$SIM_LOG"
  exit 1
}

echo ""
echo "READY: Gazebo + robot_base only (Nav2 stopped, cmd_vel is uncontended)."
echo "Then open the graphical drive panel (double-click desktop icon), or run:"
echo "  /usr/bin/python3 ~/navigation_task/scripts/drive_panel.py --namespace red_standard_robot1 --speed 0.3 --turn 0.5"
echo ""
echo "To return to Nav2 navigation mode: ~/navigation_task/scripts/start_task_new_stack.sh --rviz"
