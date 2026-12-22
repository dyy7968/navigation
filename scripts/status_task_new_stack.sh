#!/bin/bash
# Print a quick health overview of the simulation/Nav2 stack for the guided goal task.

export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

echo "=== 1. key nodes ==="
nodes=$(timeout 6 ros2 node list 2>/dev/null)
for n in /red_standard_robot1/fake_vel_transform /red_standard_robot1/controller_server \
         /red_standard_robot1/bt_navigator /red_standard_robot1/robot_base; do
  if echo "$nodes" | grep -qx "$n"; then
    echo "  [OK]   $n"
  else
    echo "  [MISS] $n"
  fi
done

echo "=== 2. navigate_to_pose action ==="
if timeout 5 ros2 action list 2>/dev/null | grep -q '^/red_standard_robot1/navigate_to_pose$'; then
  echo "  [OK] navigate_to_pose available"
else
  echo "  [MISS] navigate_to_pose not available"
fi

echo "=== 3. fake_vel_transform init_spin_speed ==="
if /usr/bin/python3 /home/dai/navigation_task/scripts/check_spin_param.py \
  --namespace red_standard_robot1 --timeout 8 >/dev/null 2>&1; then
  echo "  [OK] init_spin_speed = 0.0"
else
  echo "  [WARN] fake_vel_transform missing or init_spin_speed != 0.0"
fi

echo "=== 4. simulation clock / lidar ==="
if timeout 4 ros2 topic echo /clock --once >/dev/null 2>&1; then
  echo "  [OK] /clock is publishing"
else
  echo "  [MISS] /clock has no data (Gazebo paused or stopped)"
fi
if timeout 6 ros2 topic hz /red_standard_robot1/livox/lidar 2>&1 | grep -q 'average rate'; then
  echo "  [OK] lidar is publishing"
else
  echo "  [MISS] lidar has no data"
fi

echo "=== 5. recent log errors ==="
grep -E 'Segmentation fault|process has died|Resetting managed|Error loading XML' /tmp/new_nav.log 2>/dev/null | tail -3 | sed 's/^/  /'
echo "  (sim log: /tmp/new_sim.log, nav log: /tmp/new_nav.log, rviz log: /tmp/new_rviz.log)"
