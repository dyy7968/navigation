#!/bin/bash
# Task 2: re-run the same task-1 goal after stopping non-core camera TF edges.
set -x

export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export DISPLAY=:0
export PYTHONPATH=/home/dai/ros_ws/src/xmacro:/home/dai/ros_ws/src/sdformat_tools:$PYTHONPATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LIBGL_ALWAYS_SOFTWARE=1

source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

ros2 launch rmu_gazebo_simulator bringup_sim.launch.py > /tmp/sim_gazebo.log 2>&1 &
SIM_PID=$!

for _ in $(seq 1 60); do
  if timeout 5 ros2 topic list 2>/dev/null | grep -q '^/red_standard_robot1/livox/lidar$'; then
    break
  fi
  sleep 1
done
sleep 6

for _ in $(seq 1 15); do
  ign service -s /world/default/control \
    --reqtype ignition.msgs.WorldControl \
    --reptype ignition.msgs.Boolean \
    --timeout 30000 --req 'pause: false' > /tmp/gz_unpause.log 2>&1 || true
  if grep -q 'data: true' /tmp/gz_unpause.log 2>/dev/null; then
    break
  fi
  sleep 2
done

ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False > /tmp/sim_nav.log 2>&1 &
NAV_PID=$!

for _ in $(seq 1 180); do
  if timeout 5 ros2 action list 2>/dev/null | grep -q '^/red_standard_robot1/navigate_to_pose$'; then
    break
  fi
  sleep 1
done
/usr/bin/python3 /home/dai/navigation_task/scripts/wait_for_localization.py \
  --namespace red_standard_robot1 --timeout 180 \
  > /tmp/localization_wait.log 2>&1

/usr/bin/python3 /home/dai/navigation_task/scripts/export_tf.py \
  --namespace red_standard_robot1 --duration 8 \
  --output /home/dai/navigation_task/tf/after.txt \
  > /tmp/export_tf_after.log 2>&1

/usr/bin/python3 /home/dai/navigation_task/scripts/diagnose_topics.py \
  --namespace red_standard_robot1 --duration 10 \
  > /tmp/topic_diag.log 2>&1

/usr/bin/python3 /home/dai/navigation_task/scripts/send_goal.py \
  --namespace red_standard_robot1 \
  --x 5.0 --y 0.0 --yaw 0.0 \
  --timeout 60.0 \
  --output /home/dai/navigation_task/records/task2_run1.json \
  > /tmp/task2_run1.log 2>&1
echo "GOAL_EXIT=$?"

wait
