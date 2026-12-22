#!/bin/bash
# Start Gazebo simulation + Nav2 and wait until localization is ready.
# Handles stale processes, Gazebo startup crashes and default-paused world.

export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export PYTHONPATH=/home/dai/ros_ws/src/xmacro:/home/dai/ros_ws/src/sdformat_tools:$PYTHONPATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

SIM_LOG=/tmp/new_sim.log
NAV_LOG=/tmp/new_nav.log
UNPAUSE_LOG=/tmp/new_unpause.log

cleanup_all() {
  local patterns='rm_navigation_simulation_launch.py|bringup_sim.launch.py|ros2 launch|ign gazebo|ign-gazebo|ign_sim_pointcloud_tool|terrainAnalysis|component_container_isolated|pointlio_mapping|wait_for_localization|ros_gz_sim|parameter_bridge|robot_state_publisher|simple_competition_1v1|rviz_launch.py|pose_bridge|rfid_bridge|rmua19_robot_base|joy_node|pb_teleop_twist_joy_node'
  pkill -TERM -f "$patterns" 2>/dev/null || true
  pkill -x rviz2 2>/dev/null || true
  sleep 2
  # Escalate: software-rendered Gazebo and nav containers can ignore SIGTERM.
  pkill -KILL -f "$patterns" 2>/dev/null || true
  pkill -KILL -x rviz2 2>/dev/null || true
  for _ in $(seq 1 10); do
    if ! pgrep -f "$patterns" >/dev/null 2>&1; then
      break
    fi
    pkill -KILL -f "$patterns" 2>/dev/null || true
    sleep 1
  done
  sleep 1
  rm -f /dev/shm/fastrtps_* 2>/dev/null || true
}

cleanup_sim_only() {
  pkill -TERM -f 'bringup_sim.launch.py|ros2 launch|ign gazebo|ign-gazebo|ros_gz_sim|parameter_bridge|robot_state_publisher|rmua19_robot_base' 2>/dev/null || true
  sleep 2
  pkill -KILL -f 'bringup_sim.launch.py|ros2 launch|ign gazebo|ign-gazebo|ros_gz_sim|parameter_bridge|robot_state_publisher|rmua19_robot_base' 2>/dev/null || true
  sleep 1
}

USE_RVIZ=False
for arg in "$@"; do
  case "$arg" in
    --stop)
      cleanup_all
      echo "simulation/navigation processes stopped."
      exit 0
      ;;
    --rviz)
      USE_RVIZ=True
      ;;
  esac
done

cleanup_all
rm -f "$SIM_LOG" "$NAV_LOG" "$UNPAUSE_LOG" /tmp/new_sim.pid /tmp/new_nav.pid /tmp/new_rviz.pid

echo "[1/4] starting Gazebo simulation ..."
sim_ok=0
for attempt in 1 2 3; do
  rm -f "$SIM_LOG" "$UNPAUSE_LOG"
  nohup ros2 launch rmu_gazebo_simulator bringup_sim.launch.py > "$SIM_LOG" 2>&1 &
  SIM_PID=$!
  echo "$SIM_PID" > /tmp/new_sim.pid

  topic_ok=0
  for _ in $(seq 1 45); do
    if grep -q 'Segmentation fault\|process has died' "$SIM_LOG" 2>/dev/null; then
      break
    fi
    if grep -q 'OK creation of entity' "$SIM_LOG" 2>/dev/null; then
      topic_ok=1
      break
    fi
    sleep 1
  done

  if [ "$topic_ok" -ne 1 ] || grep -q 'Segmentation fault' "$SIM_LOG" 2>/dev/null; then
    echo "      attempt $attempt failed (sensor/topic startup)"
    cleanup_sim_only
    continue
  fi

  # Give Gazebo sensors/render threads time to settle before unpausing.
  sleep 8
  if grep -q 'Segmentation fault' "$SIM_LOG" 2>/dev/null; then
    echo "      attempt $attempt failed (Gazebo render thread crashed)"
    cleanup_sim_only
    continue
  fi

  unpaused=0
  for _ in $(seq 1 10); do
    ign service -s /world/default/control \
      --reqtype ignition.msgs.WorldControl \
      --reptype ignition.msgs.Boolean \
      --timeout 30000 --req 'pause: false' > "$UNPAUSE_LOG" 2>&1 || true
    if grep -q 'data: true' "$UNPAUSE_LOG" 2>/dev/null; then
      unpaused=1
      break
    fi
    sleep 2
  done

  if [ "$unpaused" -eq 1 ] && ! grep -q 'Segmentation fault' "$SIM_LOG" 2>/dev/null; then
    clock_ok=0
    for _ in $(seq 1 5); do
      if /usr/bin/python3 /home/dai/navigation_task/scripts/check_sim_clock.py --timeout 8; then
        clock_ok=1
        break
      fi
      ign service -s /world/default/control \
        --reqtype ignition.msgs.WorldControl \
        --reptype ignition.msgs.Boolean \
        --timeout 10000 --req 'pause: false' > /dev/null 2>&1 || true
      sleep 1
    done
    if [ "$clock_ok" -eq 1 ] && /usr/bin/python3 /home/dai/navigation_task/scripts/check_tf_ready.py \
      --namespace red_standard_robot1 --frame base_footprint --timeout 15; then
      sim_ok=1
      break
    fi
    echo "      attempt $attempt failed (clock/TF check)"
  else
    echo "      attempt $attempt failed (unpause/render check)"
  fi
  cleanup_sim_only
done

if [ "$sim_ok" -ne 1 ]; then
  echo "[ERROR] Gazebo simulation failed to start after 3 attempts."
  echo "----- $SIM_LOG (tail) -----"
  tail -15 "$SIM_LOG" 2>/dev/null
  exit 1
fi
echo "[sensor ready] [sim alive] [unpaused]"

echo "[2/4] starting Nav2 navigation stack ..."
rm -f "$NAV_LOG"
# RViz is launched separately below so closing/crashing RViz cannot shut down
# the whole navigation launch (upstream rviz_launch.py emits Shutdown on exit).
nohup ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False > "$NAV_LOG" 2>&1 &
NAV_PID=$!
echo "$NAV_PID" > /tmp/new_nav.pid

action_ok=0
for _ in $(seq 1 120); do
  if timeout 2 ros2 action list 2>/dev/null | grep -q '^/red_standard_robot1/navigate_to_pose$'; then
    action_ok=1
    break
  fi
  sleep 1
done
if [ "$action_ok" -ne 1 ]; then
  echo "[ERROR] Nav2 navigate_to_pose action did not appear; cleaning up."
  tail -15 "$NAV_LOG" 2>/dev/null
  cleanup_all
  exit 1
fi
echo "[navigation action ready]"

echo "[3/4] waiting for localization (cloud_registered + map->odom TF) ..."
if /usr/bin/python3 /home/dai/navigation_task/scripts/wait_for_localization.py \
  --namespace red_standard_robot1 --timeout 180 \
  > /tmp/new_localization_wait.log 2>&1; then
  WLOG=$(cat /tmp/new_localization_wait.log)
  echo "$WLOG"
  if ! echo "$WLOG" | grep -q 'localization ready'; then
    echo "[ERROR] localization not ready; cleaning up."
    tail -10 "$NAV_LOG" 2>/dev/null
    cleanup_all
    exit 1
  fi
else
  echo "[ERROR] wait_for_localization.py failed; cleaning up."
  cat /tmp/new_localization_wait.log 2>/dev/null
  cleanup_all
  exit 1
fi

echo "[4/4] waiting for Nav2 lifecycle activation ..."
lifecycle_ok=0
for _ in $(seq 1 90); do
  if grep -qE 'lifecycle_manager_navigation.*Managed nodes are active' "$NAV_LOG" 2>/dev/null; then
    lifecycle_ok=1
    break
  fi
  sleep 1
done
if [ "$lifecycle_ok" -ne 1 ]; then
  echo "[ERROR] Nav2 managed nodes did not become active."
  tail -10 "$NAV_LOG" 2>/dev/null
  cleanup_all
  exit 1
fi

echo "[4/4] checking fake_vel_transform init_spin_speed ..."
if /usr/bin/python3 /home/dai/navigation_task/scripts/check_spin_param.py \
  --namespace red_standard_robot1 --timeout 25; then
  echo "      fake_vel_transform init_spin_speed = 0.0"
else
  rc=$?
  echo "[ERROR] fake_vel_transform check failed (rc=$rc)."
  cleanup_all
  exit 1
fi

if [ "$USE_RVIZ" = "True" ]; then
  echo "[info] starting RViz (independent from Nav2 launch) ..."
  nohup ros2 launch pb2025_nav_bringup rviz_launch.py \
    namespace:=red_standard_robot1 > /tmp/new_rviz.log 2>&1 &
  echo $! > /tmp/new_rviz.pid
  sleep 3
  echo "      RViz log: /tmp/new_rviz.log"
fi

echo "[4/4] stack is running. Keep this terminal open."
echo "      sim PID=$(cat /tmp/new_sim.pid)  nav PID=$(cat /tmp/new_nav.pid)"
echo "      next: send the new goal (3.6, -4.1, yaw 0.0)"
