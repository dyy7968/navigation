#!/bin/bash
# Watchdog: keep the simulation + Nav2 stack healthy for the guided goal task.
# Runs in the user's host session (no sandbox), restarts the stack automatically.

export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export DISPLAY=:0

LOG=/tmp/task_watchdog.log
HEALTH_OUT=/tmp/task_watchdog_health.log
STACK_LOG=/tmp/task_watchdog_stack.log
STOP_FLAG=/tmp/task_watchdog.stop
INTERVAL=8

log() {
  echo "[$(date '+%T')] $*" >> "$LOG"
}

source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

rm -f "$STOP_FLAG"
echo "=== watchdog started $(date '+%F %T') pid=$$ ===" > "$LOG"

consecutive_fail=0

while [ ! -f "$STOP_FLAG" ]; do
  if timeout 18 /usr/bin/python3 /home/dai/navigation_task/scripts/check_stack_health.py \
      --namespace red_standard_robot1 --window 4 > "$HEALTH_OUT" 2>&1; then
    if [ "$consecutive_fail" -ne 0 ]; then
      log "stack healthy again: $(cat "$HEALTH_OUT")"
    fi
    consecutive_fail=0
    sleep "$INTERVAL"
    continue
  fi

  health="$(tr '\n' ' ' < "$HEALTH_OUT" 2>/dev/null)"
  consecutive_fail=$((consecutive_fail + 1))
  log "unhealthy #$consecutive_fail: ${health:-no output}"

  if [ "$consecutive_fail" -lt 2 ]; then
    sleep 4
    continue
  fi

  log "restarting stack ..."
  # Stop any foreground launcher the user may still have running, so it cannot
  # run its failure cleanup on top of our fresh stack.
  pkill -TERM -f 'scripts/start_task_new_stack.sh' 2>/dev/null || true
  sleep 1
  /home/dai/navigation_task/scripts/start_task_new_stack.sh --stop >> "$LOG" 2>&1
  sleep 2

  timeout 260 /home/dai/navigation_task/scripts/start_task_new_stack.sh > "$STACK_LOG" 2>&1
  rc=$?
  if [ "$rc" -eq 0 ]; then
    summary="$(grep -E 'localization ready|init_spin_speed|\[4/4\]' "$STACK_LOG" | tr '\n' ' ')"
    log "restart OK (rc=0): $summary"
    consecutive_fail=0
  else
    log "restart FAILED (rc=$rc): $(tail -4 "$STACK_LOG" | tr '\n' ' ')"
    /home/dai/navigation_task/scripts/start_task_new_stack.sh --stop >> "$LOG" 2>&1
    sleep 5
  fi
done

log "watchdog stopped by flag"
