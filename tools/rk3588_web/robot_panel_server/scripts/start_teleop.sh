#!/bin/bash
set -e

PID_FILE="/tmp/at75_teleop.pid"
LOG_FILE="/tmp/at75_teleop.log"

if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
  echo "[INFO] teleop already running, pid=$(cat "$PID_FILE")"
  exit 0
fi

source /opt/ros/humble/setup.bash
source "$HOME/coiu/at75_ws/install/setup.bash"

setsid bash -c 'ros2 launch at75_moveit_config at75_pico_full.launch.py' > "$LOG_FILE" 2>&1 &

echo $! > "$PID_FILE"

echo "[INFO] AT75 full teleop started"
echo "[INFO] PID: $(cat "$PID_FILE")"
echo "[INFO] Log: $LOG_FILE"
