#!/bin/bash
set -e

PID_FILE="/tmp/at75_gravity.pid"
LOG_FILE="/tmp/at75_gravity.log"

if [ -f "$PID_FILE" ] && kill -0 $(cat "$PID_FILE") 2>/dev/null; then
  echo "[INFO] gravity already running, pid=$(cat $PID_FILE)"
  exit 0
fi

# Sourcing ROS2 environment
if [ -f "/opt/ros/humble/setup.bash" ]; then
  source /opt/ros/humble/setup.bash
fi
if [ -f "$HOME/coiu/at75_ws/install/setup.bash" ]; then
  source "$HOME/coiu/at75_ws/install/setup.bash"
fi

# Launch gravity compensation in background and redirect output
# 用户可以根据实际需要，在 README 中替换为：ros2 launch at75_bringup gravity_comp.launch.py
nohup ros2 launch at75_bringup gravity_comp.launch.py > "$LOG_FILE" 2>&1 &

echo $! > "$PID_FILE"
echo "[INFO] AT75 gravity compensation started"
echo "[INFO] PID: $(cat $PID_FILE)"
echo "[INFO] Log: $LOG_FILE"
