#!/bin/bash

PID_FILE="/tmp/at75_gravity.pid"

echo "[INFO] stopping AT75 gravity compensation..."

if [ -f "$PID_FILE" ]; then
  PID=$(cat "$PID_FILE")

  if kill -0 "$PID" 2>/dev/null; then
    kill "$PID"
    sleep 1
    if kill -0 "$PID" 2>/dev/null; then
      kill -9 "$PID" 2>/dev/null || true
    fi
    echo "[INFO] stopped pid=$PID"
  else
    echo "[WARN] pid file exists but process is not running"
  fi

  rm -f "$PID_FILE"
else
  echo "[WARN] no pid file found"
fi

pkill -f gravity_comp.launch.py || true
pkill -f gravity_compensation_node || true

echo "[INFO] AT75 gravity compensation stopped"
