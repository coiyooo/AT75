#!/bin/bash
set -e

PID_FILE="/tmp/at75_teleop.pid"

if [ ! -f "$PID_FILE" ]; then
  echo "[INFO] teleop is not running: no pid file"
  exit 0
fi

PID=$(cat "$PID_FILE")

if kill -0 "$PID" 2>/dev/null; then
  echo "[INFO] stopping teleop process group, pid=$PID"
  kill -TERM -"$PID" 2>/dev/null || true
  sleep 2

  if kill -0 "$PID" 2>/dev/null; then
    echo "[WARN] process still alive, force killing..."
    kill -KILL -"$PID" 2>/dev/null || true
  fi
else
  echo "[INFO] pid exists but process is not alive"
fi

rm -f "$PID_FILE"
echo "[INFO] teleop stopped"
