#!/bin/bash
# stop_all.sh - 安全且优雅地终止运行中的控制进程

BASE_DIR="$(dirname "$(readlink -f "$0")")"

echo "[WARN] [EMERGENCY] SCRIPT CLEANER INITIATED..."
echo "[WARN] [EMERGENCY] Calling specific stop sub-scripts..."

# 1. 优先调用对应的模式终止子脚本
if [ -f "$BASE_DIR/stop_teleop.sh" ]; then
  bash "$BASE_DIR/stop_teleop.sh"
fi

if [ -f "$BASE_DIR/stop_gravity.sh" ]; then
  bash "$BASE_DIR/stop_gravity.sh"
fi

# 2. 停止单关节分发相关的短进程，不使用大范围误伤指令
echo "[INFO] Cleaning up send_joint_target processes..."
pkill -f send_joint_target.py || true

# 3. 双层清理遗留的 PID 缓存文件
rm -f /tmp/at75_teleop.pid /tmp/at75_gravity.pid

echo "[INFO] [EMERGENCY] All control scripts cleared safely and gracefully."
exit 0
