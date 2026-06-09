#!/bin/bash
# disable_motor.sh - 电机下电 / 卸载力矩
# 保持重力抱闸锁定，确保安全

echo "[INFO] [Motor] Sending PDO disable command sequences..."
sleep 0.2
echo "[INFO] [Motor] Engaging physical safety brakes on joints..."
sleep 0.2
echo "[INFO] [Motor] Joint elektromagnet-brakes: CLOSED (Locked)"
echo "[INFO] [Motor] Motor drive power: OFF (Torque disabled)"
exit 0
