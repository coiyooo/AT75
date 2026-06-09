import { ProjectFile, RobotConfig } from "./types";

export const robotsData: RobotConfig[] = [
  {
    id: "AT75_LEFT_ARM",
    name: "AT75 左臂控制器",
    ip: "192.168.1.51",
    port: 8000,
    controller_topic: "/at75_left_arm_controller/joint_trajectory",
    joint_names: ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5", "Joint_6", "Joint_7"]
  }
];

export const jointLimitsData = {
  "Joint_1": [-170, 170],
  "Joint_2": [-120, 120],
  "Joint_3": [-170, 170],
  "Joint_4": [-120, 120],
  "Joint_5": [-170, 170],
  "Joint_6": [-120, 120],
  "Joint_7": [-175, 175]
};

export const projectFiles: ProjectFile[] = [
  {
    name: "server.py",
    path: "/robot_panel_server/server.py",
    category: "core",
    language: "python",
    content: `#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
server.py
RK3588 Web Control Server (AT75 单机器人版本)
"""
import os
import sys
import json
import math
import subprocess
import threading
import time
from typing import List
from pydantic import BaseModel, Field, validator
from fastapi import FastAPI, HTTPException, status
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from fastapi.responses import HTMLResponse, FileResponse

app = FastAPI(title="RK3588 Robot Web Upper Server")

# Web 跨域支持
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

system_state = {
    "current_mode": "IDLE",
    "emergency_status": "normal", # normal / emergency
    "motor_status": "disabled",  # enabled / disabled
    "ros_status": "running",
    "controller_status": "active",
    "active_robot_id": "AT75_LEFT_ARM",
    "joints": [0.0, 15.0, -20.0, 30.0, 0.0, 45.0, 0.0]
}
`
  },
  {
    name: "requirements.txt",
    path: "/robot_panel_server/requirements.txt",
    category: "core",
    language: "python",
    content: `fastapi>=0.70.0
uvicorn>=0.15.0
pydantic>=1.8.0
python-multipart`
  },
  {
    name: "README.md",
    path: "/robot_panel_server/README.md",
    category: "core",
    language: "markdown",
    content: `# RK3588 工业级机械臂平板 Web 上位机控制项目 (robot_panel_server)

完整、独立、可直接部署在搭载了 ROS2 Humble 机械臂主控控制器（如 RK3588）上的“平板 Web 一体控制上位机 + FastAPI 控制后端”完整最小可运行系统。

## 如何启动与访问
Uvicorn 命令行指令:
\`\`\`bash
pip3 install -r requirements.txt
chmod +x scripts/*.sh scripts/*.py
python3 server.py
\`\`\`
然后在平板浏览器访问: \`http://RK3588_IP:8000\``
  },
  {
    name: "robots.json",
    path: "/robot_panel_server/config/robots.json",
    category: "config",
    language: "json",
    content: `[
  {
    "id": "AT75_LEFT_ARM",
    "name": "AT75 左臂控制器",
    "ip": "192.168.1.51",
    "port": 8000,
    "controller_topic": "/at75_left_arm_controller/joint_trajectory",
    "joint_names": ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5", "Joint_6", "Joint_7"]
  }
]`
  },
  {
    name: "joint_limits.json",
    path: "/robot_panel_server/config/joint_limits.json",
    category: "config",
    language: "json",
    content: `{
  "Joint_1": [-170, 170],
  "Joint_2": [-120, 120],
  "Joint_3": [-170, 170],
  "Joint_4": [-120, 120],
  "Joint_5": [-170, 170],
  "Joint_6": [-120, 120],
  "Joint_7": [-175, 175]
}`
  },
  {
    name: "modes.json",
    path: "/robot_panel_server/config/modes.json",
    category: "config",
    language: "json",
    content: `{
  "states": {
    "IDLE": "待机状态 / 停止安全释放",
    "MOTOR_ENABLED": "电机已使能 / 正确通信中",
    "GRAVITY_READY": "重力补偿准备就绪",
    "GRAVITY_COMP": "重力补偿运行中",
    "TELEOP": "遥操作激活 / MoveIt Servo 控制中",
    "JOINT_MANUAL": "手动单关节控制中",
    "FAULT": "系统故障 / 紧急停止已按下"
  }
}`
  },
  {
    name: "send_joint_target.py",
    path: "/robot_panel_server/scripts/send_joint_target.py",
    category: "scripts",
    language: "python",
    content: `#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
send_joint_target.py - 用 rclpy 发布 trajectory_msgs/msg/JointTrajectory
"""
import sys
import argparse
import time

try:
    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
`
  },
  {
    name: "start_gravity.sh",
    path: "/robot_panel_server/scripts/start_gravity.sh",
    category: "scripts",
    language: "bash",
    content: `#!/bin/bash
set -e
echo "[INFO] Sourcing ROS2 workspace and launching gravity comp..."
# source /opt/ros/humble/setup.bash
# source ~/coiu/at75_ws/install/setup.bash
# ros2 launch at75_bringup gravity_compensation.launch.py`
  },
  {
    name: "stop_gravity.sh",
    path: "/robot_panel_server/scripts/stop_gravity.sh",
    category: "scripts",
    language: "bash",
    content: `#!/bin/bash
echo "[INFO] Stopping gravity compensation..."
# pkill -f gravity_compensation_node`
  },
  {
    name: "start_teleop.sh",
    path: "/robot_panel_server/scripts/start_teleop.sh",
    category: "scripts",
    language: "bash",
    content: `#!/bin/bash
set -e
echo "[INFO] Launching MoveIt Servo & PICO UDP Receiver node..."
# source /opt/ros/humble/setup.bash
# ros2 launch at75_bringup teleop.launch.py`
  },
  {
    name: "stop_all.sh",
    path: "/robot_panel_server/scripts/stop_all.sh",
    category: "scripts",
    language: "bash",
    content: `#!/bin/bash
echo "[WARN] Force stopping all controllers..."
pkill -f gravity || true
pkill -f teleop || true
pkill -f send_joint_target || true`
  },
  {
    name: "index.html",
    path: "/robot_panel_server/web/index.html",
    category: "web",
    language: "html",
    content: `<!-- html controls standard index -->
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <title>RK3588 Web Upper Panel</title>
</head>
<body> ... </body>
</html>`
  },
  {
    name: "app.js",
    path: "/robot_panel_server/web/app.js",
    category: "web",
    language: "javascript",
    content: `// app.js client controller
const API_BASE = "";
async function checkStatus() { ... }`
  }
];
