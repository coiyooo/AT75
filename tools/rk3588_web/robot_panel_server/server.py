#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
server.py

RK3588 Web Control Server (AT75 单机器人版本)
一、技术栈: Python FastAPI + Uvicorn + Pydantic
二、功能板块:
    1. 设备监测 (ROS2 + CAN通信 + 电机状态 + 七轴角度真实/仿真反馈)
    2. 安全状态机 (IDLE -> MOTOR_ENABLED -> GRAVITY_READY -> GRAVITY_COMP / TELEOP / JOINT_MANUAL)
    3. 运行控制 (通过运行 sh/py 脚本，触发对应控制层节点，并且采用后台 PID 文件追踪)
    4. 保护断言 (关节超限检查, 模式互斥检查, 零度或非法控制输入拦截)
三、启动命令:
    uvicorn server:app --host 0.0.0.0 --port 8000
"""

import os
import sys
import json
import math
import subprocess
import threading
import time
from typing import List, Optional
from pydantic import BaseModel, Field, validator

from fastapi import FastAPI, HTTPException, status
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from fastapi.responses import HTMLResponse, FileResponse

# --- 1. 固定机器人配置 ---
ROBOT_ID = "AT75_LEFT_ARM"
ROBOT_NAME = "AT75 左臂控制器"
ROBOT_IP = "192.168.1.51"
ROBOT_PORT = 8000
CONTROLLER_TOPIC = "/at75_left_arm_group_controller/joint_trajectory"
JOINT_NAMES = ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5", "Joint_6", "Joint_7"]

# --- 2. 初始化 FastAPI ---
app = FastAPI(
    title="RK3588 Tablet Upper Computer Panel Backend (AT75 Single Arm Edition)",
    description="Dedicated single-robot control panel backend for AT75 Left Arm.",
    version="1.2.0"
)

# CORS 配置：允许指定来源的网页访问本机 FastAPI 接口
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# --- 3. 核心状态维护与路径设定 ---
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_DIR = os.path.join(BASE_DIR, "config")
SCRIPTS_DIR = os.path.join(BASE_DIR, "scripts")

# 加载安全关节限位配置
def load_json_config(filename, default_val):
    path = os.path.join(CONFIG_DIR, filename)
    try:
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
    except Exception as e:
        print(f"[WARN] Failed to load config {filename}: {e}", file=sys.stderr)
    return default_val

joint_limits_config = load_json_config("joint_limits.json", {
    "Joint_1": [-170, 170],
    "Joint_2": [-120, 120],
    "Joint_3": [-170, 170],
    "Joint_4": [-120, 120],
    "Joint_5": [-170, 170],
    "Joint_6": [-120, 120],
    "Joint_7": [-175, 175]
})

# 系统虚拟状态机变量 (在 RK3588 上维持这些运行参数)
# 可选状态: "IDLE", "MOTOR_ENABLED", "GRAVITY_READY", "GRAVITY_COMP", "TELEOP", "JOINT_MANUAL", "FAULT"
system_state = {
    "current_mode": "IDLE",
    "emergency_status": "normal",  # normal / emergency
    "motor_status": "disabled",   # enabled / disabled / unknown
    "ros_status": "stopped",       # running / stopped / unknown
    "controller_status": "inactive", # active / inactive / unknown
    "joints": [0.0, 15.0, -20.0, 30.0, 0.0, 45.0, 0.0], # 7关节当前角度值，保存为 degree
    "last_error": None
}

# --- 4. 进程存在、ROS 与控制器状态实际检测函数群 ---

def is_pid_running(pid_file: str) -> bool:
    """读取指定 pid 文件，判断进程是否存在且正在运行"""
    if not os.path.exists(pid_file):
        return False
    try:
        with open(pid_file, "r") as f:
            pid_content = f.read().strip()
            if not pid_content:
                return False
            pid = int(pid_content)
        # kill -0 探测进程是否存在且可控
        os.kill(pid, 0)
        return True
    except (ProcessLookupError, OSError):
        return False
    except Exception:
        return False

def check_ros_status() -> str:
    """尝试通过执行 ros2 命令探测 ROS2 运行状态"""
    if sys.platform != "linux":
        return "running"  # 非 Linux 下做仿真运行
    try:
        res = subprocess.run(
            ["bash", "-lc", "source /opt/ros/humble/setup.bash && ros2 node list"],
            capture_output=True,
            text=True,
            timeout=3.0
        )
        if res.returncode == 0:
            return "running"
        else:
            return "stopped"
    except Exception:
        return "stopped"

def check_controller_status() -> str:
    """尝试通过执行 ros2 control 探测控制器活动状态"""
    if sys.platform != "linux":
        return "active"  # 非 Linux 下做仿真运行
    try:
        res = subprocess.run(
            ["bash", "-lc", "source /opt/ros/humble/setup.bash && source ~/coiu/at75_ws/install/setup.bash && ros2 control list_controllers"],
            capture_output=True,
            text=True,
            timeout=3.0
        )
        if res.returncode == 0:
            output = res.stdout.lower()
            if "active" in output:
                return "active"
            return "inactive"
        else:
            return "inactive"
    except Exception:
        return "inactive"

def get_tail_of_file(filepath: str, lines_count: int = 100) -> str:
    """获取指定文本文件最后的 100 行用于提取后台流式守护日志"""
    if not os.path.exists(filepath):
        return f"[WARN] 日志文件 '{filepath}' 暂未生成。"
    try:
        with open(filepath, "r", encoding="utf-8", errors="ignore") as f:
            lines = f.readlines()
            tail = lines[-lines_count:]
            return "".join(tail)
    except Exception as e:
        return f"[ERROR] 读取日志文件异常: {str(e)}"

# --- 5. 仿真关节插值、Subprocess 触发器 ---

def run_script(script_name: str, args: List[str] = []) -> dict:
    """
    运行 shell/python 脚本，捕获输出与返回码。
    在普通非 Linux 与测试环境下支持自动 MOCK 回退。
    """
    script_path = os.path.join(SCRIPTS_DIR, script_name)
    
    if script_name.endswith(".py"):
        cmd = [sys.executable, script_path] + args
    else:
        if sys.platform != "linux" and script_name.endswith(".sh"):
            print(f"[SIMULATOR] Mock executing shell script: {script_name} with {args}")
            return {
                "success": True,
                "stdout": f"[SIMULATOR] Mock executing {script_name} successfully\n",
                "stderr": "",
                "returncode": 0
            }
        try:
            os.chmod(script_path, 0o755)
        except Exception:
            pass
        cmd = [script_path] + args

    try:
        print(f"[EXEC] Running command: {' '.join(cmd)}")
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=15.0
        )
        success = (result.returncode == 0)
        return {
            "success": success,
            "stdout": result.stdout,
            "stderr": result.stderr,
            "returncode": result.returncode
        }
    except subprocess.TimeoutExpired:
        return {
            "success": False,
            "stdout": "",
            "stderr": "Script execution timed out (limit: 15s)",
            "returncode": -1
        }
    except Exception as e:
        return {
            "success": False,
            "stdout": "",
            "stderr": f"Error running script {script_name}: {str(e)}",
            "returncode": -2
        }

# 仿真目标插值器线程，当点动关节下发后，平滑过渡关节度数
def smooth_move_joints_simulation(target_deg: List[float], duration: float):
    dt = 0.1
    steps = int(duration / dt)
    if steps <= 0:
        system_state["joints"] = target_deg.copy()
        return

    start_deg = system_state["joints"].copy()
    
    for i in range(1, steps + 1):
        if system_state["current_mode"] in ["FAULT", "IDLE"]:
            break
        
        ratio = i / steps
        current = []
        for s, tg in zip(start_deg, target_deg):
            current.append(round(s + (tg - s) * ratio, 2))
        
        system_state["joints"] = current
        time.sleep(dt)

    if system_state["current_mode"] not in ["FAULT", "IDLE"]:
        system_state["joints"] = target_deg.copy()

def trigger_joint_movement(target_deg: List[float], duration: float):
    thread = threading.Thread(
        target=smooth_move_joints_simulation,
        args=(target_deg, duration),
        daemon=True
    )
    thread.start()

# --- 6. HTTP API 接口路由与控制逻辑 ---

def make_response(success: bool, msg: str, data: dict = {}):
    return {
        "success": success,
        "message": msg,
        "timestamp": time.time(),
        "data": data,
        "state_context": {
            "mode": system_state["current_mode"],
            "emergency": system_state["emergency_status"],
            "motor": system_state["motor_status"],
            "joints": system_state["joints"]
        }
    }

class JointTargetModel(BaseModel):
    unit: str = Field(..., description="关节角单位, deg 或 rad")
    duration: float = Field(3.0, description="规划时间 (秒)")
    joints: List[float] = Field(..., description="7轴位置目标参数")

    @validator("joints")
    def check_length(cls, v):
        if len(v) != 7:
            raise ValueError("关节目标列表长度必须刚好为7")
        for val in v:
            if math.isnan(val) or math.isinf(val):
                raise ValueError("关节参数不能包含非数字（NaN / Infinity）")
        return v

    @validator("duration")
    def check_duration(cls, v):
        if v <= 0:
            raise ValueError("运动规划持续时间 duration 必须大于 0 秒")
        return v


@app.get("/status")
def get_system_status():
    """
    1. 获取全套机器人参数状态
    """
    teleop_ok = is_pid_running("/tmp/at75_teleop.pid")
    gravity_ok = is_pid_running("/tmp/at75_gravity.pid")
    
    system_state["ros_status"] = check_ros_status()
    system_state["controller_status"] = check_controller_status()
    
    # 根据后台实际 PID 是否有效，实时纠正控制模式状态机
    if teleop_ok:
        system_state["current_mode"] = "TELEOP"
    elif gravity_ok:
        system_state["current_mode"] = "GRAVITY_COMP"
    elif system_state["current_mode"] in ["TELEOP", "GRAVITY_COMP"]:
        system_state["current_mode"] = "MOTOR_ENABLED" if system_state["motor_status"] == "enabled" else "IDLE"

    return {
        "robot": ROBOT_ID,
        "ip": ROBOT_IP,
        "mode": system_state["current_mode"],
        "connection": "online",
        "ros_status": system_state["ros_status"],
        "controller_status": system_state["controller_status"],
        "motor_status": system_state["motor_status"],
        "emergency_status": system_state["emergency_status"],
        "teleop_running": teleop_ok,
        "gravity_running": gravity_ok,
        "joint_position_deg": system_state["joints"],
        "last_error": system_state["last_error"]
    }


@app.post("/motor/enable")
def motor_enable():
    """
    2. 电机主上电使能
    """
    if system_state["emergency_status"] == "emergency":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="紧急停止已下按开闭锁，操作违禁！请先在操作面板底部解除急停闭锁。"
        )
    
    if system_state["current_mode"] == "FAULT":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="系统内部处于故障状态。请排查错误或点击【停止全部】复位后再试。"
        )

    res = run_script("enable_motor.sh")
    if not res["success"]:
        system_state["last_error"] = f"使能执行失败: {res['stderr']}"
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"电机底层使能脚本执行失败: {res['stderr']}"
        )

    system_state["motor_status"] = "enabled"
    system_state["current_mode"] = "MOTOR_ENABLED"
    system_state["last_error"] = None

    return make_response(True, "7 轴伺服电机整组上电完成，成功释放阻尼抱闸！", {"script_log": res["stdout"]})


@app.post("/motor/disable")
def motor_disable():
    """
    3. 电机下电去使能抱闸锁死
    """
    res = run_script("disable_motor.sh")
    system_state["motor_status"] = "disabled"
    if system_state["current_mode"] in ["MOTOR_ENABLED", "GRAVITY_READY", "GRAVITY_COMP", "JOINT_MANUAL"]:
        system_state["current_mode"] = "IDLE"

    return make_response(True, "电机去使能下电成功，主控抱闸线圈失电，关节完全强锁安全防坠。", {"script_log": res["stdout"]})


@app.post("/mode/gravity/prepare")
def gravity_prepare():
    """
    4. 载荷自适应传感器零偏标定
    """
    curr = system_state["current_mode"]
    if curr != "MOTOR_ENABLED":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"流程拦截！启动零力矩校正须先完成上电（当前处于: {curr}）。"
        )

    res = run_script("prepare_gravity.sh")
    if not res["success"]:
        system_state["last_error"] = f"重力标定准备失败: {res['stderr']}"
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"载荷标调传感器零偏指令执行失败: {res['stderr']}"
        )

    system_state["current_mode"] = "GRAVITY_READY"
    system_state["last_error"] = None
    return make_response(True, "标定参数、引力系数自适应与零偏消除完成！进度节点激活。", {"script_log": res["stdout"]})


@app.post("/mode/gravity/start")
def gravity_start():
    """
    5. 部署拉起重力补偿拖曳节点
    """
    curr = system_state["current_mode"]
    if curr != "GRAVITY_READY":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"状态拒绝！无法从当前状态 [{curr}] 启动补偿，必须先一键校准传感器零偏。"
        )
    
    if system_state["motor_status"] != "enabled":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="抱闸去使能或伺服失电，无法进入顺从跟随阻尼，请重新上电使能。"
        )

    res = run_script("start_gravity.sh")
    if not res["success"]:
        system_state["last_error"] = f"重力前馈拉起异常: {res['stderr']}"
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"重力前馈拖拽 launch 包拉起失败: {res['stderr']}"
        )

    system_state["current_mode"] = "GRAVITY_COMP"
    system_state["last_error"] = None
    return make_response(True, "后台重力自适应前馈解算启动成功！已转入零扭矩拖曳跟随态。", {"script_log": res["stdout"]})


@app.post("/mode/gravity/stop")
def gravity_stop():
    """
    6. 退出重力补偿，重归原态姿态保持阻尼
    """
    if system_state["current_mode"] != "GRAVITY_COMP":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="当前未在重力拖拽模式下运行，无需终止。"
        )

    res = run_script("stop_gravity.sh")
    system_state["current_mode"] = "MOTOR_ENABLED"
    return make_response(True, "已成功注销拖拽前馈后台节点，系统回到正弦位置环维持姿态。", {"script_log": res["stdout"]})


@app.post("/mode/teleop/start")
def teleop_start():
    """
    7. 启动 PICO 遥控遥操作接收
    """
    curr = system_state["current_mode"]
    if curr not in ["IDLE", "MOTOR_ENABLED"]:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"模式独占拦截！当前处于 [{curr}]，不能拉起遥操作模式！请先复位退出其它控制环。"
        )

    res = run_script("start_teleop.sh")
    if not res["success"]:
        system_state["last_error"] = f"遥操作后台拉起异常: {res['stderr']}"
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"MoveIt 伺服控制组 launch 节点挂载失败: {res['stderr']}"
        )

    system_state["current_mode"] = "TELEOP"
    system_state["last_error"] = None
    return make_response(True, "空间三维手柄遥控后台启动！UDP:9005 网关就绪，开始高速位姿转换！", {"script_log": res["stdout"]})


@app.post("/mode/teleop/stop")
def teleop_stop():
    """
    8. 退出遥控模式
    """
    if system_state["current_mode"] != "TELEOP":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="当前未处于三维遥操作运行中。"
        )

    res = run_script("stop_teleop.sh")
    system_state["current_mode"] = "IDLE"
    return make_response(True, "UDP 遥控套接字已被切断，接收节点与 MoveIt 转换注销。", {"script_log": res["stdout"]})


@app.get("/joint/current")
def joint_current():
    """
    9. 读取当前 7 关节角度
    """
    return {
        "success": True,
        "active_robot": ROBOT_ID,
        "joints_deg": system_state["joints"],
        "joints_rad": [round(x * math.pi / 180.0, 5) for x in system_state["joints"]]
    }


@app.post("/joint/send_target")
def joint_send_target(payload: JointTargetModel):
    """
    10. 向 AT75 机械臂发布 7 关节精确高精插补轨迹
    """
    curr_mode = system_state["current_mode"]
    if curr_mode in ["GRAVITY_COMP", "TELEOP"]:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"控制排他锁定！当前系统处于活性的顺从模式 [{curr_mode}] 中，绝对不准下发精确绝对轨迹。"
        )

    input_deg = []
    input_rad = []

    if payload.unit == "deg":
        input_deg = [float(x) for x in payload.joints]
        input_rad = [round(x * math.pi / 180.0, 5) for x in input_deg]
    elif payload.unit == "rad":
        input_rad = [float(x) for x in payload.joints]
        input_deg = [round(x * 180.0 / math.pi, 2) for x in input_rad]
    else:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="单位必须指定为 'deg' 或 'rad'"
        )

    # 软限位越限严密拦截
    for idx, name in enumerate(JOINT_NAMES):
        limit = joint_limits_config.get(name, [-180, 180])
        val = input_deg[idx]
        if val < limit[0] or val > limit[1]:
            raise HTTPException(
                status_code=status.HTTP_400_BAD_REQUEST,
                detail=f"碰撞越限拦截！第 [{idx + 1}] 轴 ({name}) 位置 {val}° 超出物理安全上限: {limit}°"
            )

    # 包装脚本参数投递 (固定投递给 AT75 话题)
    args = [
        "--topic", CONTROLLER_TOPIC,
        "--duration", str(payload.duration),
        "--joint-names", ",".join(JOINT_NAMES)
    ] + [str(rad) for rad in input_rad]

    res = run_script("send_joint_target.py", args)
    if not res["success"]:
        system_state["last_error"] = f"关节目标发送失败: {res['stderr']}"
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"底层轨迹分发引擎异常：\n{res['stderr']}"
        )

    system_state["current_mode"] = "JOINT_MANUAL"
    system_state["last_error"] = None

    # 开启插值仿真流动重绘显示
    trigger_joint_movement(input_deg, payload.duration)

    return make_response(True, "7轴精确轨迹规划段成功投递至核心控制队列！", {
        "script_log": res["stdout"],
        "target_deg": input_deg,
        "target_rad": input_rad
    })


@app.post("/joint/home")
def joint_home():
    """
    11. 一键复位 HOME 平面绝对安全姿态 (全0.0)
    """
    home_deg = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    payload = JointTargetModel(unit="deg", duration=3.0, joints=home_deg)
    return joint_send_target(payload)


@app.post("/joint/stop")
def joint_stop():
    """
    12. 单轴位置规划点停中途刹车
    """
    res = run_script("stop_all.sh")
    system_state["current_mode"] = "IDLE"
    system_state["last_error"] = None
    return make_response(True, "点停制动命令广播成功！多轴轨迹段规划强行注销退避器。", {"script_log": res["stdout"]})


@app.post("/mode/stop_all")
def mode_stop_all():
    """
    13. 一键停止全部控制器并切回 IDLE 待机级
    """
    res = run_script("stop_all.sh")
    system_state["current_mode"] = "IDLE"
    system_state["last_error"] = None
    return make_response(True, "全套后台控制节点优雅注销停止，控制链路回到待机态 (IDLE)。", {"script_log": res["stdout"]})


@app.post("/emergency_stop")
def emergency_stop():
    """
    14. 强断物理急停 (最高指令优先级)
    """
    system_state["emergency_status"] = "emergency"
    system_state["current_mode"] = "FAULT"
    
    # 彻底关断一切交互常驻与后台
    stop_res = run_script("stop_all.sh")
    # 伺服电机主失电、电磁阻尼抱闸关闭
    disable_res = run_script("disable_motor.sh")
    system_state["motor_status"] = "disabled"
    system_state["last_error"] = "🚨 EMERGENCY STOP ACTIVE 🚨"

    return make_response(True, "🚨 紧急断电防线闭锁程序已部署！ROS 守护已斩断，抱闸落下强制刹车死封！", {
        "stop_script_log": stop_res["stdout"],
        "disable_script_log": disable_res["stdout"]
    })


@app.post("/emergency_reset")
def emergency_reset():
    """
    15. 解除急停锁
    """
    if system_state["emergency_status"] != "emergency":
        return make_response(True, "系统正处于 Nominal，无需解锁复位。")

    system_state["emergency_status"] = "normal"
    system_state["current_mode"] = "IDLE"
    system_state["last_error"] = None
    return make_response(True, "急停闭锁自弹起完成！请注意：须重新电机【一键上电使能】。系统回到安全待备态 (IDLE)。")


@app.get("/logs/teleop")
def get_teleop_logs():
    """
    16. 读取手柄遥操作后台最后 100 行流反馈
    """
    return {
        "success": True,
        "log": get_tail_of_file("/tmp/at75_teleop.log")
    }


@app.get("/logs/gravity")
def get_gravity_logs():
    """
    17. 读取重力补偿最后 100 行计算流反馈
    """
    return {
        "success": True,
        "log": get_tail_of_file("/tmp/at75_gravity.log")
    }


# 依然保留接口层但不做任何多余逻辑，防止 API 失落产生 404
@app.post("/robot/select")
def select_robot(robot_id: str):
    if robot_id != "AT75_LEFT_ARM":
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="上位平板系统已强制硬锁定并固化为 AT75 左臂控制器！"
        )
    return make_response(True, f"AT75_LEFT_ARM 设备已完成锁定加载校验。")


# --- 7. 静态文件目录映射 ---
web_dir = os.path.join(BASE_DIR, "web")
if os.path.exists(web_dir):
    app.mount("/web", StaticFiles(directory=web_dir), name="web")

@app.get("/")
def read_root():
    return FileResponse(os.path.join(web_dir, "index.html"))

# 主运行入口
if __name__ == "__main__":
    import uvicorn
    uvicorn.run("server:app", host="0.0.0.0", port=8000, reload=True)
