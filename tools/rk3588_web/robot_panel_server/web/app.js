/* ==========================================
   app.js
   平板 Web 上位机控制核心交互脚本 (AT75 单臂版)
   ========================================== */

// 统一 API 后端前缀为同域 FastAPI 服务
const API_BASE = "";

// 预定义本地关节安全软限位字典
const JOINT_LIMITS = {
    1: [-170, 170],
    2: [-120, 120],
    3: [-170, 170],
    4: [-120, 120],
    5: [-170, 170],
    6: [-120, 120],
    7: [-175, 175]
};

// 当前及目标缓存变量
let currentState = {
    robot: "AT75_LEFT_ARM",
    ip: "192.168.1.51",
    mode: "IDLE",
    connection: "offline",
    ros_status: "stopped",
    controller_status: "inactive",
    motor_status: "disabled",
    emergency_status: "normal",
    joint_position_deg: [0, 15, -20, 30, 0, 45, 0]
};

// 轮询定时器引用
let statusInterval = null;

// 初始化入口
document.addEventListener("DOMContentLoaded", () => {
    if (window.lucide) {
        lucide.createIcons();
    } else {
        console.warn("[WARN] Lucide CDN 不可用，图标将被跳过，但控制功能继续工作。");
    }
    clearLogs();
    appendSystemLog("平板上位机客户端控制面板就绪！固定加载 AT75 左臂核心模型...", "success");
    
    // 首次获取心跳状态
    refreshStatus();
    
    // 开启高频心跳轮询 (1.5s 一次)
    statusInterval = setInterval(refreshStatus, 1500);
});

// ==========================================
// 1. 定时心跳与仪表状态渲染
// ==========================================

async function refreshStatus() {
    try {
        const response = await fetch(`${API_BASE}/status`);
        if (!response.ok) throw new Error(`HTTP 异常 ${response.status}`);
        const data = await response.json();
        
        currentState = data;
        renderDashboard();
    } catch (err) {
        // 心跳失联处理
        currentState.connection = "offline";
        document.getElementById("connIndicator").className = "status-badge offline";
        document.getElementById("connIndicator").querySelector(".text").textContent = "DISCONNECTED";
        
        setAllBadgesUnknown();
        console.error("[ERROR] Backend heartbeat lost: ", err);
    }
}

function setAllBadgesUnknown() {
    document.getElementById("stateMode").className = "value text-dim font-mono";
    document.getElementById("stateMode").textContent = "DISCONNECTED";
    
    const badges = ["stateRos", "stateCtrl", "stateMotor", "stateEstop"];
    badges.forEach(id => {
        const el = document.getElementById(id);
        el.className = "value badge status-unknown";
        el.textContent = "UNKNOWN";
    });
}

function renderDashboard() {
    // 1. 连接状态
    const connBadge = document.getElementById("connIndicator");
    connBadge.className = "status-badge online";
    connBadge.querySelector(".text").textContent = "ONLINE & SAFE";

    // 2. 工作控制模式
    const modeEl = document.getElementById("stateMode");
    modeEl.textContent = currentState.mode;
    if (currentState.mode === "IDLE") {
        modeEl.className = "value text-muted font-mono";
    } else if (currentState.mode === "FAULT") {
        modeEl.className = "value text-red font-mono pulse-icon";
    } else {
        modeEl.className = "value text-orange font-mono";
    }

    // 3. ROS状态
    const rosEl = document.getElementById("stateRos");
    rosEl.textContent = currentState.ros_status.toUpperCase();
    rosEl.className = "value badge " + (currentState.ros_status === "running" ? "status-running" : "status-stopped");

    // 4. 控制器状态
    const ctrlEl = document.getElementById("stateCtrl");
    ctrlEl.textContent = currentState.controller_status.toUpperCase();
    ctrlEl.className = "value badge " + (currentState.controller_status === "active" ? "status-active" : "status-inactive");

    // 5. 电机状态
    const motorEl = document.getElementById("stateMotor");
    motorEl.textContent = currentState.motor_status.toUpperCase();
    motorEl.className = "value badge " + (currentState.motor_status === "enabled" ? "status-enabled" : "status-disabled");

    // 6. 急停状态
    const estopEl = document.getElementById("stateEstop");
    estopEl.textContent = currentState.emergency_status.toUpperCase();
    estopEl.className = "value badge " + (currentState.emergency_status === "emergency" ? "status-emergency" : "status-normal");

    // 重置急停闭锁按钮可用状态
    const btnResetEstop = document.getElementById("btnResetEstop");
    if (currentState.emergency_status === "emergency") {
        btnResetEstop.removeAttribute("disabled");
    } else {
        btnResetEstop.setAttribute("disabled", "true");
    }

    // 7. 重力补偿启动队列步骤高亮 (Zero-G Pipeline)
    updateGravityStepTimeline();

    // 8. 更新 7 关节角度状态反馈与进度条
    for (let i = 1; i <= 7; i++) {
        const val = currentState.joint_position_deg[i - 1];
        const valFormatted = val !== undefined ? val.toFixed(2) : "0.00";
        
        // 角度数字显示
        document.getElementById(`angleVal_${i}`).textContent = `${valFormatted}°`;
        document.getElementById(`curLabel_${i}`).textContent = `${valFormatted}°`;

        // 算出进度百分比: (val - min) / (max - min) * 100
        const limits = JOINT_LIMITS[i];
        const totalRange = limits[1] - limits[0];
        const currentProgress = ((val - limits[0]) / totalRange) * 100;
        
        const progressEl = document.getElementById(`angleBar_${i}`);
        progressEl.style.width = `${Math.max(0, Math.min(100, currentProgress))}%`;
    }
}

function updateGravityStepTimeline() {
    const step1 = document.getElementById("step_1");
    const step2 = document.getElementById("step_2");
    const step3 = document.getElementById("step_3");
    
    step1.className = "step-node";
    step2.className = "step-node";
    step3.className = "step-node";

    if (currentState.mode === "IDLE") {
        step1.className = "step-node active";
    } else if (currentState.mode === "MOTOR_ENABLED") {
        step1.className = "step-node completed";
        step2.className = "step-node active";
    } else if (currentState.mode === "GRAVITY_READY") {
        step1.className = "step-node completed";
        step2.className = "step-node completed";
        step3.className = "step-node active";
    } else if (currentState.mode === "GRAVITY_COMP") {
        step1.className = "step-node completed";
        step2.className = "step-node completed";
        step3.className = "step-node completed";
    } else {
        step1.className = "step-node completed";
    }
}

// ==========================================
// 2. 单关节卡片软限位越限检验 (输入框边框变红)
// ==========================================

function validateInputBounds(jIndex) {
    const elId = `degInput_${jIndex}`;
    const cellId = `joint_cell_${jIndex}`;
    
    const inputEl = document.getElementById(elId);
    const cellEl = document.getElementById(cellId);
    
    const value = parseFloat(inputEl.value);
    const limits = JOINT_LIMITS[jIndex];

    if (isNaN(value) || value < limits[0] || value > limits[1]) {
        cellEl.classList.add("out-of-bounds");
        return false;
    } else {
        cellEl.classList.remove("out-of-bounds");
        return true;
    }
}

// 轮询进行全部关节输入检验
function validateAllJointInputs() {
    let allOk = true;
    for (let i = 1; i <= 7; i++) {
        const ok = validateInputBounds(i);
        if (!ok) allOk = false;
    }
    return allOk;
}

// ==========================================
// 3. 通用 API 发送方法
// ==========================================

async function sendAction(endpoint, payload = null, customLoggerText = "") {
    try {
        if (customLoggerText) {
            appendSystemLog(`[TRY] Initiating: ${customLoggerText}`, "info");
        }
        
        const options = {
            method: "POST"
        };
        
        if (payload) {
            options.headers = { "Content-Type": "application/json" };
            options.body = JSON.stringify(payload);
        }

        const response = await fetch(`${API_BASE}${endpoint}`, options);
        const resData = await response.json();

        if (!response.ok) {
            const errMsg = resData.detail || "未知底层接口异常";
            appendSystemLog(`[FAIL] ${errMsg}`, "error");
            showToast(errMsg, "error");
            return false;
        }

        if (resData.success) {
            appendSystemLog(`[OK] ${resData.message}`, "success");
            showToast(resData.message, "success");
            
            if (resData.data && resData.data.script_log) {
                appendScriptOutput(resData.data.script_log);
            }
            
            refreshStatus();
            return true;
        } else {
            appendSystemLog(`[FAIL] ${resData.message}`, "error");
            showToast(resData.message, "error");
            return false;
        }
    } catch (err) {
        appendSystemLog(`[ERROR] 网络连通测试失败或后端离线: ${err.message}`, "error");
        showToast("无法连上 RK3588 后端控制服务！", "error");
        return false;
    }
}

// ==========================================
// 4. 控制命令广播
// ==========================================

// 一键上电
function powerOnMotor() {
    sendAction("/motor/enable", null, "一键全轴伺服上电并释放抱闸阻尼");
}

// 一键去使能下电抱闸锁死
function powerOffMotor() {
    sendAction("/motor/disable", null, "伺服快速卸力去使能、物理制动抱闸锁死");
}

// 传感器零位校准标定
function prepareGravity() {
    sendAction("/mode/gravity/prepare", null, "执行一键标零传感器及重力自调节零偏标定");
}

// 激活重力补偿
function startGravityComp() {
    sendAction("/mode/gravity/start", null, "部署拉起零力矩拖曳顺从节点（Zero-G）");
}

// 退出重力补偿
function stopGravityComp() {
    sendAction("/mode/gravity/stop", null, "注销重力补偿，重返正弦刚性姿态保持阻尼");
}

// 开启 UDP 手柄遥操作姿态跟踪
function startTeleop() {
    sendAction("/mode/teleop/start", null, "挂载 MoveIt 遥操套接字，开启 50Hz 网关监听...");
}

// 关闭手柄遥操作姿态跟踪
function stopTeleop() {
    sendAction("/mode/teleop/stop", null, "注销终止遥控控制，断开 UDP socket");
}

// 一键停止全部控制器并切回 IDLE 准备级
function stopAllControllers() {
    sendAction("/mode/stop_all", null, "全套运行控制常驻节点注销复位");
}

// 紧急断电 E-STOP (高优先级)
function triggerEmergencyStop() {
    sendAction("/emergency_stop", null, "🚨🚨 !!! TRIGGERED PHYSICAL EMERGENCY STOP (E-STOP) !!! 🚨🚨");
}

// 解除急停锁
function resetEmergencyLock() {
    sendAction("/emergency_reset", null, "重置解除电气急停闭锁状态");
}

// 点停单关节运动
function stopJointMovement() {
    sendAction("/joint/stop", null, "轨迹规划段立即点刹刹停");
}

// 同步所有输入框的值为指定列表
function syncInputsToCurrent(anglesArray) {
    if (!anglesArray) return;
    for (let i = 1; i <= 7; i++) {
        const val = anglesArray[i - 1];
        if (val !== undefined) {
            document.getElementById(`degInput_${i}`).value = Math.round(val);
            validateInputBounds(i);
        }
    }
}

// 面板上一键“同步当前位置”
function readCurrentJoints(interactive = false) {
    syncInputsToCurrent(currentState.joint_position_deg);
    if (interactive) {
        appendSystemLog("[OK] 7-DOF 目标期望值与实时物理反馈校准同步对齐。", "success");
        showToast("已同步实际反馈角度到目标参数输入栏");
    }
}

// ==========================================
// 5. 七关节轨迹分发二次核验弹窗 (Modal / Transition)
// ==========================================

let pendingTargetPayload = null;

function confirmAndSendJoints() {
    if (!validateAllJointInputs()) {
        showToast("检测到关节指令越界，出于保护拒绝下发分发！", "error");
        appendSystemLog("[WARN] 控制截断：目标关节设定超程，请核实卡片上的限位安全提示。", "warn");
        return;
    }

    const curAngles = currentState.joint_position_deg.map(x => `${x.toFixed(1)}°`).join(", ");
    const targetAngles = [];
    for (let i = 1; i <= 7; i++) {
        targetAngles.push(`${parseFloat(document.getElementById(`degInput_${i}`).value).toFixed(1)}°`);
    }
    const targetAnglesStr = targetAngles.join(", ");
    const duration = parseFloat(document.getElementById("inputDuration").value) || 3.0;

    pendingTargetPayload = {
        unit: "deg",
        duration: duration,
        joints: []
    };
    for (let i = 1; i <= 7; i++) {
        pendingTargetPayload.joints.push(parseFloat(document.getElementById(`degInput_${i}`).value));
    }

    document.getElementById("labelRobotActive").textContent = "AT75_LEFT_ARM";
    document.getElementById("modalCurrAngle").textContent = curAngles;
    document.getElementById("modalTargetAngle").textContent = targetAnglesStr;
    document.getElementById("modalDurationVal").textContent = duration.toFixed(1);

    document.getElementById("confirmModal").classList.add("active");
}

function closeConfirmModal() {
    document.getElementById("confirmModal").classList.remove("active");
    pendingTargetPayload = null;
}

// 确认从弹窗发射轨迹
function executeTrajectoryDispatch() {
    if (!pendingTargetPayload) return;
    
    closeConfirmModal();
    sendAction("/joint/send_target", pendingTargetPayload, "将精密七轴多维位置规划段向 AT75 控制器下发");
}

// 一键归 HOME (全度数置归零点)
function triggerHomePosition() {
    sendAction("/joint/home", null, "一键复位机械臂回归绝对直立零偏姿态 (Home位)");
}

// ==========================================
// 6. 高级日志拉取终端
// ==========================================

async function fetchModeLogs(modeType) {
    appendSystemLog(`[TRY] 加载底层 ${modeType === 'teleop' ? '遥操作' : '重力前馈'} 最近的流输出...`, "info");
    const url = modeType === "teleop" ? "/logs/teleop" : "/logs/gravity";
    
    try {
        const response = await fetch(`${API_BASE}${url}`);
        if (!response.ok) throw new Error(`HTTP 状态码 ${response.status}`);
        const data = await response.json();
        
        if (data.success) {
            appendSystemLog(`--- [ ${modeType.toUpperCase()} BACKEND LOG FEEDS ] ---`, "info");
            appendScriptOutput(data.log);
        } else {
            appendSystemLog(`[FAIL] 日志流刷新异常: ${data.log}`, "error");
        }
    } catch (err) {
        appendSystemLog(`[ERROR] 通信接口离线，日志加载中止: ${err.message}`, "error");
    }
}

function clearLogs() {
    const term = document.getElementById("terminalLog");
    term.innerHTML = `<div class="sys-log-line font-mono text-dim">[TERMINAL RE-INIT STANDBY]</div>`;
}

function appendSystemLog(message, level = "info") {
    const term = document.getElementById("terminalLog");
    const now = new Date();
    const timeStr = `[${String(now.getHours()).padStart(2, '0')}:${String(now.getMinutes()).padStart(2, '0')}:${String(now.getSeconds()).padStart(2, '0')}]`;
    
    let levelClass = "log-info";
    if (level === "warn") levelClass = "log-warn";
    else if (level === "error") levelClass = "log-error";
    else if (level === "success") levelClass = "log-success";

    const line = document.createElement("div");
    line.className = `sys-log-line font-mono ${levelClass}`;
    line.innerHTML = `<span class="log-time">${timeStr}</span> ${message}`;
    
    term.appendChild(line);
    term.scrollTop = term.scrollHeight;
}

// 将子进程大段文本流分行格式解析并追加着色
function appendScriptOutput(multilineText) {
    if (!multilineText) return;
    const term = document.getElementById("terminalLog");
    const lines = multilineText.split("\n");
    
    lines.forEach(raw => {
        if (!raw.trim()) return;
        
        let levelClass = "log-info";
        let lower = raw.toLowerCase();
        
        if (lower.includes("error") || lower.includes("fail") || lower.includes("exception") || lower.includes("🚨")) {
            levelClass = "log-error";
        } else if (lower.includes("warn")) {
            levelClass = "log-warn";
        } else if (lower.includes("success") || lower.includes("completed")) {
            levelClass = "log-success";
        }

        const line = document.createElement("div");
        line.className = `sys-log-line font-mono ${levelClass}`;
        line.textContent = raw;
        term.appendChild(line);
    });
    
    term.scrollTop = term.scrollHeight;
}

// ==========================================
// 7. 顶层分发吐司
// ==========================================

function showToast(message, type = "info") {
    const toast = document.getElementById("globalToast");
    toast.textContent = message;
    
    toast.className = "global-toast";
    if (type === "error") toast.classList.add("toast-error");
    if (type === "success") toast.classList.add("toast-success");
    
    toast.classList.add("active");
    
    setTimeout(() => {
        toast.classList.remove("active");
    }, 3500);
}
