import React, { useState, useEffect, useRef } from "react";
import { 
  Cpu, 
  Network, 
  Activity, 
  Settings, 
  Terminal, 
  Sliders, 
  Radio, 
  Play, 
  Square, 
  ShieldAlert, 
  Wifi, 
  FileCode, 
  FolderLock, 
  RefreshCw, 
  Flame, 
  SlidersHorizontal,
  FileText,
  Copy,
  Check,
  Zap,
  CheckSquare,
  AlertTriangle,
  MoveUpRight,
  Tablet,
  FolderOpen
} from "lucide-react";
import { robotsData, jointLimitsData, projectFiles } from "./data";
import { RobotState, LogEntry, RobotConfig } from "./types";

export default function App() {
  // 核心 Tab 切换: 'simulator' (平板大面板) | 'explorer' (代码目录浏览器)
  const [activeTab, setActiveTab] = useState<"simulator" | "explorer">("simulator");
  
  // 1. 模拟器状态 (固化为单个 AT75 左臂)
  const [systemState, setSystemState] = useState<RobotState>({
    current_mode: "IDLE",
    emergency_status: "normal",
    motor_status: "disabled",
    ros_status: "running",
    controller_status: "active",
    active_robot_id: "AT75_LEFT_ARM",
    joints: [0.0, 15.0, -20.0, 30.0, 0.0, 45.0, 0.0]
  });

  const activeRobot = robotsData[0]; // 固定为 AT75_LEFT_ARM 配置

  // 关节输入框值控制 (度数 deg)
  const [jointInputs, setJointInputs] = useState<number[]>([0, 15, -20, 30, 0, 45, 0]);
  const [moveDuration, setMoveDuration] = useState<number>(3.0);
  
  // 仿真运动定时器 ref, 用于平稳刷新过渡
  const simTimerRef = useRef<number | null>(null);

  // 终端日志列表
  const [logs, setLogs] = useState<LogEntry[]>([
    {
      id: "init",
      timestamp: new Date().toLocaleTimeString(),
      category: "SYSTEM",
      message: "RK3588 Web Control Console initialized. Standing by for AT75 Left Arm...",
      type: "success"
    }
  ]);

  // 全局 Toast 浮窗
  const [toast, setToast] = useState<{ show: boolean; msg: string; type: "success" | "error" | "info" }>({
    show: false,
    msg: "",
    type: "info"
  });

  // 2. 源码浏览器状态
  const [selectedFileIdx, setSelectedFileIdx] = useState<number>(0);
  const selectedFile = projectFiles[selectedFileIdx];
  const [copiedFile, setCopiedFile] = useState<boolean>(false);

  // 3. 多重确认 Modal
  const [showConfirmModal, setShowConfirmModal] = useState<boolean>(false);
  const [pendingTargetJoints, setPendingTargetJoints] = useState<number[]>([]);

  // 自动触发 Toast 延时销毁
  useEffect(() => {
    if (toast.show) {
      const timer = setTimeout(() => {
        setToast(prev => ({ ...prev, show: false }));
      }, 3000);
      return () => clearTimeout(timer);
    }
  }, [toast.show]);

  // 定时心跳 1s 轮询模拟 (模拟工业现场极其微弱的震颤抖动反馈)
  useEffect(() => {
    const handlePoller = setInterval(() => {
      setSystemState(prev => {
        if (prev.current_mode === "GRAVITY_COMP") {
          return {
            ...prev,
            joints: prev.joints.map(j => parseFloat((j + (Math.random() - 0.5) * 0.15).toFixed(2)))
          };
        } else if (prev.current_mode === "TELEOP") {
          return {
            ...prev,
            joints: prev.joints.map(j => parseFloat((j + (Math.random() - 0.5) * 0.08).toFixed(2)))
          };
        }
        return prev;
      });
    }, 1000);
    return () => clearInterval(handlePoller);
  }, []);

  // 触发 Toast 提示
  const triggerToast = (msg: string, type: "success" | "error" | "info" = "info") => {
    setToast({ show: true, msg, type });
  };

  // 添加自定义日志
  const pushLog = (category: LogEntry["category"], message: string, type: LogEntry["type"] = "info") => {
    const timestamp = new Date().toLocaleTimeString();
    const id = Math.random().toString(36).substr(2, 9);
    setLogs(prev => [...prev, { id, timestamp, category, message, type }]);
    
    setTimeout(() => {
      const el = document.getElementById("react-terminal");
      if (el) el.scrollTop = el.scrollHeight;
    }, 50);
  };

  // 1. 电机上电使能
  const handleEnableMotors = () => {
    if (systemState.emergency_status === "emergency") {
      triggerToast("急停闭锁中，越权操作禁止！", "error");
      pushLog("MOTORS", "拦截：紧急停止按钮处于按下闭锁姿态，无法启动使能。", "error");
      return;
    }

    pushLog("MOTORS", "执行 scripts/enable_motor.sh... 开启全数字驱控器使能并释放抱闸...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        motor_status: "enabled",
        current_mode: "MOTOR_ENABLED"
      }));
      pushLog("MOTORS", "硬件反馈: Joint 1-7 STATUS_WORD = 0x27 (使能到位，伺服阻尼释放)", "success");
      triggerToast("AT75 7轴电机已全部就绪并释放抱闸！", "success");
    }, 400);
  };

  // 2. 电机去使能 (卸力)
  const handleDisableMotors = () => {
    pushLog("MOTORS", "执行 scripts/disable_motor.sh... 停止励磁断开力矩自由落重防倾覆抱闸上锁...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        motor_status: "disabled",
        current_mode: prev.current_mode === "FAULT" ? "FAULT" : "IDLE"
      }));
      pushLog("MOTORS", "硬件反馈: 电力卸载完毕，高精度电磁抱闸线圈失电关闭，关节安全死锁受控。", "info");
      triggerToast("电机力矩已安全切断，抱闸刹死！", "info");
    }, 200);
  };

  // 3. 重力补偿前置标偏校零
  const handlePrepareGravity = () => {
    const curr = systemState.current_mode;
    if (curr !== "MOTOR_ENABLED") {
      triggerToast(`步骤违禁：当前状态 ${curr} 不允许直接进行重力准备。`, "error");
      pushLog("GRAVITY", `安全断言拦截: 必须由 [MOTOR_ENABLED] 状态进入，当前为 [${curr}]。`, "error");
      return;
    }

    pushLog("GRAVITY", "执行 scripts/prepare_gravity.sh... 自重模型及扭偏校零开启...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        current_mode: "GRAVITY_READY"
      }));
      pushLog("GRAVITY", "校验通过：传感器标定完成，扭偏量及姿态零偏消除完毕。", "success");
      triggerToast("传感器标定校零完成，满足拖曳条件！", "success");
    }, 500);
  };

  // 4. 启动重力补偿
  const handleStartGravity = () => {
    const curr = systemState.current_mode;
    if (curr !== "GRAVITY_READY") {
      triggerToast(`启动越权：当前状态为 ${curr}，必须在完成第2步自重校准后再试！`, "error");
      pushLog("GRAVITY", `流程异常拦截: 必须由 [GRAVITY_READY] 进入 [GRAVITY_COMP]。`, "error");
      return;
    }

    if (systemState.motor_status !== "enabled") {
      triggerToast("电机失电中，请先使能松闸！", "error");
      return;
    }

    pushLog("GRAVITY", "执行 scripts/start_gravity.sh... 启动后台重力自适应拖拽前馈...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        current_mode: "GRAVITY_COMP"
      }));
      pushLog("GRAVITY", "自重前馈拖拽 launch 监听中！系统切入 0 阻尼顺从手拽拖动层。", "success");
      triggerToast("0力矩拖曳顺从式引力前馈补偿运行中！", "success");
    }, 400);
  };

  // 5. 退出重力补偿
  const handleStopGravity = () => {
    pushLog("GRAVITY", "执行 scripts/stop_gravity.sh... 关闭零阻力前馈，重新锁入刚性伺服...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        current_mode: "MOTOR_ENABLED"
      }));
      pushLog("GRAVITY", "重力自锁控制节点成功注销，机械臂回归静阻姿态保持。", "success");
      triggerToast("零力矩拖曳模式已安全退出！", "success");
    }, 300);
  };

  // 6. 开启/拉入空间遥操作
  const handleStartTeleop = () => {
    const curr = systemState.current_mode;
    if (curr !== "IDLE" && curr !== "MOTOR_ENABLED") {
      triggerToast(`模式冲突！当前处于 [${curr}] 会话中，禁止直接切换。`, "error");
      pushLog("TELEOP", `互斥规则驳回：必须处于 IDLE / MOTOR_ENABLED 下，当前为 [${curr}]。`, "error");
      return;
    }

    pushLog("TELEOP", "执行 scripts/start_teleop.sh... 挂载 MoveIt Servo 与 UDP 网关端口监听...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        current_mode: "TELEOP"
      }));
      pushLog("TELEOP", "遥控制导节点拉起完成: Listening to UDP:9005 (手柄位姿高精度数据流 @50Hz)", "success");
      triggerToast("PICO 三维遥控控制接管成功，MoveIt 网关畅通！", "success");
    }, 500);
  };

  // 7. 关闭遥操作
  const handleStopTeleop = () => {
    pushLog("TELEOP", "执行 scripts/stop_teleop.sh... 关闭接收网关并卸载遥感包...", "cmd");
    
    setTimeout(() => {
      setSystemState(prev => ({
        ...prev,
        current_mode: "IDLE"
      }));
      pushLog("TELEOP", "UDP socket 套接字彻底注销，遥操转换退出。", "info");
      triggerToast("已退出三维遥操模式，回到待机 (IDLE)", "info");
    }, 300);
  };

  // 8. 精准数值角度下发
  const handleValidateAndSendJoints = () => {
    const curr = systemState.current_mode;
    if (curr === "GRAVITY_COMP" || curr === "TELEOP") {
      triggerToast(`控制互斥！当前处于 [${curr}]，禁止数值指令插补覆盖定位！`, "error");
      pushLog("MANUAL", `安全截断拦截: 处于 [${curr}] 状态中时，拒绝进行多关节数值下发。`, "error");
      return;
    }

    // 限位超程拦截
    const keys = ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5", "Joint_6", "Joint_7"] as const;
    let isOOB = false;
    let oobReason = "";

    for (let i = 0; i < 7; i++) {
      const val = jointInputs[i];
      const limit = jointLimitsData[keys[i]];
      if (val < limit[0] || val > limit[1]) {
        isOOB = true;
        oobReason = `J${i+1} 设定值 (${val}°) 超出安全行程软约束 [${limit[0]}°, ${limit[1]}°]`;
        break;
      }
    }

    if (isOOB) {
      triggerToast(`软行程约束拦截: ${oobReason}`, "error");
      pushLog("EMERGENCY", `极限界限预判拦截: ${oobReason}`, "error");
      return;
    }

    if (moveDuration <= 0) {
      triggerToast("过渡持续时长须大于0秒！", "error");
      return;
    }

    setPendingTargetJoints([...jointInputs]);
    setShowConfirmModal(true);
  };

  // 执行最终物理分发
  const executeTrajectoryDispatch = () => {
    setShowConfirmModal(false);
    
    const radList = pendingTargetJoints.map(d => parseFloat((d * Math.PI / 180.0).toFixed(5)));
    
    pushLog("MANUAL", `执行 scripts/send_joint_target.py --topic ${activeRobot.controller_topic} --duration ${moveDuration} ${radList.join(" ")}`, "cmd");
    
    setSystemState(prev => ({
      ...prev,
      current_mode: "JOINT_MANUAL"
    }));

    if (simTimerRef.current) clearInterval(simTimerRef.current);
    
    const startJoints = [...systemState.joints];
    const steps = 30;
    const stepInterval = (moveDuration * 1000) / steps;
    let stepCount = 0;

    simTimerRef.current = window.setInterval(() => {
      stepCount++;
      const ratio = stepCount / steps;
      
      setSystemState(prev => {
        if (prev.current_mode === "IDLE" || prev.current_mode === "FAULT") {
          if (simTimerRef.current) clearInterval(simTimerRef.current);
          return prev;
        }

        const newJoints = startJoints.map((startVal, idx) => {
          const targetVal = pendingTargetJoints[idx];
          return parseFloat((startVal + (targetVal - startVal) * ratio).toFixed(2));
        });

        return {
          ...prev,
          joints: newJoints
        };
      });

      if (stepCount >= steps) {
        if (simTimerRef.current) clearInterval(simTimerRef.current);
        pushLog("MANUAL", "目标轨迹抵达！七自由度角度数据流完全对齐。", "success");
        triggerToast("关节轨迹平滑到达指定坐标位！", "success");
      }
    }, stepInterval);
  };

  // 从物理读取当前角度同步
  const readCurrentJoints = (notify: boolean) => {
    setJointInputs([...systemState.joints]);
    if (notify) {
      pushLog("MANUAL", "读取控制器反馈：在线示教角度同步对齐完毕。", "success");
      triggerToast("已同步实际反馈角度到目标参数输入栏", "success");
    }
  };

  // 一键回零
  const handleGoHome = () => {
    const zero = [0, 0, 0, 0, 0, 0, 0];
    setJointInputs(zero);
    setPendingTargetJoints(zero);
    setShowConfirmModal(true);
  };

  // 关节手动点停
  const handleStopJointMove = () => {
    if (simTimerRef.current) clearInterval(simTimerRef.current);
    pushLog("MANUAL", "执行 scripts/stop_all.sh... 关节中途紧急点刹停止", "cmd");
    
    setSystemState(prev => ({
      ...prev,
      current_mode: "IDLE"
    }));
    triggerToast("关节位置行进已被中途刹停！", "info");
  };

  // 9. 强物理急停 (E-STOP)
  const handleEmergencyStop = () => {
    if (simTimerRef.current) clearInterval(simTimerRef.current);
    
    pushLog("EMERGENCY", "🚨🚨 !!! TRIGGERED PHYSICAL EMERGENCY STOP (E-STOP) !!! 🚨🚨", "error");
    pushLog("EMERGENCY", "执行 scripts/stop_all.sh... 强行终止全部控制器各节点进程！", "error");
    pushLog("EMERGENCY", "执行 scripts/disable_motor.sh... 将驱控电源斩电，抱闸无条件上死死封！", "error");

    setSystemState(prev => ({
      ...prev,
      emergency_status: "emergency",
      current_mode: "FAULT",
      motor_status: "disabled"
    }));

    triggerToast("🚨 紧急切电！伺服抱闸强制落下！", "error");
  };

  // 10. 安全解封急停
  const handleResetEmergency = () => {
    setSystemState(prev => ({
      ...prev,
      emergency_status: "normal",
      current_mode: "IDLE"
    }));
    pushLog("EMERGENCY", "安全门限复弹解锁，状态机回归。请注意：需要重新点选【一键松闸上电】。", "success");
    triggerToast("急停机制解除，驱控恢复就绪态 (IDLE)", "success");
  };

  // 11. 释放终止全部后台
  const handleStopAll = () => {
    if (simTimerRef.current) clearInterval(simTimerRef.current);
    pushLog("SYSTEM", "执行 scripts/stop_all.sh... 清算释放全部后台 ROS 驱动节点与通信进程...", "cmd");
    
    setSystemState(prev => ({
      ...prev,
      current_mode: "IDLE"
    }));
    triggerToast("后台各层常驻控制节点已被优雅杀死注销！", "success");
  };

  const handleCopyToClipboard = (content: string) => {
    navigator.clipboard.writeText(content);
    setCopiedFile(true);
    triggerToast("代码成功复制到剪贴板！", "success");
    setTimeout(() => setCopiedFile(false), 2000);
  };

  return (
    <div className="flex flex-col h-screen text-[#E0E0E0] bg-[#0E0E0F] font-sans select-none antialiased">
      {/* 顶部主系统控制 Bar */}
      <header className="flex flex-col md:flex-row justify-between items-center bg-[#141416] border-b border-[#2C2C2F] px-6 py-3 shrink-0 gap-4">
        <div className="flex items-center gap-4">
          <div className="w-10 h-10 bg-[#F27D26] rounded flex items-center justify-center font-bold text-black tracking-tighter text-xl">AT</div>
          <div>
            <h1 className="text-sm font-bold tracking-wider text-white uppercase">
              RK3588 TABLET UPPER COMPUTER PANEL
            </h1>
            <div className="flex items-center gap-2 text-[10px] uppercase tracking-widest text-[#8E9299] font-mono mt-1">
              <span className="flex h-2 w-2 rounded-full bg-[#FACC15] shadow-[0_0_8px_#FACC15]"></span>
              DEVICE: <span className="text-[#F27D26] font-bold">AT75_LEFT_ARM</span> | IP: 192.168.1.51
            </div>
          </div>
        </div>

        {/* 核心双重主视角 Tab */}
        <div className="flex bg-[#0E0E0F] p-1 rounded-lg border border-[#2C2C2F] shrink-0">
          <button
            onClick={() => setActiveTab("simulator")}
            className={`flex items-center gap-2 px-4 py-1.5 rounded-md text-xs font-semibold tracking-wide transition-all cursor-pointer ${
              activeTab === "simulator" 
                ? "bg-[#2C2C2F] text-white shadow-sm font-bold border border-neutral-700"
                : "text-[#8E9299] hover:text-white"
            }`}
          >
            <Tablet className="w-3.5 h-3.5 text-[#F27D26]" />
            工业触摸平板大面 (Tablet Dashboard)
          </button>
          <button
            onClick={() => {
              setActiveTab("explorer");
              pushLog("SYSTEM", "打开底层代码审阅面。可直观比对 Python FastAPI 核心运行源码。", "info");
            }}
            className={`flex items-center gap-2 px-4 py-1.5 rounded-md text-xs font-semibold tracking-wide transition-all cursor-pointer ${
              activeTab === "explorer"
                ? "bg-[#2C2C2F] text-white shadow-sm font-bold border border-neutral-700"
                : "text-[#8E9299] hover:text-white"
            }`}
          >
            <FolderOpen className="w-3.5 h-3.5 text-[#F27D26]" />
            代码浏览与部署 (Source browser)
          </button>
        </div>

        {/* 右侧指示器组: 黄/橙/黑 极简工业风格 */}
        <div className="flex gap-6 items-center shrink-0">
          <div className="flex flex-col items-end">
            <span className="text-[10px] text-[#8E9299] uppercase font-mono">System Health</span>
            <span className={`text-xs font-mono font-bold ${systemState.emergency_status === "normal" ? "text-[#FACC15]" : "text-[#FF4444]"}`}>
              {systemState.emergency_status === "normal" ? "ONLINE / NOMINAL" : "🚨 EMERGENCY"}
            </span>
          </div>
          <div className="w-px h-8 bg-[#2C2C2F]"></div>
          <div className="flex flex-col items-end">
            <span className="text-[10px] text-[#8E9299] uppercase font-mono">System Mode</span>
            <span className="text-xs font-mono font-bold text-[#F27D26]">{systemState.current_mode}</span>
          </div>
        </div>
      </header>

      {/* 主面板内容 */}
      <div className="flex flex-1 overflow-hidden p-4 gap-4 bg-[#0E0E0F]">
        
        {activeTab === "simulator" && (
          <div className="flex flex-1 flex-col lg:flex-row gap-4 overflow-hidden">
            
            {/* 左边：运行状态监测与七轴角度反馈 (30%) */}
            <div className="w-full lg:w-[32%] flex flex-col gap-4 overflow-y-auto shrink-0 pr-1">
              
              {/* 只读控制卡，取代先前的多机器人 dropdown */}
              <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl p-4 shadow-sm flex flex-col gap-2">
                <div className="flex items-center gap-2 text-[#8E9299] font-medium text-xs">
                  <Network className="w-4 h-4 text-[#F27D26]" />
                  <span>当前锁定控制对象:</span>
                </div>
                <div className="bg-[#0E0E0F] border border-[#2C2C2F] rounded p-3">
                  <div className="text-sm font-bold text-[#FACC15]">AT75 左臂控制器</div>
                  <div className="text-[11px] text-[#8E9299] font-mono mt-1 flex flex-col gap-1.5 leading-normal">
                    <div><b>ID</b>：AT75_LEFT_ARM</div>
                    <div><b>IP</b>：192.168.1.51</div>
                    <div><b>Controller</b>：/at75_left_arm_controller/joint_trajectory</div>
                  </div>
                </div>
              </div>

              {/* 后端状态面板 */}
              <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm">
                <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3 flex items-center gap-2">
                  <Activity className="w-4 h-4 text-[#F27D26]" />
                  <h3 className="text-xs font-semibold text-slate-300">RK3588 后端状态监控仪表盘</h3>
                </div>
                <div className="p-4 flex flex-col gap-2.5">
                  
                  <div className="flex items-center justify-between p-2.5 bg-[#0E0E0F] border border-[#2C2C2F] rounded">
                    <span className="text-xs text-[#8E9299]">工作控制模式 (Mode)</span>
                    <span className={`text-sm font-mono font-bold ${
                      systemState.current_mode === "FAULT" ? "text-[#FF4444]" :
                      systemState.current_mode === "GRAVITY_COMP" ? "text-[#F27D26] drop-shadow-[0_0_4px_#F27D26]" :
                      systemState.current_mode === "TELEOP" ? "text-[#FACC15] drop-shadow-[0_0_4px_#FACC15]" :
                      systemState.current_mode === "MOTOR_ENABLED" ? "text-[#FACC15]" :
                      "text-amber-500"
                    }`}>
                      {systemState.current_mode}
                    </span>
                  </div>

                  <div className="flex items-center justify-between p-2.5 bg-[#0E0E0F] border border-[#2C2C2F] rounded">
                    <span className="text-xs text-[#8E9299]">ROS2 Humble 核心</span>
                    <span className="text-xs font-mono font-semibold text-[#FACC15] bg-[#FACC15]/10 border border-[#FACC15]/20 px-2 py-0.5 rounded">
                      {systemState.ros_status.toUpperCase()}
                    </span>
                  </div>

                  <div className="flex items-center justify-between p-2.5 bg-[#0E0E0F] border border-[#2C2C2F] rounded">
                    <span className="text-xs text-[#8E9299]">通信控制器状态 (Control)</span>
                    <span className="text-xs font-mono font-semibold text-[#F27D26] bg-[#F27D26]/10 border border-[#F27D26]/20 px-2 py-0.5 rounded">
                      {systemState.controller_status.toUpperCase()}
                    </span>
                  </div>

                  <div className="flex items-center justify-between p-2.5 bg-[#0E0E0F] border border-[#2C2C2F] rounded">
                    <span className="text-xs text-[#8E9299]">伺服上电电机使能</span>
                    <span className={`text-xs font-mono font-semibold px-2 py-0.5 rounded ${
                      systemState.motor_status === "enabled" 
                        ? "text-[#FACC15] bg-[#FACC15]/10 border border-[#FACC15]/20"
                        : "text-[#8E9299] bg-[#141416]/30 border border-[#2C2C2F]"
                    }`}>
                      {systemState.motor_status.toUpperCase()}
                    </span>
                  </div>

                  <div className="flex items-center justify-between p-2.5 bg-[#0E0E0F] border border-[#2C2C2F] rounded block">
                    <span className="text-xs text-[#8E9299]">急停锁安全机制 (E-STOP)</span>
                    <span className={`text-xs font-mono font-semibold px-2 py-0.5 rounded ${
                      systemState.emergency_status === "emergency"
                        ? "text-[#FF4444] bg-[#FF4444]/10 border border-[#FF4444]/20 animate-pulse font-bold"
                        : "text-[#FACC15] bg-[#FACC15]/10 border border-[#2C2C2F]"
                    }`}>
                      {systemState.emergency_status.toUpperCase()}
                    </span>
                  </div>

                </div>
              </div>

              {/* Joint Feedbacks */}
              <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm flex-1 min-h-[300px]">
                <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3 flex justify-between items-center">
                  <div className="flex items-center gap-2">
                    <Sliders className="w-4 h-4 text-[#F27D26]" />
                    <h3 className="text-xs font-semibold text-slate-300">7-DOF 角度实时图形反馈</h3>
                  </div>
                  <span className="text-[10px] font-mono text-[#8E9299]">单位: DEG</span>
                </div>
                <div className="p-4 flex flex-col gap-3">
                  {(["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5", "Joint_6", "Joint_7"] as const).map((key, i) => {
                    const val = systemState.joints[i] || 0.0;
                    const limit = jointLimitsData[key];
                    const range = limit[1] - limit[0];
                    const percent = ((val - limit[0]) / range) * 100;
                    
                    const isNearLimit = val < limit[0] + 15 || val > limit[1] - 15;
                    const isCrucialLimit = val < limit[0] + 5 || val > limit[1] - 5;
                    
                    const barColor = isCrucialLimit 
                      ? "bg-[#FF4444] shadow-[0_0_8px_#FF4444]" 
                      : isNearLimit 
                        ? "bg-amber-500 shadow-[0_0_8px_rgba(245,158,11,0.5)]" 
                        : "bg-[#F27D26] shadow-[0_0_8px_rgba(242,125,38,0.5)]";

                    return (
                      <div key={key} className="bg-[#0E0E0F] border border-[#2C2C2F] border-l-4 border-l-[#F27D26] rounded p-2.5">
                        <div className="flex justify-between items-center text-xs mb-1">
                           <span className="font-mono font-bold text-[#8E9299]">{key}</span>
                           <span className="font-mono font-semibold text-[#FACC15]">{val.toFixed(2)}°</span>
                        </div>
                        <div className="w-full h-1.5 bg-[#151619] rounded-full overflow-hidden relative border border-[#2C2C2F]">
                          <div 
                            className={`h-full rounded-full transition-all duration-300 ${barColor}`} 
                            style={{ width: `${Math.min(Math.max(percent, 0), 100)}%` }}
                          ></div>
                        </div>
                        <div className="flex justify-between text-[9px] text-[#8E9299] mt-1 font-mono">
                          <span>{limit[0]}°</span>
                          <span>{limit[1]}°</span>
                        </div>
                      </div>
                    );
                  })}
                </div>
              </div>

            </div>

            {/* 右边：控制 Bento */}
            <div className="flex-1 flex flex-col gap-4 overflow-y-auto pr-1">
              
              <div className="grid grid-cols-1 md:grid-cols-3 gap-4 shrink-0">
                
                {/* 1. 重力补偿 (占 2/3) */}
                <div className="col-span-1 md:col-span-2 bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm flex flex-col">
                  <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3 border-t-2 border-t-[#F27D26] flex justify-between items-center">
                    <div className="flex items-center gap-2">
                      <Flame className="w-4 h-4 text-[#FACC15]" />
                      <h3 className="text-xs font-semibold text-slate-300">1. 重力补偿启动模式</h3>
                    </div>
                    <span className="text-[10px] text-[#8E9299] bg-[#0E0E0F] border border-[#2C2C2F] px-2 py-0.5 rounded font-mono">引力自引拖曵</span>
                  </div>
                  <div className="p-5 flex-1 flex flex-col justify-between">
                    
                    {/* 三阶引导连接图 */}
                    <div className="relative flex justify-between items-center px-6 mb-5">
                      <div className="absolute top-4 left-6 right-6 h-0.5 bg-[#262629] -z-10"></div>
                      <div 
                        className="absolute top-4 left-6 h-0.5 bg-[#F27D26] -z-10 transition-all duration-500" 
                        style={{
                          width: systemState.current_mode === "IDLE" || systemState.current_mode === "FAULT" 
                            ? "0%" 
                            : systemState.current_mode === "MOTOR_ENABLED" 
                              ? "50%" 
                              : "100%"
                        }}
                      ></div>

                      {/* Step 1 */}
                      <div className="flex flex-col items-center">
                        <div className={`w-8 h-8 rounded-full border-2 flex items-center justify-center text-xs font-bold transition-all ${
                          systemState.current_mode !== "IDLE" && systemState.current_mode !== "FAULT"
                            ? "bg-[#0E0E0F] border-[#F27D26] text-[#F27D26]"
                            : "bg-[#F27D26] border-[#F27D26] text-slate-950 shadow-[0_0_8px_rgba(242,125,38,0.4)]"
                        }`}>
                          1
                        </div>
                        <span className={`text-[10px] mt-1.5 font-semibold ${
                          systemState.current_mode === "IDLE" || systemState.current_mode === "FAULT" ? "text-[#F27D26]" : "text-[#8E9299]"
                        }`}>上电松闸</span>
                      </div>

                      {/* Step 2 */}
                      <div className="flex flex-col items-center">
                        <div className={`w-8 h-8 rounded-full border-2 flex items-center justify-center text-xs font-bold transition-all ${
                          systemState.current_mode === "GRAVITY_READY" || systemState.current_mode === "GRAVITY_COMP"
                            ? "bg-[#0E0E0F] border-[#F27D26] text-[#F27D26]"
                            : systemState.current_mode === "MOTOR_ENABLED"
                              ? "bg-[#F27D26] border-[#F27D26] text-white shadow-[0_0_8px_rgba(242,125,38,0.4)]"
                              : "bg-[#0E0E0F] border-[#2C2C2F] text-[#8E9299]"
                        }`}>
                          2
                        </div>
                        <span className={`text-[10px] mt-1.5 font-semibold ${
                          systemState.current_mode === "MOTOR_ENABLED" ? "text-[#F27D26]" : "text-[#8E9299]"
                        }`}>标定零偏</span>
                      </div>

                      {/* Step 3 */}
                      <div className="flex flex-col items-center">
                        <div className={`w-8 h-8 rounded-full border-2 flex items-center justify-center text-xs font-bold transition-all ${
                          systemState.current_mode === "GRAVITY_COMP"
                            ? "bg-[#F27D26] border-[#F27D26] text-black shadow-[0_0_8px_rgba(242,125,38,0.4)]"
                            : "bg-[#0E0E0F] border-[#2C2C2F] text-[#8E9299]"
                        }`}>
                          3
                        </div>
                        <span className={`text-[10px] mt-1.5 font-semibold ${
                          systemState.current_mode === "GRAVITY_COMP" ? "text-[#F27D26]" : "text-[#8E9299]"
                        }`}>拖动跟随</span>
                      </div>

                    </div>

                    <div className="grid grid-cols-2 gap-3">
                      <button
                        onClick={handleEnableMotors}
                        disabled={systemState.motor_status === "enabled"}
                        className="bg-[#1C1C1F] hover:bg-[#2C2C2F] text-white font-semibold py-2.5 px-4 rounded border border-[#2C2C2F] hover:border-[#F27D26] flex items-center justify-center gap-2 text-xs transition-colors cursor-pointer disabled:opacity-40"
                      >
                        <CheckSquare className="w-4 h-4 text-[#FACC15]" />
                        1. 电机使能上电释闸
                      </button>

                      <button
                        onClick={handlePrepareGravity}
                        disabled={systemState.current_mode !== "MOTOR_ENABLED"}
                        className="bg-[#1C1C1F] hover:bg-[#2C2C2F] text-white font-semibold py-2.5 px-4 rounded border border-[#2C2C2F] hover:border-[#F27D26] flex items-center justify-center gap-2 text-xs transition-colors cursor-pointer disabled:opacity-40"
                      >
                        <SlidersHorizontal className="w-4 h-4 text-[#FACC15]" />
                        2. 标定零偏准备
                      </button>

                      <button
                        onClick={handleStartGravity}
                        disabled={systemState.current_mode !== "GRAVITY_READY"}
                        className="bg-[#F27D26] hover:bg-[#ff8f3c] text-slate-950 font-bold py-2.5 px-4 rounded flex items-center justify-center gap-2 text-xs transition-colors cursor-pointer disabled:opacity-40 shadow-[0_0_12px_rgba(242,125,38,0.2)]"
                      >
                        <Play className="w-4 h-4 fill-current text-slate-950" />
                        3. 激活引力自适应
                      </button>

                      <button
                        onClick={handleStopGravity}
                        disabled={systemState.current_mode !== "GRAVITY_COMP"}
                        className="border border-[#FF4444]/40 hover:bg-[#FF4444]/10 text-[#FF4444] font-semibold py-2.5 px-4 rounded flex items-center justify-center gap-2 text-xs transition-colors cursor-pointer disabled:opacity-40"
                      >
                        <Square className="w-4 h-4 text-[#FF4444]" />
                        退出重力跟随
                      </button>
                    </div>

                    <div className="flex border-t border-[#2C2C2F] mt-4 pt-3 justify-end gap-3">
                      <button
                        onClick={handleDisableMotors}
                        disabled={systemState.motor_status === "disabled"}
                        className="text-xs text-[#FF4444] hover:bg-[#FF4444]/10 border border-[#FF4444]/20 rounded px-3 py-1.5 font-medium transition-colors cursor-pointer disabled:opacity-30"
                      >
                        电机物理卸荷 [上抱闸强制断能]
                      </button>
                    </div>

                  </div>
                </div>

                {/* 2. PICO 遥操 */}
                <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm flex flex-col">
                  <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3 border-t-2 border-t-[#FACC15] flex justify-between items-center">
                    <div className="flex items-center gap-2">
                      <Radio className="w-4 h-4 text-[#FACC15]" />
                      <h3 className="text-xs font-semibold text-slate-300">2. PICO 遥操模式</h3>
                    </div>
                  </div>
                  <div className="p-4 flex-1 flex flex-col justify-between">
                    <p className="text-[#8E9299] text-xs leading-relaxed">
                      接受高精度三维位姿指令。MoveIt Servo 进行笛卡尔空间计算直接下发。
                    </p>
                    
                    <div className="bg-[#FACC15]/5 border border-[#FACC15]/10 rounded p-3 my-3">
                      <div className="flex items-center gap-2 text-xs">
                        <span className="flex w-2 h-2 rounded-full bg-[#FACC15] animate-ping"></span>
                        <span className="text-[#8E9299]">端口侦听:</span>
                        <span className="font-mono text-[#FACC15] font-bold ml-auto">UDP : 9005</span>
                      </div>
                    </div>

                    <div className="flex flex-col gap-2 mt-auto">
                      <button
                        onClick={handleStartTeleop}
                        disabled={systemState.current_mode === "GRAVITY_COMP" || systemState.current_mode === "TELEOP"}
                        className="bg-[#F27D26] hover:bg-[#ff8f3c] text-white font-bold py-2.5 rounded flex items-center justify-center gap-1.5 text-xs transition-colors cursor-pointer disabled:opacity-40"
                      >
                        <Play className="w-3.5 h-3.5 fill-current" />
                        启动空间遥操作
                      </button>
                      <button
                        onClick={handleStopTeleop}
                        disabled={systemState.current_mode !== "TELEOP"}
                        className="border border-[#2C2C2F] hover:bg-[#1C1C1F] text-[#8E9299] hover:text-white font-semibold py-2.5 rounded flex items-center justify-center gap-1.5 text-xs transition-colors cursor-pointer disabled:opacity-40"
                      >
                        <Square className="w-3.5 h-3.5 text-slate-400" />
                        停止遥操作控制
                      </button>
                    </div>
                  </div>
                </div>

              </div>

              {/* 3. 七关节单独输入控制 */}
              <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm shrink-0">
                <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3 border-t-2 border-t-[#F27D26] flex justify-between items-center">
                  <div className="flex items-center gap-2">
                    <Sliders className="w-4 h-4 text-[#F27D26]" />
                    <h3 className="text-xs font-semibold text-[#E0E0E0]">3. 七关节单独数值输入模式 (Teach panel)</h3>
                  </div>
                  <span className="text-[10px] text-[#FACC15] bg-[#0E0E0F] border border-[#2C2C2F] px-2 py-0.5 rounded font-mono">CSP JOINTS</span>
                </div>
                
                <div className="p-5">
                  <div className="grid grid-cols-2 sm:grid-cols-4 md:grid-cols-7 gap-3 mb-4">
                    {[1, 2, 3, 4, 5, 6, 7].map((num, idx) => (
                      <div key={num} className="bg-[#0E0E0F] border border-[#2C2C2F] rounded p-2.5 flex flex-col gap-1">
                        <label className="text-[10px] text-[#8E9299] font-semibold font-mono">Joint {num}°</label>
                        <input
                          type="number"
                          value={jointInputs[idx]}
                          onChange={(e) => {
                            const val = parseFloat(e.target.value) || 0;
                            setJointInputs(prev => {
                              const copy = [...prev];
                              copy[idx] = val;
                              return copy;
                            });
                          }}
                          className="bg-transparent border-none text-white font-bold font-mono text-center outline-none shrink-0"
                        />
                      </div>
                    ))}
                  </div>

                  <div className="flex flex-col sm:flex-row justify-between items-start sm:items-center gap-4 bg-[#0E0E0F] border border-[#2C2C2F] p-4 rounded-xl mb-4">
                    <div className="flex items-center gap-2">
                      <span className="text-xs text-[#8E9299]">过渡行进预计总用时 (Duration):</span>
                      <input
                        type="number"
                        value={moveDuration}
                        onChange={(e) => setMoveDuration(parseFloat(e.target.value) || 1.0)}
                        min="0.5"
                        step="0.5"
                        className="w-16 bg-[#1C1C1F] border border-[#2C2C2F] text-white font-mono text-center rounded px-1.5 py-1 text-xs outline-none focus:border-[#F27D26] font-bold"
                      />
                      <span className="text-xs text-[#8E9299]">秒 (Seconds)</span>
                    </div>
                    <div className="flex items-center gap-2">
                      <span className="text-[10px] text-[#F27D26] bg-[#F27D26]/10 border border-[#F27D26]/20 px-2 py-1 rounded font-bold font-mono">度坐标单位 (Deg)</span>
                    </div>
                  </div>

                  <div className="flex flex-wrap gap-2">
                    <button
                      onClick={() => readCurrentJoints(true)}
                      className="bg-[#1C1C1F] hover:bg-[#2C2C2F] border border-[#2C2C2F] hover:border-[#F27D26] text-slate-300 py-2.5 px-4 rounded text-xs cursor-pointer transition-colors"
                    >
                      从编码器读取最新角度对齐
                    </button>
                    <button
                      onClick={handleGoHome}
                      className="bg-[#1C1C1F] hover:bg-[#2C2C2F] border border-[#2C2C2F] hover:border-[#F27D26] text-slate-300 py-2.5 px-4 rounded text-xs cursor-pointer transition-colors"
                    >
                      一键复直 (Home)
                    </button>
                    <button
                      onClick={handleValidateAndSendJoints}
                      className="bg-[#F27D26] hover:bg-[#ff8f3c] text-[#000] font-bold py-2.5 flex-1 rounded text-xs cursor-pointer transition-colors shadow-[0_0_12px_rgba(242,125,38,0.25)]"
                    >
                      安全发射规划轨迹段
                    </button>
                    <button
                      onClick={handleStopJointMove}
                      className="border border-[#FF4444]/40 hover:bg-[#FF4444]/10 text-[#FF4444] py-2.5 px-4 rounded text-xs cursor-pointer transition-colors"
                    >
                      点点停点刹
                    </button>
                  </div>

                </div>
              </div>

              {/* 4. 急停 */}
              <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm shrink-0">
                <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3 border-t-2 border-t-[#FF4444] flex items-center gap-2">
                  <ShieldAlert className="w-4 h-4 text-[#FF4444]" />
                  <h3 className="text-xs font-semibold text-slate-300">4. 及停止全部安全控制防线 (E-STOP)</h3>
                </div>
                <div className="p-4 flex flex-col sm:flex-row gap-3">
                  <button
                    onClick={handleEmergencyStop}
                    className="bg-[#FF4444] hover:bg-[#E53E3E] active:scale-95 text-white font-bold py-4 px-6 rounded text-sm flex-1 flex items-center justify-center gap-2 border-b-4 border-red-900 shadow-[0_0_20px_rgba(255,68,68,0.25)] transition-all cursor-pointer"
                  >
                    <Flame className="w-5 h-5 fill-current text-white animate-bounce" />
                    🚨 E-STOP / 强切物理急停并下电锁螺
                  </button>

                  <div className="flex flex-col gap-2 shrink-0 sm:w-1/3">
                    <button
                      onClick={handleResetEmergency}
                      disabled={systemState.emergency_status !== "emergency"}
                      className="bg-[#FACC15] hover:bg-[#eab308] text-slate-950 font-bold py-2.5 rounded text-xs disabled:opacity-30 transition-all cursor-pointer"
                    >
                      弹出解锁急停
                    </button>
                    <button
                      onClick={handleStopAll}
                      className="border border-[#2C2C2F] hover:bg-[#1C1C1F] text-[#8E9299] hover:text-white py-2.5 rounded text-xs cursor-pointer transition-all"
                    >
                      安全注销终止底层控制流
                    </button>
                  </div>
                </div>
              </div>

              {/* 5. 终端 */}
              <div className="bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm flex-1 min-h-[160px] flex flex-col">
                <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-2 flex justify-between items-center shrink-0">
                  <div className="flex items-center gap-2">
                    <Terminal className="w-4 h-4 text-[#8E9299]" />
                    <h3 className="text-xs font-semibold text-[#E0E0E0] font-mono">Tablet Upper Controller Feedback Console</h3>
                  </div>
                  <button
                    onClick={() => {
                      setLogs([]);
                      triggerToast("历史调试控制日志已清空");
                    }}
                    className="text-[10px] text-[#FACC15] hover:text-white font-mono cursor-pointer"
                  >
                    CLEAR
                  </button>
                </div>
                
                <div 
                  id="react-terminal"
                  className="p-3 bg-[#050505] flex-1 overflow-y-auto font-mono text-[11px] leading-relaxed flex flex-col gap-1.5 h-[160px]"
                >
                  {logs.map((log) => {
                    let typeColor = "text-[#CCCCCC]";
                    if (log.type === "success") typeColor = "text-[#FACC15]";
                    else if (log.type === "error") typeColor = "text-[#FF4444] font-semibold";
                    else if (log.type === "cmd") typeColor = "text-[#F27D26]";

                    return (
                      <div key={log.id} className="sys-log-line">
                        <span className="text-slate-600">[{log.timestamp}]</span>{" "}
                        <span className="text-[#8E9299] bg-[#1C1C1F] border border-[#2C2C2F] px-1 py-0.5 rounded mr-1.5 text-[9px] font-mono">[{log.category}]</span>{" "}
                        <span className={typeColor}>{log.message}</span>
                      </div>
                    );
                  })}
                </div>
              </div>

            </div>

          </div>
        )}

        {/* Explorers View */}
        {activeTab === "explorer" && (
          <div className="flex flex-1 gap-4 overflow-hidden">
            
            {/* Folder Lists */}
            <div className="w-[30%] bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden flex flex-col shadow-sm shrink-0">
              
              <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-4 py-3.5 flex justify-between items-center">
                <div className="flex items-center gap-2">
                  <FolderLock className="w-4 h-4 text-[#F27D26]" />
                  <h3 className="text-xs font-bold text-[#E0E0E0]">robot_panel_server /</h3>
                </div>
                <div className="text-[10px] bg-[#F27D26]/10 text-[#F27D26] border border-[#F27D26]/20 px-2 py-0.5 rounded font-bold font-mono">
                  SINGLE ARM AT75
                </div>
              </div>

              <div className="p-4 flex-1 overflow-y-auto flex flex-col gap-4">
                
                {/* Core */}
                <div>
                  <span className="text-[10px] font-bold text-[#8E9299] uppercase tracking-widest pl-1">核心通信控制层</span>
                  <div className="flex flex-col gap-1 mt-1.5">
                    {projectFiles.filter(f => f.category === "core").map((f) => {
                      const originIdx = projectFiles.findIndex(item => item.name === f.name);
                      const isSelected = selectedFileIdx === originIdx;
                      return (
                        <button
                          key={f.name}
                          onClick={() => {
                            setSelectedFileIdx(originIdx);
                            pushLog("SYSTEM", `正在阅读核心服务端模块: ${f.path}`);
                          }}
                          className={`flex items-center gap-2.5 text-xs text-left px-3 py-2.5 rounded transition-colors cursor-pointer ${
                            isSelected 
                              ? "bg-[#0E0E0F] border border-[#2C2C2F] text-white font-semibold" 
                              : "text-[#8E9299] hover:text-[#E0E0E0] hover:bg-[#1C1C1F]"
                          }`}
                        >
                          <FileCode className={`w-3.5 h-3.5 ${isSelected ? "text-[#F27D26]" : "text-[#8E9299]"}`} />
                          <div className="flex flex-col">
                            <span>{f.name}</span>
                            <span className="text-[9px] text-[#8E9299] mt-0.5">{f.path}</span>
                          </div>
                        </button>
                      );
                    })}
                  </div>
                </div>

                {/* Calibration Config */}
                <div>
                  <span className="text-[10px] font-bold text-[#8E9299] uppercase tracking-widest pl-1">安全限幅及属性配置 (config/)</span>
                  <div className="flex flex-col gap-1 mt-1.5">
                    {projectFiles.filter(f => f.category === "config").map((f) => {
                      const originIdx = projectFiles.findIndex(item => item.name === f.name);
                      const isSelected = selectedFileIdx === originIdx;
                      return (
                        <button
                          key={f.name}
                          onClick={() => {
                            setSelectedFileIdx(originIdx);
                            pushLog("SYSTEM", `审阅参数安全设置: ${f.name}`);
                          }}
                          className={`flex items-center gap-2.5 text-xs text-left px-3 py-2.5 rounded transition-colors cursor-pointer ${
                            isSelected 
                              ? "bg-[#0E0E0F] border border-[#2C2C2F] text-white font-semibold" 
                              : "text-[#8E9299] hover:text-[#E0E0E0] hover:bg-[#1C1C1F]"
                          }`}
                        >
                          <Settings className={`w-3.5 h-3.5 ${isSelected ? "text-[#F27D26]" : "text-[#8E9299]"}`} />
                          <div className="flex flex-col">
                            <span>{f.name}</span>
                            <span className="text-[9px] text-[#8E9299] mt-0.5">{f.path}</span>
                          </div>
                        </button>
                      );
                    })}
                  </div>
                </div>

                {/* Sub-process scripts */}
                <div>
                  <span className="text-[10px] font-bold text-[#8E9299] uppercase tracking-widest pl-1">ROS2 驱动及硬件脚本 (scripts/)</span>
                  <div className="flex flex-col gap-1 mt-1.5">
                    {projectFiles.filter(f => f.category === "scripts").map((f) => {
                      const originIdx = projectFiles.findIndex(item => item.name === f.name);
                      const isSelected = selectedFileIdx === originIdx;
                      return (
                        <button
                          key={f.name}
                          onClick={() => {
                            setSelectedFileIdx(originIdx);
                            pushLog("SYSTEM", `阅备进程控制脚本: ${f.name}`);
                          }}
                          className={`flex items-center gap-2.5 text-xs text-left px-3 py-2.5 rounded transition-colors cursor-pointer ${
                            isSelected 
                              ? "bg-[#0E0E0F] border border-[#2C2C2F] text-white font-semibold" 
                              : "text-[#8E9299] hover:text-[#E0E0E0] hover:bg-[#1C1C1F]"
                          }`}
                        >
                          <Zap className={`w-3.5 h-3.5 ${isSelected ? "text-[#F27D26]" : "text-[#8E9299]"}`} />
                          <div className="flex flex-col">
                            <span>{f.name}</span>
                            <span className="text-[9px] text-[#8E9299] mt-0.5">{f.path}</span>
                          </div>
                        </button>
                      );
                    })}
                  </div>
                </div>

                {/* Web App Assets */}
                <div>
                  <span className="text-[10px] font-bold text-[#8E9299] uppercase tracking-widest pl-1">平板网页面板静态资源 (web/)</span>
                  <div className="flex flex-col gap-1 mt-1.5">
                    {projectFiles.filter(f => f.category === "web").map((f) => {
                      const originIdx = projectFiles.findIndex(item => item.name === f.name);
                      const isSelected = selectedFileIdx === originIdx;
                      return (
                        <button
                          key={f.name}
                          onClick={() => {
                            setSelectedFileIdx(originIdx);
                            pushLog("SYSTEM", `装载平板上位机原生客户端文件: ${f.name}`);
                          }}
                          className={`flex items-center gap-2.5 text-xs text-left px-3 py-2.5 rounded transition-colors cursor-pointer ${
                            isSelected 
                              ? "bg-[#0E0E0F] border border-[#2C2C2F] text-white font-semibold" 
                              : "text-[#8E9299] hover:text-[#E0E0E0] hover:bg-[#1C1C1F]"
                          }`}
                        >
                          <Tablet className={`w-3.5 h-3.5 ${isSelected ? "text-[#F27D26]" : "text-[#8E9299]"}`} />
                          <div className="flex flex-col">
                            <span>{f.name}</span>
                            <span className="text-[9px] text-[#8E9299] mt-0.5">{f.path}</span>
                          </div>
                        </button>
                      );
                    })}
                  </div>
                </div>

              </div>

              <div className="p-4 border-t border-[#2C2C2F] bg-[#141416] text-xs">
                <p className="text-[#FACC15] text-xs mb-2">💡 <b>双流独立部署单元完毕</b></p>
                <p className="text-[11px] text-[#8E9299] leading-relaxed">
                  本系统支持将 `/robot_panel_server` 完整工程一键部署在搭载了 RK3588 的主控制器上。本地运行 `python3 server.py` 直接承载本控制界面！
                </p>
              </div>

            </div>

            {/* Source detailed preview */}
            <div className="flex-1 bg-[#151619] border border-[#2C2C2F] rounded-xl overflow-hidden shadow-sm flex flex-col justify-between">
              
              <div className="bg-[#1C1C1F] border-b border-[#2C2C2F] px-5 py-3.5 flex justify-between items-center shrink-0">
                <div className="flex items-center gap-2">
                  <FileText className="w-4 h-4 text-[#F27D26]" />
                  <span className="text-xs font-semibold uppercase text-slate-300 font-mono">{selectedFile.name}</span>
                </div>
                
                <button
                  onClick={() => handleCopyToClipboard(selectedFile.content)}
                  className="flex items-center gap-2 px-3 py-1.5 bg-[#0E0E0F] text-slate-300 border border-[#2C2C2F] rounded hover:text-white hover:bg-[#1C1C1F] text-xs font-medium transition-colors cursor-pointer"
                >
                  {copiedFile ? <Check className="w-3.5 h-3.5 text-emerald-400" /> : <Copy className="w-3.5 h-3.5" />}
                  <span>{copiedFile ? "已复制" : "复制代码"}</span>
                </button>
              </div>

              <div className="flex-1 p-5 bg-[#0E0E0F] overflow-auto font-mono text-xs text-[#CCCCCC] leading-relaxed">
                <pre className="whitespace-pre-wrap word-break-all">
                  <code>{selectedFile.content}</code>
                </pre>
              </div>

              <div className="bg-[#1C1C1F] shrink-0 px-5 py-3 border-t border-[#2C2C2F] flex items-center justify-between text-[11px] text-[#8E9299] font-medium font-mono">
                <span>Path: {selectedFile.path}</span>
                <span>Type: {selectedFile.language.toUpperCase()}</span>
              </div>

            </div>

          </div>
        )}

      </div>

      {/* Confirmation Model Popup */}
      {showConfirmModal && (
        <div className="fixed inset-0 z-50 bg-[#0E0E0F]/85 backdrop-blur-sm flex justify-center items-center p-4">
          <div className="bg-[#151619] border-2 border-[#2C2C2F] rounded-xl w-full max-w-md shadow-2xl overflow-hidden animate-in fade-in zoom-in-95 duration-200">
            
            <div className="bg-[#1C1C1F] px-5 py-4 border-b border-[#2C2C2F] flex items-center gap-3">
              <div className="p-2 bg-amber-500/10 border border-amber-500/20 text-amber-500 rounded-lg">
                <AlertTriangle className="w-5 h-5 text-amber-500" />
              </div>
              <h3 className="text-sm font-bold text-white">确认下发并执行 7 轴插值轨迹</h3>
            </div>

            <div className="p-5 text-xs text-[#8E9299] leading-relaxed">
              <p className="mb-4">
                目标话题: <b className="text-[#F27D26]">{activeRobot.controller_topic}</b>。请务必确认机械臂运动包络区间空旷，无碰撞风险。
              </p>

              <div className="flex justify-between items-stretch gap-2 bg-[#0E0E0F] border border-[#2C2C2F] p-3.5 rounded-lg mb-4">
                <div className="flex-1 flex flex-col gap-1 items-center">
                  <span className="text-[10px] text-[#8E9299]">示教当前姿态</span>
                  <div className="font-mono text-[#E0E0E0] font-bold text-center leading-normal">
                    {systemState.joints.map((v, i) => (
                      <div key={i}>J{i+1}: {v}°</div>
                    ))}
                  </div>
                </div>
                
                <div className="flex items-center justify-center shrink-0">
                  <MoveUpRight className="w-5 h-5 text-[#F27D26]" />
                </div>

                <div className="flex-1 flex flex-col gap-1 items-center">
                  <span className="text-[10px] text-[#F27D26]">数值预备目标</span>
                  <div className="font-mono text-[#F27D26] font-bold text-center leading-normal">
                    {pendingTargetJoints.map((v, i) => (
                      <div key={i}>J{i+1}: {v}°</div>
                    ))}
                  </div>
                </div>
              </div>

              <div className="bg-[#F27D26]/10 border border-[#F27D26]/20 text-[#F27D26] text-center rounded-lg p-3 font-semibold mb-2">
                行进过渡时长预计：<span className="font-bold underline">{moveDuration}</span> 秒。
              </div>

            </div>

            <div className="bg-[#0E0E0F] px-5 py-3 border-t border-[#2C2C2F] flex justify-end gap-2.5">
              <button
                onClick={() => setShowConfirmModal(false)}
                className="px-4 py-2 bg-[#0E0E0F] border border-[#2C2C2F] text-slate-300 rounded text-xs font-semibold hover:bg-[#1C1C1F] transition-colors cursor-pointer"
              >
                放弃下发
              </button>
              <button
                onClick={executeTrajectoryDispatch}
                className="px-5 py-2 bg-[#F27D26] hover:bg-[#ff8f3c] text-white font-bold rounded text-xs transition-colors cursor-pointer shadow-[0_0_12px_rgba(242,125,38,0.2)]"
              >
                授权无误 - 安全发射
              </button>
            </div>

          </div>
        </div>
      )}

      {/* Globally consistent warning toast alerts */}
      {toast.show && (
        <div className={`fixed bottom-6 right-6 z-[999] bg-[#151619] text-white border-2 font-semibold py-3 px-5 rounded-lg shadow-2xl text-xs flex items-center gap-2 animate-in slide-in-from-bottom duration-300 ${
          toast.type === "error" 
            ? "border-[#FF4444]/80 bg-[#FF4444]/5 text-[#FF4444]" 
            : toast.type === "success"
              ? "border-[#FACC15]/80 bg-[#FACC15]/5 text-[#FACC15]"
              : "border-[#F27D26]/80 bg-[#F27D26]/5 text-[#F27D26]"
        }`}>
          <div className="w-1.5 h-1.5 rounded-full bg-current animate-ping"></div>
          <span>{toast.msg}</span>
        </div>
      )}

    </div>
  );
}
