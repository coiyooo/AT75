/**
 * types.ts
 * Type definitions for the React robotic control station simulator application.
 */

export interface RobotState {
  current_mode: "IDLE" | "MOTOR_ENABLED" | "GRAVITY_READY" | "GRAVITY_COMP" | "TELEOP" | "JOINT_MANUAL" | "FAULT";
  emergency_status: "normal" | "emergency";
  motor_status: "enabled" | "disabled" | "unknown";
  ros_status: "running" | "stopped" | "unknown";
  controller_status: "active" | "inactive" | "unknown";
  active_robot_id: string;
  joints: number[]; // 7 joints
}

export interface LogEntry {
  id: string;
  timestamp: string;
  category: "SYSTEM" | "MOTORS" | "GRAVITY" | "TELEOP" | "MANUAL" | "EMERGENCY" | "DEVICE";
  message: string;
  type: "info" | "success" | "error" | "cmd";
}

export interface RobotConfig {
  id: string;
  name: string;
  ip: string;
  port: number;
  controller_topic: string;
  joint_names: string[];
}

export interface ProjectFile {
  name: string;
  path: string;
  category: "core" | "config" | "scripts" | "web";
  content: string;
  language: "python" | "json" | "bash" | "html" | "css" | "javascript" | "markdown";
}
