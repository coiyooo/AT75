#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
send_joint_target.py

用于向 ROS2 机械臂控制器发送七关节目标位置轨迹（JointTrajectory）。
设计为可配置的话题名、关节序列、运动持续时间等参数，并增加严格的运行环境检测。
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

class JointTrajectoryPublisher:
    def __init__(self, topic, joints, duration, joint_names, simulate=False):
        self.topic = topic
        self.joints = joints
        self.duration = duration
        self.joint_names = joint_names
        self.simulate = simulate

    def run(self):
        print(f"[INFO] Initializing Joint trajectory publisher...", flush=True)
        print(f"[INFO] Destination Topic: {self.topic}", flush=True)
        print(f"[INFO] Target positions (rad): {list(self.joints)}", flush=True)
        print(f"[INFO] Joint names: {self.joint_names}", flush=True)
        print(f"[INFO] Duration (s): {self.duration}", flush=True)

        # 1. 显式仿真模式校验
        if self.simulate:
            print("[INFO] Running in EMULATION mode explicitly (--simulate is enabled).", flush=True)
            print("[SIM] Packaging JointTrajectory message structure...", flush=True)
            print(f"[SIM] Target Point positions successfully aligned. Waiting {self.duration}s.", flush=True)
            print("[SIM] Publishing command successful. [EMULATED]", flush=True)
            return True

        # 2. 默认真实模式下，若 ROS2 rclpy 库不可用，则抛出错误并退出
        if not ROS2_AVAILABLE:
            print("[ERROR] rclpy is not available. Please source ROS2 environment or use --simulate.", file=sys.stderr, flush=True)
            return False

        try:
            # 初始化 rclpy
            rclpy.init(args=None)
            node = Node('tablet_joint_target_publisher')
            
            # 创建发送给系统的控制器话题发布者
            pub = node.create_publisher(JointTrajectory, self.topic, 10)
            
            # 等待连接建立，使得关节轨迹控制器开始倾听
            time.sleep(0.3)

            # 填充轨迹消息
            msg = JointTrajectory()
            msg.joint_names = self.joint_names

            point = JointTrajectoryPoint()
            point.positions = self.joints
            
            # 持续时间配置
            sec = int(self.duration)
            nanosec = int((self.duration - sec) * 1e9)
            point.time_from_start = Duration(sec=sec, nanosec=nanosec)
            
            # 点集注入
            msg.points = [point]
            
            print("[INFO] Dispatching JointTrajectory frame...", flush=True)
            # 发送三次，防止网络抖动丢包
            for i in range(3):
                pub.publish(msg)
                node.get_logger().info(f"Published joint target command (attempt {i+1}/3)")
                time.sleep(0.05)

            # 精准回收节点
            node.destroy_node()
            rclpy.shutdown()
            print("[INFO] Trajectory message sent successfully.", flush=True)
            return True
        except Exception as e:
            print(f"[ERROR] Failed to publish ROS2 message: {str(e)}", file=sys.stderr, flush=True)
            return False

def main():
    parser = argparse.ArgumentParser(description="Send joint positions to ROS2 JointTrajectoryController")
    parser.add_argument("--topic", type=str, default="/at75_left_arm_controller/joint_trajectory",
                        help="The ROS2 topic to publish JointTrajectory to")
    parser.add_argument("--duration", type=float, default=3.0,
                        help="Movement duration in seconds")
    parser.add_argument("--joint-names", nargs='+', default=["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5", "Joint_6", "Joint_7"],
                        help="Comma-separated or space-separated list of joint names to map with positions")
    parser.add_argument("--simulate", action="store_true", help="Override and run in emulation/simulation mode even if ROS2 is missing")
    parser.add_argument("angles", type=float, nargs=7,
                        help="7 joint angles in radians")

    args = parser.parse_args()
    
    # 兼容支持：--joint-names Joint_1 ... 或者是逗号分割
    if len(args.joint_names) == 1 and "," in args.joint_names[0]:
        joint_names_list = [name.strip() for name in args.joint_names[0].split(",")]
    else:
        joint_names_list = [name.strip() for name in args.joint_names]
    
    if len(joint_names_list) != 7:
        print(f"[ERROR] Expected exactly 7 joint names, but got {len(joint_names_list)}: {joint_names_list}", file=sys.stderr, flush=True)
        sys.exit(1)

    publisher = JointTrajectoryPublisher(
        topic=args.topic,
        joints=args.angles,
        duration=args.duration,
        joint_names=joint_names_list,
        simulate=args.simulate
    )
    
    success = publisher.run()
    if success:
        sys.exit(0)
    else:
        sys.exit(1)

if __name__ == '__main__':
    main()
