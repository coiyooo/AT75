#!/usr/bin/env python3
import socket
import json
import threading
import time
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from std_srvs.srv import Trigger


class PicoToServoNode(Node):
    def __init__(self):
        super().__init__("pico_to_servo_node")

        # =========================
        # ROS 参数
        # =========================
        self.declare_parameter("udp_ip", "0.0.0.0")
        self.declare_parameter("udp_port", 5005)
        self.declare_parameter("servo_topic", "/servo_node/delta_twist_cmds")
        self.declare_parameter("frame_id", "eeflink")

        self.declare_parameter("publish_rate", 50.0)

        # PICO 位移增量 -> 机械臂末端速度 的比例
        self.declare_parameter("linear_scale", 0.5)

        # 速度死区，单位是 m/s
        self.declare_parameter("deadzone", 0.003)

        # 最大末端线速度，单位 m/s
        self.declare_parameter("max_linear_speed", 0.03)

        # UDP 超时保护
        self.declare_parameter("timeout_sec", 0.3)

        # trigger 超过这个值才允许控制机械臂
        self.declare_parameter("trigger_threshold", 0.6)


        # 线速度最大加速度，单位 m/s^2
        # 作用：限制 vx/vy/vz 每一帧变化量，避免大幅移动时速度瞬间打满
        self.declare_parameter("max_linear_accel", 4.0)

        # 角速度最大加速度，单位 rad/s^2
        # 作用：限制 wx/wy/wz 每一帧变化量，避免姿态突然炸
        self.declare_parameter("max_angular_accel", 30.0)


        # =========================
        # A 键回 home 参数
        # =========================
        self.declare_parameter(
            "home_action_name",
            "/arm_group_controller/follow_joint_trajectory"
        )

        self.declare_parameter(
            "pause_servo_service",
            "/servo_node/pause_servo"
        )

        self.declare_parameter(
            "unpause_servo_service",
            "/servo_node/unpause_servo"
        )

        self.declare_parameter(
            "home_joint_names",
            ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]
        )

        # 默认 home 姿态
        self.declare_parameter(
            "home_positions",
            [0.0, 0.4, 0.0, -0.8, 0.0, 0.6, 0.0]
        )

        # 回 home 用几秒完成
        self.declare_parameter("home_duration_sec", 3.0)

        # A 键回 home 冷却时间，防止长按/连按重复触发
        self.declare_parameter("home_cooldown_sec", 1.0)

        # =========================
        # 姿态控制参数
        # =========================
        self.declare_parameter("enable_angular", False)

        self.declare_parameter("angular_scale", 1.0)
        self.declare_parameter("angular_deadzone", 0.02)
        self.declare_parameter("max_angular_speed", 0.8)

        self.declare_parameter("dominant_angular_axis_only", True)
        self.declare_parameter("dominant_angular_min_delta", 0.01)

        self.declare_parameter("enable_angular_x", False)
        self.declare_parameter("enable_angular_y", False)
        self.declare_parameter("enable_angular_z", True)

        self.declare_parameter("map_ax_from", "rx")
        self.declare_parameter("map_ay_from", "ry")
        self.declare_parameter("map_az_from", "rz")

        self.declare_parameter("sign_ax", 1.0)
        self.declare_parameter("sign_ay", 1.0)
        self.declare_parameter("sign_az", 1.0)

        # =========================
        # 平移轴映射参数
        # =========================
        self.declare_parameter("map_x_from", "dx")
        self.declare_parameter("map_y_from", "-dz")
        self.declare_parameter("map_z_from", "dy")

        self.declare_parameter("sign_x", 1.0)
        self.declare_parameter("sign_y", 1.0)
        self.declare_parameter("sign_z", 1.0)

        self.declare_parameter("dominant_axis_only", True)
        self.declare_parameter("dominant_min_delta", 0.0003)

        # =========================
        # 读取参数
        # =========================
        self.udp_ip = self.get_parameter("udp_ip").value
        self.udp_port = int(self.get_parameter("udp_port").value)
        self.servo_topic = self.get_parameter("servo_topic").value
        self.frame_id = self.get_parameter("frame_id").value

        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.linear_scale = float(self.get_parameter("linear_scale").value)
        self.deadzone = float(self.get_parameter("deadzone").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_linear_accel = float(self.get_parameter("max_linear_accel").value)
        self.max_angular_accel = float(self.get_parameter("max_angular_accel").value)
        self.timeout_sec = float(self.get_parameter("timeout_sec").value)
        self.trigger_threshold = float(self.get_parameter("trigger_threshold").value)

        self.home_action_name = self.get_parameter("home_action_name").value
        self.pause_servo_service = self.get_parameter("pause_servo_service").value
        self.unpause_servo_service = self.get_parameter("unpause_servo_service").value

        self.home_joint_names = list(self.get_parameter("home_joint_names").value)
        self.home_positions = list(self.get_parameter("home_positions").value)

        self.home_duration_sec = float(self.get_parameter("home_duration_sec").value)
        self.home_cooldown_sec = float(self.get_parameter("home_cooldown_sec").value)

        self.enable_angular = bool(self.get_parameter("enable_angular").value)
        self.angular_scale = float(self.get_parameter("angular_scale").value)
        self.angular_deadzone = float(self.get_parameter("angular_deadzone").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)

        self.dominant_angular_axis_only = bool(self.get_parameter("dominant_angular_axis_only").value)
        self.dominant_angular_min_delta = float(self.get_parameter("dominant_angular_min_delta").value)

        self.enable_angular_x = bool(self.get_parameter("enable_angular_x").value)
        self.enable_angular_y = bool(self.get_parameter("enable_angular_y").value)
        self.enable_angular_z = bool(self.get_parameter("enable_angular_z").value)

        self.map_ax_from = self.get_parameter("map_ax_from").value
        self.map_ay_from = self.get_parameter("map_ay_from").value
        self.map_az_from = self.get_parameter("map_az_from").value

        self.sign_ax = float(self.get_parameter("sign_ax").value)
        self.sign_ay = float(self.get_parameter("sign_ay").value)
        self.sign_az = float(self.get_parameter("sign_az").value)

        self.map_x_from = self.get_parameter("map_x_from").value
        self.map_y_from = self.get_parameter("map_y_from").value
        self.map_z_from = self.get_parameter("map_z_from").value

        self.sign_x = float(self.get_parameter("sign_x").value)
        self.sign_y = float(self.get_parameter("sign_y").value)
        self.sign_z = float(self.get_parameter("sign_z").value)

        self.dominant_axis_only = bool(self.get_parameter("dominant_axis_only").value)
        self.dominant_min_delta = float(self.get_parameter("dominant_min_delta").value)

        # =========================
        # 状态变量
        # =========================
        self.lock = threading.Lock()

        self.last_udp_time = 0.0

        self.px = 0.0
        self.py = 0.0
        self.pz = 0.0

        self.qx = 0.0
        self.qy = 0.0
        self.qz = 0.0
        self.qw = 1.0

        self.trigger = 0.0
        self.grip = 0.0
        self.button_a = False
        self.button_b = False

        self.prev_px = None
        self.prev_py = None
        self.prev_pz = None

        self.prev_qx = None
        self.prev_qy = None
        self.prev_qz = None
        self.prev_qw = None

        self.was_control_enabled = False
        # =========================
        # 速度斜坡状态
        # =========================
        # 上一次真正发布出去的线速度
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_vz = 0.0

        # 上一次真正发布出去的角速度
        self.last_wx = 0.0
        self.last_wy = 0.0
        self.last_wz = 0.0



        # A 键上升沿检测，防止长按 A 时一直重复回 home
        self.prev_button_a = False
        self.last_home_time = 0.0

        # 回 home 期间禁止 PICO 速度控制
        self.returning_home = False

        # =========================
        # ROS Publisher
        # =========================
        self.pub = self.create_publisher(
            TwistStamped,
            self.servo_topic,
            10
        )

        # =========================
        # FollowJointTrajectory Action Client
        # =========================
        self.home_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.home_action_name
        )

        # =========================
        # Servo pause / unpause service clients
        # =========================
        self.pause_servo_client = self.create_client(
            Trigger,
            self.pause_servo_service
        )

        self.unpause_servo_client = self.create_client(
            Trigger,
            self.unpause_servo_service
        )

        # =========================
        # UDP 接收线程
        # =========================
        self.udp_thread = threading.Thread(
            target=self.udp_loop,
            daemon=True
        )
        self.udp_thread.start()

        # =========================
        # 定时发布 Twist
        # =========================
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info("pico_to_servo_node started.")
        self.get_logger().info(f"UDP listening on {self.udp_ip}:{self.udp_port}")
        self.get_logger().info(f"Publishing to {self.servo_topic}")
        self.get_logger().info(f"frame_id = {self.frame_id}")

        self.get_logger().info(f"A button home action = {self.home_action_name}")
        self.get_logger().info(f"pause_servo_service = {self.pause_servo_service}")
        self.get_logger().info(f"unpause_servo_service = {self.unpause_servo_service}")
        self.get_logger().info(f"home_joint_names = {self.home_joint_names}")
        self.get_logger().info(f"home_positions = {self.home_positions}")

        self.get_logger().info(
            f"axis map: linear.x <- {self.map_x_from}, "
            f"linear.y <- {self.map_y_from}, "
            f"linear.z <- {self.map_z_from}"
        )

        self.get_logger().info(
            f"sign: x={self.sign_x}, y={self.sign_y}, z={self.sign_z}"
        )

        self.get_logger().info(
            f"dominant_axis_only={self.dominant_axis_only}, "
            f"dominant_min_delta={self.dominant_min_delta}"
        )

        self.get_logger().info(
            f"angular: enable={self.enable_angular}, "
            f"axis_enable=({self.enable_angular_x}, {self.enable_angular_y}, {self.enable_angular_z}), "
            f"map=(x<-{self.map_ax_from}, y<-{self.map_ay_from}, z<-{self.map_az_from})"
        )

    def udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((self.udp_ip, self.udp_port))
        sock.settimeout(0.1)

        while rclpy.ok():
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception as e:
                self.get_logger().error(f"UDP recv error: {e}")
                continue

            text = data.decode("utf-8", errors="ignore")

            try:
                msg = json.loads(text)
            except json.JSONDecodeError:
                self.get_logger().warn(f"Bad JSON: {text}")
                continue

            px = float(msg.get("px", 0.0))
            py = float(msg.get("py", 0.0))
            pz = float(msg.get("pz", 0.0))

            qx = float(msg.get("qx", 0.0))
            qy = float(msg.get("qy", 0.0))
            qz = float(msg.get("qz", 0.0))
            qw = float(msg.get("qw", 1.0))
            qx, qy, qz, qw = self.normalize_quat(qx, qy, qz, qw)

            trigger = float(msg.get("trigger", 0.0))
            grip = float(msg.get("grip", 0.0))
            button_a = bool(msg.get("buttonA", False))
            button_b = bool(msg.get("buttonB", False))

            with self.lock:
                self.px = px
                self.py = py
                self.pz = pz

                self.qx = qx
                self.qy = qy
                self.qz = qz
                self.qw = qw

                self.trigger = trigger
                self.grip = grip
                self.button_a = button_a
                self.button_b = button_b

                self.last_udp_time = time.time()

    def timer_callback(self):
        now = time.time()

        with self.lock:
            px = self.px
            py = self.py
            pz = self.pz

            qx = self.qx
            qy = self.qy
            qz = self.qz
            qw = self.qw

            trigger = self.trigger
            grip = self.grip
            button_a = self.button_a
            button_b = self.button_b

            last_udp_time = self.last_udp_time

        # 1. UDP 超时保护
        if now - last_udp_time > self.timeout_sec:
            self.reset_control_state()
            self.publish_zero()
            return

        # 2. B 键急停
        if button_b:
            self.returning_home = False
            self.reset_control_state()
            self.publish_zero()
            self.get_logger().warn("Emergency stop: buttonB pressed.")
            return

        # 2.5 A 键：暂停 Servo，然后机械臂自动回 home 点
        if button_a and not self.prev_button_a:
            if now - self.last_home_time > self.home_cooldown_sec:
                self.last_home_time = now

                self.publish_zero()
                self.reset_control_state()

                self.get_logger().warn("A pressed: pause Servo then go HOME.")
                self.pause_servo_then_home()
            else:
                self.get_logger().warn("Home command ignored: cooldown.")

            self.prev_button_a = button_a
            return

        self.prev_button_a = button_a

        # 回 home 期间不允许 PICO 速度控制
        if self.returning_home:
            self.publish_zero()
            return

        # 3. trigger 作为机械臂运动使能
        control_enabled = trigger > self.trigger_threshold

        if not control_enabled:
            # 关键修复：
            # 松开 trigger 后不能只发一次 0。
            # 真实 position trajectory controller 可能还在追上一帧较远的目标点；
            # 持续给 Servo 发送 0 Twist，能更快生成 halt 轨迹，减少“松手后继续走”的拖尾。
            self.publish_zero()
            if self.was_control_enabled:
                self.get_logger().debug("Control disabled: continuously publishing zero twist.")
            self.reset_control_state()
            return

        # 4. trigger 刚按下：记录当前位置，不运动
        if control_enabled and not self.was_control_enabled:
            self.prev_px = px
            self.prev_py = py
            self.prev_pz = pz

            self.prev_qx = qx
            self.prev_qy = qy
            self.prev_qz = qz
            self.prev_qw = qw

            self.was_control_enabled = True
            self.publish_zero()
            return

        # 防御保护：避免 prev 为空时报错
        if self.prev_px is None or self.prev_py is None or self.prev_pz is None:
            self.prev_px = px
            self.prev_py = py
            self.prev_pz = pz

            self.prev_qx = qx
            self.prev_qy = qy
            self.prev_qz = qz
            self.prev_qw = qw

            self.publish_zero()
            return

        # 5. trigger 持续按下：计算 PICO 位移增量
        dx = px - self.prev_px
        dy = py - self.prev_py
        dz = pz - self.prev_pz

        self.prev_px = px
        self.prev_py = py
        self.prev_pz = pz

        # =========================
        # 主轴过滤
        # =========================
        if self.dominant_axis_only:
            dx, dy, dz = self.keep_dominant_axis(dx, dy, dz)

        # =========================
        # 姿态增量：四元数差分 -> 旋转向量 rx/ry/rz
        # =========================
        if self.enable_angular and self.prev_qx is not None:
            rx, ry, rz = self.quat_delta_to_rotvec(
                self.prev_qx, self.prev_qy, self.prev_qz, self.prev_qw,
                qx, qy, qz, qw
            )
        else:
            rx, ry, rz = 0.0, 0.0, 0.0

        self.prev_qx = qx
        self.prev_qy = qy
        self.prev_qz = qz
        self.prev_qw = qw

        if self.enable_angular and self.dominant_angular_axis_only:
            rx, ry, rz = self.keep_dominant_angular_axis(rx, ry, rz)

        delta_dict = {
            "dx": dx,
            "dy": dy,
            "dz": dz,
            "-dx": -dx,
            "-dy": -dy,
            "-dz": -dz,
            "rx": rx,
            "ry": ry,
            "rz": rz,
            "-rx": -rx,
            "-ry": -ry,
            "-rz": -rz,
        }

        raw_x = delta_dict.get(self.map_x_from, dx)
        raw_y = delta_dict.get(self.map_y_from, dy)
        raw_z = delta_dict.get(self.map_z_from, dz)

        raw_ax = delta_dict.get(self.map_ax_from, rx)
        raw_ay = delta_dict.get(self.map_ay_from, ry)
        raw_az = delta_dict.get(self.map_az_from, rz)

        # 位移增量转换成速度
        vx = self.sign_x * raw_x * self.linear_scale * self.publish_rate
        vy = self.sign_y * raw_y * self.linear_scale * self.publish_rate
        vz = self.sign_z * raw_z * self.linear_scale * self.publish_rate

        if self.enable_angular:
            wx = self.sign_ax * raw_ax * self.angular_scale * self.publish_rate
            wy = self.sign_ay * raw_ay * self.angular_scale * self.publish_rate
            wz = self.sign_az * raw_az * self.angular_scale * self.publish_rate
        else:
            wx, wy, wz = 0.0, 0.0, 0.0

        if not self.enable_angular_x:
            wx = 0.0
        if not self.enable_angular_y:
            wy = 0.0
        if not self.enable_angular_z:
            wz = 0.0

        # 死区
        vx = self.apply_deadzone(vx)
        vy = self.apply_deadzone(vy)
        vz = self.apply_deadzone(vz)

        wx = self.apply_angular_deadzone(wx)
        wy = self.apply_angular_deadzone(wy)
        wz = self.apply_angular_deadzone(wz)

        # 限幅：先限制最大速度
        vx = self.limit(vx, self.max_linear_speed)
        vy = self.limit(vy, self.max_linear_speed)
        vz = self.limit(vz, self.max_linear_speed)

        wx = self.limit(wx, self.max_angular_speed)
        wy = self.limit(wy, self.max_angular_speed)
        wz = self.limit(wz, self.max_angular_speed)

        # =========================
        # 速度斜坡 / 限加速度
        # =========================
        # 这里解决的是：
        # PICO 大幅移动时，速度不要一帧从 0 跳到最大值。
        # 这样可以减少 Servo 保护、关节限速、姿态跳变导致的卡顿。
        dt = 1.0 / max(self.publish_rate, 1e-6)

        max_dv = self.max_linear_accel * dt
        max_dw = self.max_angular_accel * dt

        vx = self.slew_limit(vx, self.last_vx, max_dv)
        vy = self.slew_limit(vy, self.last_vy, max_dv)
        vz = self.slew_limit(vz, self.last_vz, max_dv)

        wx = self.slew_limit(wx, self.last_wx, max_dw)
        wy = self.slew_limit(wy, self.last_wy, max_dw)
        wz = self.slew_limit(wz, self.last_wz, max_dw)

        self.last_vx = vx
        self.last_vy = vy
        self.last_vz = vz

        self.last_wx = wx
        self.last_wy = wy
        self.last_wz = wz

        self.publish_twist(vx, vy, vz, wx, wy, wz)

        # 夹爪逻辑先只打印，后面再接真实 gripper topic/service
        if grip > 0.6:
            self.get_logger().debug("gripper close command")

    # =========================
    # A 键回 HOME 流程
    # =========================
    def pause_servo_then_home(self):
        self.returning_home = True
        self.publish_zero()
        self.reset_control_state()

        if not self.pause_servo_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error(
                f"Pause Servo service not available: {self.pause_servo_service}"
            )
            self.returning_home = False
            return

        req = Trigger.Request()
        future = self.pause_servo_client.call_async(req)
        future.add_done_callback(self.pause_servo_done_callback)

    def pause_servo_done_callback(self, future):
        try:
            res = future.result()
            self.get_logger().warn(
                f"Servo paused before HOME: success={res.success}, message='{res.message}'"
            )
        except Exception as e:
            self.get_logger().error(f"Pause Servo failed: {e}")
            self.returning_home = False
            return

        self.send_home_goal()

    def send_home_goal(self):
        if len(self.home_joint_names) != len(self.home_positions):
            self.get_logger().error(
                "Home goal failed: home_joint_names and home_positions length mismatch."
            )
            self.returning_home = False
            self.unpause_servo_after_home()
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.home_joint_names

        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in self.home_positions]

        duration_sec = max(0.1, self.home_duration_sec)
        sec = int(duration_sec)
        nanosec = int((duration_sec - sec) * 1e9)

        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        goal_msg.trajectory.points.append(point)

        self.get_logger().warn("Sending HOME trajectory goal.")
        self.get_logger().warn(f"HOME joints: {self.home_joint_names}")
        self.get_logger().warn(f"HOME positions: {self.home_positions}")

        if not self.home_action_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error(
                f"Home action server not available: {self.home_action_name}"
            )
            self.returning_home = False
            self.unpause_servo_after_home()
            return

        send_goal_future = self.home_action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.home_goal_response_callback)

    def home_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f"Home goal send failed: {e}")
            self.returning_home = False
            self.unpause_servo_after_home()
            return

        if not goal_handle.accepted:
            self.get_logger().error("Home goal rejected by controller.")
            self.returning_home = False
            self.unpause_servo_after_home()
            return

        self.get_logger().warn("Home goal accepted.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.home_result_callback)

    def home_result_callback(self, future):
        try:
            result = future.result().result
            self.get_logger().warn(
                f"Home motion finished. error_code={result.error_code}, "
                f"error_string='{result.error_string}'"
            )
        except Exception as e:
            self.get_logger().error(f"Home result error: {e}")

        self.reset_control_state()
        self.publish_zero()
        self.unpause_servo_after_home()

    def unpause_servo_after_home(self):
        if not self.unpause_servo_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error(
                f"Unpause Servo service not available: {self.unpause_servo_service}"
            )
            self.returning_home = False
            return

        req = Trigger.Request()
        future = self.unpause_servo_client.call_async(req)
        future.add_done_callback(self.unpause_servo_done_callback)

    def unpause_servo_done_callback(self, future):
        try:
            res = future.result()
            self.get_logger().warn(
                f"Servo unpaused after HOME: success={res.success}, message='{res.message}'"
            )
        except Exception as e:
            self.get_logger().error(f"Unpause Servo failed: {e}")

        self.returning_home = False
        self.reset_control_state()
        self.publish_zero()

    # =========================
    # 工具函数
    # =========================
    def keep_dominant_axis(self, dx, dy, dz):
        abs_dx = abs(dx)
        abs_dy = abs(dy)
        abs_dz = abs(dz)

        max_delta = max(abs_dx, abs_dy, abs_dz)

        if max_delta < self.dominant_min_delta:
            return 0.0, 0.0, 0.0

        if abs_dx >= abs_dy and abs_dx >= abs_dz:
            return dx, 0.0, 0.0
        if abs_dy >= abs_dx and abs_dy >= abs_dz:
            return 0.0, dy, 0.0
        return 0.0, 0.0, dz

    def keep_dominant_angular_axis(self, rx, ry, rz):
        abs_rx = abs(rx)
        abs_ry = abs(ry)
        abs_rz = abs(rz)

        max_delta = max(abs_rx, abs_ry, abs_rz)

        if max_delta < self.dominant_angular_min_delta:
            return 0.0, 0.0, 0.0

        if abs_rx >= abs_ry and abs_rx >= abs_rz:
            return rx, 0.0, 0.0
        if abs_ry >= abs_rx and abs_ry >= abs_rz:
            return 0.0, ry, 0.0
        return 0.0, 0.0, rz

    def normalize_quat(self, x, y, z, w):
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if norm < 1e-9:
            return 0.0, 0.0, 0.0, 1.0
        return x / norm, y / norm, z / norm, w / norm

    def quat_multiply(self, a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )

    def quat_inverse(self, q):
        x, y, z, w = q
        return (-x, -y, -z, w)

    def quat_delta_to_rotvec(self, prev_x, prev_y, prev_z, prev_w, cur_x, cur_y, cur_z, cur_w):
        q_prev_inv = self.quat_inverse((prev_x, prev_y, prev_z, prev_w))
        q_delta = self.quat_multiply((cur_x, cur_y, cur_z, cur_w), q_prev_inv)
        x, y, z, w = self.normalize_quat(*q_delta)

        # 取最短旋转，避免四元数符号翻转导致角速度突然变大
        if w < 0.0:
            x, y, z, w = -x, -y, -z, -w

        sin_half = math.sqrt(x * x + y * y + z * z)
        if sin_half < 1e-9:
            return 0.0, 0.0, 0.0

        angle = 2.0 * math.atan2(sin_half, w)
        axis_x = x / sin_half
        axis_y = y / sin_half
        axis_z = z / sin_half

        return axis_x * angle, axis_y * angle, axis_z * angle

    def reset_control_state(self):
        self.was_control_enabled = False

        self.prev_px = None
        self.prev_py = None
        self.prev_pz = None

        self.prev_qx = None
        self.prev_qy = None
        self.prev_qz = None
        self.prev_qw = None

        # 重置速度斜坡状态
        # 否则松开 trigger 后，再次按下时可能继承上一轮速度
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_vz = 0.0

        self.last_wx = 0.0
        self.last_wy = 0.0
        self.last_wz = 0.0

    def apply_deadzone(self, value):
        # 软死区：
        # 小于 deadzone 直接归零；
        # 大于 deadzone 后，把 deadzone 那一段扣掉。
        # 这样速度从 0 开始更平滑，不会刚过死区就突然跳一下。
        if abs(value) < self.deadzone:
            return 0.0

        if value > 0.0:
            return value - self.deadzone

        return value + self.deadzone


    def apply_angular_deadzone(self, value):
        # 角速度软死区
        if abs(value) < self.angular_deadzone:
            return 0.0

        if value > 0.0:
            return value - self.angular_deadzone

        return value + self.angular_deadzone

    def limit(self, value, max_abs):
        if value > max_abs:
            return max_abs
        if value < -max_abs:
            return -max_abs
        return value
    def slew_limit(self, target, last, max_delta):
        # 限制速度变化率：
        # target 是当前算出来的目标速度
        # last 是上一帧发布出去的速度
        # max_delta 是这一帧最多允许变化多少
        diff = target - last

        if diff > max_delta:
            return last + max_delta

        if diff < -max_delta:
            return last - max_delta

        return target

    def publish_zero(self):
        self.publish_twist(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def publish_twist(self, vx, vy, vz, wx, wy, wz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz

        msg.twist.angular.x = wx
        msg.twist.angular.y = wy
        msg.twist.angular.z = wz

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PicoToServoNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero()
        except Exception:
            pass

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()