import os

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    at75_share = get_package_share_directory("at75_moveit_config")

    demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(at75_share, "launch", "demo.launch.py")
        )
    )

    servo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(at75_share, "launch", "servo.launch.py")
        )
    )

    # 1. 先让机械臂到准备姿势
    # 注意：这个 action 需要 controller 已经启动，所以放在 demo_launch 后面，并用 TimerAction 延迟几秒
    go_ready_action = ExecuteProcess(
        cmd=[
            "ros2",
            "action",
            "send_goal",
            "/at75_left_arm_group_controller/follow_joint_trajectory",
            "control_msgs/action/FollowJointTrajectory",
            "{trajectory: {joint_names: [Joint_1, Joint_2, Joint_3, Joint_4, Joint_5, Joint_6, Joint_7], points: [{positions: [0.0, 0.0, 0.0, 1.5, 0.0, 0.1, 0.0], time_from_start: {sec: 3, nanosec: 0}}]}}",
        ],
        output="screen",
    )

    delayed_go_ready = TimerAction(
        period=6.0,
        actions=[go_ready_action],
    )

    # 2. PICO 节点，等准备姿势执行完之后再启动
    pico_node = Node(
        package="aw01_pico_servo",
        executable="pico_to_servo_node",
        name="pico_to_servo_node",
        output="screen",
        parameters=[{
            "udp_ip": "0.0.0.0",
            "udp_port": 5005,
            "servo_topic": "/servo_node/delta_twist_cmds",
            "frame_id": "eeflink",

            "publish_rate": 50.0,
            "max_linear_speed": 0.20,
            "linear_scale": 5.0,
            "deadzone": 0.001,
            "max_linear_accel": 4.0,
            "timeout_sec": 0.3,
            "trigger_threshold": 0.6,

            "dominant_axis_only": False,
            "map_x_from": "-dx",
            "map_y_from": "-dz",
            "map_z_from": "dy",
            "sign_x": 1.0,
            "sign_y": 1.0,
            "sign_z": 1.0,

            "enable_angular": True,
            "enable_angular_x": True,
            "enable_angular_y": True,
            "enable_angular_z": True,
            "dominant_angular_axis_only": False,
            "map_ax_from": "ry",
            "map_ay_from": "rx",
            "map_az_from": "rz",
            "sign_ax": 1.0,
            "sign_ay": 1.0,
            "sign_az": 1.0,
            "angular_scale": 3.0,
            "max_angular_speed": 1.2,
            "angular_deadzone": 0.01,
            "max_angular_accel": 30.0,

            "home_action_name": "/at75_left_arm_group_controller/follow_joint_trajectory",
            "pause_servo_service": "/servo_node/pause_servo",
            "unpause_servo_service": "/servo_node/unpause_servo",
            "home_joint_names": [
                "Joint_1",
                "Joint_2",
                "Joint_3",
                "Joint_4",
                "Joint_5",
                "Joint_6",
                "Joint_7",
            ],
            "home_positions": [
                0.0,
                0.0,
                0.0,
                1.5,
                0.0,
                0.1,
                0.0,
            ],
            "home_duration_sec": 3.0,
            "home_cooldown_sec": 1.0,
        }],
    )

    # 3. Servo 启动后，再 start / unpause / 开六维
    start_servo = TimerAction(
        period=3.0,
        actions=[ExecuteProcess(
            cmd=[
                "ros2",
                "service",
                "call",
                "/servo_node/start_servo",
                "std_srvs/srv/Trigger",
                "{}",
            ],
            output="screen",
        )],
    )

    unpause_servo = TimerAction(
        period=4.0,
        actions=[ExecuteProcess(
            cmd=[
                "ros2",
                "service",
                "call",
                "/servo_node/unpause_servo",
                "std_srvs/srv/Trigger",
                "{}",
            ],
            output="screen",
        )],
    )

    enable_6d = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=[
                "ros2",
                "service",
                "call",
                "/servo_node/change_control_dimensions",
                "moveit_msgs/srv/ChangeControlDimensions",
                "{control_x_translation: true, control_y_translation: true, control_z_translation: true, control_x_rotation: true, control_y_rotation: true, control_z_rotation: true}",
            ],
            output="screen",
        )],
    )

    # 4. 当 go_ready_action 执行结束后，再启动 Servo 和 PICO
    start_servo_after_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=go_ready_action,
            on_exit=[
                servo_launch,
                pico_node,
                start_servo,
                unpause_servo,
                enable_6d,
            ],
        )
    )

    return LaunchDescription([
        demo_launch,
        delayed_go_ready,
        start_servo_after_ready,
    ])
