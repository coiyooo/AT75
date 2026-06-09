import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder(
            "AT75_left_arm",
            package_name="at75_moveit_config"
        )
        .to_moveit_configs()
    )

    servo_yaml = os.path.join(
        get_package_share_directory("at75_moveit_config"),
        "config",
        "servo.yaml"
    )

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            ParameterFile(servo_yaml, allow_substs=True),
        ],
    )

    return LaunchDescription([
        servo_node
    ])