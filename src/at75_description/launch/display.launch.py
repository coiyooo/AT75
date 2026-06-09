import os

from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_path = get_package_share_directory('at75_description')

    xacro_path = os.path.join(
        pkg_path,
        'urdf',
        'AT75_V1.urdf.xacro'
    )

    rviz_config_path = os.path.join(
        pkg_path,
        'rviz',
        'at75_display.rviz'
    )

    robot_description = {
        'robot_description': Command([
            'xacro ',
            xacro_path
        ])
    }

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen'
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen'
    )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path]
    )

    return LaunchDescription([
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz2_node,
    ])
