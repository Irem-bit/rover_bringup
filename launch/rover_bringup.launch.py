import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_bringup')
    dashboard_script = os.path.join(pkg_share, 'scripts', 'wheel_dashboard.py')

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
    )

    rover_drive_node = Node(
        package='rover_bringup',
        executable='rover_drive_node',
        name='rover_drive_node',
        output='screen',
    )

    wheel_dashboard_proc = ExecuteProcess(
        cmd=['python3', dashboard_script],
        output='screen',
    )

    return LaunchDescription([
        joy_node,
        rover_drive_node,
        wheel_dashboard_proc,
    ])