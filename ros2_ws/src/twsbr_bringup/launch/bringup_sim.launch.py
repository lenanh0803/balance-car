"""Full ROS 2 + Gazebo Closed-Loop Simulation Bringup (ME6615 Topic 5)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory("twsbr_description")

    ctrl_arg = DeclareLaunchArgument(
        "controller_type",
        default_value="rl_shield",
        description="Controller mode: pid | lqr | mpc | rl_raw | rl_shield",
    )
    pitch_arg = DeclareLaunchArgument(
        "init_pitch",
        default_value="0.1745",
        description="Initial pitch tilt in radians (default 10 deg)",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_pkg, "launch", "gazebo.launch.py")),
        launch_arguments={"init_pitch": LaunchConfiguration("init_pitch")}.items(),
    )

    controller = Node(
        package="twsbr_bringup",
        executable="controller_node",
        name="twsbr_controller_node",
        parameters=[
            {
                "use_sim_time": True,
                "controller_type": LaunchConfiguration("controller_type"),
                "use_safety_shield": True,
            }
        ],
        output="screen",
    )

    return LaunchDescription([ctrl_arg, pitch_arg, gazebo, controller])
