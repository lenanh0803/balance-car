"""Launch Gazebo Harmonic + robot_state_publisher + ROS-Gazebo bridge for TWSBR."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory("twsbr_description")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    urdf_path = os.path.join(desc_pkg, "urdf", "twsbr.urdf")
    world_path = os.path.join(desc_pkg, "worlds", "flat_lab.sdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_desc = f.read()

    init_pitch_arg = DeclareLaunchArgument("init_pitch", default_value="0.1745")  # 10 deg

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-r {world_path}"}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        output="screen",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "twsbr_mini_me6615",
            "-string", robot_desc,
            "-x", "0.0", "-y", "0.0", "-z", "0.034",
            "-P", LaunchConfiguration("init_pitch"),
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/twsbr/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/twsbr/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            "/model/twsbr_mini_me6615/joint/left_wheel_joint/cmd_force@std_msgs/msg/Float64]gz.msgs.Double",
            "/model/twsbr_mini_me6615/joint/right_wheel_joint/cmd_force@std_msgs/msg/Float64]gz.msgs.Double",
        ],
        output="screen",
    )

    return LaunchDescription([init_pitch_arg, gz_sim, rsp, spawn, bridge])
