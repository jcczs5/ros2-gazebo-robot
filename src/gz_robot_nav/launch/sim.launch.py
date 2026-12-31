"""
Launch Gazebo with the obstacle course, the ROS <-> Gazebo bridge, and the
navigation node.

    ros2 launch gz_robot_nav sim.launch.py            # autonomous waypoint run
    ros2 launch gz_robot_nav sim.launch.py nav:=false # just the sim (drive it with teleop)
    ros2 launch gz_robot_nav sim.launch.py gui:=false # no Gazebo window (lighter; sensors still need a display or xvfb-run)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("gz_robot_nav")
    world = os.path.join(pkg, "worlds", "obstacle_course.sdf")

    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": f"-r {world}"}.items(),  # -r = start running immediately
        condition=IfCondition(LaunchConfiguration("gui")),
    )
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": f"-r -s {world}"}.items(),
        condition=UnlessCondition(LaunchConfiguration("gui")),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml"), "use_sim_time": True}],
        output="screen",
    )

    nav = Node(
        package="gz_robot_nav",
        executable="nav_node",
        parameters=[os.path.join(pkg, "config", "nav_params.yaml"), {"use_sim_time": True}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("nav")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("nav", default_value="true", description="start the navigation node"),
        DeclareLaunchArgument("gui", default_value="true", description="open the Gazebo window"),
        gazebo,
        gazebo_headless,
        bridge,
        nav,
    ])
