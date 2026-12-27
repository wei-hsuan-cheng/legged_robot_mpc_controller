"""Run the local Mid-360 mapping and plane-segmentation pipeline."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    parameters = [LaunchConfiguration("config_file"),
                  {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]
    return LaunchDescription([
        DeclareLaunchArgument("config_file"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="legged_robot_mpc_controller", executable="lidar_display.py",
             name="lidar_display", parameters=parameters, output="screen",
             condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="legged_robot_mpc_controller", executable="elevation_mapping_node",
             name="elevation_mapping", parameters=parameters, output="screen"),
        Node(package="legged_robot_mpc_controller", executable="plane_segmentation_node",
             name="plane_segmentation", parameters=parameters, output="screen"),
    ])
