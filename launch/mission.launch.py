"""Запуск усієї системи однією командою: Gazebo (maze) + ArduPilot SITL + Cartographer + вузли місії."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, arguments=None):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=(arguments or {}).items())


def slam_nodes():
    """Стандартний Cartographer з ardupilot_cartographer, але скан береться відфільтрований
    (/scan_filtered): без променів, що при нахилі дрона влучили в підлогу."""
    carto = get_package_share_directory("ardupilot_cartographer")
    rviz_config = os.path.join(get_package_share_directory("drone_nav"), "config", "kursova.rviz")
    sim_time = {"use_sim_time": True}
    return [
        Node(package="cartographer_ros", executable="cartographer_node", output="screen",
             parameters=[sim_time],
             arguments=["-configuration_directory", os.path.join(carto, "config"),
                        "-configuration_basename", "cartographer.lua"],
             remappings=[("/imu", "/imu"), ("/odom", "/odometry"), ("scan", "/scan_filtered")]),
        Node(package="cartographer_ros", executable="cartographer_occupancy_grid_node",
             parameters=[sim_time, {"resolution": 0.05}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_config], parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    params = os.path.join(get_package_share_directory("drone_nav"), "config", "params.yaml")
    overrides = {name: LaunchConfiguration(name) for name in
                 ("max_speed", "seed", "static_obstacles", "dynamic_obstacles", "results_csv")}

    def node(executable):
        return Node(package="drone_nav", executable=executable, output="screen",
                    parameters=[params, overrides], remappings=[("/scan", "/scan_filtered")])

    return LaunchDescription([
        DeclareLaunchArgument("max_speed", default_value="0.8"),
        DeclareLaunchArgument("seed", default_value="-1"),
        DeclareLaunchArgument("static_obstacles", default_value="2"),
        DeclareLaunchArgument("dynamic_obstacles", default_value="1"),
        DeclareLaunchArgument("results_csv", default_value="~/kursova_results/results.csv"),
        DeclareLaunchArgument("rviz", default_value="true"),
        include("ardupilot_gz_bringup", "iris_maze.launch.py", {"lidar_dim": "2", "rviz": "false"}),
        *slam_nodes(),
        Node(package="drone_nav", executable="scan_filter", output="screen", parameters=[params]),
        node("planner_node"),
        node("obstacle_spawner"),
        # Місія стартує, коли симулятор і SITL уже піднялися; далі вона сама чекає сервісів.
        TimerAction(period=10.0, actions=[node("mission_node")]),
    ])
