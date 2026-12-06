#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
端到端管线一键启动：bringup + 检测节点 + 评测节点 + episode 录制器。
（W10 起日常用这个）

用法：
  ros2 launch ur5_vision_grasp pipeline.launch.py trials:=10 randomize:=false
  ros2 launch ur5_vision_grasp pipeline.launch.py trials:=20 randomize:=true record:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    trials = LaunchConfiguration("trials")
    randomize = LaunchConfiguration("randomize")
    record = LaunchConfiguration("record")
    use_icp = LaunchConfiguration("use_icp")

    grasp_share = get_package_share_directory("ur5_vision_grasp")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(grasp_share, "launch", "sim_bringup.launch.py")),
    )

    home = os.path.expanduser("~")
    hand_eye_yaml = os.path.join(home, "ur5-vision-grasp", "docs", "hand_eye_result.yaml")

    detector = Node(
        package="ur5_vision_grasp",
        executable="object_detector",
        parameters=[
            {"hand_eye_yaml": hand_eye_yaml,
             "use_icp": use_icp,
             "use_sim_time": True},
        ],
        output="screen",
    )

    trials_node = Node(
        package="ur5_vision_grasp",
        executable="run_trials",
        parameters=[
            {"trials": trials,
             "randomize": randomize,
             "record": record,
             "hand_eye_yaml": hand_eye_yaml,
             "use_sim_time": True},
        ],
        output="screen",
    )

    recorder = Node(
        package="ur5_vision_grasp",
        executable="episode_recorder",
        parameters=[
            {"episode_dir": os.path.join(home, "ur5-vision-grasp", "data", "episodes"),
             "use_sim_time": True},
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("trials", default_value="10"),
        DeclareLaunchArgument("randomize", default_value="false"),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("use_icp", default_value="false"),
        bringup, detector, trials_node, recorder,
    ])
