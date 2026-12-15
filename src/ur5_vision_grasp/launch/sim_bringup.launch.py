#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
一键启动：Gazebo(world) + UR5/workcell 一体描述 + 控制器 + move_group + RViz2。
默认 gzserver 无界面（6GB 内存友好），gzclient 用 gui:=true 单独开。

用法：
  ros2 launch ur5_vision_grasp sim_bringup.launch.py
  ros2 launch ur5_vision_grasp sim_bringup.launch.py gui:=true rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,RegisterEventHandler,TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
from moveit_configs_utils import MoveItConfigsBuilder

JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    declared_arguments = [
        DeclareLaunchArgument("gui", default_value="false",
                              description="启动 gzclient 图形界面"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="启动 RViz2"),
    ]
    workcell_share = get_package_share_directory("ur5_vision_workcell")
    grasp_share = get_package_share_directory("ur5_vision_grasp")

    mappings = {}



    xacro_path = os.path.join(workcell_share, "urdf", "ur5_workcell.urdf.xacro")
    robot_description = {
        "robot_description": xacro.process_file(xacro_path, mappings=mappings).toxml()
    }

    moveit_config = (
        MoveItConfigsBuilder("ur5_workcell", package_name="ur5_vision_grasp")
        # 注意：这里必须传"绝对路径"。Builder 默认把 file_path 拼到它自己包的 share 目录下，
        # 而 xacro 在 ur5_vision_workcell 包里，相对路径会解析错位。
        .robot_description(file_path=xacro_path, mappings=mappings)
        .robot_description_semantic(file_path="config/ur5.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    gazebo_share = get_package_share_directory("gazebo_ros")

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gzserver.launch.py")),
        launch_arguments={"world": os.path.join(workcell_share, "world", "workcell.world")}.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gzclient.launch.py")),
        launch_arguments={}.items(),
        condition=IfCondition(gui),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description, {"use_sim_time": True}],
        output="screen",
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-topic", "robot_description", "-entity", "ur5_workcell"],
        output="screen",
    )

    def spawner(name, delay=None):
        node = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
            output="screen",
        )
        return TimerAction(period=delay, actions=[node]) if delay else node

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(grasp_share, "rviz", "ur5.rviz")],
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
        condition=IfCondition(rviz),
        output="screen",
    )
    load_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[
                spawner("joint_state_broadcaster"),
                spawner("joint_trajectory_controller"),
            ],
        )
    )

    return LaunchDescription([
       *declared_arguments,
        gzserver,
        gzclient,
        robot_state_publisher,
        TimerAction(period=3.0, actions=[spawn_entity]),
        load_controllers,
        TimerAction(period=10.0, actions=[move_group]),
        TimerAction(period=13.0, actions=[rviz_node]),
    ])

    
