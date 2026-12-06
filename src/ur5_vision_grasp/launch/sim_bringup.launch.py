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
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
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

    workcell_share = get_package_share_directory("ur5_vision_workcell")
    grasp_share = get_package_share_directory("ur5_vision_grasp")
    ur_share = get_package_share_directory("ur_description")

    # ---- xacro 参数（对齐 humble 分支 ur.urdf.xacro 的 arg 名）----
    # 传的是"超集"：某版本里没有的参数会被忽略；若 xacro 报 unknown arg，
    # 打开 src/Universal_Robots_ROS2_Driver/ur_description/urdf/ur.urdf.xacro
    # 对照下面字典的键名（见操作手册 附录A）。
    mappings = {
        "name": "ur5",
        "tf_prefix": "",
        "parent": "robot_mount_link",           # 把 UR5 base_link 装到安装板上
        "ur_type": "ur5",
        "joint_limits_parameters_file": os.path.join(ur_share, "config", "ur5", "joint_limits.yaml"),
        "kinematics_parameters_file": os.path.join(ur_share, "config", "ur5", "default_kinematics.yaml"),
        "physical_parameters_file": os.path.join(ur_share, "config", "physical_parameters.yaml"),
        "visual_parameters_file": os.path.join(ur_share, "config", "visual_parameters.yaml"),
        "safety_limits": "false",
        "safety_position_margin": "0.15",
        "safety_k_position": "20",
        "safety_k_velocity": "40",
        "safety_controller": "false",
        "use_sim": "true",
        "use_fake_hardware": "false",
        "fake_sensor_commands": "false",
        "sim_gazebo": "true",
        "sim_ignition": "false",
        "generate_initial_positions_file": "false",
        "initial_positions_file": os.path.join(grasp_share, "config", "initial_positions.yaml"),
    }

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
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(rviz),
        output="screen",
    )

    return LaunchDescription([
        gzserver,
        gzclient,
        robot_state_publisher,
        TimerAction(period=4.0, actions=[spawn_entity]),
        spawner("joint_state_broadcaster", 6.0),
        spawner("joint_trajectory_controller", 7.0),
        spawner("joint_group_position_controller", 7.0),
        TimerAction(period=9.0, actions=[move_group]),
        TimerAction(period=12.0, actions=[rviz_node]),
    ])
