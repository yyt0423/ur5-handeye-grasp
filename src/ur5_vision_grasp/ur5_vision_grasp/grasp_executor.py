#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W8/W9：抓取执行器 —— MoveIt2 规划 + 笛卡尔直线 + 吸盘 + 规划场景 attach。

设计：
  - 关节空间大移动用 pymoveit2（OMPL 规划 → FollowJointTrajectory 执行）
  - 下压/抬升用 MoveIt 的 /compute_cartesian_path（保证直线），再经
    /execute_trajectory action 执行 —— 不依赖 pymoveit2 的笛卡尔接口（humble 版没有）
  - 吸盘 gazebo_ros_vacuum_gripper 的 /suction/on /suction/off 服务
  - 规划场景：物体 box 用 /apply_planning_scene 加进场景，吸附后 attach 到 tool0
    （这样放的时候碰撞模型跟着走 —— 标准做法，也是面试可讲的细节）

关键常量（与 workcell_parts.xacro 同步）：
  CUP_TIP = 0.025   tool0 → 吸盘尖端距离
  COMPRESS = 0.003  吸附时下压压缩量
  → 抓取时 tool0 z = 物体顶面 z - 0.022
"""
import time

import rclpy
from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject,
                             RobotState)
from moveit_msgs.srv import GetCartesianPath, ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool
from std_srvs.srv import Empty, Trigger

JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]
HOME_JOINTS = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

CUP_TIP = 0.025
COMPRESS = 0.003
HOVER_CLEAR = 0.10          # 悬停高度（物体顶面之上）
OBJECT_SIZE = 0.06
PLACE_ZONE = [1.0, -0.12]   # 放置点（xy），z 按桌面
TABLE_TOP = 0.76


class GraspExecutor(Node):

    def __init__(self):
        super().__init__("grasp_executor")
        self.declare_parameter("vacuum_ns", "/suction")

        # ---- pymoveit2（若报参数名不对，对照 src/pymoveit2 源码签名） ----
        from pymoveit2 import MoveIt2
        self.arm = MoveIt2(
            node=self,
            joint_names=JOINTS,
            base_link_name="base_link",
            end_effector_name="tool0",
            group_name="ur_manipulator",
            follow_joint_trajectory_action_name="joint_trajectory_controller/follow_joint_trajectory",
        )
        self.arm.max_velocity = 0.5
        self.arm.max_acceleration = 1.0

        # ---- MoveIt 服务/动作 ----
        self.cli_cartesian = self.create_client(GetCartesianPath, "compute_cartesian_path")
        self.cli_scene = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.action_exec = ActionClient(self, ExecuteTrajectory, "execute_trajectory")

        # ---- 吸盘 ----
        ns = self.get_parameter("vacuum_ns").get_parameter_value().string_value
        self.cli_vac_on = self.create_client(Empty, f"{ns}/on")
        self.cli_vac_off = self.create_client(Empty, f"{ns}/off")
        self.pub_suction = self.create_publisher(Bool, "suction_state", 5)

        self.get_logger().info("GraspExecutor 就绪")

    # ============ 基础动作 ============
    def move_to_pose_quat(self, pos, quat, blocking=True):
        """关节空间移动到（基坐标系）位姿。pos=[x,y,z] quat=[x,y,z,w]"""
        try:
            self.arm.move_to_pose(position=list(pos), quat_xyzw=list(quat))
            return self.arm.wait_until_executed()
        except TypeError:
            # 老版本 pymoveit2 的回退写法
            try:
                return self.arm.move_to_pose(position=list(pos), quat=list(quat), blocking=blocking)
            except TypeError as e:
                self.get_logger().error(f"move_to_pose 参数不匹配: {e}；"
                                        "对照 src/pymoveit2/pymoveit2/moveit2.py 签名修改。")
                return False


    def goto_home(self):
        self.get_logger().info("回 home ...")
        try:
            self.arm.move_to_configuration(joint_positions=HOME_JOINTS)
            return self.arm.wait_until_executed()
        except TypeError:
            # 老版本 pymoveit2 的回退写法
            return self.arm.move_to_configuration(HOME_JOINTS, blocking=True)


    def _wait_service(self, cli, sec=5.0):
        if not cli.wait_for_service(timeout_sec=sec):
            raise RuntimeError(f"服务不可用: {cli.srv_name}")

    def cartesian_move(self, target_pos, target_quat):
        """从当前状态直线移动到目标位姿（tool0），经 compute_cartesian_path + execute_trajectory。"""
        self._wait_service(self.cli_cartesian)
        req = GetCartesianPath.Request()
        req.header.frame_id = "base_link"
        req.start_state = RobotState()
        req.start_state.is_diff = True
        req.group_name = "ur_manipulator"
        req.link_name = "tool0"
        wp = Pose()
        wp.position = Point(x=float(target_pos[0]), y=float(target_pos[1]), z=float(target_pos[2]))
        wp.orientation = Quaternion(x=float(target_quat[0]), y=float(target_quat[1]),
                                    z=float(target_quat[2]), w=float(target_quat[3]))
        req.waypoints = [wp]
        req.max_step = 0.01
        req.jump_threshold = 0.0        # 0 = 关闭跳变检测
        req.avoid_collisions = True

        fut = self.cli_cartesian.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        if fut.result() is None:
            raise RuntimeError("compute_cartesian_path 超时")
        sol = fut.result().solution
        fraction = fut.result().fraction
        if fraction < 0.9:
            raise RuntimeError(f"笛卡尔路径完成率过低: {fraction:.2f}")

        if not self.action_exec.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("execute_trajectory action 不可用")
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = sol
        gh = self.action_exec.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, gh, timeout_sec=10.0)
        if gh.result() is None or not gh.result().accepted:
            raise RuntimeError("execute_trajectory 目标被拒绝")
        res_fut = gh.result().get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=60.0)
        if res_fut.result() is None:
            raise RuntimeError("execute_trajectory 执行超时")
        ec = res_fut.result().result.error_code
        if ec.val != 1:   # moveit_msgs/MoveItErrorCodes SUCCESS=1
            raise RuntimeError(f"笛卡尔执行失败 error_code={ec.val}")

    # ============ 吸盘 ============
    def set_vacuum(self, on: bool):
        cli = self.cli_vac_on if on else self.cli_vac_off
        self._wait_service(cli)
        fut = cli.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        self.pub_suction.publish(Bool(data=bool(on)))
        self.get_logger().info(f"吸盘 {'ON' if on else 'OFF'}")
        time.sleep(0.5 if on else 0.3)

    # ============ 规划场景 ============
    def _apply_scene(self, scene):
        self._wait_service(self.cli_scene)
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self.cli_scene.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if fut.result() is None or not fut.result().success:
            raise RuntimeError("apply_planning_scene 失败")

    def add_object(self, obj_id: str, pos, quat=(0.0, 0.0, 0.0, 1.0)):
        """把物体 box 加进规划场景（世界系）。"""
        co = CollisionObject()
        co.id = obj_id
        co.header.frame_id = "base_link"
        co.operation = CollisionObject.ADD
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [OBJECT_SIZE, OBJECT_SIZE, OBJECT_SIZE]
        co.primitives = [prim]
        pose = Pose()
        pose.position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
        pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
        co.primitive_poses = [pose]
        scene = self._get_scene()
        scene.world.collision_objects = [co]
        scene.is_diff = True
        self._apply_scene(scene)
        self.get_logger().info(f"规划场景加入物体 {obj_id}")

    def attach_object(self, obj_id: str):
        aco = AttachedCollisionObject()
        aco.link_name = "tool0"
        aco.object.id = obj_id
        aco.object.header.frame_id = "tool0"
        aco.object.operation = CollisionObject.ADD
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [OBJECT_SIZE, OBJECT_SIZE, OBJECT_SIZE]
        aco.object.primitives = [prim]
        pose = Pose()
        pose.orientation.w = 1.0
        aco.object.primitive_poses = [pose]
        scene = self._get_scene()
        scene.robot_state = RobotState()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        scene.is_diff = True
        self._apply_scene(scene)
        self.get_logger().info(f"物体 {obj_id} attach 到 tool0")

    def detach_and_remove_object(self, obj_id: str):
        aco = AttachedCollisionObject()
        aco.link_name = "tool0"
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.REMOVE
        scene = self._get_scene()
        scene.robot_state = RobotState()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        scene.is_diff = True
        self._apply_scene(scene)

        co = CollisionObject()
        co.id = obj_id
        co.header.frame_id = "base_link"
        co.operation = CollisionObject.REMOVE
        scene2 = self._get_scene()
        scene2.world.collision_objects = [co]
        scene2.is_diff = True
        self._apply_scene(scene2)
        self.get_logger().info(f"物体 {obj_id} detach + 移除")

    def _get_scene(self):
        from moveit_msgs.msg import PlanningScene
        return PlanningScene()

    # ============ pick / place ============
    def grasp_pose_from_top(self, top_pos):
        """物体顶面位置 → tool0 目标位姿（tool 朝下，含下压偏移）。"""
        return [top_pos[0], top_pos[1], top_pos[2] - (CUP_TIP - COMPRESS)], [1.0, 0.0, 0.0, 0.0]

    def hover_pose(self, top_pos):
        return [top_pos[0], top_pos[1], top_pos[2] + HOVER_CLEAR], [1.0, 0.0, 0.0, 0.0]

    def pick(self, top_pos, obj_id="object_1"):
        """pick 状态机：悬停 → 直线下压 → 吸附 → attach → 直线抬升。"""
        try:
            hover_p, hover_q = self.hover_pose(top_pos)
            grasp_p, grasp_q = self.grasp_pose_from_top(top_pos)
            self.get_logger().info("pick: 移动到悬停点 ...")
            if self.move_to_pose_quat(hover_p, hover_q) is False:
                raise RuntimeError("规划到悬停点失败")
            self.get_logger().info("pick: 直线下压 ...")
            self.cartesian_move(grasp_p, grasp_q)
            self.set_vacuum(True)
            self.attach_object(obj_id)
            self.get_logger().info("pick: 直线抬升 ...")
            self.cartesian_move(hover_p, hover_q)
            return True
        except RuntimeError as e:
            self.get_logger().error(f"pick 失败: {e}")
            self.set_vacuum(False)
            return False

    def place(self, place_xy, top_z=None, obj_id="object_1"):
        """place：对称序列。top_z 给 None 时按桌面 + 物体高度。"""
        if top_z is None:
            top_z = TABLE_TOP + OBJECT_SIZE
        try:
            target_top = [place_xy[0], place_xy[1], top_z]
            hover_p, hover_q = self.hover_pose(target_top)
            grasp_p, grasp_q = self.grasp_pose_from_top(target_top)
            self.get_logger().info("place: 移动到放置悬停点 ...")
            if self.move_to_pose_quat(hover_p, hover_q) is False:
                raise RuntimeError("规划到放置悬停点失败")
            self.cartesian_move(grasp_p, grasp_q)
            self.set_vacuum(False)
            self.detach_and_remove_object(obj_id)
            self.cartesian_move(hover_p, hover_q)
            return True
        except RuntimeError as e:
            self.get_logger().error(f"place 失败: {e}")
            return False
