# -*- coding: utf-8 -*-
"""Gazebo 服务封装：spawn / delete / set_entity_state / get_entity_state。

服务名可用参数覆盖（若 ros2 service list 显示服务挂在 /gazebo/ 下，
给节点加 -p gazebo_ns:=/gazebo 即可，无需改代码）。
"""
import os

from geometry_msgs.msg import Pose, Point, Quaternion
from gazebo_msgs.srv import (DeleteEntity, GetEntityState, SetEntityState,
                             SpawnEntity)
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile


def make_pose(x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
    p = Pose()
    p.position = Point(x=float(x), y=float(y), z=float(z))
    p.orientation = Quaternion(x=float(qx), y=float(qy), z=float(qz), w=float(qw))
    return p


class GazeboClient:
    """挂在一个 rclpy Node 上的 Gazebo 服务客户端集合。"""

    def __init__(self, node: Node, gazebo_ns: str = ""):
        self.node = node
        self.ns = gazebo_ns
        self.cli_spawn = node.create_client(SpawnEntity, f"{gazebo_ns}/spawn_entity")
        self.cli_delete = node.create_client(DeleteEntity, f"{gazebo_ns}/delete_entity")
        self.cli_set = node.create_client(SetEntityState, f"{gazebo_ns}/set_entity_state")
        self.cli_get = node.create_client(GetEntityState, f"{gazebo_ns}/get_entity_state")

    def _call(self, cli, req, timeout_sec=5.0):
        if not cli.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f"服务不可用: {cli.srv_name} （检查 gazebo_ns 参数）")
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout_sec)
        if fut.result() is None:
            raise RuntimeError(f"服务超时: {cli.srv_name}")
        return fut.result()

    def spawn_model_file(self, model_dir: str, name: str, pose) -> bool:
        """按 model 目录（含 model.sdf）spawn。需要 GAZEBO_MODEL_PATH 包含 models 根目录。"""
        sdf_path = os.path.join(model_dir, "model.sdf")
        with open(sdf_path, "r", encoding="utf-8") as f:
            xml = f.read()
        req = SpawnEntity.Request()
        req.name = name
        req.xml = xml
        req.initial_pose = pose
        req.reference_frame = "world"
        res = self._call(self.cli_spawn, req, timeout_sec=10.0)
        return bool(res.success)

    def delete_model(self, name: str) -> bool:
        req = DeleteEntity.Request()
        req.name = name
        res = self._call(self.cli_delete, req)
        return bool(res.success)

    def set_model_pose(self, name: str, pose) -> bool:
        req = SetEntityState.Request()
        req.state.name = name
        req.state.pose = pose
        req.state.reference_frame = "world"
        res = self._call(self.cli_set, req)
        return bool(res.success)

    def get_model_pose(self, name: str):
        req = GetEntityState.Request()
        req.name = name
        req.body_name = ""
        res = self._call(self.cli_get, req)
        if not res.success:
            return None
        p = res.state.pose
        return dict(position=[p.position.x, p.position.y, p.position.z],
                    quat=[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])


def random_object_pose(rng: np.random.Generator, center=(0.82, 0.0), half=(0.13, 0.10),
                       z=0.791, table_top=0.76):
    """在抓取作业区随机摆放（z 按落桌高度）。"""
    x = center[0] + rng.uniform(-half[0], half[0])
    y = center[1] + rng.uniform(-half[1], half[1])
    yaw = rng.uniform(-np.pi, np.pi)
    qz = np.sin(yaw / 2.0)
    qw = np.cos(yaw / 2.0)
    return make_pose(x, y, z, 0.0, 0.0, qz, qw)
