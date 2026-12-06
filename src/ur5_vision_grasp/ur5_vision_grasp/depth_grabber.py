#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W11：场景快照（深度+RGB+内参+手眼+GT+PnP初值 一次性落盘）。
离线点云脚本（Open3D）从这些文件读数据 → 与 ROS 环境解耦（避免 open3d 依赖冲突）。

服务：/grab_scene (Trigger)
输出：~/ur5-vision-grasp/data/scenes/scene_XXX/
  rgb.png, depth.npy(float32, 米), meta.yaml(K, D, T_base_camera, gt, pnp)

用法：
  ros2 run ur5_vision_grasp depth_grabber
  # 触发一张：
  ros2 service call /grab_scene std_srvs/srv/Trigger {}
"""
import json
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from .charuco_utils import (camera_info_to_K_D, detect_object_marker,
                            rvec_tvec_to_T)


def save_yaml(path, data):
    import yaml
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True)


class DepthGrabber(Node):

    def __init__(self):
        super().__init__("depth_grabber")
        self.declare_parameter("hand_eye_yaml",
                               os.path.expanduser("~/ur5-vision-grasp/docs/hand_eye_result.yaml"))
        self.declare_parameter("out_dir",
                               os.path.expanduser("~/ur5-vision-grasp/data/scenes"))
        self.declare_parameter("object_name", "object_1")

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.rgb = None
        self.depth = None
        self._pending = False
        self._scene_idx = self._count()

        import yaml
        path = os.path.expanduser(
            self.get_parameter("hand_eye_yaml").get_parameter_value().string_value)
        self.T_base_cam = None
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                self.T_base_cam = np.array(yaml.safe_load(f)["base_to_camera"])

        from .gazebo_utils import GazeboClient
        self.gz = GazeboClient(self)
        self.object_name = self.get_parameter("object_name").value

        self.create_subscription(CameraInfo, "camera/camera_info", self._info_cb, 10)
        self.create_subscription(Image, "camera/image_raw", self._rgb_cb, 10)
        self.create_subscription(Image, "camera/depth/image_raw", self._depth_cb, 10)
        self.create_service(Trigger, "grab_scene", lambda q, r: self._flag(r))

    def _count(self):
        out = os.path.expanduser(self.get_parameter("out_dir").value)
        return len([d for d in os.listdir(out) if d.startswith("scene_")]) if os.path.isdir(out) else 0

    def _info_cb(self, m):
        self.K, self.D = camera_info_to_K_D(m)

    def _rgb_cb(self, m):
        self.rgb = self.bridge.imgmsg_to_cv2(m, "bgr8")

    def _depth_cb(self, m):
        try:
            self.depth = self.bridge.imgmsg_to_cv2(m, "32FC1")
        except Exception:
            pass

    def _flag(self, resp):
        self._pending = True
        resp.success = True
        resp.message = "queued"
        return resp

    def grab(self):
        i = self._scene_idx
        self._scene_idx += 1
        d = os.path.expanduser(
            os.path.join(self.get_parameter("out_dir").value, f"scene_{i:03d}"))
        os.makedirs(d, exist_ok=True)
        cv2.imwrite(os.path.join(d, "rgb.png"), self.rgb)
        np.save(os.path.join(d, "depth.npy"), np.nan_to_num(self.depth).astype(np.float32))

        gt = None
        try:
            gt = self.gz.get_model_pose(self.object_name)
        except RuntimeError as e:
            self.get_logger().warn(f"GT 获取失败: {e}")

        pnp = None
        if self.T_base_cam is not None and self.rgb is not None:
            gray = cv2.cvtColor(self.rgb, cv2.COLOR_BGR2GRAY)
            res = detect_object_marker(gray, self.K, self.D, marker_id=1)
            if res is not None:
                T = self.T_base_cam @ rvec_tvec_to_T(res["rvec"], res["tvec"])
                pnp = dict(position=T[:3, 3].tolist(), reproj=res["reproj"])

        save_yaml(os.path.join(d, "meta.yaml"), dict(
            width=int(self.depth.shape[1]), height=int(self.depth.shape[0]),
            K=self.K.tolist(), D=self.D.flatten().tolist(),
            camera_frame="camera_optical_frame",
            T_base_camera=(self.T_base_cam.tolist() if self.T_base_cam is not None else None),
            gt=gt, pnp_init=pnp, note="depth.npy 单位为米，无效值 0"))
        self.get_logger().info(f"快照已存 {d}（GT={'有' if gt else '无'}, PnP={'有' if pnp else '无'}）")


def main():
    rclpy.init()
    node = DepthGrabber()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if node._pending:
                node._pending = False
                if node.K is None or node.rgb is None or node.depth is None:
                    node.get_logger().warn("数据没齐（K/RGB/depth），稍后再试")
                    continue
                node.grab()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
