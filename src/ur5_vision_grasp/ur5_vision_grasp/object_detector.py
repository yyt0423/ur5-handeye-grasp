#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W8：物体检测节点。
ArUco(顶面) → PnP → 手眼变换 → 基坐标系物体位姿；MarkerArray 发 RViz；
service /detect_objects 返回 JSON（供 run_trials 调用）。

物体顶面 marker 中心 = 物体顶面中心（贴图居中），因此：
  grasp 目标（tool0）位置 = marker 位置 + 沿 -z 下压偏移；姿态固定 tool 朝下。

启动（通常由 pipeline.launch.py 拉）：
  ros2 run ur5_vision_grasp object_detector --ros-args \
      -p hand_eye_yaml:=~/ur5-vision-grasp/docs/hand_eye_result.yaml
"""
import json
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .charuco_utils import (camera_info_to_K_D, detect_object_marker,
                            rvec_tvec_to_T)

# tool0 朝下（抓取姿态）四元数：Rx(180°) → tool z 轴 = -base z
GRASP_QUAT_DOWN = [1.0, 0.0, 0.0, 0.0]


class ObjectDetector(Node):

    def __init__(self):
        super().__init__("object_detector")
        self.declare_parameter("hand_eye_yaml",
                               os.path.expanduser("~/ur5-vision-grasp/docs/hand_eye_result.yaml"))
        self.declare_parameter("use_icp", False)   # W12：true 时对 PnP 结果做 ICP 精化

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.last_rgb = None
        self.last_depth = None
        self.T_base_cam = None     # base → camera_optical_frame

        path = os.path.expanduser(
            self.get_parameter("hand_eye_yaml").get_parameter_value().string_value)
        if os.path.exists(path):
            import yaml
            with open(path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
            self.T_base_cam = np.array(data["base_to_camera"])
            self.get_logger().info(f"手眼标定已加载: {path}")
        else:
            self.get_logger().warn(f"手眼标定文件不存在: {path}（先跑 W7）")

        self.create_subscription(CameraInfo, "camera/camera_info", self._info_cb, 10)
        self.create_subscription(Image, "camera/image_raw", self._img_cb, 10)
        self.create_subscription(Image, "camera/depth/image_raw", self._depth_cb, 5)
        self.pub_markers = self.create_publisher(MarkerArray, "detected_objects", 5)
        self.srv = self.create_service(Trigger, "detect_objects", self._detect_cb)

    def _info_cb(self, msg):
        self.K, self.D = camera_info_to_K_D(msg)

    def _img_cb(self, msg):
        self.last_rgb = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def _depth_cb(self, msg):
        try:
            self.last_depth = self.bridge.imgmsg_to_cv2(msg, "32FC1")
        except Exception:
            self.last_depth = None

    def _publish_markers(self, objects):
        arr = MarkerArray()
        m_delete = Marker()
        m_delete.action = Marker.DELETEALL
        arr.markers.append(m_delete)
        for obj in objects:
            m = Marker()
            m.header.frame_id = "base_link"
            m.ns = f"object_{obj['id']}"
            m.id = obj["id"]
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = obj["position"]
            m.pose.orientation.x = obj["quat"][0]
            m.pose.orientation.y = obj["quat"][1]
            m.pose.orientation.z = obj["quat"][2]
            m.pose.orientation.w = obj["quat"][3]
            m.scale.x = 0.06
            m.scale.y = 0.06
            m.scale.z = 0.06
            m.color.r = 0.2
            m.color.g = 0.8
            m.color.b = 0.3
            m.color.a = 0.7
            arr.markers.append(m)
        self.pub_markers.publish(arr)

    def _refine_with_icp(self, objects):
        """W12 抓取源切换：ArUco-PnP 初值 → ICP 精化（算法在 pointcloud_core.py）。
        ICP 模板原点 = 立方体中心；抓取需要"顶面中心" → 加回 CUBE/2。
        失败时自动沿用 PnP（混合管线的降级路径）。"""
        import numpy as np
        try:
            from .pointcloud_core import estimate_pose, CUBE
        except Exception as e:
            self.get_logger().error(f"ICP 精化不可用（open3d 没装？pip3 install open3d==0.18.0）: {e}")
            return objects
        refined = []
        for obj in objects:
            pnp_pos = obj["position"]
            try:
                res = estimate_pose(
                    np.nan_to_num(self.last_depth).astype(np.float32),
                    self.K, self.T_base_cam, pnp_pos, verbose=False)
                top = [res["position_center"][0],
                       res["position_center"][1],
                       res["position_center"][2] + CUBE / 2.0]
                delta = float(np.linalg.norm(
                    np.array(pnp_pos) - np.array(top)) * 1000.0)
                self.get_logger().info(
                    f"ICP 精化 id={obj['id']}: fitness={res['fitness']:.2f}，"
                    f"PnP→ICP 修正 {delta:.1f} mm")
                obj = dict(obj)
                obj["pnp_position"] = pnp_pos
                obj["position"] = top
                obj["icp_center"] = res["position_center"]
                obj["icp_fitness"] = res["fitness"]
            except RuntimeError as e:
                self.get_logger().warn(f"ICP 精化失败 id={obj['id']}: {e}（沿用 PnP）")
            refined.append(obj)
        return refined

    def _detect_cb(self, req, resp):
        if self.K is None or self.last_rgb is None:
            resp.success = False
            resp.message = json.dumps({"error": "no camera data"})
            return resp
        if self.T_base_cam is None:
            resp.success = False
            resp.message = json.dumps({"error": "hand_eye_yaml not loaded (run W7 first)"})
            return resp

        gray = cv2.cvtColor(self.last_rgb, cv2.COLOR_BGR2GRAY)
        objects = []
        for mid in (1, 2, 3):
            res = detect_object_marker(gray, self.K, self.D, marker_id=mid)
            if res is None or res["reproj"] > 2.0:
                continue
            T_cam_marker = rvec_tvec_to_T(res["rvec"], res["tvec"])
            T_base_marker = self.T_base_cam @ T_cam_marker
            pos = T_base_marker[:3, 3].tolist()
            # 物体顶面法向 = marker z 轴（朝上）；抓取姿态固定 tool 朝下
            objects.append(dict(id=int(res["id"]), position=pos,
                                quat=GRASP_QUAT_DOWN, reproj=res["reproj"]))

        use_icp = bool(self.get_parameter("use_icp").value)
        if use_icp and objects and self.last_depth is not None:
            objects = self._refine_with_icp(objects)

        self._publish_markers(objects)
        resp.success = len(objects) > 0
        resp.message = json.dumps({"objects": objects})
        self.get_logger().info(f"检测到 {len(objects)} 个物体")
        return resp


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
