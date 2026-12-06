#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W5：ChArUco 静态检测验证（不碰机械臂）。

两种用法：
  1) 在线：bringup 启动后
     ros2 run ur5_vision_grasp test_detect_charuco
     打印 board→camera 位姿 + 重投影误差，发布 /charuco/debug_image（rqt_image_view 查看）
  2) 离线单图：
     ros2 run ur5_vision_grasp test_detect_charuco --ros-args -p image:=/path/to/xxx.png

验收：任意角度截图角点检出率 100%，重投影误差 < 1 px。
"""
import argparse
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from .charuco_utils import camera_info_to_K_D, detect_charuco


class CharucoTestNode(Node):

    def __init__(self, image_path: str = ""):
        super().__init__("test_detect_charuco")
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.count = 0
        self.image_path = image_path

        self.pub_debug = self.create_publisher(Image, "charuco/debug_image", 5)

        if image_path:
            self._run_offline(image_path)
            return

        self.create_subscription(CameraInfo, "camera/camera_info", self._info_cb, 10)
        self.create_subscription(Image, "camera/image_raw", self._img_cb, 10)
        self.get_logger().info("等待 /camera/camera_info 与 /camera/image_raw ...")

    def _info_cb(self, msg: CameraInfo):
        self.K, self.D = camera_info_to_K_D(msg)
        self.get_logger().info(f"camera_info 就绪: fx={self.K[0,0]:.1f} fy={self.K[1,1]:.1f}")

    def _process(self, bgr):
        if self.K is None:
            self.get_logger().warn("尚未收到 camera_info", throttle_duration_sec=5.0)
            return
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        res = detect_charuco(gray, self.K, self.D)
        if res is None:
            self.get_logger().warn("未检出 ChArUco（角点数不足）")
        else:
            self.count += 1
            t = res["tvec"].flatten()
            self.get_logger().info(
                f"[{self.count}] n={res['n']} reproj={res['reproj']:.3f}px  "
                f"t(cam->board)=[{t[0]:.3f} {t[1]:.3f} {t[2]:.3f}] m"
            )
            cv2.drawFrameAxes(bgr, self.K, self.D, res["rvec"], res["tvec"], 0.05)
        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(bgr, "bgr8"))

    def _img_cb(self, msg: Image):
        bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self._process(bgr)

    def _run_offline(self, path):
        bgr = cv2.imread(path)
        if bgr is None:
            self.get_logger().error(f"读不到图片 {path}")
            sys.exit(1)
        # 离线模式用图中标定：这里仍建议在线先收到 camera_info；若没有，用 Gazebo 已知内参近似
        if self.K is None:
            h, w = bgr.shape[:2]
            fov = 0.873  # 与 workcell_parts.xacro 中 horizontal_fov 一致
            fx = w / (2.0 * np.tan(fov / 2.0))
            self.K = np.array([[fx, 0, w / 2.0],
                               [0, fx, h / 2.0],
                               [0, 0, 1.0]])
            self.D = np.zeros((5, 1))
            self.get_logger().info(f"未收到 camera_info，按 HFOV={fov} 近似: fx={fx:.1f}")
        self._process(bgr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default="", help="离线单图模式")
    args, unknown = ap.parse_known_args()

    rclpy.init()
    node = CharucoTestNode(image_path=args.image)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
