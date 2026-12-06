#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W6：标定数据采集。
UR5 走 N 个预设位姿（绕标定板 ±45° 多方位 + 2-3 个不同距离），每个位姿保存：
  calib_data/pose_XX/rgb.png       相机 RGB
  calib_data/pose_XX/depth_mm.png  深度（uint16 毫米，0=无效；W11 点云要用）
  calib_data/pose_XX/tf.yaml       T_base_tool0（= gripper2base）
  calib_data/pose_XX/pnp.yaml      PnP 解 target2cam（rvec/tvec/重投影/角点数）
  calib_data/meta.yaml             相机内参 K/D

用法：
  # 先 source install/setup.bash，然后：
  ros2 run ur5_vision_grasp calibration_collector --ros-args \
      -p out_dir:=~/ur5-vision-grasp/calib_data

注意：
  - 姿态多样性是标定质量的命门。检出失败/重投影差的位姿直接剔除（多样性 > 数量）。
  - 不需要 T_tool0_board！AX=XB 标定只用 (gripper2base, target2cam) 对，
    板在法兰上的安装偏移会被标定吸收。
"""
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .charuco_utils import (camera_info_to_K_D, detect_charuco,
                            transform_stamped_to_T)
from .gazebo_utils import GazeboClient, make_pose

JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]

# ---- 场景常量（与 workcell_parts.xacro 一致；改场景要同步改） ----
CAM_POS_IN_BASE = np.array([0.60, 0.55, 0.42])   # 相机在 base_link 系下位置
BOARD_OFFSET = 0.1265                             # 板面沿法向距 tool0 的距离
OBJECT_MODEL_DIR = ""                             # 采标定时不需要物体
MAX_REACH = 0.75
MIN_BOARD_Z = 0.05


def gen_calib_poses(max_poses=20):
    """生成候选 tool0 位姿列表 [(position, quat_xyzw), ...]。
    板面法向指向相机 ±方位角 ±俯仰角，距离 0.45/0.55/0.65 m。"""
    from transforms3d.quaternions import mat2quat

    ref_dir = CAM_POS_IN_BASE / np.linalg.norm(CAM_POS_IN_BASE)  # 指向相机
    out = []

    def rot_z(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def rot_y(b):
        c, s = np.cos(b), np.sin(b)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    dists = [0.45, 0.55, 0.65]
    alphas = np.deg2rad([0, 25, -25, 45, -45])
    betas = np.deg2rad([0, 25, -25])
    rolls = [0.0, np.deg2rad(30), np.deg2rad(-30)]

    idx = 0
    for dist in dists:
        for a in alphas:
            for b in betas:
                dir_v = rot_z(a) @ rot_y(b) @ ref_dir
                dir_v = dir_v / np.linalg.norm(dir_v)
                board_center = CAM_POS_IN_BASE - dir_v * dist
                tool_pos = board_center - dir_v * BOARD_OFFSET

                if np.linalg.norm(tool_pos) > MAX_REACH:
                    continue
                if board_center[2] < MIN_BOARD_Z or tool_pos[2] < 0.02:
                    continue
                if dist < 0.35:
                    continue

                # 姿态：tool0 的 -z = 板面法向 = 指向相机方向；再绕法向加 roll 变化
                z_ax = -dir_v
                x_ax = np.cross([0.0, 0.0, 1.0], z_ax)
                if np.linalg.norm(x_ax) < 1e-6:
                    x_ax = np.array([1.0, 0.0, 0.0])
                x_ax /= np.linalg.norm(x_ax)
                y_ax = np.cross(z_ax, x_ax)
                roll = rolls[idx % len(rolls)]
                c, s = np.cos(roll), np.sin(roll)
                x_ax2 = c * x_ax + s * y_ax
                y_ax2 = -s * x_ax + c * y_ax
                R = np.column_stack([x_ax2, y_ax2, z_ax])
                q = mat2quat(R)  # (w,x,y,z)
                out.append((tool_pos.tolist(), [q[1], q[2], q[3], q[0]]))
                idx += 1
                if len(out) >= max_poses:
                    return out
    return out


class CalibrationCollector(Node):

    def __init__(self):
        super().__init__("calibration_collector")
        self.declare_parameter("out_dir", os.path.expanduser("~/ur5-vision-grasp/calib_data"))

        self.out_dir = os.path.expanduser(
            self.get_parameter("out_dir").get_parameter_value().string_value)
        os.makedirs(self.out_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.last_rgb = None
        self.last_depth = None

        self.create_subscription(CameraInfo, "camera/camera_info", self._info_cb, 10)
        self.create_subscription(Image, "camera/image_raw", self._rgb_cb, 10)
        self.create_subscription(Image, "camera/depth/image_raw", self._depth_cb, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # pymoveit2（若此处报 TypeError/参数名不对，打开
        # src/pymoveit2/pymoveit2/moveit2.py 看 __init__/move_to_pose 的签名再对齐）
        from pymoveit2 import MoveIt2
        self.arm = MoveIt2(
            node=self,
            joint_names=JOINTS,
            base_link_name="base_link",
            end_effector_name="tool0",
            group_name="ur_manipulator",
            follow_joint_trajectory_action_name="joint_trajectory_controller/follow_joint_trajectory",
        )
        self.arm.max_velocity = 0.3
        self.arm.max_acceleration = 0.5

    # ---------------- 回调 ----------------
    def _info_cb(self, msg):
        self.K, self.D = camera_info_to_K_D(msg)

    def _rgb_cb(self, msg):
        self.last_rgb = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def _depth_cb(self, msg):
        try:
            self.last_depth = self.bridge.imgmsg_to_cv2(msg, "32FC1")
        except Exception:
            pass

    def _spin(self, sec):
        """不阻塞地边等边处理回调。"""
        import time
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _get_T_base_tool0(self):
        try:
            st = self.tf_buffer.lookup_transform("base_link", "tool0", Time(), timeout=Time(seconds=0.5))
            return transform_stamped_to_T(st)
        except Exception as e:
            self.get_logger().error(f"TF base_link->tool0 失败: {e}")
            return None

    # ---------------- 主流程 ----------------
    def run(self):
        self._spin(3.0)
        if self.K is None:
            self.get_logger().error("没收到 camera_info，先启动 sim_bringup。退出。")
            return

        poses = gen_calib_poses()
        self.get_logger().info(f"候选位姿 {len(poses)} 个，开始采集 ...")

        meta = dict(K=self.K.tolist(), D=self.D.flatten().tolist(),
                    camera_frame="camera_optical_frame",
                    note="T_base_camera 由 hand_eye_calibrator.py 产出")

        n_ok = 0
        for i, (pos, quat) in enumerate(poses):
            self.get_logger().info(f"[{i+1}/{len(poses)}] 目标 tool0 pos={np.round(pos,3).tolist()}")
            try:
                self.arm.move_to_pose(position=pos, quat_xyzw=quat)
                ok = self.arm.wait_until_executed()
            except TypeError:
                # 老版本 pymoveit2 的回退写法
                try:
                    ok = self.arm.move_to_pose(position=pos, quat=quat, blocking=True)
                except TypeError as e:
                    self.get_logger().error(
                        f"move_to_pose 参数不匹配（pymoveit2 版本差异）：{e}；"
                        "请对照 src/pymoveit2 源码签名修改调用参数。")
                    return
            if ok is False:
                self.get_logger().warn("  规划/执行失败，跳过该位姿")
                continue

            self._spin(1.2)  # 稳定 + 让相机出图

            T = self._get_T_base_tool0()
            rgb = self.last_rgb
            depth = self.last_depth
            if T is None or rgb is None:
                self.get_logger().warn("  缺 TF 或 RGB，跳过")
                continue

            gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
            res = detect_charuco(gray, self.K, self.D)
            if res is None or res["reproj"] > 1.5 or res["n"] < 8:
                self.get_logger().warn(
                    f"  检测失败/质量差（reproj={getattr(res, 'reproj', None)}），剔除")
                continue

            d = os.path.join(self.out_dir, f"pose_{n_ok:02d}")
            os.makedirs(d, exist_ok=True)
            cv2.imwrite(os.path.join(d, "rgb.png"), rgb)
            if depth is not None:
                depth_mm = np.clip(np.nan_to_num(depth) * 1000.0, 0, 65535).astype(np.uint16)
                cv2.imwrite(os.path.join(d, "depth_mm.png"), depth_mm)

            _save_yaml(os.path.join(d, "tf.yaml"),
                       dict(T_base_tool0=T.tolist(),
                            note="gripper2base：tool0 在 base 系下的位姿"))
            _save_yaml(os.path.join(d, "pnp.yaml"),
                       dict(rvec=res["rvec"].flatten().tolist(),
                            tvec=res["tvec"].flatten().tolist(),
                            reproj=res["reproj"], n_corners=int(res["n"]),
                            note="target2cam（camera_optical_frame）"))

            n_ok += 1
            self.get_logger().info(f"  已存 pose_{n_ok-1:02d}  (reproj={res['reproj']:.3f}px)")

        _save_yaml(os.path.join(self.out_dir, "meta.yaml"), meta)
        self.get_logger().info(f"完成：有效标定数据 {n_ok} 组 → {self.out_dir}")
        if n_ok < 15:
            self.get_logger().warn("少于 15 组！增加位姿多样性后重跑（直接重跑即可覆盖）。")


def _save_yaml(path, data):
    import yaml
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True)


def main():
    rclpy.init()
    node = CalibrationCollector()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
