#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W10：episode 录制器（LeRobot 数据引擎）。
每条成功 episode 存到 data/episodes/ep_XXXX/：
  rgb.mp4        相机 RGB 视频（15fps, mp4v）
  states.npz     t_joints/joints(6)、t_tool/tool(7位姿)、t_suction/suction、t_gt/gt(7位姿)
  depth.npz      抽帧深度（uint16 毫米）+ 时间戳
  meta.json      fps、帧数、任务描述

服务：
  /recorder/start  Trigger  开始录制（清空缓冲）
  /recorder/save   Trigger  保存当前 episode 并继续录制

run_trials 开 record:=true 后每个 trial 结束自动 save（配合"只存成功 episode"策略，
可在 W14 按结果筛掉失败的）。
"""
import json
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.srv import GetEntityState
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .charuco_utils import transform_stamped_to_T
from .gazebo_utils import GazeboClient

DEPTH_STRIDE = 5          # 每 5 帧深度存 1 帧（省内存，够 LeRobot/点云用）
JOINT_MIN_DT = 0.02       # 关节状态 ≥50Hz 记录
FPS = 15.0


class EpisodeRecorder(Node):

    def __init__(self):
        super().__init__("episode_recorder")
        self.declare_parameter("episode_dir",
                               os.path.expanduser("~/ur5-vision-grasp/data/episodes"))
        self.declare_parameter("object_name", "object_1")
        self.declare_parameter("gazebo_ns", "")

        self.ep_dir = os.path.expanduser(
            self.get_parameter("episode_dir").get_parameter_value().string_value)
        os.makedirs(self.ep_dir, exist_ok=True)
        self.object_name = self.get_parameter("object_name").value
        self.gz = GazeboClient(self, self.get_parameter("gazebo_ns").value)

        self.bridge = CvBridge()
        self.episode_id = self._next_episode_id()

        self.recording = False
        self.video_writer = None
        self.t_joints, self.joints = [], []
        self.t_tool, self.tool = [], []
        self.t_suction, self.suction = [], []
        self.t_gt, self.gt = [], []
        self.depth_frames, self.t_depth = [], []
        self._depth_count = 0
        self._last_joint_t = 0.0
        self._t0 = None

        self.create_subscription(Image, "camera/image_raw", self._img_cb, 10)
        self.create_subscription(Image, "camera/depth/image_raw", self._depth_cb, 10)
        self.create_subscription(JointState, "joint_states", self._joint_cb, 50)
        self.create_subscription(Bool, "suction_state", self._suction_cb, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.05, self._tf_tick)
        self.create_timer(0.2, self._gt_tick)

        self.create_service(Trigger, "recorder/start", self._start_cb)
        self.create_service(Trigger, "recorder/save", self._save_cb)
        self.get_logger().info(f"episode_recorder 就绪，输出目录 {self.ep_dir}")

    # ---------- episode 编号 ----------
    def _next_episode_id(self):
        existing = [d for d in os.listdir(self.ep_dir) if d.startswith("ep_")]
        return len(existing)

    # ---------- 回调 ----------
    def _img_cb(self, msg):
        if not self.recording or self._t0 is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        if self.video_writer is not None:
            self.video_writer.write(bgr)

    def _depth_cb(self, msg):
        if not self.recording:
            return
        self._depth_count += 1
        if self._depth_count % DEPTH_STRIDE:
            return
        try:
            d = self.bridge.imgmsg_to_cv2(msg, "32FC1")
        except Exception:
            return
        self.depth_frames.append(np.clip(np.nan_to_num(d) * 1000.0, 0, 65535).astype(np.uint16))
        self.t_depth.append(self._now())

    def _joint_cb(self, msg):
        if not self.recording:
            return
        t = self._now()
        if t - self._last_joint_t < JOINT_MIN_DT:
            return
        self._last_joint_t = t
        vals = [float(msg.position[msg.name.index(j)]) if j in msg.name else 0.0
                for j in ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")]
        self.t_joints.append(t)
        self.joints.append(vals)

    def _suction_cb(self, msg):
        if not self.recording:
            return
        self.t_suction.append(self._now())
        self.suction.append(1.0 if msg.data else 0.0)

    def _now(self):
        return (self.get_clock().now().nanoseconds - self._t0) * 1e-9

    def _tf_tick(self):
        if not self.recording:
            return
        try:
            st = self.tf_buffer.lookup_transform("base_link", "tool0", Time())
            T = transform_stamped_to_T(st)
            from transforms3d.quaternions import mat2quat
            q = mat2quat(T[:3, :3])
            self.t_tool.append(self._now())
            self.tool.append(T[:3, 3].tolist() + [q[1], q[2], q[3], q[0]])
        except Exception:
            pass

    def _gt_tick(self):
        """异步轮询 GT 位姿（不在回调里阻塞 spin）。"""
        if not self.recording:
            return
        if getattr(self, "_gt_fut", None) is not None and self._gt_fut.done():
            res = self._gt_fut.result()
            self._gt_fut = None
            if res is not None and res.success:
                p, q = res.state.pose.position, res.state.pose.orientation
                self.t_gt.append(self._now())
                self.gt.append([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if self._gt_fut is None:
            req = GetEntityState.Request()
            req.name = self.object_name
            req.body_name = ""
            self._gt_fut = self.gz.cli_get.call_async(req)

    # ---------- 服务 ----------
    def _start_cb(self, req, resp):
        self._reset_buffers()
        path = os.path.join(self.ep_dir, f"ep_{self.episode_id:04d}", "rgb.mp4")
        self.video_writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"),
                                            FPS, (640, 480))
        self.recording = self.video_writer.isOpened()
        if not self.recording:
            self.get_logger().error("VideoWriter 打不开（缺 mp4 编码）→ 只存 npz")
            self.video_writer = None
            self.recording = True
        self._t0 = self.get_clock().now().nanoseconds
        resp.success = True
        resp.message = f"recording ep_{self.episode_id:04d}"
        return resp

    def _save_cb(self, req, resp):
        self.recording = False
        d = os.path.join(self.ep_dir, f"ep_{self.episode_id:04d}")
        os.makedirs(d, exist_ok=True)
        try:
            if self.video_writer is not None:
                self.video_writer.release()
                self.video_writer = None
            np.savez_compressed(
                os.path.join(d, "states.npz"),
                t_joints=np.array(self.t_joints), joints=np.array(self.joints),
                t_tool=np.array(self.t_tool), tool=np.array(self.tool),
                t_suction=np.array(self.t_suction), suction=np.array(self.suction),
                t_gt=np.array(self.t_gt), gt=np.array(self.gt))
            if self.depth_frames:
                np.savez_compressed(
                    os.path.join(d, "depth.npz"),
                    t=np.array(self.t_depth),
                    frames=np.stack(self.depth_frames))
            with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(dict(fps=FPS, task="pick_object_1_to_place_zone",
                               camera="/camera/image_raw",
                               n_rgb_est=int(len(self.t_joints)),
                               duration_s=float(self.t_joints[-1]) if self.t_joints else 0.0),
                          f, ensure_ascii=False, indent=2)
            resp.success = True
            resp.message = d
            self.get_logger().info(f"episode 已保存: {d}")
        except Exception as e:
            resp.success = False
            resp.message = str(e)
        finally:
            self.episode_id += 1
            self._reset_buffers()
        return resp

    def _reset_buffers(self):
        self.t_joints, self.joints = [], []
        self.t_tool, self.tool = [], []
        self.t_suction, self.suction = [], []
        self.t_gt, self.gt = [], []
        self.depth_frames, self.t_depth = [], []
        self._depth_count = 0


def main():
    rclpy.init()
    node = EpisodeRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
