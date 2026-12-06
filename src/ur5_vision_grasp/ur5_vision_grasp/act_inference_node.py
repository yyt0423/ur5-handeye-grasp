#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W15：ACT 策略部署节点（ONNX 推理 → 低层位置控制器）。

ONNX 输入/输出契约（与 docs/lerobot_runbook.md 的导出脚本对齐）：
  input  "image"  : float32 [1,3,224,224]，RGB，0~1
  input  "state"  : float32 [1,7] = [joints(6), gripper(1)]
  output "actions": float32 [1,T,6] 关节位置目标（T=chunk size）

节点做的事：
  1) 切换控制器：stop joint_trajectory_controller → start joint_group_position_controller
  2) service /act/run：按 10Hz 执行：取最新图像+状态 → ONNX 推理 → 把 action chunk
     逐拍发到 /joint_group_position_controller/commands（chunk 用完再推理）
  3) service /act/stop：切回 JTC

用法：
  pip3 install onnxruntime   # 装完跑 scripts/env_check.py 确认 numpy 没被动
  ros2 run ur5_vision_grasp act_inference_node --ros-args \
      -p policy_path:=~/ur5-vision-grasp/data/act.onnx
  ros2 service call /act/run std_srvs/srv/Trigger {}
"""
import os

import numpy as np
import rclpy
from controller_manager_msgs.srv import SwitchController
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]


class ActInferenceNode(Node):

    def __init__(self):
        super().__init__("act_inference_node")
        self.declare_parameter("policy_path",
                               os.path.expanduser("~/ur5-vision-grasp/data/act.onnx"))
        self.declare_parameter("input_size", 224)
        self.declare_parameter("control_rate", 10.0)
        self.declare_parameter("steps", 150)      # 一次 run 的最大控制拍数
        self.declare_parameter("chunk_execute", 10)  # 每次推理执行 chunk 的前 N 拍

        self.bridge = CvBridge()
        self.latest_img = None
        self.latest_joints = None
        self.latest_gripper = 0.0
        self._queue = []          # 待执行的动作 chunk
        self._running = False

        self.create_subscription(Image, "camera/image_raw", self._img_cb, 5)
        self.create_subscription(JointState, "joint_states", self._joint_cb, 10)
        self.create_subscription(Bool, "suction_state", self._suction_cb, 5)
        self.pub_cmd = self.create_publisher(Float64MultiArray,
                                             "joint_group_position_controller/commands", 5)

        self.cli_switch = self.create_client(SwitchController, "/controller_manager/switch_controller")
        self.create_service(Trigger, "act/run", self._run_cb)
        self.create_service(Trigger, "act/stop", self._stop_cb)

        path = os.path.expanduser(
            self.get_parameter("policy_path").get_parameter_value().string_value)
        try:
            import onnxruntime as ort
            self.sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
            self.get_logger().info(f"ONNX 已加载: {path}，inputs="
                                   f"{[i.name for i in self.sess.get_inputs()]}, "
                                   f"outputs={[o.name for o in self.sess.get_outputs()]}")
        except Exception as e:
            self.get_logger().error(f"加载 ONNX 失败: {e}")
            self.sess = None

    # ---------- 回调 ----------
    def _img_cb(self, m):
        self.latest_img = self.bridge.imgmsg_to_cv2(m, "bgr8")

    def _joint_cb(self, m):
        try:
            self.latest_joints = np.array([m.position[m.name.index(j)] for j in JOINTS],
                                          dtype=np.float32)
        except ValueError:
            pass

    def _suction_cb(self, m):
        self.latest_gripper = 1.0 if m.data else 0.0

    # ---------- 控制器切换 ----------
    def _switch(self, start, stop):
        if not self.cli_switch.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("controller_manager/switch_controller 不可用")
        req = SwitchController.Request()
        req.start_controllers = start
        req.stop_controllers = stop
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.start_asap = True
        fut = self.cli_switch.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        self.get_logger().info(f"控制器切换: start={start} stop={stop}")

    # ---------- 推理 ----------
    def _infer(self):
        if self.sess is None or self.latest_img is None or self.latest_joints is None:
            return None
        size = int(self.get_parameter("input_size").value)
        import cv2
        rgb = cv2.cvtColor(cv2.resize(self.latest_img, (size, size)), cv2.COLOR_BGR2RGB)
        img = (rgb.astype(np.float32) / 255.0).transpose(2, 0, 1)[None]      # [1,3,H,W]
        state = np.concatenate([self.latest_joints,
                                np.array([self.latest_gripper], np.float32)])[None]  # [1,7]
        names = [i.name for i in self.sess.get_inputs()]
        feeds = {}
        for n in names:
            if "image" in n:
                feeds[n] = img
            else:
                feeds[n] = state
        out = self.sess.run(None, feeds)[0]      # [1,T,6]
        return np.asarray(out).reshape(-1, len(JOINTS))

    # ---------- 服务 ----------
    def _run_cb(self, req, resp):
        try:
            self._switch(["joint_group_position_controller"], ["joint_trajectory_controller"])
            rate = self.create_rate(float(self.get_parameter("control_rate").value))
            steps = int(self.get_parameter("steps").value)
            chunk_execute = int(self.get_parameter("chunk_execute").value)
            self._running = True
            for k in range(steps):
                if not self._running:
                    break
                if not self._queue:
                    actions = self._infer()
                    if actions is None:
                        self.get_logger().warn("推理失败（图像/状态/模型没就绪）", throttle_duration_sec=2.0)
                    else:
                        self._queue = actions[:chunk_execute].tolist()
                if self._queue:
                    a = self._queue.pop(0)
                    msg = Float64MultiArray()
                    msg.data = [float(v) for v in a]
                    self.pub_cmd.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.0)
                rate.sleep()
            self._running = False
            self._switch(["joint_trajectory_controller"], ["joint_group_position_controller"])
            resp.success = True
            resp.message = f"ACT 执行完成（{steps} 拍上限）"
        except Exception as e:
            self._running = False
            resp.success = False
            resp.message = str(e)
        return resp

    def _stop_cb(self, req, resp):
        self._running = False
        try:
            self._switch(["joint_trajectory_controller"], ["joint_group_position_controller"])
            resp.success = True
            resp.message = "stopped"
        except Exception as e:
            resp.success = False
            resp.message = str(e)
        return resp


def main():
    rclpy.init()
    node = ActInferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
