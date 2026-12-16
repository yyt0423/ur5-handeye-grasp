# -*- coding: utf-8 -*-
"""W4 标定数据集采集：让机械臂带法兰板走一组关节位姿，每个位姿存一套图。

Краткое описание (RU): сбор датасета для手眼标定 — робот с калибровочной
платой на фланце последовательно занимает набор суставных конфигураций,
для каждой сохраняются RGB, карта глубины (float32, метры), внутренние
параметры камеры, углы суставов, поза платы по прямой кинематике и
координаты найденных углов ChArUco.

为什么要这么写：
  1 采样在关节空间做，不碰逆解。手眼标定只要求"板子出现在不同位姿里"，
     不要求末端到达某个笛卡尔点，所以随机关节角 + 可见性筛选就够，
     省掉 IK 失败这一整类麻烦。
  2 先用正运动学预筛，再真的动。compute_fk 是毫秒级，动一次是秒级，
     先算后动可以把"板子完全不在画面里"的候选直接丢掉，不浪费时间。
  3 每个位姿存关节角而不是只存位姿。关节角是唯一真值源，W6 求手眼时
     任何坐标系都能从它重算出来；只存位姿等于把一次算错永久固化。

用法（终端 B，终端 A 的 bringup 必须已在跑）：
  # 1 先只做预筛，不动机械臂，用来确认采样区间能出候选
  python3 scripts/capture_calib_dataset.py --plan-only --trials 60

  # 2 预筛能出 18 个以上候选，再真的采
  python3 scripts/capture_calib_dataset.py --samples 18 --max-attempts 80

  # 3 采集结果
  ls data/w4_calib
  column -s, -t data/w4_calib/manifest.csv
"""
import argparse
import csv
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from pymoveit2 import MoveIt2
from ur5_vision_grasp.charuco_utils import (
    camera_info_to_K_D,
    detect_charuco,
    quat_to_R,
    transform_stamped_to_T,
)

# ---- 场景常量（与 workcell_parts.xacro 保持一致，改一处必须改两处）----
BASE_LINK = "base_link"
EE_LINK = "tool0"
GROUP_NAME = "ur_manipulator"
BOARD_LINK = "calib_board_link"
CAM_OPTICAL = "camera_optical_frame"
WORLD = "world"

PLATE = 0.26          # 板边长（米）
PLATE_Z = -0.1265     # 板面在 calib_board_link 下的 z（米）
PLATE_HALF = PLATE / 2.0

# 板的四个角在 calib_board_link 下的坐标（齐次）
CORNERS_LOCAL = np.array([
    [-PLATE_HALF, -PLATE_HALF, PLATE_Z, 1.0],
    [PLATE_HALF, -PLATE_HALF, PLATE_Z, 1.0],
    [PLATE_HALF, PLATE_HALF, PLATE_Z, 1.0],
    [-PLATE_HALF, PLATE_HALF, PLATE_Z, 1.0],
])

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# 采样区间（弧度）：围绕"板子吊在相机下方"这一片工作区。
# 区间是初值，靠 --plan-only 的输出去调，不要指望第一次就完美。
JOINT_RANGES = [
    (-1.00, 0.70),   # shoulder_pan 左右摆
    (-2.00, -1.10),  # shoulder_lift 抬到相机附近
    (-1.90, -1.00),  # elbow
    (-1.90, -1.10),  # wrist_1
    (-0.90, 0.90),   # wrist_2
    (-3.00, 3.00),   # wrist_3 绕自身轴转，主要提供旋转多样性
]


def T_from_pos_quat(pos, quat_xyzw):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(*quat_xyzw)
    T[:3, 3] = pos
    return T


def project_points(pts_world, T_world_cam, K):
    """世界点 -> 像素。返回 (uv[N,2], z[N])，z 为相机系前向深度。"""
    R = T_world_cam[:3, :3]
    t = T_world_cam[:3, 3]
    pts_cam = (pts_world[:, :3] - t) @ R          # 等价于 R^T (p - t)
    z = pts_cam[:, 2]
    uv = np.zeros((len(pts_cam), 2))
    safe = np.where(np.abs(z) < 1e-6, 1e-6, z)
    uv[:, 0] = K[0, 0] * pts_cam[:, 0] / safe + K[0, 2]
    uv[:, 1] = K[1, 1] * pts_cam[:, 1] / safe + K[1, 2]
    return uv, z


class Capturer(Node):
    def __init__(self):
        super().__init__("calib_dataset_capturer")
        self.bridge = CvBridge()
        self.rgb = None
        self.depth = None
        self.info = None

        self.create_subscription(Image, "/camera/image_raw", self._on_rgb, 10)
        self.create_subscription(Image, "/camera/depth/image_raw", self._on_depth, 10)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_info, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_rgb(self, msg):
        self.rgb = msg

    def _on_depth(self, msg):
        self.depth = msg

    def _on_info(self, msg):
        self.info = msg

    def wait_ready(self, timeout=20.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.rgb is not None and self.depth is not None and self.info is not None:
                return True
            time.sleep(0.1)
        return False

    def lookup(self, target, source):
        return transform_stamped_to_T(
            self.tf_buffer.lookup_transform(target, source, rclpy.time.Time()).to_msg()
        )


def sample_joints(rng, prev=None, min_delta=0.55):
    """在区间内随机取一组关节角；与上一组至少差 min_delta（越大越分散）。"""
    for _ in range(200):
        q = [float(rng.uniform(lo, hi)) for lo, hi in JOINT_RANGES]
        if prev is None or np.linalg.norm(np.subtract(q, prev)) > min_delta:
            return q
    return q


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="data/w4_calib")
    ap.add_argument("--samples", type=int, default=18)
    ap.add_argument("--max-attempts", type=int, default=80)
    ap.add_argument("--margin", type=float, default=20.0, help="板角到画面边界的最小像素距离")
    ap.add_argument("--max-tilt-deg", type=float, default=60.0, help="板面法向与光轴的最大夹角")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--plan-only", action="store_true", help="只做正运动学预筛，不动机械臂")
    ap.add_argument("--trials", type=int, default=60, help="--plan-only 时的候选数")
    args = ap.parse_args()

    rclpy.init()
    node = Capturer()
    executor = MultiThreadedExecutor(2)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    if not node.wait_ready():
        node.get_logger().error("20 秒内没凑齐 rgb / depth / camera_info，先确认终端 A 的 bringup 在跑")
        rclpy.shutdown()
        return

    K, D = camera_info_to_K_D(node.info)
    H, W = node.rgb.height, node.rgb.width
    node.get_logger().info(f"图像 {W}x{H}，fx={K[0, 0]:.1f} fy={K[1, 1]:.1f}")

    moveit2 = MoveIt2(
        node=node,
        joint_names=JOINT_NAMES,
        base_link_name=BASE_LINK,
        end_effector_name=EE_LINK,
        group_name=GROUP_NAME,
        execute_via_moveit=False,
    )
    moveit2.max_velocity = 0.3
    moveit2.max_acceleration = 0.3

    T_world_base = node.lookup(WORLD, BASE_LINK)
    T_world_cam = node.lookup(WORLD, CAM_OPTICAL)
    node.get_logger().info(f"相机在世界系位置 {np.round(T_world_cam[:3, 3], 3).tolist()}")

    rng = np.random.default_rng(args.seed)

    def board_in_view(q, verbose=False):
        """用正运动学预筛：板四角是否都在画面内、板面是否朝相机。"""
        ps = moveit2.compute_fk(joint_state=q, fk_link_names=[BOARD_LINK])
        if ps is None:
            return False, None
        p = ps.pose
        T_base_board = T_from_pos_quat(
            [p.position.x, p.position.y, p.position.z],
            [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w],
        )
        T_world_board = T_world_base @ T_base_board
        pts = (T_world_board @ CORNERS_LOCAL.T).T
        uv, z = project_points(pts, T_world_cam, K)
        if np.min(z) <= 0.05:
            if verbose:
                print(f"  深度非正：z={np.round(z, 3).tolist()}")
            return False, None
        margin = min(uv[:, 0].min(), W - uv[:, 0].max(),
                     uv[:, 1].min(), H - uv[:, 1].max())
        if margin < args.margin:
            if verbose:
                print(f"  出画：margin={margin:.1f}")
            return False, None
        # 板面法向（板 z 轴）与相机视线（相机 z 轴）的夹角
        n_world = T_world_board[:3, 2]
        v_world = T_world_cam[:3, 2]
        cosang = abs(float(np.dot(n_world, v_world)))
        tilt = math.degrees(math.acos(min(1.0, cosang)))
        if tilt > args.max_tilt_deg:
            if verbose:
                print(f"  太斜：tilt={tilt:.1f} 度")
            return False, None
        return True, dict(margin=margin, tilt=tilt, center=np.round(uv.mean(axis=0), 1).tolist())

    if args.plan_only:
        ok = 0
        prev = None
        for i in range(args.trials):
            q = sample_joints(rng, prev)
            prev = q
            good, info = board_in_view(q, verbose=True)
            if good:
                ok += 1
                print(f"候选 {i} 通过：margin={info['margin']:.1f} tilt={info['tilt']:.1f} "
                      f"板中心像素={info['center']}")
        print(f"\n预筛结果：{ok}/{args.trials} 个候选能让整板入画")
        print("若为 0，把 JOINT_RANGES 往相机下方那片挪；若有通过但很少，"
              "说明区间偏了，按通过样本的关节值收窄。")
        rclpy.shutdown()
        return

    os.makedirs(args.out, exist_ok=True)
    manifest = os.path.join(args.out, "manifest.csv")
    new_file = not os.path.exists(manifest)
    fcsv = open(manifest, "a", newline="", encoding="utf-8")
    writer = csv.writer(fcsv)
    if new_file:
        writer.writerow(["index"] + JOINT_NAMES +
                        ["n_corners", "reproj_px", "fx_x", "fx_y", "fx_z",
                         "cam_x", "cam_y", "cam_z", "margin_px", "tilt_deg"])

    saved = 0
    attempts = 0
    prev = None
    stat = dict(fk_fail=0, out_of_view=0, plan_fail=0, detect_fail=0)

    while saved < args.samples and attempts < args.max_attempts:
        attempts += 1
        q = sample_joints(rng, prev)
        prev = q

        good, info = board_in_view(q)
        if not good:
            stat["out_of_view"] += 1
            continue

        node.get_logger().info(
            f"尝试 {attempts}：预筛通过 margin={info['margin']:.1f}，开始运动"
        )
        moveit2.move_to_configuration(q)
        if not moveit2.wait_until_executed():
            stat["plan_fail"] += 1
            node.get_logger().warn("  规划或执行失败，跳过")
            continue

        time.sleep(1.2)   # 等机械臂停稳、图像刷新

        gray = node.bridge.imgmsg_to_cv2(node.rgb, desired_encoding="mono8")
        res = detect_charuco(gray, K, D, min_corners=16)
        if res is None or res["n"] < 16:
            stat["detect_fail"] += 1
            node.get_logger().warn("  检测不足 16 角点，跳过")
            continue

        saved += 1
        idx = saved
        d = os.path.join(args.out, f"pose_{idx:03d}")
        os.makedirs(d, exist_ok=True)

        cv2.imwrite(os.path.join(d, "rgb.png"),
                    node.bridge.imgmsg_to_cv2(node.rgb, desired_encoding="bgr8"))
        depth = node.bridge.imgmsg_to_cv2(node.depth, desired_encoding="passthrough")
        np.save(os.path.join(d, "depth.npy"), np.asarray(depth, dtype=np.float32))

        with open(os.path.join(d, "camera_info.txt"), "w", encoding="utf-8") as fp:
            fp.write(f"width {node.info.width}\nheight {node.info.height}\n")
            fp.write("K " + " ".join(f"{v:.10f}" for v in node.info.k) + "\n")
            fp.write("D " + " ".join(f"{v:.10f}" for v in node.info.d) + "\n")
            fp.write(f"frame_id {node.info.header.frame_id}\n")

        with open(os.path.join(d, "joints.txt"), "w", encoding="utf-8") as fp:
            for name, val in zip(JOINT_NAMES, q):
                fp.write(f"{name} {val:.10f}\n")

        ps = moveit2.compute_fk(joint_state=q, fk_link_names=[BOARD_LINK])
        p = ps.pose
        with open(os.path.join(d, "board_pose.txt"), "w", encoding="utf-8") as fp:
            fp.write("frame base_link\n")
            fp.write(f"position {p.position.x:.10f} {p.position.y:.10f} {p.position.z:.10f}\n")
            fp.write("orientation_xyzw %.10f %.10f %.10f %.10f\n" % (
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))

        with open(os.path.join(d, "charuco.txt"), "w", encoding="utf-8") as fp:
            fp.write(f"n_corners {res['n']}\n")
            fp.write(f"reproj_px {res['reproj']:.6f}\n")
            fp.write("rvec " + " ".join(f"{v:.8f}" for v in np.ravel(res["rvec"])) + "\n")
            fp.write("tvec " + " ".join(f"{v:.8f}" for v in np.ravel(res["tvec"])) + "\n")
            for u, v in np.ravel(res["corners"]).reshape(-1, 2):
                fp.write(f"{u:.3f} {v:.3f}\n")

        writer.writerow([idx] + [f"{v:.6f}" for v in q] +
                        [res["n"], f"{res['reproj']:.4f}",
                         f"{p.position.x:.4f}", f"{p.position.y:.4f}", f"{p.position.z:.4f}",
                         f"{float(res['tvec'][0]):.4f}", f"{float(res['tvec'][1]):.4f}",
                         f"{float(res['tvec'][2]):.4f}",
                         f"{info['margin']:.1f}", f"{info['tilt']:.1f}"])
        fcsv.flush()

        node.get_logger().info(
            f"  已存 {idx}/{args.samples}：角点 {res['n']}，重投影 {res['reproj']:.3f} px，"
            f"板深度 {float(res['tvec'][2]):.3f} m"
        )

    fcsv.close()
    print(f"\n完成：存下 {saved} 组，用了 {attempts} 次尝试")
    print(f"跳过统计：出画 {stat['out_of_view']}，规划失败 {stat['plan_fail']}，"
          f"检测不足 {stat['detect_fail']}")
    print(f"数据在 {os.path.abspath(args.out)}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
