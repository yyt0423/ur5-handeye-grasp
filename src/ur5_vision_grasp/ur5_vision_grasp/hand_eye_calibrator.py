#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W7：手眼标定（eye-to-hand，全项目技术核心）—— 离线脚本。

输入：W6 采集的 calib_data/pose_XX/{tf.yaml, pnp.yaml}
输出：docs/hand_eye_result.yaml（含 T_base_camera，即 base→camera_optical_frame）

方法与自检（不背方向约定，用实验自证）：
  - 输入 R_gripper2base/t_gripper2base = T_base_tool0（tf2: lookup("base_link","tool0")）
  - 输入 R_target2cam/t_target2cam     = PnP 输出（board 在相机光学系下的位姿）
  - calibrateHandEye 返回 cam2gripper = T_gripper_camera
  - 则 T_base_camera = T_base_tool0 @ T_gripper_camera
  - 自检：板刚性固连法兰 → T_gripper_board = inv(T_base_tool0) @ T_base_camera @ T_cam_board
          在所有位姿下应"恒定"。平移波动 mm 级 = 标定质量。方向搞反时该残差会爆炸。

用法：
  python3 -m ur5_vision_grasp.hand_eye_calibrator --calib_dir calib_data --out docs/hand_eye_result.yaml
  # 带在线投影验证（<2cm 验收）：
  python3 -m ur5_vision_grasp.hand_eye_calibrator --calib_dir calib_data --out docs/hand_eye_result.yaml --grab
"""
import argparse
import glob
import os
import sys

import cv2
import numpy as np
import yaml

from .charuco_utils import (camera_info_to_K_D, detect_charuco,
                            rvec_tvec_to_T, T_inv)


def load_yaml(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def save_yaml(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True)


def quat_mean(Q_wxyz):
    """四元数平均（符号对齐后取均值再归一化）。"""
    Q = np.array(Q_wxyz)
    ref = Q[0]
    Q = Q * np.sign(Q @ ref)[:, None]
    m = Q.mean(axis=0)
    return m / np.linalg.norm(m)


def T_from_R_t(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).reshape(3)
    return T


def calibrate(calib_dir, methods=("TSAI", "PARK")):
    pose_dirs = sorted(glob.glob(os.path.join(calib_dir, "pose_*")))
    if len(pose_dirs) < 6:
        raise RuntimeError(f"标定数据太少（{len(pose_dirs)} 组），至少 6 组，建议 ≥15。")

    R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
    Ts_base_tool0, Ts_cam_board = [], []
    for d in pose_dirs:
        tf = load_yaml(os.path.join(d, "tf.yaml"))
        pnp = load_yaml(os.path.join(d, "pnp.yaml"))
        T_base_tool0 = np.array(tf["T_base_tool0"])
        T_cam_board = rvec_tvec_to_T(np.array(pnp["rvec"]), np.array(pnp["tvec"]))
        Ts_base_tool0.append(T_base_tool0)
        Ts_cam_board.append(T_cam_board)
        R_g2b.append(T_base_tool0[:3, :3])
        t_g2b.append(T_base_tool0[:3, 3])
        R_t2c.append(T_cam_board[:3, :3])
        t_t2c.append(T_cam_board[:3, 3])

    method_flags = dict(TSAI=cv2.CALIB_HAND_EYE_TSAI, PARK=cv2.CALIB_HAND_EYE_PARK,
                        HORAUD=cv2.CALIB_HAND_EYE_HORAUD, ANDREFF=cv2.CALIB_HAND_EYE_ANDREFF,
                        DANIILIDIS=cv2.CALIB_HAND_EYE_DANIILIDIS)

    results = {}
    for name in methods:
        R_cg, t_cg = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c,
                                          method=method_flags[name])
        T_gripper_cam = T_from_R_t(R_cg, t_cg)

        # base→camera：对每个位姿计算再取平均
        Ts = [T_b @ T_gripper_cam for T_b in Ts_base_tool0]
        ts = np.mean([T[:3, 3] for T in Ts], axis=0)
        from transforms3d.quaternions import mat2quat, quat2mat
        qs = [mat2quat(T[:3, :3]) for T in Ts]
        qm = quat_mean(qs)
        T_base_cam = T_from_R_t(quat2mat(qm), ts)

        # 残差：T_gripper_board 应恒定
        T_base_cam_ref = Ts[0]
        trans_list, ang_list = [], []
        for T_b, T_cb in zip(Ts_base_tool0, Ts_cam_board):
            T_gb = T_inv(T_b) @ T_base_cam @ T_cb
            trans_list.append(T_gb[:3, 3])
            R0 = T_inv(Ts_base_tool0[0]) @ T_base_cam_ref @ Ts_cam_board[0]
            dR = T_gb[:3, :3] @ R0[:3, :3].T
            ang_list.append(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))))
        trans_list = np.array(trans_list)
        trans_std_mm = trans_list.std(axis=0) * 1000.0
        ang_max_deg = float(np.max(ang_list))

        results[name] = dict(T_gripper_camera=T_gripper_cam.tolist(),
                             T_base_camera=T_base_cam.tolist(),
                             trans_std_mm=trans_std_mm.tolist(),
                             rot_spread_deg=ang_max_deg)
        print(f"[{name}] 平移一致性 std (mm) = {np.round(trans_std_mm, 2)}  "
              f"旋转波动 max = {ang_max_deg:.2f} deg")

    best = min(results, key=lambda k: np.linalg.norm(results[k]["trans_std_mm"]))
    print(f"选定方法: {best}")
    return results, best


def live_projection_check(T_base_cam, timeout_s=20.0):
    """在线验证：检测静态标定板，比较 PnP+手眼 反推的板位姿 vs TF 真值（验收 <2cm）。"""
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from cv_bridge import CvBridge
    from tf2_ros import Buffer, TransformListener
    from .charuco_utils import transform_stamped_to_T

    rclpy.init(args=None) if not rclpy.ok() else None
    node = Node("hand_eye_validation")
    bridge = CvBridge()
    state = dict(K=None, img=None)

    node.create_subscription(CameraInfo, "camera/camera_info",
                             lambda m: state.update(K=camera_info_to_K_D(m)), 10)
    node.create_subscription(Image, "camera/image_raw",
                             lambda m: state.update(img=bridge.imgmsg_to_cv2(m, "bgr8")), 10)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    import time
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.1)
        if state["K"] is not None and state["img"] is not None:
            break
    if state["K"] is None or state["img"] is None:
        print("验证失败：没收到相机数据")
        return None

    gray = cv2.cvtColor(state["img"], cv2.COLOR_BGR2GRAY)
    res = detect_charuco(gray, state["K"][0], state["K"][1])
    if res is None:
        print("验证失败：没检出静态标定板（把机械臂移到 home，确保板在视野内）")
        return None

    T_cam_board = rvec_tvec_to_T(res["rvec"], res["tvec"])
    T_base_board_meas = T_base_cam @ T_cam_board

    try:
        st = tf_buffer.lookup_transform("base_link", "static_board_link",
                                        Time(), timeout=Time(seconds=2.0))
    except Exception as e:
        print(f"验证失败：拿不到 static_board_link TF: {e}")
        return None
    T_base_board_tf = transform_stamped_to_T(st)

    err_mm = np.linalg.norm(T_base_board_meas[:3, 3] - T_base_board_tf[:3, 3]) * 1000.0
    print(f"投影验证：静态板位置误差 = {err_mm:.1f} mm "
          f"({'PASS (<20mm)' if err_mm < 20.0 else 'FAIL —— 依次查: 方向反了/姿态不多样/K 不一致'})")
    return err_mm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib_dir", required=True)
    ap.add_argument("--out", default="docs/hand_eye_result.yaml")
    ap.add_argument("--grab", action="store_true", help="在线投影验证（需 bringup 在跑）")
    args = ap.parse_args()

    results, best = calibrate(args.calib_dir)

    # 在线验证（可选）
    err_mm = None
    if args.grab:
        T_base_cam = np.array(results[best]["T_base_camera"])
        err_mm = live_projection_check(T_base_cam)

    out_data = dict(
        selected_method=best,
        base_to_camera=results[best]["T_base_camera"],   # = T_base_camera_optical_frame
        camera_frame="camera_optical_frame",
        n_methods={k: dict(T_base_camera=v["T_base_camera"],
                           trans_std_mm=v["trans_std_mm"],
                           rot_spread_deg=v["rot_spread_deg"])
                   for k, v in results.items()},
        live_projection_err_mm=err_mm,
        note=("T_base_camera 用于把 PnP/ICP 结果从相机系变换到 base 系。"
              "下游统一：T_base_target = base_to_camera @ T_cam_target"),
    )
    save_yaml(args.out, out_data)
    print(f"已写入 {args.out}")


if __name__ == "__main__":
    main()
