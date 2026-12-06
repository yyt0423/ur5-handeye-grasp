#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W11：深度 → 点云 → 平面分割 → 聚类 → ICP 精化 6D 位姿（离线批处理，瘦封装）。
算法实现在 ur5_vision_grasp/pointcloud_core.py（与在线 ICP 精化共用同一份代码，
避免"离线评测"和"在线抓取"两套参数漂移）。

用法（系统 python3 即可，无需 ROS；若提示找不到包，先 source install/setup.bash）：
  cd ~/ur5-vision-grasp
  python3 scripts/pointcloud/icp_pose.py --scene data/scenes/scene_000
  for d in data/scenes/scene_*; do python3 scripts/pointcloud/icp_pose.py --scene $d; done
  python3 scripts/pointcloud/eval_pose_error.py --csv docs/pose_stats.csv

验收：20 组统计，位置误差均值 <1cm，旋转 <10°。
"""
import argparse
import csv
import json
import os
import sys

import numpy as np
import yaml


def _import_core():
    try:
        from ur5_vision_grasp import pointcloud_core as core
        return core
    except ImportError:
        # 未 source 工作区时退化为直接把 src 挂进 sys.path
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        sys.path.insert(0, os.path.join(root, "src"))
        from ur5_vision_grasp import pointcloud_core as core
        return core


core = _import_core()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--out_csv", default=os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "docs", "pose_stats.csv"))
    args = ap.parse_args()

    with open(os.path.join(args.scene, "meta.yaml"), "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    pnp = meta.get("pnp_init")
    if pnp is None:
        print("没有 PnP 初值（marker-free 场景请用 fpfh_global.py）")
        sys.exit(2)

    depth = np.load(os.path.join(args.scene, "depth.npy")).astype(np.float32)
    K = np.array(meta["K"])
    print(f"scene={args.scene}")
    res = core.estimate_pose(depth, K, meta.get("T_base_camera"),
                             pnp["position"], verbose=True)

    pos = np.array(res["position_center"])
    q = res["quat"]
    pos_err = rot_err = None
    gt = meta.get("gt")
    if gt and gt.get("position"):
        gt_pos = np.array(gt["position"])
        # GT 原点=立方体中心；模板原点=盒心 → 直接比
        pos_err = float(np.linalg.norm(pos - gt_pos) * 1000)
        if gt.get("quat"):
            rot_err = core.quat_angle_diff(q, gt["quat"])
    print(f"  ICP fitness={res['fitness']:.3f}  pos=[{pos[0]:.3f} {pos[1]:.3f} {pos[2]:.3f}]"
          + (f"  err={pos_err:.1f}mm / {rot_err:.1f}deg" if pos_err is not None else ""))

    with open(os.path.join(args.scene, "icp_result.json"), "w", encoding="utf-8") as f:
        json.dump(dict(position=pos.tolist(), quat=list(q), fitness=res["fitness"],
                       pos_err_mm=pos_err, rot_err_deg=rot_err), f, indent=2)
    if pos_err is not None:
        os.makedirs(os.path.dirname(args.out_csv), exist_ok=True)
        new = not os.path.exists(args.out_csv)
        with open(args.out_csv, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["scene", "method", "pos_err_mm", "rot_err_deg"])
            w.writerow([os.path.basename(args.scene), "pnp+icp",
                        f"{pos_err:.1f}", f"{rot_err:.1f}"])


if __name__ == "__main__":
    main()
