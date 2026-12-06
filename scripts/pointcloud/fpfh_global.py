#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W12：marker-free 全局配准（FPFH + RANSAC）→ ICP 精化。
不依赖 ArUco 初值，纯几何。算法骨架（载入/聚类/模板/ICP/评测）复用
ur5_vision_grasp/pointcloud_core.py；本脚本只实现 FPFH+RANSAC 全局配准部分。

用法：
  python3 scripts/pointcloud/fpfh_global.py --scene data/scenes/scene_000
"""
import argparse
import csv
import json
import os
import sys

import numpy as np
import open3d as o3d
import yaml


def _import_core():
    try:
        from ur5_vision_grasp import pointcloud_core as core
        return core
    except ImportError:
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        sys.path.insert(0, os.path.join(root, "src"))
        from ur5_vision_grasp import pointcloud_core as core
        return core


core = _import_core()


def fpfh_register(tmpl, cluster):
    src = tmpl.voxel_down_sample(core.VOX_COARSE)
    tgt = cluster.voxel_down_sample(core.VOX_COARSE)
    src.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30))
    tgt.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30))
    src_f = o3d.pipelines.registration.compute_fpfh_feature(
        src, o3d.geometry.KDTreeSearchParamHybrid(radius=0.025, max_nn=100))
    tgt_f = o3d.pipelines.registration.compute_fpfh_feature(
        tgt, o3d.geometry.KDTreeSearchParamHybrid(radius=0.025, max_nn=100))

    crit = o3d.pipelines.registration.RANSACConvergenceCriteria(200000, 0.999)
    try:
        res = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            src, tgt, src_f, tgt_f, True, 0.02,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
            4, [], crit)
    except TypeError:  # 旧版本无 mutual_filter 参数
        res = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            src, tgt, src_f, tgt_f, 0.02,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
            4, crit)
    return res.transformation, float(res.fitness)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--out_csv", default=os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "docs", "pose_stats.csv"))
    args = ap.parse_args()

    with open(os.path.join(args.scene, "meta.yaml"), "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    depth = np.load(os.path.join(args.scene, "depth.npy")).astype(np.float32)
    K = np.array(meta["K"])
    print(f"scene={args.scene}")
    pcd = core.crop_roi(core.depth_to_cloud_base(depth, K, meta.get("T_base_camera")))
    cluster = core.extract_object_cluster(pcd)
    tmpl = core.make_template()

    T0, fit0 = fpfh_register(tmpl, cluster)
    print(f"  FPFH+RANSAC fitness={fit0:.3f}")
    if fit0 < 0.3:
        print("  全局配准质量差 → 可直接用混合方案（PnP 初值 + ICP）作终态")
    T_total, fitness = core.run_icp(tmpl, cluster, T0)

    pos = T_total[:3, 3]
    from transforms3d.quaternions import mat2quat
    q = mat2quat(T_total[:3, :3])

    pos_err = rot_err = None
    gt = meta.get("gt")
    if gt and gt.get("position"):
        gt_pos = np.array(gt["position"])
        pos_err = float(np.linalg.norm(pos - gt_pos) * 1000)
        if gt.get("quat"):
            rot_err = core.quat_angle_diff(q, gt["quat"])
    print(f"  最终 fitness={fitness:.3f}  pos=[{pos[0]:.3f} {pos[1]:.3f} {pos[2]:.3f}]"
          + (f"  err={pos_err:.1f}mm / {rot_err:.1f}deg" if pos_err is not None else ""))

    with open(os.path.join(args.scene, "fpfh_result.json"), "w", encoding="utf-8") as f:
        json.dump(dict(position=pos.tolist(), quat=list(q), fitness=fitness,
                       pos_err_mm=pos_err, rot_err_deg=rot_err), f, indent=2)
    if pos_err is not None:
        new = not os.path.exists(args.out_csv)
        with open(args.out_csv, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["scene", "method", "pos_err_mm", "rot_err_deg"])
            w.writerow([os.path.basename(args.scene), "fpfh+icp",
                        f"{pos_err:.1f}", f"{rot_err:.1f}"])


if __name__ == "__main__":
    main()
