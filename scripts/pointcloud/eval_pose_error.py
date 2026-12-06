#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W11/W12：位姿误差统计汇总（csv → markdown 报告 + 控制台表格）。

用法：
  python3 scripts/pointcloud/eval_pose_error.py --csv docs/pose_stats.csv
"""
import argparse
import csv
import os
from collections import defaultdict

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    data = defaultdict(lambda: dict(pos=[], rot=[]))
    with open(args.csv, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            m = row["method"]
            data[m]["pos"].append(float(row["pos_err_mm"]))
            if row.get("rot_err_deg"):
                data[m]["rot"].append(float(row["rot_err_deg"]))

    lines = ["# 6D 位姿误差统计（vs Gazebo GT）\n",
             "| 方法 | 组数 | 位置误差 mean (mm) | median | max | 旋转误差 mean (deg) | median | max |",
             "|---|---|---|---|---|---|---|---|"]
    print("\n方法           组数   pos mean/mm  median  max    rot mean/deg median  max")
    for m, d in data.items():
        p = np.array(d["pos"])
        r = np.array(d["rot"]) if d["rot"] else np.array([np.nan])
        lines.append(
            f"| {m} | {len(p)} | {p.mean():.1f} | {np.median(p):.1f} | {p.max():.1f} | "
            f"{np.nanmean(r):.1f} | {np.nanmedian(r):.1f} | {np.nanmax(r):.1f} |")
        print(f"{m:<14} {len(p):>4}   {p.mean():>8.1f}  {np.median(p):>6.1f}  {p.max():>6.1f}"
              f"    {np.nanmean(r):>8.1f}  {np.nanmedian(r):>5.1f}  {np.nanmax(r):>5.1f}")

    out = args.out or os.path.join(os.path.dirname(args.csv), "pose_error_report.md")
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"\n报告已写入 {out}")


if __name__ == "__main__":
    main()
