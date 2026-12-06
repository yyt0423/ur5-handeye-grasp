#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W15：scripted expert vs ACT 策略对比表生成（README 的对比表数据源）。

用法：
  # 1) 经典管线跑 10 次：
  ros2 run ur5_vision_grasp run_trials --ros-args \
      -p trials:=10 -p csv_path:=~/ur5-vision-grasp/docs/trials_scripted.csv
  # 2) ACT 节点启动后跑 10 次：
  ros2 run ur5_vision_grasp run_trials --ros-args -p policy:=act \
      -p trials:=10 -p csv_path:=~/ur5-vision-grasp/docs/trials_act.csv
  # 3) 生成对比表：
  python3 scripts/compare_policies.py \
      --a ~/ur5-vision-grasp/docs/trials_scripted.csv \
      --b ~/ur5-vision-grasp/docs/trials_act.csv \
      --out ~/ur5-vision-grasp/docs/policy_comparison.md
"""
import argparse
import csv
import os
from collections import Counter, defaultdict


def summarize(paths):
    stats = defaultdict(lambda: dict(n=0, ok=0, fails=Counter(), trials=set()))
    for path in paths:
        if not os.path.exists(path):
            continue
        with open(path, "r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                p = row.get("policy") or "scripted"
                stats[p]["n"] += 1
                stats[p]["trials"].add(row.get("trial"))
                if row["result"] == "success":
                    stats[p]["ok"] += 1
                else:
                    stats[p]["fails"][row.get("fail_stage") or "unknown"] += 1
    return stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True, help="scripted 的 csv（也可传多份，逗号分隔）")
    ap.add_argument("--b", default="", help="act 的 csv（可选）")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    paths_a = [p.strip() for p in args.a.split(",") if p.strip()]
    paths_b = [p.strip() for p in args.b.split(",") if p.strip()]
    stats = summarize(paths_a + paths_b)
    if not stats:
        raise SystemExit("没有任何 csv 数据")

    lines = ["# scripted expert vs ACT 策略对比\n",
             "| 策略 | trial 数 | 物体次 | 成功 | 成功率 | 失败分布 |",
             "|---|---|---|---|---|---|"]
    print("\n策略        trial数  物体次  成功  成功率   失败分布")
    for p, s in sorted(stats.items()):
        rate = s["ok"] / s["n"] * 100.0 if s["n"] else 0.0
        fails = dict(s["fails"]) if s["fails"] else "-"
        lines.append(f"| {p} | {len(s['trials'])} | {s['n']} | {s['ok']} | "
                     f"{rate:.0f}% | `{fails}` |")
        print(f"{p:<10}  {len(s['trials']):>5}   {s['n']:>5}  {s['ok']:>4}  "
              f"{rate:>5.0f}%   {fails}")

    out = args.out or os.path.join(os.path.dirname(paths_a[0] or "."),
                                   "policy_comparison.md")
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"\n对比表已写入 {out} （贴进 README 时数字与简历保持一致）")


if __name__ == "__main__":
    main()
