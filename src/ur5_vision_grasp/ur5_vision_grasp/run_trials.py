#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W9-W15：自动评测 + 端到端状态机（单物体 / 多物体 / scripted vs ACT 对比）。

  固定位姿 10 次（W9 验收）：
    ros2 run ur5_vision_grasp run_trials --ros-args -p trials:=10
  随机位姿 20 次（W10 验收）：
    ros2 run ur5_vision_grasp run_trials --ros-args -p trials:=20 -p randomize:=true -p record:=true
  多物体 6 次（W12 验收，物体间距 ≥9cm 自动保证）：
    ros2 run ur5_vision_grasp run_trials --ros-args -p trials:=6 -p randomize:=true -p objects:="1,2,3"
  ACT 对比（W15，act_inference_node 需已启动）：
    ros2 run ur5_vision_grasp run_trials --ros-args -p trials:=10 -p policy:=act \
        -p csv_path:=~/ur5-vision-grasp/docs/trials_act.csv

统计区分失败类型（detect / pick_plan / place / missed_zone / object_lost / act_*），
csv 列：trial, object, obj_x, obj_y, result, fail_stage, duration_s, policy。
对比表生成：python3 scripts/compare_policies.py --a docs/trials_scripted.csv --b docs/trials_act.csv
"""
import csv
import json
import os
import time
from collections import Counter

import numpy as np
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from .gazebo_utils import GazeboClient, make_pose, random_object_pose
from .grasp_executor import GraspExecutor, PLACE_ZONE, TABLE_TOP, OBJECT_SIZE

MODEL_DIR_TEMPLATE = os.path.join(
    os.path.expanduser("~"), "ur5-vision-grasp", "src", "ur5_vision_workcell",
    "models", "object_cube_{id}")

GRASP_ZONE_CENTER = (0.82, 0.0)
GRASP_ZONE_HALF = (0.11, 0.09)
MIN_OBJECT_SEP = 0.09      # 多物体最小间距（>DBSCAN eps 与物体边长，保证可分）
PLACE_DY = 0.09            # 多物体放置点纵向间隔


class TrialRunner(Node):

    def __init__(self):
        super().__init__("run_trials")
        self.declare_parameter("trials", 10)
        self.declare_parameter("randomize", False)
        self.declare_parameter("record", False)
        self.declare_parameter("policy", "scripted")     # scripted | act
        self.declare_parameter("objects", "1")           # "1" 或 "1,2,3"
        self.declare_parameter("act_timeout", 240.0)
        self.declare_parameter("csv_path",
                               os.path.expanduser("~/ur5-vision-grasp/docs/trials.csv"))
        self.declare_parameter("gazebo_ns", "")

        self.n_trials = int(self.get_parameter("trials").value)
        self.randomize = bool(self.get_parameter("randomize").value)
        self.record = bool(self.get_parameter("record").value)
        self.policy = self.get_parameter("policy").value
        self.object_ids = [s.strip() for s in
                           self.get_parameter("objects").value.split(",") if s.strip()]
        self.act_timeout = float(self.get_parameter("act_timeout").value)
        self.csv_path = os.path.expanduser(
            self.get_parameter("csv_path").get_parameter_value().string_value)

        self.gz = GazeboClient(self, self.get_parameter("gazebo_ns").value)
        self.executor = GraspExecutor()   # 独立节点（pymoveit2 需要自己 spin 自己）
        self.cli_detect = self.create_client(Trigger, "detect_objects")
        self.cli_act = self.create_client(Trigger, "act/run")
        self.cli_rec_start = self.create_client(Trigger, "recorder/start")
        self.cli_rec_save = self.create_client(Trigger, "recorder/save")

        self.rng = np.random.default_rng(42)
        self.model_dirs = {oid: MODEL_DIR_TEMPLATE.format(id=oid) for oid in self.object_ids}

    # ---------- 服务封装（主流程中顺序调用，不嵌套 spin） ----------
    def _call(self, cli, req=None, timeout=8.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"服务不可用: {cli.srv_name}")
        fut = cli.call_async(req or cli.srv_type.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if fut.result() is None:
            raise RuntimeError(f"服务超时: {cli.srv_name}")
        return fut.result()

    # ---------- 初始化 ----------
    def setup(self):
        for oid in self.object_ids:
            name = f"object_{oid}"
            pose = make_pose(0.80, 0.0, TABLE_TOP + OBJECT_SIZE / 2.0 + 0.001)
            if not self.gz.spawn_model_file(self.model_dirs[oid], name, pose):
                self.gz.delete_model(name)
                self.gz.spawn_model_file(self.model_dirs[oid], name, pose)
            self.get_logger().info(f"spawn {name} ok")
        self.executor.goto_home()
        if self.record:
            self._call(self.cli_rec_start)

    # ---------- 摆放 ----------
    def _random_poses(self):
        """带最小间距的随机摆放（拒绝采样）。"""
        poses, taken = [], []
        for _ in self.object_ids:
            for _attempt in range(200):
                p = random_object_pose(self.rng, GRASP_ZONE_CENTER, GRASP_ZONE_HALF)
                xy = (p.position.x, p.position.y)
                if all(np.hypot(xy[0] - t[0], xy[1] - t[1]) >= MIN_OBJECT_SEP
                       for t in taken):
                    taken.append(xy)
                    poses.append(p)
                    break
            else:
                raise RuntimeError("摆放区放不下这么多物体（间距不足），缩小 objects 数量")
        return poses

    def _fixed_poses(self):
        n = len(self.object_ids)
        ys = [0.0] if n == 1 else [0.09 * (i - (n - 1) / 2.0) for i in range(n)]
        return [make_pose(GRASP_ZONE_CENTER[0], y,
                          TABLE_TOP + OBJECT_SIZE / 2.0 + 0.001) for y in ys]

    def place_objects(self):
        poses = self._random_poses() if self.randomize else self._fixed_poses()
        for oid, p in zip(self.object_ids, poses):
            self.gz.set_model_pose(f"object_{oid}", p)
        time.sleep(0.8)   # 落桌稳定
        return poses

    # ---------- 感知 / 判定 ----------
    def detect(self):
        res = self._call(self.cli_detect)
        if not res.success:
            return None
        data = json.loads(res.message)
        return data.get("objects") or None

    def check_success(self, oid):
        gt = self.gz.get_model_pose(f"object_{oid}")
        if gt is None:
            return False, "object_lost"
        p = gt["position"]
        ok = (abs(p[0] - PLACE_ZONE[0]) < 0.07 and abs(p[1] - PLACE_ZONE[1]) < 0.09
              and 0.6 < p[2] < TABLE_TOP + OBJECT_SIZE + 0.05)
        return ok, "ok" if ok else "missed_zone"

    # ---------- scripted 经典管线 trial ----------
    def run_scripted_trial(self):
        results = []
        objs = self.detect()
        if not objs:
            return [(oid, "fail", "detect") for oid in self.object_ids]
        for idx, obj in enumerate(sorted(objs, key=lambda o: o["id"])):
            oid = str(obj["id"])
            top = obj["position"]
            try:
                self.executor.add_object(
                    f"object_{oid}", [top[0], top[1], top[2] - OBJECT_SIZE / 2.0])
                if not self.executor.pick(top, f"object_{oid}"):
                    results.append((oid, "fail", "pick_plan"))
                    continue
                place_xy = [PLACE_ZONE[0], PLACE_ZONE[1] + PLACE_DY * idx]
                if not self.executor.place(place_xy, obj_id=f"object_{oid}"):
                    results.append((oid, "fail", "place"))
                    continue
                ok, why = self.check_success(oid)
                results.append((oid, "success" if ok else "fail", "" if ok else why))
            except RuntimeError as e:
                results.append((oid, "fail", f"error:{str(e)[:60]}"))
        return results

    # ---------- ACT 策略 trial ----------
    def run_act_trial(self):
        try:
            res = self._call(self.cli_act, timeout=self.act_timeout)
            if not res.success:
                return [(oid, "fail", f"act:{res.message[:60]}")
                        for oid in self.object_ids]
        except RuntimeError as e:
            return [(oid, "fail", f"act:{str(e)[:60]}") for oid in self.object_ids]
        results = []
        for oid in self.object_ids:
            ok, why = self.check_success(oid)
            results.append((oid, "success" if ok else "fail", "" if ok else why))
        return results

    # ---------- 主流程 ----------
    def run(self):
        self.setup()
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        rows = []
        with open(self.csv_path, "a", newline="", encoding="utf-8") as fcsv:
            writer = csv.writer(fcsv)
            if fcsv.tell() == 0:
                writer.writerow(["trial", "object", "obj_x", "obj_y", "result",
                                 "fail_stage", "duration_s", "policy"])
            for t in range(self.n_trials):
                self.get_logger().info(
                    f"===== Trial {t + 1}/{self.n_trials} "
                    f"(policy={self.policy}, objects={self.object_ids}) =====")
                t0 = time.monotonic()
                self.place_objects()
                results = (self.run_act_trial() if self.policy == "act"
                           else self.run_scripted_trial())
                dur = time.monotonic() - t0
                for oid, result, fail_stage in results:
                    gt = self.gz.get_model_pose(f"object_{oid}") or {"position": [0, 0, 0]}
                    writer.writerow([t + 1, f"object_{oid}",
                                     f"{gt['position'][0]:.3f}", f"{gt['position'][1]:.3f}",
                                     result, fail_stage, f"{dur:.1f}", self.policy])
                    rows.append(result)
                fcsv.flush()
                self.executor.goto_home()
                if self.record:
                    try:
                        self._call(self.cli_rec_save)
                    except RuntimeError as e:
                        self.get_logger().warn(f"episode 保存失败: {e}")

        n_ok = sum(1 for r in rows if r == "success")
        self.get_logger().info(
            f"===== 汇总 [{self.policy}] {n_ok}/{len(rows)} 物体次成功 "
            f"({'固定' if not self.randomize else '随机'}位姿, "
            f"{len(self.object_ids)} 物体) =====")
        self.get_logger().info(
            f"失败类型分布: {dict(Counter(r for r in rows if r != 'success'))}")
        self.get_logger().info(f"明细: {self.csv_path}")


def main():
    rclpy.init()
    runner = TrialRunner()
    try:
        runner.run()
    finally:
        runner.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
