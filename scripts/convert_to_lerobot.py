#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W14：episode 数据（npz + mp4）→ LeRobotDataset v2.x。
在 lerobot 的独立 venv 里运行（不要在 ROS 环境装 lerobot）：

  source ~/venvs/lerobot/bin/activate
  python scripts/convert_to_lerobot.py \
      --episodes ~/ur5-vision-grasp/data/episodes \
      --out ~/datasets/ur5_pick --fps 15

数据约定（与 episode_recorder.py 对齐）：
  observation.images.camera_top : RGB 视频（直接复用 rgb.mp4）
  observation.state             : [joints(6), gripper(1)] = 7 维
  action                        : 下一拍的 6 关节目标位置（位置增量式专家）
  task                          : "pick the cube"

⚠ 库迭代极快：本脚本按 lerobot==0.3.x（LeRobotDataset v2.1）写主路径，
  并对 0.4+/新 API（save_episode）做了分支。报错时优先：
  1) pip show lerobot 确认版本；
  2) 翻 lerobot/examples 里的 convert/record 脚本对照字段名；
  3) 数据格式本质 = parquet(states/actions) + mp4(videos) + meta，字段见下。
"""
import argparse
import glob
import os
import sys

import numpy as np


def read_episode(ep_dir):
    """读取一条 episode → (frames_images list, states Nx7, actions Nx6)。
    返回 None 表示该 episode 不完整。"""
    import cv2
    states_path = os.path.join(ep_dir, "states.npz")
    video_path = os.path.join(ep_dir, "rgb.mp4")
    if not (os.path.exists(states_path) and os.path.exists(video_path)):
        return None
    data = np.load(states_path)
    joints = data["joints"]
    suction = data["suction"]
    n = min(len(joints), len(suction))
    if n < 10:
        return None
    joints, suction = joints[:n], suction[:n]

    cap = cv2.VideoCapture(video_path)
    imgs = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        imgs.append(frame)
    cap.release()
    m = min(len(imgs), n)
    if m < 10:
        return None

    states = np.concatenate([joints[:m], suction[:m, None]], axis=1).astype(np.float32)
    # action = 下一拍关节目标（最后一拍复制自身）
    actions = np.vstack([joints[1:m], joints[m - 1][None]]).astype(np.float32)
    return imgs[:m], states, actions


def convert_0_3x(episodes, out, fps, task):
    """lerobot 0.3.x：LeRobotDataset.create + add_frame + consolidate。"""
    import torch
    from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

    features = {
        "observation.images.camera_top": {
            "dtype": "video", "shape": (480, 640, 3), "names": None},
        "observation.state": {
            "dtype": "float32", "shape": (7,), "names": None},
        "action": {
            "dtype": "float32", "shape": (6,), "names": None},
    }
    dataset = LeRobotDataset.create(
        repo_id=out, fps=fps, features=features,
        image_writer_threads=4, image_writer_processes=0)

    ep_dirs = sorted(glob.glob(os.path.join(episodes, "ep_*")))
    n_used = 0
    for ep in ep_dirs:
        item = read_episode(ep)
        if item is None:
            print(f"  跳过（不完整）: {ep}")
            continue
        imgs, states, actions = item
        for t in range(len(imgs)):
            frame = {
                "observation.images.camera_top": torch.from_numpy(imgs[t]),
                "observation.state": torch.from_numpy(states[t]),
                "action": torch.from_numpy(actions[t]),
                "task": task,
            }
            dataset.add_frame(frame)
        dataset.consolidate(run_compute_sam=False)
        n_used += 1
        print(f"  已转换: {ep} ({len(imgs)} 帧)")
    print(f"完成：{n_used} 条 episode → {out}")
    return n_used


def convert_new_api(episodes, out, fps, task):
    """lerobot 0.4+：save_episode。字段名以你安装版本的源码为准。"""
    import torch
    from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

    dataset = LeRobotDataset.create(
        repo_id=out, fps=fps,
        features={
            "observation.images.camera_top": {"dtype": "video", "shape": (480, 640, 3)},
            "observation.state": {"dtype": "float32", "shape": (7,)},
            "action": {"dtype": "float32", "shape": (6,)},
        })
    ep_dirs = sorted(glob.glob(os.path.join(episodes, "ep_*")))
    n_used = 0
    for ep in ep_dirs:
        item = read_episode(ep)
        if item is None:
            continue
        imgs, states, actions = item
        frames = []
        for t in range(len(imgs)):
            frames.append({
                "observation.images.camera_top": torch.from_numpy(imgs[t]),
                "observation.state": torch.from_numpy(states[t]),
                "action": torch.from_numpy(actions[t]),
            })
        dataset.save_episode(frames, episode_tasks=[task])
        n_used += 1
        print(f"  已转换: {ep}")
    print(f"完成：{n_used} 条 episode → {out}")
    return n_used


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--task", default="pick the cube")
    args = ap.parse_args()

    try:
        import lerobot  # noqa: F401
    except ImportError:
        sys.exit("未找到 lerobot：请先 source ~/venvs/lerobot/bin/activate")

    import lerobot
    print(f"lerobot 版本: {getattr(lerobot, '__version__', '?')}")
    from lerobot.common.datasets.lerobot_dataset import LeRobotDataset  # noqa: F401

    if hasattr(LeRobotDataset, "add_frame"):
        convert_0_3x(args.episodes, args.out, args.fps, args.task)
    else:
        convert_new_api(args.episodes, args.out, args.fps, args.task)


if __name__ == "__main__":
    main()
