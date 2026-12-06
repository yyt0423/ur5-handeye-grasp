#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W1：环境自检。全绿 = 环境冲突清零。

用法：
  cd ~/ur5-vision-grasp && source install/setup.bash
  python3 scripts/env_check.py

关键版本（计划红线）：
  cv2    == 4.5.4   （apt 的 python3-opencv；不要 pip 装 opencv）
  numpy  == 1.26.4 （pip；装 open3d/onnxruntime 后重跑本脚本确认没被升级）
"""
import os
import shutil
import subprocess
import sys

OK, BAD, WARN = "✅", "❌", "⚠️ "


def check(name, fn, required=True):
    try:
        detail = fn()
        return (name, OK, str(detail))
    except Exception as e:
        return (name, BAD if required else WARN, str(e)[:120])


def main():
    results = []

    def must(cond, msg):
        if not cond:
            raise Exception(msg)
        return msg

    results.append(check("python>=3.10", lambda: must(
        sys.version_info >= (3, 10), sys.version.split()[0])))

    results.append(check("ROS_DISTRO=humble", lambda: must(
        os.environ.get("ROS_DISTRO") == "humble",
        os.environ.get("ROS_DISTRO") or "未 source /opt/ros/humble/setup.bash")))

    def mod(name, attr=None):
        m = __import__(name)
        if attr:
            getattr(m, attr)
        return getattr(m, "__version__", "ok")

    results.append(check("rclpy", lambda: mod("rclpy")))
    results.append(check("tf2_ros", lambda: mod("tf2_ros")))
    results.append(check("cv_bridge", lambda: mod("cv_bridge")))
    results.append(check("cv2 == 4.5.4 (apt)", lambda: must(
        mod("cv2").startswith("4.5.4"), f"cv2={mod('cv2')}（pip 装错了 opencv？卸掉 pip 版）")))
    def aruco_ok():
        # __import__("cv2.aruco") 返回的是顶层 cv2，必须显式导入子模块再取属性
        import cv2.aruco as aruco_mod
        getattr(aruco_mod, "CharucoBoard_create")
        return "ok"

    results.append(check("cv2.aruco 可用", aruco_ok))
    results.append(check("numpy == 1.26.4", lambda: must(
        mod("numpy").startswith("1.26.4"), f"numpy={mod('numpy')}")))
    results.append(check("transforms3d", lambda: mod("transforms3d")))
    results.append(check("open3d (W11 起需要)", lambda: mod("open3d"), required=False))
    results.append(check("yaml", lambda: mod("yaml")))
    results.append(check("gazebo_msgs", lambda: mod("gazebo_msgs")))
    results.append(check("moveit_msgs", lambda: mod("moveit_msgs")))
    results.append(check("controller_manager_msgs", lambda: mod("controller_manager_msgs")))
    results.append(check("pymoveit2 (colcon 装的)", lambda: mod("pymoveit2")))

    def pkg(name):
        from ament_index_python.packages import get_package_share_directory
        return os.path.basename(get_package_share_directory(name))

    results.append(check("ur_description 包", lambda: pkg("ur_description")))
    results.append(check("两个工作区包已安装", lambda: pkg("ur5_vision_workcell")
                         + " / " + pkg("ur5_vision_grasp")))

    def gz():
        p = shutil.which("gzserver")
        if not p:
            raise Exception("找不到 gzserver（apt 装 gazebo-ros-pkgs）")
        out = subprocess.run(["gzserver", "--version"], capture_output=True, text=True)
        return out.stdout.strip().splitlines()[0] if out.stdout else "ok"

    results.append(check("Gazebo Classic (gzserver)", gz))
    results.append(check("colcon", lambda: must(shutil.which("colcon"), "没装")))

    print("\n===== 环境自检 =====")
    n_bad = 0
    for name, flag, detail in results:
        print(f" {flag} {name:<38} {detail}")
        if flag == BAD:
            n_bad += 1
    print("=====================")
    if n_bad:
        print(f"❗ {n_bad} 项未过 —— 按操作手册 W1 卡壳速查处理后再继续")
        sys.exit(1)
    print("全绿 ✅  可以开工")


if __name__ == "__main__":
    main()
