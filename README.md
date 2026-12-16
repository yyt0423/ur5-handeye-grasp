# UR5 视觉抓取系统 / UR5 Vision-based Grasping System

> ChArUco 手眼标定 + 点云 6D 位姿估计 + MoveIt2 运动规划 + LeRobot ACT 模仿学习，基于 ROS 2 Humble / Gazebo 仿真。

>!-- ![demo](docs/assets/demo.gif) -->

## 核心指标 / Key Metrics

| 指标 | 目标 | 实测 | 复现命令 |
|---|---|---|---|
| 手眼标定平移误差 | < 2 cm | - | `ros2 run ur5_handeye calibrate` |
| 6D 位姿估计误差（ICP） | < 1 cm / < 10 度 | - | `python3 scripts/eval_icp.py` |
| 固定位姿 pick 成功率 | >= 9/10 | - | `python3 scripts/grasp_test.py --mode fixed` |
| 随机位姿 pick 成功率 | >= 7/10 | - | `python3 scripts/grasp_test.py --mode random` |
| ACT 策略成功率 | >= 5/10 | - | `python3 scripts/eval_act.py` |
| 环境复现时间 | <= 30 min | - | `bash setup.sh` |

## 系统架构 / Architecture

```mermaid
flowchart LR
A[Gazebo 仿真] --> B[RGB-D 相机]
B --> C[ChArUco 检测]
C --> D["手眼标定 T_cam2base"]
B --> E[点云预处理]
E --> F[ICP 6D  位姿]
D --> G[抓取位姿变换]
F --> G
G --> H[MoveIt2 规则]
H --> I[UR5 执行]
I --> J[LeRobot 数据采集]
J --> K[ACT 策略训练]
K --> I

```
## 开发路线 / Roadmap

- [x] W1 仓库 + 环境自检
- [x] W2 MoveIt -> Gazebo 跑通
- [x] W3 workcell 细化 / 相机图像发布 10.6 Hz / ChArUco 离线检测 0.13 px
- [ ] W4-W5 标定数据集准备 + 检测鲁棒性（多视角）
- [ ] W6 标定数据集 >= 15 组（含 depth 图）
- [ ] W7 手眼标定 < 2cm
- [ ] W8 检测 -> 抓取位姿 -> 规划场景
- [ ] W9 pick 序列 >= 9/10
- [ ] W10 端到端 + 随机位姿 >= 7/10
- [ ] W11 点云 + 6D 位姿 I（ICP）
- [ ] W12 6D 位姿 II（marker-free）+ 多物
- [ ] W13 交付 v1.0
- [ ] W14-W16 LeRobot 数据采集 + ACT 训练部署

## 环境 / Requirements

- Ubuntu 22.04 / ROS 2 Humble
- Gazebo Classic 11
- Python 3.10
- MoveIt2 / OpenCV / Open3D

## 快速开始 / Quick Start

```bash 
git clone https://github.com/yyt0423/ur5-handeye-grasp.git 
cd ur5-handeye-grasp 
python3 src/ur5_vision_workcell/scripts/gen_assets.py
colcon build --symlink-install
source install/setup.bash
python3 scripts/env_check.py 

```
## 开发日志
逐周记录（踩坑过程）：[docs/progress.md](docs/progress.md)
## License

MIT