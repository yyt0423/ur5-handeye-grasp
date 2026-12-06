# progress.md —— 每周日晚 5 行进度 + 1 条「最难问题」（16 周 = 16 条面试故事）

> 格式：`W## ｜ 日期 ｜ 完成了什么（≤3条） ｜ 验收结果 ｜ 下周计划`
> 「最难问题」单独记在最下面，写清：现象 → 定位过程 → 根因 → 解法 → 收获。

## 周进度

| 周 | 日期 | 完成 | 验收 | 下周计划 |
|---|---|---|---|---|
| W1 | 11.30-12.6 | ① 环境自检全绿（ROS 2 Humble + Gazebo 11.10.2 + MoveIt 2）；② workcell 资产生成（8 个贴图/DAE）；③ 双包管线代码入库，colcon 10 包通过；④ pymoveit2 3.0.0 接口适配 | env_check 全绿；首个功能提交 17eed15 | W2：MoveIt → Gazebo 跑通 |
| W2 | 12.7-12.13 | | | |
| W3 | 12.14-12.20 | | | |
| W4 | 12.21-12.27 | | | |
| W5 | 12.28-1.3 | | | |
| W6 | 1.4-1.10 | | | |
| W7 | 1.11-1.17 | | | |
| W8 | 1.18-1.24 | | | |
| W9 | 1.25-1.31 | | | |
| W10 | 2.1-2.7 | | | |
| W11 | 2.8-2.14 | | | |
| W12 | 2.15-2.21 | | | |
| W13 | 2.22-2.28 | | | |
| W14 | 3.1-3.7 | | | |
| W15 | 3.8-3.14 | | | |
| W16 | 3.15-3.21 | | | |

## 本周最难的问题

> 每条按六段写：现象 / 定位过程 / 根因 / 解法 / 影响面 / 收获。

### 001｜W1｜pymoveit2 根本没有 humble 分支，代码里的调用参数在任何 release 里都不存在

- 现象：1：按最初参考的命令 `git clone -b humble pymoveit2` 直接失败，报 `Remote branch humble not found`； 2：改成 main 之后，`MoveIt2(interface_node=...)` 又报 `unexpected keyword argument`。 3：顺带清掉一个 numpy 兼容坑：apt 的 transforms3d 0.3.1 内部调用已被移除的 `np.float`，在 numpy 1.26 下 import 即崩。

- 定位过程：1：`git ls-remote --heads` 列出全部分支，只有 main/dev 和各发行版 CI 分支，从来没有 humble； 2：用 `git show <tag>:pymoveit2/moveit2.py` 逐个 tag 比对签名； 3：发现初版代码里的 `interface_node=`、`quat=`、`blocking=` 在**任何**版本都不存在，说明这段是 "理想化写法" 而非真实 API。

- 根因：上游库改用 tag + 发行版 CI 分支发布，教程里的分支名已过期；代码则是照着想象写的接口，从来没有被真实库验证过。

- 解法：1：pin 3.0.0（humble 时代 API），`interface_node=`→`node=`、`quat=`→`quat_xyzw=`、去掉 `blocking` 改调 `wait_until_executed()`； 2：action 名从裸 `follow_joint_trajectory` 改为 `joint_trajectory_controller/follow_joint_trajectory`，与 `moveit_controllers.yaml` 的 `controller_names + action_ns` 对齐。

- 影响面：不改的话编译期毫无异常，W3 之后所有依赖 TF 的节点会在 import 阶段崩，W8 抓取时三个参数名会以 TypeError 炸在运行时。

- 收获：依赖要 pin 到 "与代码实际签名核对过" 的版本，而不是文档写的版本。"接口不匹配的代价总是延后支付"—— 它不在编译期收，而是在你最需要它工作的那一周收。
