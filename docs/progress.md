# progress.md —— 每周日晚 5 行进度 + 1 条「最难问题」（16 周 = 16 条面试故事）

> 格式：`W## ｜ 日期 ｜ 完成了什么（≤3条） ｜ 验收结果 ｜ 下周计划`
> 「最难问题」单独记在最下面，写清：现象 → 定位过程 → 根因 → 解法 → 收获。

## 周进度

| 周 | 日期 | 完成 | 验收 | 下周计划 |
|---|---|---|---|---|
| W1 | 11.30-12.6 | 1：环境自检全绿（ROS 2 Humble + Gazebo 11.10.2 + MoveIt 2）；2：workcell 资产生成（8 个贴图/DAE）；3： 双包管线代码入库，colcon 10 包通过；4： pymoveit2 3.0.0 接口适配 | env_check 全绿；首个功能提交 17eed15 | W2：MoveIt → Gazebo 跑通 |
| W2 | 12.7-12.13 | 1： 重写装配链：`ur5_workcell.urdf.xacro` 不再 include `ur.urdf.xacro`，改为直连 `ur_macro.xacro` 自行实例化 `ur_robot`，消除 launch 向 xacro 注入 9 个不存在键名（被静默忽略）的问题；2： 打通 MoveIt→Gazebo 执行链路：删除资源冲突的 `joint_group_position_controller` spawner，启动时序改为 `OnProcessExit(spawn_entity)` 后拉起两个控制器，消除控制器激活前的关节自由下落窗口；3： SRDF 碰撞矩阵补全至 29 条、修正 `calib_board_link` 支架侵入腕部的几何、RViz 改用官方 `view_robot.rviz` 模板 | MoveIt Plan→Execute 成功，`/joint_states` 由 home `[0,-1.57,0,-1.57,0,0]` 变为 `[-0.156,-1.832,1.525,3.449,0.156,0.000]`，`check_state_validity` 返回 `valid=True`（无接触对），RViz 与 Gazebo 姿态一致；commit 42667b1 | W3：workcell 细化 / 相机图像发布 / ChArUco 离线检测 |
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


### 002｜W2｜RViz 里整张桌子变红、机械臂横躺在桌面上——真正的原因是 UR5 的零位根本不是竖直

- 现象：启动后 RViz 里机械臂横躺在桌面上，整张桌子显示为碰撞红色，`MotionPlanning` 面板 `Global Status` 一度报错；`/joint_states` 六关节读数接近全 0，`check_state_validity` 返回 `valid=False`，报出 `table_link↔suction_cup`、`wrist_2_link↔table_link`、`wrist_3_link↔table_link` 共 4 对接触，接触点集中在 `x≈1.14–1.18, z≈0.73–0.76`（桌面远端边缘）。

- 定位过程：1：先怀疑控制器没激活、重力把机械臂拽倒，核对 `list_controllers` 后 `joint_trajectory_controller` 与 `joint_state_broadcaster` 均为 active，排除； 2：再怀疑红色是旧窗口残留，重启后依旧复现，排除； 3：改用 TF 定量测量，`tf2_echo world base_link` 得 `[0.350, 0.000, 0.780]`（底座位置正确），`base_link→tool0` 得 `[0.817, 0.191, -0.044]`——关键在于 `0.817` 恰好等于上臂 0.425 + 前臂 0.39225 = 0.81725，且 z 为负； 4：据此反推，六关节全 0 时两臂是水平前伸、末端在底座下方 4.4 cm，对应世界高度 0.736，而桌面高 0.76，末端天生插进桌子 2.4 cm。

- 根因：UR5 的零位语义是两臂水平前伸，而不是竖直站立；竖直向上（candle pose）需要 `shoulder_lift=-1.5708`、`wrist_1=-1.5708`。初版 `initial_positions.yaml` 六项全写 0，等于让机械臂一上电就把手腕戳进桌面。另一个独立 bug 叠加：`calib_board_joint` 的 origin 为 `z=-0.1265`，盒体又以 `z=-0.05` 为中心、长 0.10，两者叠加后支架实际占据 tool0 的 -0.1265 到 -0.2265，而 `wrist_2_link` 在法兰后方 0.177，产生与姿态无关的恒定 1.3 cm 穿透。

- 解法：1：`initial_positions.yaml` 改为 `shoulder_lift_joint: -1.5708`、`wrist_1_joint: -1.5708`，其余保持 0，SRDF 的 `home` group_state 同步； 2：`calib_board_joint` 的 origin 改为 `0 0 0`，支架盒体尺寸改为 `0.03 0.03 0.1265`、中心 `z=-0.06325`（visual 与 collision 各一处），板面 mesh 的 `z=-0.1265` 保持不动； 3：重启后核验 `base_link→tool0` 竖直化、`valid=True`。

- 影响面：不改的话，任何从零位启动的仿真都会在初始化阶段就把末端插进桌面，导致 W3 之后所有相机视野检查、W8 抓取位姿采样全部建立在一个物理上不成立的初始状态上；而标定板的恒定量穿透会让 `valid=True` 永远拿不到，MoveIt 的 `Plan` 会持续返回失败，却报不出明确原因。

- 收获：机器人学里「零位」是一个必须显式确认的语义，不能默认等于「看起来正常站立的姿态」。判断姿态问题不要靠肉眼读图，要靠 `tf2_echo` 把位移量算出来，再用连杆长度去对——`0.817 = 0.425 + 0.39225` 这一个等式比任何截图都可靠。同理，`check_state_validity` 不套用 SRDF 的 `disable_collisions`，它报的接触对里既有真穿透也有已禁用的对儿，必须结合几何去分辨。

