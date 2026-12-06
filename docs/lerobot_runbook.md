# LeRobot 跑通手册（W14–W16）

> 原则：LeRobot **绝不装进 ROS 环境**，独立 venv；数据全部走文件交换（npz/mp4）。
> 库迭代极快：先 pin 版本，命令以你安装版本的官方文档为准。

## W14-1 独立环境

```bash
python3 -m venv ~/venvs/lerobot
source ~/venvs/lerobot/bin/activate
pip install -U pip
# pin 版本（0.3.3 = LeRobotDataset v2.1 时代；装不上就 pip install lerobot 再按官方文档调整）
pip install "lerobot[pusht]"==0.3.3   # 或 pip install lerobot==0.3.3
python -c "import lerobot; print(lerobot.__version__)"
```

## W14-2 内置环境全流程（pusht / aloha-sim）

```bash
# 录数据（用键盘遥操作或内置 scripted policy，按当前版本文档）
python lerobot/scripts/record.py \
  --robot.type=... --robot.task=pusht ...        # ← 参数以 pinned 版本 README 为准
# 训练 ACT（本机太弱 → 用 Colab，见下）
python lerobot/scripts/train.py ...              # 新版本: lerobot-train
# 评估
python lerobot/scripts/eval.py ...
```

要求：内置示例拿到**训练曲线 + eval 可视化截图**，存 `docs/`。

## W14-3 Colab 训练 ACT（T4，小时级）

Colab 单元格（示意，按 pinned 版本 API 调整）：

```python
!git clone https://github.com/huggingface/lerobot.git && cd lerobot && pip install -e .
!pip install "lerobot[act]"

from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
from lerobot.common.policies.act.configuration_act import ACTConfig
from lerobot.scripts.train import train

cfg = ACTConfig()   # 输入维度/相机 key/动作维度要与你的 dataset 一致
train(...)          # 或使用 CLI: !python train.py ... 
# 训练完下载 checkpoint 到 WSL: policy.pt
```

## W14-4 自采数据转换（本仓库脚本）

```bash
# ROS 环境的 episode 数据在 ~/ur5-vision-grasp/data/episodes/（run_trials 已存 ≥50 条）
source ~/venvs/lerobot/bin/activate
cd ~/ur5-vision-grasp
python scripts/convert_to_lerobot.py \
  --episodes data/episodes --out ~/datasets/ur5_pick --fps 15
python - <<'PY'
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset("~/datasets/ur5_pick")
print(len(ds), ds[0].keys())   # 能加载 + 回放可视化即通过
PY
```

## W15-1 导出 ONNX（在 lerobot venv 里做，不要污染 ROS 环境）

```python
# 在 lerobot venv 中运行；输入/输出契约见 act_inference_node.py 文件头注释
import torch
from lerobot.common.policies.act.modeling_act import ACTPolicy
policy = ACTPolicy.from_pretrained("<your-checkpoint-dir>")
policy.eval()

class Wrap(torch.nn.Module):
    def __init__(self, p):
        super().__init__(); self.p = p
    def forward(self, image, state):
        batch = {"observation.image": image, "observation.state": state}
        return self.p.model(batch)["action"] if isinstance(self.p.model(batch), dict) else self.p.model(batch)

img = torch.zeros(1, 3, 224, 224); st = torch.zeros(1, 7)
torch.onnx.export(Wrap(policy).eval(), (img, st), "act.onnx",
                  input_names=["image", "state"], output_names=["actions"],
                  opset_version=14, dynamic_axes={})
```

> 如果 API 对不上：翻 pinned 版本的 `modeling_act.py`，找到 forward 的 batch 字典键名照改。
> 本质只有三件事：图像 [1,3,224,224]（0~1 RGB）、状态 [1,7]、输出 [1,T,6] 关节位置。

## W15-2 部署回 ROS

```bash
pip3 install onnxruntime   # ROS 环境装（装完跑一遍 scripts/env_check.py 确认 numpy 没被升级）
ros2 run ur5_vision_grasp act_inference_node --ros-args \
  -p policy_path:=~/ur5-vision-grasp/data/act.onnx
# 另开终端触发一次推理执行：
ros2 service call /act/run std_srvs/srv/Trigger {}
```

## W16 关账清单

- [ ] 博客③《从经典管线到模仿学习》发布
- [ ] README 增加 LeRobot 章节 + 对比表（scripted 9/10 vs ACT x/10）
- [ ] 视频补「学习策略 vs 经典管线」对比段
- [ ] 简历 v1.2 数字三方一致（README=视频=简历）
- [ ] tag v1.0，面试卡片更新
