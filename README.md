# Franka Policy Runtime

**同一句指令，机械臂可能需要动两次、一次，也可能一次都不用动。** 这个项目让仿真 Franka 看桌面决定下一件要做什么，放好一件再看一次。

> 帮我整理桌面，把碗放到盘子上，酒瓶放回酒架，已经放好的东西不用动。

<p align="center">
  <a href="docs/evidence/goal-pair/continuous.mp4"><img src="docs/evidence/goal-pair/preview.gif" width="500" alt="同一个仿真回合里，Franka 把碗放到盘子上，空爪退开，再把酒瓶横放到酒架上。"></a>
</p>

**[连续原片 · 16.1 秒](docs/evidence/goal-pair/continuous.mp4)**　[查看相机画面与规划记录](docs/evidence/goal-pair/)　[快速验证](#快速验证)　[![Core checks](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml/badge.svg)](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml)

上图为 2 倍速预览。原片按仿真时间录制，保留全部 321 步，省去模型计算时仿真静止的等待。两次抓放都由 SmolWAM 生成动作，中间有一段固定的空爪退让。全程只初始化一次。

## 换个起点，规划会变吗？

| 用户开口时的桌面 | 规划器依次请求 | 实际结果 |
| --- | --- | --- |
| 两件都没放好 | 碗 → 酒瓶 | 两件放稳 |
| 碗已在盘中 | 只放酒瓶 | 酒瓶归架，碗仍在盘中 |
| 酒瓶已归架 | 只放碗 | 初态 00 放碗失败，初态 01 成功 |
| 两件都已就位 | 观察后结束 | 0 次运动调用，步号停在 321 |

最后一行最能说明规划层做了什么。录像结束后，新开一个对话，给它同一句话和当时的画面。规划器[看图后直接结束](docs/evidence/goal-pair/repeat/plan.json)，没有再次启动策略。反过来，选对目标也可能抓放失败。[逐次结果与失败记录](docs/evidence/goal-pair/cases.json) · [把整句英文直接交给策略的对照](docs/evidence/goal-pair/#直接让策略听整句会怎样)

## 从指令到控制

![规划层选择剩余目标，策略层用相机与机器人状态预测动作，控制层执行并反馈。](docs/figures/runtime.svg)

| 层 | 录像里的工作 |
| --- | --- |
| [Planning · System 2](scripts/goal_pair/planner.py) | RPent 先看现场，选择一个目标。等执行反馈和新照片回来，再决定下一步。 |
| [Policy · System 1](scripts/goal_pair/scene.py) | SmolWAM 根据单件指令、双相机和机械臂状态预测 16 步动作。调度器逐步取用，目标完成时丢弃余下动作。 |
| [Control · System 0](src/robot_policy_demo/robot_policy_demo/arm_execution.py) | 每 50 ms 仿真时间执行一次末端增量与夹爪指令。LIBERO 的 OSC 驱动 Franka，MuJoCo 返回新状态。 |

这是在一个 LIBERO-Goal 场景里组合两项已有技能的实验。完成条件要求碗与酒瓶**同时**位于各自目的地、脱离夹爪并连续稳定 5 步。[原生单任务对照与组合判据](docs/evidence/goal-pair/#如何判定放好)

## 如果动作被打断

[双物体实验](docs/evidence/tabletop/)使用 SmolWAM 生成动作。第 147 步，测试程序在抓黄油前打断了执行。规划器重新看图，确认奶油奶酪盒仍在篮里，只重试黄油。第 250 步，LIBERO 判定两件入篮。

[中断与恢复原片](docs/media/tabletop-interrupt-raw.mp4) · [异步推理与控制器对照](docs/engineering.md) · [九次运行记录](docs/evidence/runtime/) · [更多实验](EXPERIMENTS.md)

## 快速验证

用 Python 3.12 核对归档的规划回执、视频指纹、动作顺序和终态，无需模型、密钥或 ROS。

```bash
git clone https://github.com/feibin95/franka-policy-runtime.git
cd franka-policy-runtime
python3 -B -m scripts.goal_pair.verify docs/evidence/goal-pair --showcase
python3 -B -m scripts.phase12.verify
```

[重新运行桌面整理](docs/evidence/goal-pair/#复现) · [运行双物体恢复实验](docs/evidence/tabletop/#复现)

<details>
<summary>运行轻量单元测试</summary>

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
./scripts/check_core.sh
```

测试覆盖控制、调度、执行回执、故障处理和演示记录校验。

</details>
