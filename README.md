# Franka Policy Runtime

一句中文指令，仿真机械臂看图排出抓取顺序，再把桌上的七件物品逐一收进篮子。

> 把桌面所有的东西都逐一放到篮子里。

<p align="center">
  <a href="docs/evidence/clear-table/continuous.mp4"><img src="docs/evidence/clear-table/preview.gif" width="740" alt="一个连续仿真回合。Franka 依次收起两只扁盒、两只罐头、牛奶、橙汁和番茄酱瓶，最后退开，露出放好七件物品的篮子。"></a>
</p>

**[观看完整录像 · 1 分 17 秒](docs/evidence/clear-table/continuous.mp4)**　[逐件核对记录](docs/evidence/clear-table/)　[快速验证](#快速验证)　[![Core checks](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml/badge.svg)](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml)

上图为 3 倍速预览。原片从空篮录到机械臂退开，只有一次初始化，全程无剪接。

## 从指令到控制

用户说了要收什么、放到哪里，没给抓取顺序。规划器看到右侧的空篮和前排的两只扁盒，决定先腾出前排，再收罐头，最后处理高盒和瓶子。[查看原始计划](docs/evidence/clear-table/plan.json)

![Planning 根据图像安排顺序，Policy 根据实时位姿生成动作，Control 执行。每步更新状态，每件核对放置结果。](docs/figures/runtime.svg)

| 哪一层 | 这段录像里，它负责什么 |
| --- | --- |
| [Planning · System 2](scripts/tabletop/plan.py) | 读取本回合第一帧，结合候选物品名称，生成一份不重不漏的七件计划。 |
| [Policy · System 1](scripts/tabletop/run.py) | 读取仿真位姿，控制接近、夹取、抬升、搬运和松爪。每件结束都复查之前放好的物品。 |
| [Control · System 0](src/robot_policy_demo/robot_policy_demo/arm_execution.py) | 每 50 ms 接收一条末端增量和夹爪指令，交给 OSC 驱动 Franka，返回物理步进结果。 |

**这次能不能继续，取决于已经放好的东西还在不在。** 第 223 步，奶油奶酪盒放稳。第 415 步，系统同时核对奶油奶酪盒和黄油。到最后一次搬运，七件都必须在篮内、脱离夹爪并保持稳定。

这段演示使用定制的 LIBERO 桌面和加宽的篮子。规划器看图排一次顺序，抓放程序使用仿真位姿和预设抓取参数。下列独立实验展示学习型策略、执行中断和恢复。

## 如果动作被打断

[双物体实验](docs/evidence/tabletop/)使用 SmolWAM 生成动作。第 147 步，测试程序在抓黄油前打断了执行。规划器重新看图，确认奶油奶酪盒仍在篮里，只重试黄油。第 250 步，LIBERO 判定两件入篮。

[中断与恢复原片](docs/media/tabletop-interrupt-raw.mp4) · [异步推理与控制器对照](docs/engineering.md) · [九次运行记录](docs/evidence/runtime/) · [更多实验](EXPERIMENTS.md)

## 快速验证

用 Python 3.12 核对归档的规划回执、视频指纹、动作顺序和终态，无需模型、密钥或 ROS。

```bash
git clone https://github.com/feibin95/franka-policy-runtime.git
cd franka-policy-runtime
python3 -B -m scripts.tabletop.verify docs/evidence/clear-table
python3 -B -m scripts.phase12.verify
```

[从一句话重新运行七件演示](docs/evidence/clear-table/#复现) · [运行双物体恢复实验](docs/evidence/tabletop/#复现)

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
