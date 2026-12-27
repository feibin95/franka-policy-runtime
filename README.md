# Franka Policy Runtime

让仿真机械臂根据中文指令整理桌面。它会先问清收拾范围，每次操作后重新看现场，遇到中断时判断还剩什么。

[![Core checks](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml/badge.svg)](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml)　[完整演示](docs/media/tabletop-interrupt.mp4) · [逐步记录](docs/evidence/tabletop/) · [快速验证](#快速验证)

> **用户**　帮我整理一下桌面。<br>
> **机器人**　你想把桌上的哪些东西放到哪里？<br>
> **用户**　把奶油奶酪盒和黄油都收进篮子里。

<p align="center">
  <a href="docs/media/tabletop-interrupt.mp4"><img src="docs/media/tabletop-interrupt.gif" width="800" alt="仿真演示。规划器追问范围，确认两件物品，先收奶油奶酪盒。拿黄油时测试程序注入中断，规划器重新核实现场，仅重试黄油。"></a>
</p>

**第 147 步，测试程序在机械臂抓到黄油前中断了动作。** 规划器收到新画面和执行结果，给出了下一步决定。

> 奶油奶酪盒已放稳。实拍中黄油仍在罐头前方，篮口可见，夹爪是空的；我只重试黄油。

它从当前姿态继续，只为黄油重新生成动作。整个回合没有重置。

| 同样的两句用户指令 | 规划器实际调用的目标 | 仿真结果 |
| --- | --- | --- |
| [正常执行](docs/media/tabletop.mp4) | 奶油奶酪盒 → 黄油 | 第 256 步两件入篮 |
| [注入一次中断](docs/media/tabletop-interrupt.mp4) | 奶油奶酪盒 → 黄油（中断）→ 黄油 | 第 250 步两件入篮 |

两次均由 LIBERO 判定成功。环境在黄油进入篮子时就结束了，无法确认它随后是否放稳。[未剪接录像、现场图与两次失败记录](docs/evidence/tabletop/)

## 从指令到控制

![Planning 下达单件指令，Policy 选择下一步，Control 驱动机械臂。策略逐步获取反馈，规划器逐件获取结果。](docs/figures/runtime.svg)

**两个反馈循环，分别回答两个问题。** 手臂还在动时，策略根据相机和机器人状态更新接下来的动作。一次操作结束或中断后，规划器根据新画面和结果决定继续、重试还是停止。

| 模块 | 在这次演示里做了什么 | 实现 |
| --- | --- | --- |
| **Planning** · System 2 | 追问、看图、选择顺序，核对剩余目标 | [RPent 工具](scripts/phase09e/planner.py) · [恢复条件](scripts/phase09d/recovery.py) |
| **Policy** · System 1 | 将单件指令、双相机画面和机器人状态转换成动作块，逐步下发 | [SmolWAM](scripts/wam/driver.py) · [调度器](src/robot_policy_demo/robot_policy_demo/libero_runtime.py) |
| **Control** · System 0 | 执行末端增量和夹爪命令，返回每一步的执行结果 | [执行接口](src/robot_policy_demo/robot_policy_demo/arm_execution.py) · [ros2_control 与 OSC](scripts/phase11c/backend.py) |

在[整句直推实验](docs/smolwam.md)里，策略拿到完整的标准英文指令也能完成两件入篮。这里展示的规划能力是**澄清用户意图、根据现场分步决策、从中断处继续**。当前任务限定在固定的双物体仿真场景，恢复最多一次。

## 快速验证

克隆后用 Python 3.12 核对演示的相机图、工具调用、动作步数与回执。只读取已归档记录，无需 ROS、模型或密钥。

```bash
git clone https://github.com/feibin95/franka-policy-runtime.git
cd franka-policy-runtime
python3 -B -m scripts.phase12.verify
```

[运行真实桌面实验](docs/evidence/tabletop/#复现) · [异步调度、控制器对照与停止时序](docs/engineering.md) · [故障回归记录](docs/evidence/runtime/) · [更多实验与环境配置](EXPERIMENTS.md)

<details>
<summary>运行轻量单元测试</summary>

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
./scripts/check_core.sh
```

测试覆盖控制、调度、执行回执与故障处理。完整仿真另需 [LIBERO 环境](docs/phase06.md)、[策略权重](docs/smolwam.md)、[规划模型](docs/phase09e.md) 和 [ROS 2 控制桥](docs/phase11c6.md)。

</details>
