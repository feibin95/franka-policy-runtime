# Franka Policy Runtime

[![Core checks](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml/badge.svg)](https://github.com/feibin95/franka-policy-runtime/actions/workflows/core.yml)　[抓碗视频](docs/media/black-bowl.mp4) · [中断恢复视频](docs/media/recovery.mp4) · [运行证据](docs/evidence/runtime/) · [快速验证](#快速验证)

一个运行在 Apple Silicon 上的机器人策略执行系统。用户给出中文任务，RPent 观察场景并选择工具，SmolWAM 生成动作，Franka 在 LIBERO / MuJoCo 中完成抓放。

> 把盘子和小烤盅之间的黑碗放到盘子上。

<p align="center">
  <img src="docs/media/black-bowl.gif" width="640" alt="左侧为主相机，右侧为腕部相机。Franka 抓起目标黑碗并移至盘子上方。">
</p>

这次仿真调用了 **9 次策略推理，执行 74 步动作，完成 1,850 次底层控制更新**。LIBERO 返回成功。[工具实参](docs/evidence/runtime/normal/dialog.json) · [控制器记录](docs/evidence/runtime/normal/call-1/B/00/report.json)

## 从指令到控制

![RPent 选择工具，SmolWAM 生成动作，ros2_control 管理控制器。相机、状态和回执提供反馈。](docs/figures/runtime.svg)

| 层次 | 主要实现 | 代码入口 |
| --- | --- | --- |
| System 2 · 任务 | 区分观察、预测与执行。中断后重新检查现场，只允许对剩余目标恢复一次。 | [工具分发](scripts/phase09e/planner.py) · [恢复条件](scripts/phase09d/recovery.py) |
| System 1 · 策略 | 异步预取 16 × 7 动作块，按已提交步号裁剪过期前缀，检查计划分歧与夹爪开合。 | [SmolWAM 适配](scripts/wam/driver.py) · [动作调度](src/robot_policy_demo/robot_policy_demo/libero_runtime.py) |
| System 0 · 执行 | 每次接收一条末端增量和夹爪指令，检查代次与步号。支持在回合边界更换控制后端。 | [单步执行](src/robot_policy_demo/robot_policy_demo/arm_execution.py) · [控制桥](scripts/phase11c/backend.py) |

## 三个工程问题

**推理赶不上动作怎么办？** 每步覆盖 50 ms 仿真时间。调度器根据近期延迟提前请求，最多提前 7 步。在同一黑碗初态 00 上，异步执行的累计等队列时间从 **1.587 s 降至 0.553 s**。两次都完成任务，分别用了 74 步和 73 步。这里统计首动作之后的等待，不能直接当作整轮提速比例。[三组配对结果](docs/phase11f.md) · [原始耗时摘录](docs/evidence/scheduling.json)

**换控制器后，模型看到的状态还一样吗？** 同样沿基座 X 轴移动 5 mm，50 ms 后，原生 OSC、KDL + JTC、CRISP OSC 分别移动了 **0.529、0.239、0.532 mm**。策略在下一拍看到的机械臂位置已经不同。[位移曲线](docs/media/step-response.png) · [回放与闭环对照](docs/phase11e.md)

**停止指令与推理结果同时到达怎么办？** 一次中断试验中，系统在收到停止请求 **2.118 ms** 后禁止接收新动作，**488.404 ms** 后确认已停止。期间返回的预测没有被执行。另一次实验故意扣住第 5 步的回执，通过只读查询确认已执行，避免重复移动。[事件时间线](docs/evidence/runtime/cancel-running/events-1.jsonl) · [超时与取消处理](scripts/phase12/control.py)

## 快速验证

使用 Python 3.12 即可复核已归档的仿真记录。第一条检查命令只用标准库，无需 ROS、模型权重或密钥。

```bash
git clone https://github.com/feibin95/franka-policy-runtime.git
cd franka-policy-runtime
python3 -B -m scripts.phase12.verify
```

预期末行是 `Verified 9 archived runs, 14 calls, 978 steps, 24450 ticks.` 其中包含主动中断、超时和未完成的任务。验证通过表示记录符合各自的预期行为。

运行轻量单元测试，覆盖控制、调度、执行回执与故障处理。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
./scripts/check_core.sh
```

## 实验范围

- [运行记录与证据边界](docs/evidence/runtime/) · [现场恢复](docs/phase09d.md) · [取消与回执核对](docs/stage12_runtime_reliability.md)
- [仿真环境与依赖](docs/phase06.md) · [SmolWAM 模型配置](docs/smolwam.md) · [RPent 交互入口](docs/phase09e.md)
- [单轴控制、早期策略与实验索引](EXPERIMENTS.md) · [Python / C++ 历史对照](v2/README.md)

以上结果来自 Mac M4 Pro 上的仿真。完整联调另需 ROS 2 Jazzy、LIBERO 资产、SmolWAM 权重和已配置的规划模型。小样本用于定位系统行为。环境成功不保证物体松爪后持续稳定，软件停止时序也不能作为真机急停指标。
