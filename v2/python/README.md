# Python 版 SmolVLA 机械臂策略执行系统

这套 ROS 2 节点让模拟机械臂从木柜拿起黑碗，放到盘子里。使用 LeRobot 官方 LIBERO 权重 `lerobot/smolvla_libero@1611e7bf8e0769ca05e39c7604fdee32a96dd82d`，固定为 FP32、seed 42、`libero_spatial` 对应任务的初始状态 0。启动时先让仿真稳定 10 步，报告只统计随后由模型驱动的步数。[官方模型卡](https://huggingface.co/lerobot/smolvla_libero)

## 运行 Python 版

策略适配、执行保护和仿真执行三个节点默认都用 Python 运行。Pixi 会先构建 ROS 消息接口，模型和模拟器复用这台 Mac 上的离线环境。

```bash
cd ~/ros2_ws/v2
pixi run --locked run-python
```

默认使用 Apple GPU（MPS）。设置 `VLA_DEVICE=cpu` 可选择 CPU。单次 GPU 回合的报告在 `artifacts/python-run/mps-episode.json`，其中 `guard` 为 `python`。同名的 `.policy.log`、`.guard.log`、`.episode.log` 分别记录三个节点的输出。运行 `pixi run --locked fault-python` 可单独复现推理超时和恢复。

ROS 使用 `v2/` 的 Pixi Python，模型和 LIBERO 使用现有实验目录 `~/Documents/Codex/expert-rl-cpu-walkthrough` 的 Python 3.12 虚拟环境、LeRobot 源码和仿真资源。两个运行环境通过本机套接字交换数据。权重与 tokenizer 在 `~/.cache/robot-vla-m1/`。要复用另一份已安装的环境，可设置 `VLA_EXPERIMENT_ROOT`，模型文件夹和视觉语言模型配置文件夹分别由 `VLA_MODEL_DIR`、`VLA_VLM_DIR` 指定。

## 一轮怎么走

1. LIBERO 同时取得场景相机、腕部相机的两张 256 × 256 RGB 图，以及 8 维状态（末端位置 3、轴角 3、两个夹爪关节位置）。仿真节点把它们与任务文字装在同一条 `/v2/observation` 消息里，附上本次许可代号、观测编号和采集时间。
2. 策略节点按权重配套的处理器做预处理和动作反归一化，模型一次预测 50 个动作，提交前 10 个到 `/v2/proposed`。每个动作是 7 个数，对应相对平移 3、相对旋转 3、夹爪控制 1。平移和旋转分量是控制器的输入量，由控制器缩放成位姿变化。
3. Guard 核对观测、响应时间、动作年龄和心跳，放行后才发布 `/v2/command`。仿真节点在每个 `env.step` 前再检查许可和观测年龄。执行完本组动作，取末步产生的图像和状态，发起下一次预测。达到任务成功条件时可以在组内提前结束。

启动或显式 reset 后，会在当前物理状态重新采图。普通回合沿用上一步产生的图像和原采集时间。等待模型时，仿真停在当前状态。

## 看懂耗时和超时

| 报告字段 | 计时范围 |
|---|---|
| 策略日志的 `inference_s` | 数据预处理、生成动作、后处理与结果回到 CPU |
| `acquired_to_command_s` | 仿真节点拿到图像与状态，直到收到 Guard 放行的动作 |
| `step_s` | 单个 LIBERO 步，包括推进物理和得到该步原始观测 |
| `chunk_execution_wall_s` | 整组实际执行，包括逐步许可检查、进程通信和仿真 |
| `to_next_observation_acquired_s` | 本轮观测就绪到下一轮观测就绪，包括中间全部计算和执行。最后一组没有下一轮 |
| `rollout_elapsed_s` | 正常或恢复后的首个有效观测就绪到最后一步返回，单独排除模型加载、预热和故障等待 |

本机运行采用 2.5 秒策略响应上限。Guard 从收到观测开始等待策略，每步执行时还会检查原观测是否超过 3.5 秒。策略和 Guard 每 0.2 秒分别发送心跳和许可，有效期 0.8 秒。启动加载和预热有单独的等待时间。

`fault-python` 将首轮模型调用额外延迟 3 秒。测试等待 Guard 超时撤销许可，显式 reset 换发新代号，再等待旧模型结果实际到达。验收会核对旧命令数、停住前后的仿真步数、MuJoCo 时钟和机械臂状态，并用新观测把任务做完。这里的停住发生在等待首组动作期间。

## 跟读 Python 闭环

**先跟一组正常动作。** 运行 `run-python`，在 `artifacts/python-run/mps-episode.guard.log` 里找第一条 `ACTION_FORWARDED`，再打开 JSON 的 `rounds[0]`。前者表示 Guard 放行了一组动作，后者记录仿真实际走了多少步。相同的许可代号和观测编号能把两处记录对起来。

| 带着什么问题读 | 代码入口 |
|---|---|
| 哪些消息把策略、Guard 和仿真连起来？ | [消息定义](../interfaces/msg) 和 [策略节点](policy_node.py) |
| 谁订阅观测、放行动作、管理超时？ | [Python Guard](guard_node.py) 的 `on_observation`、`on_proposal` 和 `watchdog` |
| 哪段代码真正调用模型或推进仿真？ | [模型与仿真工作进程](runtime_worker.py) 的 `Policy.predict` 和 `Sim.step` |
| 为什么进程消失后，已收到的动作也会停？ | [仿真执行端](episode.py) 的 `execute`、`allowed` 和 `expire_permit` |
| 怎样复现故障并验证恢复？ | [ROS 消息测试](../tests/guard_contract.py) 和 [系统验收入口](../tests/accept_python.py) |

Python Guard 通过 rclpy 接收 ROS 消息。单线程 executor 逐个调用回调，因此观测、动作和超时检查按顺序更新同一份状态。正常退出时，Guard 在关闭 ROS 之前发布零许可。进程突然退出时，仿真端依靠最后一次许可的到期时间自行停下。

**再跟一次执行途中的故障。** 下面的命令使用 Python Guard 跑正常回合、首轮响应超时、组内策略退出、组内 Guard 退出，以及 ROS 消息测试。

```bash
cd ~/ros2_ws/v2
pixi run --locked test-python
```

组内退出测试先让机械臂实际走两步，再终止本次测试启动的目标进程组。仅在这两种测试中，每次继续执行前额外等待 0.2 秒，使 0.8 秒的失联检测能在 10 步动作执行完之前生效。保护触发后会再次读取 MuJoCo 步数、时钟和机械臂状态。测试启动器随后重启目标进程，显式 reset，重新采图并完成同一任务。

打开 `artifacts/python-acceptance/python-guard-loss.json`，在 `events` 里找到 `mid_chunk_loss`。依次看 `planned`（已放行动作数）、`observed_steps`（停住前执行数）、`dropped`（丢弃数）和 `sim_time_before/after`（停住时两次取样）。再看 `reset_generation` 和 `new_observation_generation`，可以追踪恢复后的第一帧。

现行 C++ 版本及其验收见 [C++ 说明](../cpp/README.md)。历史双 Guard 对照见 [历史记录](../tests/history/guard-comparison.md)。

## 本机测量

在这台 M4 Pro 上，CPU 与 MPS 各完成了一个正常回合，均调用模型 12 次。CPU 执行 119 步，用时 10.31 秒。MPS 执行 114 步，用时 4.72 秒。每个完整组执行 10 步，观测就绪到下一轮观测就绪的中位耗时分别为 0.856 秒和 0.402 秒。以上均为墙钟时间，未计入冷启动。

固定输入时，Apple GPU 让推理约快 3 倍。闭环中还要执行动作、更新传感器，因此本次完整组约快 2.1 倍。另一条候选路径是让下一轮推理与当前动作的执行重叠。使用这种方式需要处理新动作和在途动作的衔接，故障恢复时也需要清空两代之间的缓冲。[LeRobot 的 Real-Time Chunking 说明](https://huggingface.co/docs/lerobot/en/rtc)

## 复现单独的推理对照

`tests/fixtures/black-bowl.npz` 固定两张图、状态、任务和一份随机噪声，两台设备得到完全相同的输入。分别预热 2 次，每台设备测 15 次，使用 GPU 时等待计算完成再停止计时。下面两条命令在同一台 Mac 上依次运行。

```bash
PYTORCH_ENABLE_MPS_FALLBACK=0 ~/Documents/Codex/expert-rl-cpu-walkthrough/.venv/bin/python tests/benchmark.py --device cpu
PYTORCH_ENABLE_MPS_FALLBACK=0 ~/Documents/Codex/expert-rl-cpu-walkthrough/.venv/bin/python tests/benchmark.py --device mps
```

原始对照保存在 `artifacts/benchmark/reference/`。重新测量的耗时样本和两端动作差异写入 `artifacts/benchmark/runs/`。单种子单场景的回合适合核对集成和计时，多种子任务成功率要另外评测。
