# SmolVLA 机械臂策略执行系统

> `artifacts/` 为本地生成的实验文件，未随仓库发布。

让模拟机械臂从木柜拿起黑碗，放到盘子上。同一个任务有两套完整实现。在本机从 `~/ros2_ws/v2` 运行以下命令。

| 版本 | 读代码 | 跑一个回合 | 跑完整验收 |
| --- | --- | --- | --- |
| Python · 默认使用 Apple GPU（MPS） | [Python 版说明](python/README.md) | `pixi run --locked run-python` | `pixi run --locked test-python` |
| C++ · LibTorch CPU 推理 | [C++ 版说明](cpp/README.md) | `pixi run --locked run-cpp` | `pixi run --locked test-cpp` |

## 跟一组动作读代码

两版都有三个 ROS 2 节点。仿真执行端采集两路图像和机械臂状态，策略用 SmolVLA 预测一组动作。Guard 核对动作对应的观测、代号和时间，检查通过后放行。执行端每走一步都会再查许可，再用新的观测开始下一轮。

| 想看哪一环 | Python | C++ |
| --- | --- | --- |
| 策略怎样算出动作 | [策略节点](python/policy_node.py) · [模型推理](python/runtime_worker.py) | [策略节点](cpp/nodes/policy_node.cpp) · [模型推理](cpp/policy/policy.cpp) |
| Guard 怎样放行、超时和复位 | [Python Guard](python/guard_node.py) | [C++ Guard](cpp/guard/src/execution_guard.cpp) |
| 谁查许可、谁推进仿真 | [逐步执行](python/episode.py) · [LIBERO 环境](python/runtime_worker.py) | [逐步执行](cpp/nodes/episode.cpp) · [MuJoCo 环境](cpp/sim/sim.cpp) |

[interfaces/](interfaces/) 存两版共用的 ROS 消息。[tests/](tests/) 存验收脚本、固定输入、Guard 消息测试和跨语言对照。运行产生的报告与离线资产在 `artifacts/`，构建产物由 Pixi、CMake 和 colcon 放在 `.pixi/`、`build/`、`install/` 和 `log/`。

## 运行和验收记录

| 版本 | 最近一次正常回合 | 最近一次验收 |
| --- | --- | --- |
| Python | MPS 回合（`artifacts/python-run/mps-episode.json`） | 验收汇总（`artifacts/python-acceptance/summary.json`） |
| C++ | CPU 回合（`artifacts/cpp-run/episode.json`） | 验收汇总（`artifacts/cpp-acceptance/summary.json`） |

`test-python` 和 `test-cpp` 分别运行正常回合、三个故障恢复场景和同一套 Guard 消息测试。`test-cpp` 还会比较两种实现算出的动作，并把一条固定动作轨迹交给两套仿真回放。正常回合每轮重新推理，回放使用预先记录的动作。

要单独观察 Python 推理超时，可运行 `pixi run --locked fault-python`。设置 `VLA_DEVICE=cpu` 可以用 CPU 跑 Python 版。重新导出 C++ 模型和场景资产使用 `pixi run --locked prepare-cpp`，单独构建使用 `pixi run --locked build-cpp`。本机已有的模型资产可直接复用。

早期实验曾保持 Python 策略与仿真相同，只切换 Guard 来比较两种实现。实验设置和报告保存在[双 Guard 历史对照](tests/history/guard-comparison.md)。
