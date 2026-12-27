# System 2 · 用一句话驱动单轴仿真

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

System 2 由 RPent 编排自然语言任务。RPent 根据用户指令和每站的实测结果选择下一步。默认使用 ros2_control、JTC Effort 和单轴 ACT 模型。

```text
一句话 → RPent → MotionClient → /policy/move_to → System 1 → System 0
```

## 运行

从仓库根目录开始。新工作区先按 [主说明](../README.md) 运行 `pixi install --locked` 和 `scripts/setup_policy_env.sh`。以下命令都用本机的单轴仿真和随仓库提供的 ACT 权重。

```bash
# 在仓库根目录运行

# 首次安装需要网络，离线验收无需模型凭据
scripts/setup_rpent_env.sh
pixi run --locked verify-rpent

# 使用本机已登录的 Codex，逐条运行自然语言任务
pixi run --locked demo-control --instruction '先去 3 米，再回到 1 米，最后走到 10 米'
pixi run --locked demo-control --instruction '先到 2 米，再退回 0 米'

# 也可以让验收程序调用真实模型，自动逐站核对这两句
pixi run --locked verify-rpent --online
```

省略 `--instruction` 时，演示只运行 System 1 和 System 0。真实模型需要可用网络和相应的模型权限，会产生模型用量。日志与 JSON 汇总在本地 `artifacts/rpent/`，同名测试重新运行会更新记录。

### 依赖和后端

- 工作区继续用 Pixi CPython 3.14、ROS 2 Jazzy、JTC 4.43.1 和 LeRobot 0.7.1。上游 [RPent 0.1.0 的依赖声明](https://github.com/RLinf/RPent/blob/0c60ab6d068e797420188115e8d7774d4d0b92ac/pyproject.toml) 要求 Python ≥3.10 且 <3.13。[安装脚本](../scripts/setup_rpent_env.sh) 用 uv 在 `.rpent-venv` 单独安装 Python 3.11 的依赖。[版本清单](../scripts/rpent-requirements.txt) 固定源码提交和依赖，Codex CLI wheel 针对 macOS arm64。
- 最初完整 `[planner]` 安装时，本机 uv 索引返回 `openai-codex was not found in the package registry`。保留原始日志（`artifacts/rpent/install.log`）。当前安装脚本使用官方源码包和带 SHA256 的 PyPI SDK、CLI wheel，安装核心及所用的 API 和 Codex 规划依赖，没有安装机器人组件或其他代理后端。
- 默认 `RPENT_MODEL=codex` 使用上游 [CodexPlanner](https://github.com/RLinf/RPent/blob/0c60ab6d068e797420188115e8d7774d4d0b92ac/rpent/planner/codex.py)，复用 Codex 登录和模型配置。可用 `codex login status` 确认登录。启用只读沙箱和临时工作目录，推理档位用本机模型支持的 medium。该后端通过 RPent 的本机 MCP 服务调工具。
- 如已配置兼容的工具调用 API，设置 `RPENT_MODEL=openai-chat:<模型名>` 和对应提供商的环境变量，如 `OPENAI_API_KEY`、`OPENAI_BASE_URL`。可用 `RPENT_BASE_URL` 显式指定服务地址。这个入口调用上游 `build_api_model` 和 [ApiAgentLoop](https://github.com/RLinf/RPent/blob/0c60ab6d068e797420188115e8d7774d4d0b92ac/rpent/planner/api_loop.py)。本机真实联网验收使用 Codex，未测试第三方端点。
- 离线测试只用 [FunctionModel](../scripts/rpent_offline.py) 提供模型回复。RPent 仍负责调用循环、参数验证、工具分发和 `finish`。第二条回复前会检查上一条工具结果有实际到位记录。预期目标和故障输入仅在[验收脚本](../scripts/verify_rpent.py)中，运行时不解析句子里的数值。

## 一次 move_to 如何完成

1. [规划器](../scripts/rpent_planner.py) 每轮建立一个无记忆的 `Toolkit(memory=None)`，保留上游 `finish`，只注册一个运动工具 `move_to(position_m: float)`。用 `Planner.solve` 直接驱动工具，仿真生命周期由已有启动器管理，无需再用 Runner 创建机器人或 RobotSpec。
2. 工具只接受单轴 ACT 训练覆盖范围内的有限绝对位置，含 0 和 10 m。这是本示例工具的输入边界。
3. [本机进程间通信](../scripts/rpent_task.py) 用私有双向管道传递 JSON。RPent 进程不导入 ROS。MotionClient 调用 System 1 的 [`/policy/move_to`](../src/robot_policy_interfaces/action/MoveTo.action)，由 ROS 2 Action 的 UUID 匹配反馈、取消和结果。
4. System 1 用与本站匹配的控制帧检查到位。[GoalMonitor](../src/robot_policy_demo/robot_policy_demo/goal_monitor.py) 要求位置误差 ≤ 0.01 m 且速度绝对值 ≤ 0.01 m/s，连续保持 0.5 秒。100 Hz 下需要连续 51 条反馈。每站调用 `SetMotion(false)`，等到保持模式的实测反馈仍满足位置和速度容差才返回成功。等待模型决定下一站时，执行端继续保持。
5. 规划器根据单站结果决定下一步，模型调用 `finish` 结束编排。

每轮最多 8 次工具调用，含 `finish`。整轮默认 240 秒，可用 `--task-timeout` 修改。单站最多等待 90 秒，同时受整轮剩余时间限制。拒绝、执行失败、超时、取消或规划器断开会结束本轮。取消走 Action，由 System 1 调用 `/scheduler/stop`。无目标句柄或状态未知时用 `/policy/stop`（Trigger）兜底。超时后的清理最多额外等待 2 秒接收取消终态，必要时再等 2 秒接收兜底停止回复。若无法确认保持，报告“执行状态未知”。失败记录里的 `actual_m` 是最近一次有效测量，无反馈时为空。

### MoveTo 协议

| 方向 | 内容 |
| --- | --- |
| 目标 | `position_m` 为单轴绝对位置。服务端拒绝越界、非有限值以及正在执行时的第二个目标 |
| 反馈 | `control_tick`、`position`、`velocity` 来自执行端。Action 允许订阅进度，RPent 只等待终态 |
| 结果 | ROS 2 返回成功、取消或中止。结果附带 `holding`、`has_position`、`actual_position`、`reason`。没有有效测量时，工具返回的 `actual_m` 为空 |

每次请求有独立 UUID。System 1 也用它区分异步推理，旧推理返回时不能替换新轨迹。System 0 沿用原有控制拍和轨迹接口，不需要了解 UUID。

## 如何读结果

`MOVE_RESULT` 是单站结果。`RPENT_REPORT.model_finish` 只记录模型如何结束，`moves` 逐项记录实际调用，`holding` 表示执行端是否确认保持。在线入口不会独立推断应有的完整路线，退出码 0 表示已请求的运动都到位、模型报告成功、保持已确认。只有给定预期序列的验收脚本才会判定有无漏站、重复或乱序。

## 数字路线回归

[回归脚本](../scripts/verify_goals.py)通过 MotionClient 依次调用同一 Action，每站确认到位并保持后才发下一站。无需安装 RPent。默认用 ros2_control 和 JTC Effort，也可传入控制参数或切换到 Python 执行端。

```sh
pixi run --locked verify-goals --goals 3 1 10
pixi run --locked verify-goals --system0 python --goals 3 1 10
```

## 本次 Action 验收

真实 CodexPlanner（`artifacts/move-action/real-acceptance.json`） 和 离线模型回复（`artifacts/move-action/offline-acceptance.json`） 都经过 RPent 工具分发、ROS 2 Action、LeRobot ACT 和 JTC Effort。下表是一次本机运行，耗时从客户端发起目标算到收到保持确认，不含模型思考时间。

| 目标 | 实际位置 | 单站耗时 | 终态 |
| --- | ---: | ---: | --- |
| 3 m | 2.99836 m | 18.27 s | 成功并保持 |
| 1 m | 1.00437 m | 12.96 s | 成功并保持 |
| 10 m | 9.99453 m | 50.72 s | 成功并保持 |

第二条指令（`artifacts/move-action/real-alternate.log`）只触发两次移动，到达 1.99939 和 0.00141 m。第二站超时（`artifacts/move-action/second-timeout.log`）时最后一次有效测量为 1.56348 m，确认保持后结束，没有下发 10 m。漏掉中间站的脚本虽然返回了模型成功，仍被验收程序识别。11 m 输入在工具层被拒绝，没有生成运动目标。

[独立 Action 检查](../scripts/verify_move_action.py)可在不启动 RPent 的情况下验证反馈 UUID、忙碌拒绝、取消终态和停止后拒绝新目标。执行以下命令可重跑。部分运行在控制器退出时会打印 `pal_statistics` 线程的 ROS 上下文错误，出现在终态记录之后。

```sh
pixi run --locked build-jtc
pixi run --locked bash -c 'source install/setup.bash && python scripts/verify_move_action.py --system0 ros2_control'
```
