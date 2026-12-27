> 历史实验记录。以下 demo 命令与节点图描述当时的三节点版本。现在的默认启动入口和验收命令见[当前 README](../README.md)。

# ROS 2 单轴仿真 · 第二阶段，异步推理与动作切换

机器人从 0 米走向 10 米。每走一步，Robot 都报告实际位置。默认发出第 5 步就请求采样，Policy 计算下一块时，机器人仍按 20 Hz 继续走。新块到达后，Scheduler 立即取消旧块里还没发出去的动作。

当前主线只有三个 Python 节点。**只用于本机单轴仿真**。独立 Execution Guard 暂时退出主线，第七阶段再评估必要的保护措施。原有[四节点同步演示和故障测试](guarded-demo.md)保留，不能与主线混用同一 ROS 域。真实 VLA 和 C++ 项目未改动。

## System 0 单轴动力学实验

在工作区根目录运行 `pixi run --locked verify-dynamics`。这个实验单独驱动 [SingleAxisDynamics](../src/robot_policy_demo/robot_policy_demo/single_axis_dynamics.py)。默认质量 1 kg，从静止开始，依次施加 +1 N、0 N、−1 N。每步推进 0.01 秒仿真时间，先更新速度，再用新速度更新位置。逐步日志写入 `artifacts/single-axis-dynamics.log`，每行的力作用于刚结束的 10 ms。下方 ROS 演示使用原有的相对位移指令。

### 从 0 m 跟踪到 1 m

在工作区根目录运行以下命令。第一条运行独立测试，第二条按 100 Hz 运行 8 秒，并通过本机的 uv 加载 Matplotlib 绘图。

```sh
pixi run --locked verify-system0
pixi run --locked demo-system0
```

每个 10 ms 周期读取位置和速度，由 [PDController](../src/robot_policy_demo/robot_policy_demo/pd_controller.py) 计算 `F = kp * (target_position - position) - kd * velocity`，再由[控制循环](../src/robot_policy_demo/robot_policy_demo/system0.py) 写入力并推进动力学一步。对照实验使用两个从静止开始的 1 kg 物体，目标均为 1 m，Kp 均为 4。纯 P 取 Kd = 0，PD 取 Kd = 4。

实测纯 P 第一次峰值出现在 1.57 s，位置约 2.00 m。PD 从 3.68 s 到实验结束始终满足位置误差 ≤ 0.01 m、速度绝对值 ≤ 0.01 m/s。三幅曲线保存在 `artifacts/system0-response.png`。逐步数据在 `artifacts/system0-response.csv`，每行的位置和速度是该步终点值，力作用于刚结束的 10 ms；初始行记录静止状态。

## 先跑一个能看见切换的例子

在 Mac 上从仓库根目录运行，按 Ctrl+C 退出。演示到达目标后会保持位置，性能测试在首次到达目标时结束。

```sh
pixi install --locked
pixi run --locked demo --inference-delay-ms 200
```

默认延迟为 0 ms。这里设置 200 ms，更容易观察推理期间旧动作继续执行。Policy 使用单调时钟和定时回调模拟等待，期间照常处理消息、每 200 ms 发心跳。规则计算本身很轻，接入真实阻塞模型时仍需独立推理任务。

```mermaid
flowchart LR
    S[Action Scheduler] -->|请求新观测| R[Sim Robot]
    R -->|采样位置和累计步数| P[Policy Adapter]
    P -->|预测 50 步| S
    S -->|每拍最多发一步| R
    R -.->|实际执行反馈| M[可选的性能统计脚本]
```

## 新块到了，在路上的那一步怎么办？

假设 A5 执行完就采到了 B 的观测，位置为 0.05 米。B 返回时，A9 已经发出，A10 还在队列。

```text
旧块 A     A5  │ A6   A7   A8   A9 │ A10
              │                在路上   取消
新块 B    采样 │ B1   B2   B3   B4 │ B5   B6  …  B14
              └── 已经发出，跳过 ──┘  ↑ 下一拍从这里走
```

1. B 到达时，Scheduler 立即取消尚未发出的 A10。已发的 A9 留在原来的指令流中，下一拍就能发 B 的动作。
2. **跳过步数 = 切换时累计已发送步数 − Robot 采集 B 观测时的累计实际执行步数**。两项都从本次 reset 开始计算。这里是 9 − 5 = 4。若到 A6 后才采样，就跳 3 步。
3. 从原预测取 `B[skip:skip+10]`。本例从 B5 开始，最多选到 B14。若跳过后没有可用动作，就请求新观测。

日志 `SWITCH request=2 skipped=4 cancelled=1 selected=10 sent=9` 表示新块跳过 4 步，旧块撤掉 1 步，新选最多 10 步，累计已发 9 步。这里假设同一指令流按序执行。即使 A9 仍在路上，也会排在 B5 前面。

这次 Mac 上的 200 ms 实验还出现了另一种情况。Scheduler 发完 A5 就请求观测，但请求和动作走不同话题，Robot 采样时只执行到 A4，位置是 0.04 米。切换时已发 9 步，所以跳过 9 − 4 = 5 步，从 B6 接上。整次实验中，68 次切换跳过 4 步，43 次跳过 5 步。这就是为什么要保留采样时的实际步数，不能写死跳过 4 步。

**发送和执行分开统计。** Scheduler 不订阅逐步反馈，启动、发下一步、请求采样和切换都无需回执。Robot 在采样时把真实累计步数写进观测，Policy 随动作块原样带回。性能脚本另行订阅执行反馈来测量真实速度。

## 谁决定何时采样

[Scheduler](../src/robot_policy_demo/robot_policy_demo/direct_scheduler.py) 决定何时请求。每次最多等一份新预测。[Robot](../src/robot_policy_demo/robot_policy_demo/direct_robot.py) 在同一次采样里记录位置和累计步数。[Policy](../src/robot_policy_demo/robot_policy_demo/policy_adapter.py) 按这帧生成动作。

| Scheduler 参数 | 请求时机 |
| --- | --- |
| `--trigger-mode async --low-watermark 5`（默认） | 每发一步检查一次，未发送的动作剩余不超过 5 步就请求 |
| `--trigger-mode sync` | 发完最后一步就请求 |
| `--trigger-mode fixed_rate --inference-frequency 2` | 定时尝试请求。已有请求或新窗口尚未发出第一步时跳过该拍 |

Robot 默认 `--observation-mode completion`，沿用旧参数名，在三节点模式中表示收到请求就采样。也可用 `--observation-mode periodic --observation-frequency 2` 等下一帧定频采样。做性能对照时保持默认，避免额外采样等待。

## 消息与停止行为

为保留本实验的代次字段，历史实验使用 `DirectPlanningObservation`、`DirectActionChunk` 和 `DirectExecutionFeedback`。当前主线的观测、动作和执行报告均已移除代次。

| 话题 | 内容 |
| --- | --- |
| `/robot/observation_request` | Scheduler 发代次和请求编号。编号 0 表示停止 |
| `/robot/planning_observation` | Robot 发原始 ROS 时间、位置、代次、请求编号和采样时累计步数。另发原始位置到 `/robot/observation` |
| `/policy/action_chunk` | Policy 原样携带采样信息、预测序列和推理计时。每块最多规划 0.5 米，默认 50 步 |
| `/robot/command` | Scheduler 直接发单步，保留原观测时间。`source_index` 是原预测下标，`action_index` 是选中窗口下标，均从 0 开始 |
| `/robot/execution_feedback` | Robot 移动后发[反馈](../src/robot_policy_interfaces/msg/DirectExecutionFeedback.msg)。含代次、请求、观测和块 ID、原下标、本窗口实际累计步数、计划步数、同代累计步数、位置、实际执行时间 |

队列耗尽就等新块，不重复最后一步。原观测的 3 秒 ROS 规划期限仍然有效，Scheduler 不再设置逐步反馈超时。Robot 保留尚可能被在途指令引用的采样记录，因此新观测先到也不会覆盖旧指令的依据。

若指令丢失或被 Robot 拒绝，发送数可能领先实际步数，后续动作可能无法对齐。当前没有自动补发或恢复机制。这个假设只适用于本阶段的正常单轴仿真。

在另一终端进入同一工作区，替换为演示打印的域号。停止和复位是软件请求，无法撤回已经执行的动作。reset 保留当前位置、更新代次并重新采样，旧推理结果不能启动新一轮。

```sh
pixi run --locked bash
source install/setup.bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /robot/execution_feedback
# 停止旁听后可单独调用
ros2 service call /scheduler/stop std_srvs/srv/Trigger '{}'
ros2 service call /scheduler/reset std_srvs/srv/Trigger '{}'
```

当前没有独立许可、持续心跳看门狗或硬件急停。若采样请求本身丢失且从未收到规划帧，可能等待到手动 reset。原版 Guard 保持原协议，未接入异步主线。

## 验收与性能对照

```sh
pixi run --locked verify-switch
pixi run --locked benchmark-inference --jobs 12
```

本阶段只验正常流程。`verify-switch` 控制消息到达顺序，在完全不发送逐步反馈的情况下验证同步发完再采样、异步提前采样和立即切换。`benchmark-inference` 启动三个真实 ROS 节点，逐步核对位置和执行序号。报告写入 `artifacts/`。

故障注入单独保留在 `verify-direct-faults`，留到第七阶段。旧四节点的调度和故障回归入口见[旧版说明](guarded-demo.md)，都不会随上述命令运行。

性能报告 `inference-benchmark.json` 使用同机单调时钟。任务时间从首帧采集到首次到达 10 米，频率按首末执行间隔计算。跨块间隔包含正常的 50 ms 控制周期。报告另含每轮实际步数、原预测下标、推理耗时、心跳及执行间隔分布和原始记录。

### Mac 实测

同机并行运行 12 个独立 ROS 域，每种配置跑一次。每次都实际执行了 1000 步，到达 10 米。预测 50 步，每次最多选 10 步，控制频率 20 Hz，异步水位为 5。每对数字均按同步 / 异步排列。

| 设置延迟 | 实际执行频率（Hz） | 跨块平均间隔（ms） | 完成时间（秒） |
| ---: | ---: | ---: | ---: |
| 0 ms | 20.00 / 20.00 | 51.0 / 49.8 | 50.00 / 50.03 |
| 100 ms | 16.69 / 20.00 | 153.0 / 50.2 | 60.01 / 50.10 |
| 200 ms | 14.32 / 20.00 | 249.8 / 50.1 | 69.99 / 50.19 |
| 400 ms | 11.16 / 15.42 | 450.2 / 199.8 | 89.99 / 65.25 |
| 800 ms | 7.73 / 9.57 | 849.8 / 600.0 | 130.06 / 105.26 |
| 1200 ms | 5.92 / 6.94 | 1248.8 / 1001.3 | 170.01 / 145.25 |

剩余 5 步按 20 Hz 可覆盖约 250 ms 的推理等待。推理再慢，队列仍可能耗尽。以上是规则策略模拟延迟的单次测量，不能推算真实 VLA 的吞吐量。
