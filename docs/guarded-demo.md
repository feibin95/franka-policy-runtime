# 保留的四节点同步版本

本文只描述 `--guarded`。当前三节点主线见[首页](../README.md)。两套演示请使用不同 ROS 域。

机器人默认每秒报告两次位置，规则策略让它从 0 米走向 10 米。默认每轮预测 50 步，Action Scheduler 只选前 10 步，以 20 Hz 逐步发送。Execution Guard 检查每一步，Sim Robot 执行获准的指令。本阶段使用本机的单轴 Python 模拟。

## 第一轮从 0 米走到 0.1 米

```mermaid
flowchart LR
    R["Sim Robot"] -->|"/robot/planning_observation · x=0"| P["Policy Adapter"]
    R -->|同一条观测| G["Execution Guard"]
    P -->|"/policy/action_chunk · 50 × 0.01 米"| S["Action Scheduler<br/>前 10 步入队，舍弃后 40 步"]
    S -->|"/policy/proposed_action · 每 50 ms 一步"| G
    G -->|"/robot/command · 已检查的一步"| R
    P -.->|"/policy/heartbeat"| G
    G -.->|"/execution/permit"| S
    G -.->|"/execution/permit"| R
```

1. **Policy 规划。** 每块最多规划 0.5 米，按 `chunk_size` 生成相对位移。预计到达目标后，余下各步填零。每条规划观测只生成一个块，观测 ID 和块 ID 都取原始观测的纳秒时间戳。
2. **Scheduler 选步和定时发布。** 取前 `min(块长度, execution_horizon)` 步入 FIFO。队列忙时拒收新块，已接收的观测不能重播。基于单调时钟的 ROS 2 Timer 按 `control_frequency` 每拍最多发一步。
3. **Guard 逐步放行。** 十步共用原始观测 Header，序号为 0 至 9，`action_count=10`。Guard 核对当前轮次、规划期限、心跳、位移和顺序，第 10 步通过就结束本轮等待。
4. **Robot 改变位置。** Robot 再次检查许可、观测和序号。第一轮走到 0.1 米，执行完成后的第一条观测触发重新规划。20 Hz 是队列有动作时的发布频率。十步占约 0.5 秒的调度周期，定频采样若恰好早于最后一步，就要等下一帧。实际执行间隔还受传输和回调调度影响。

日志中 `predicted=50 selected=10 trimmed=40` 表示正常截取。若发出 4 步后收到 STOP，另记 `CHUNK_DROPPED reason=GUARD_STOPPED remaining=6`。实际走了几步，以 Sim Robot 的执行日志为准。

## 在 Mac 上运行

此工作区用 Pixi 锁定 macOS 14 或更新版本、Apple Silicon 和 ROS 2 Jazzy 的依赖。在含 `pixi.toml` 的工作区根目录运行。[Pixi 安装说明](https://pixi.sh/latest/installation/)

```sh
pixi install --locked
pixi run --locked demo --guarded
```

演示会构建两个 ROS 包、启动四个节点，并在 Policy 心跳可用后调用 reset。默认约 100 轮规划走到 10 米，按 Ctrl+C 结束。下列命令可切回原来每轮走 0.5 米的五步示例。

```sh
pixi run --locked demo --guarded --chunk-size 5 --execution-horizon 5 --control-frequency 20
```

块长度和调度步数分别支持 1 至 50。采集观测、策略计算、传输和逐步放行共用 3 秒规划期限，Robot 在执行每一步前也检查该期限。

| 命令 | 验证内容 |
| --- | --- |
| `pixi run --locked build-demo` | 生成消息并构建四个节点 |
| `pixi run --locked verify-scheduler` | 验证两种观测模式及 50 选 10、5 选 5 的发布、间隔、队列和仿真位置，并验证调度故障分支。报告写入 `artifacts/action-scheduler.json` |
| `pixi run --locked verify-faults` | 运行回调测试，以原来的 1 Hz 在两个独立 ROS 域回归超时、重复、reset、失联和 10 米目标保持等场景。报告写入 `artifacts/fault-verification-full.json` |
| `pixi run --locked demo-fault` | 单轮演示慢响应与心跳中断等故障 |

## 什么时候采集下一帧

当前同步模式下，Robot 收到新一代有效许可后启动首轮，之后每轮都等到最后一步实际执行完成，才送出下一条规划观测。

| 模式 | 采样时机 | 启动命令 |
| --- | --- | --- |
| 定频（默认） | 每 0.5 秒发布原始观测，执行结束后取下一帧规划 | `pixi run --locked demo --guarded` |
| 调整采样频率 | 例如每秒采集 5 次 | `pixi run --locked demo --guarded --observation-frequency 5` |
| 执行完成触发 | 获得许可后采第一帧，此后每次执行完最后一步立即采样 | `pixi run --locked demo --guarded --observation-mode completion` |

Guard 只跟踪规划观测。Robot 保留本轮规划帧的标识，执行期间的高频原始观测可以用于观察位置。Guard 放行最后一步后即结束本轮跟踪。若最后一条指令在传输中丢失，Robot 会继续等待，可通过 reset 开始新一轮。

## 接口与时效

| 接口 | ROS 类型 | 发布者 → 接收者 |
| --- | --- | --- |
| `/robot/observation` | `geometry_msgs/PointStamped` | Robot 发布每次采样，便于记录位置 |
| `/robot/planning_observation` | `geometry_msgs/PointStamped` | Robot → Policy、Guard，仅转发本轮选中的原始帧 |
| `/policy/action_chunk` | `robot_policy_interfaces/ActionChunk` | Policy → Scheduler |
| `/policy/proposed_action` | `robot_policy_interfaces/ScheduledAction` | Scheduler → Guard |
| `/robot/command` | `robot_policy_interfaces/ScheduledAction` | Guard → Robot |
| `/policy/heartbeat` | `std_msgs/Empty` | Policy → Guard，每 0.2 秒一次 |
| `/execution/permit` | `std_msgs/Int64` | Guard → Scheduler、Robot，每 0.2 秒刷新；停止时主动发送 0 |
| `/execution/reset` | `std_srvs/Trigger` | 操作者或测试脚本请求 Guard 恢复 |

建议和指令话题沿用原名。原先订阅这两个话题的外部工具需要将消息类型从 `Vector3Stamped` 改为 `ScheduledAction`。新类型保留 Header 和位移向量，同时带有观测 ID、块 ID、序号和步数，便于分清同一观测的下一步与重复包。[块消息](../src/robot_policy_interfaces/msg/ActionChunk.msg) · [单步消息](../src/robot_policy_interfaces/msg/ScheduledAction.msg)

Guard 启动时处于 STOPPED。心跳可用且显式 reset 成功后，Guard 进入 RUNNING，许可的正数值代表本代 reset 的时间。观测必须晚于本代 reset。策略生成时间和调度发布时间仅用于诊断，后续各步一直使用最初的观测采集时间。

### 三类时间保护

| 保护 | 谁检查 | 触发条件与处理 |
| --- | --- | --- |
| Policy 心跳 | Guard | 按单调时钟连续 0.8 秒未收到心跳，进入 STOPPED 并撤销许可 |
| 规划有效期 | Guard、Robot | 从原始观测的 ROS 采集时间算起，满 3 秒时 Guard 仍有未放行的步骤，就停止并撤销许可。Robot 拒绝到期指令 |
| 执行许可 | Scheduler、Robot | 收到零许可，或最后一次许可从 DDS 发送起满 0.8 秒，Scheduler 清队列，Robot 拒绝执行。恢复需要新一代许可 |

例如在第 2 秒才收到第一步，该轮还剩 1 秒。Guard 每 50 ms 巡检，也在收到动作时检查。即使 Policy 只发心跳、Scheduler 中途卡住，Guard 仍能发现本轮到期。

### 单轮如何防重

Guard 只记录最新观测 ID 和当前轮次。新规划必须晚于 reset 和上一轮，第一步确定块 ID 和步数，后续只接受同一块的下一个序号。完成后清空当前轮次，保留最新 ID，防止旧观测重新开启一轮。

提前到达或来源不匹配的动作直接拒绝。若跨话题乱序导致缺步，整轮可能到期，需要 reset。旧轮次的迟到动作只会被拒绝。Scheduler 和 Robot 各自维护一份许可，Guard 失联后，最后一份许可可能还有剩余有效期。[单轮校验](../src/robot_policy_demo/robot_policy_demo/protocol.py) · [公共许可逻辑](../src/robot_policy_demo/robot_policy_demo/execution_permit.py)

## 阅读和调试

源码可按数据流顺序阅读：[规则策略](../src/robot_policy_demo/robot_policy_demo/policy_adapter.py) → [动作调度](../src/robot_policy_demo/robot_policy_demo/action_scheduler.py) → [逐步放行](../src/robot_policy_demo/robot_policy_demo/execution_guard.py) → [模拟执行](../src/robot_policy_demo/robot_policy_demo/sim_robot.py)。[调度验收脚本](../scripts/verify_scheduler.py) · [故障回归脚本](../scripts/verify_faults.py)

要旁听某一拍的消息，在第二个终端进入同一工作区，用演示打印的域号替换下面的 173。

```sh
pixi run --locked bash
source install/setup.bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /policy/proposed_action
```

项目保留了加入调度节点前的三节点基线报告和原始证据，用于历史对照。[三节点测试报告](test_report.md) · [工程验收报告](acceptance.md) · [历史原始记录](evidence/v1-acceptance.json)

本阶段验证同机、可信发布者、单轴离散位移。位移幅度由规则策略限制，Guard 和 Robot 检查数值有限性及消息有效性。连续运动的制动、碰撞保护和实体机器人需要独立验收。
