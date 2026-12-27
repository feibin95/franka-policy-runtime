# 单轴实验与历次仿真记录

[返回项目首页](README.md) · 本页保留各阶段实验时的配置和命令。文中的 `artifacts/` 均为本地生成路径，精选公开记录见[运行证据](docs/evidence/runtime/)。

单轴主线默认用 LeRobot 0.7.1 的 `PolicyRunner` 运行随项目提供的 [LeRobot ACT 单轴模型](src/robot_policy_demo/models/axis-act/)。System 2 由 RPent 编排任务，System 1 执行单站运动、根据实测反馈确认到位并异步生成候选轨迹，System 0 独占正在执行的轨迹并以 100 Hz 闭环控制。用 `--instruction` 启动 [RPent 自然语言任务](docs/rpent.md)。省略该参数时只运行下两层，默认持续跟踪 10 m。

![System 2 决定下一站，System 1 生成轨迹并确认到位，System 0 闭环执行](docs/figures/system-architecture.svg)

## 阶段 12 · 运行时可靠性

[取消、超时、回执核对与一次现场恢复](docs/stage12_runtime_reliability.md)。运行 `bash scripts/phase12/check.sh` 做离线回归。09E 保留默认同步 OSC，执行中单独输入“停”可取消当前仿真任务。

## 阶段 11F · SmolWAM 异步交接

[复现命令、逐步证据与回退](docs/phase11f.md) · 本机回合和视频（`artifacts/phase11f/run-8rczXJwJ/index.html`）

固定原生 OSC。异步实验沿用 16 步预测、动态预取上限 7 步，按已提交步号裁剪并核对夹爪变化。实测缺少可替换的共同未来动作，本次无需融合。原启动默认值保留。

## 阶段 11E · 同一台 Franka 的三种控制后端

在 Mac 上用 `caffeinate -i scripts/phase11e/mac.sh` 测 5 mm 位移，运行 `caffeinate -i scripts/phase11e/paired.sh` 做同动作回放、三初态闭环和回退。三路在 00、01 触发 LIBERO 成功，在 05 均未抓起。11F 建议沿用默认 `osc`，另在 B 和 C 中优先研究 CRISP。环境报告成功时仍有夹爪接触，松爪后稳定性待验证。

[实验设计与复现](docs/phase11e.md) · 逐回合数据和九段视频（`artifacts/phase11e/paired-lLjzLZKF/index.html`）

## 阶段 11D · Franka 的连续关节轨迹与 CRISP OSC

在本机运行 `caffeinate -i scripts/phase11d/mac.sh tool --preview`，用 CRISP 执行 SmolWAM 黑碗任务。默认后端仍为 `osc`。三个常规后端都只接收当前动作。选择 `kdl-jtc` 时，每步只做一次逆解，接续上一段参考终点，段末参考速度为零。每段 50 ms，每 2 ms 更新一次。黑碗初态 00 实测同步 75 步、异步 79 步触发 LIBERO 成功。结束时夹爪仍接触碗，松爪后稳定性未确认。

[验收、命令和回退](docs/phase11d.md) · 无前瞻 JTC 实测（`artifacts/phase11c/jtc-single-u48697g8/hermite-zero/summary-hermite.json`） · CRISP 完整视频（`artifacts/phase11b/tool-jjpx6ps6/episode.mp4`）

## 阶段 11C.6 · 用 ros2_control 统一管理 Franka 手臂

同一个 LIBERO 场景只创建一个 Controller Manager。默认用末端位姿控制器接 robosuite OSC，选择 `--arm-backend kdl-jtc` 则由 KDL 计算关节目标，交给 JTC 和关节伺服。两种模式互斥，夹爪和仿真时钟沿用 LIBERO。

在这台 Mac 上用 `caffeinate -i scripts/phase11c/pair.sh` 构建并跑两条同步闭环。固定黑碗初态 00，两边均触发 LIBERO 成功。当时的异步补测中 OSC 成功，旧版 KDL + JTC 在 280 步耗尽预算。用阶段 11 的 `--jtc-profile stop` 可复现旧轨迹方式。

[11C.6 架构和验收](docs/phase11c6.md) · 本次双视频与关键步（`artifacts/phase11c/pair-JpICcFtl/index.html`） · [历史 11B 至 11C.5](docs/phase11bc.md)


## 阶段 11 · SmolWAM 异步对齐

在本机运行 `scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0`，对比黑碗同初态的同步和异步执行。异步预取上限为 7 步，队列空时暂停仿真并等待已有请求。两条路径都默认使用单帧编码和 FP32 动作推理优化。本机单块推理中位数由 448.8 降至 405.1 毫秒。阶段 11 可加 `--fp16` 做半精度实验，动作数值会改变。09E 继续默认同步。

[复现步骤、时序与局限](docs/phase11.md) · 配对时间条、原始记录和视频（`artifacts/phase11/speed-E5N16l1S/verify/index.html`）

## 阶段 09 · 看图决策、换目标与连续执行

**09E · 在同一场景里观察、预测、执行**　运行 `.rpent-venv/bin/python -m scripts.phase09e.run`，逐句输入请求。RPent 用 GPT-6.2 Sol 选择工具。SmolWAM 预览只出图，获准执行时从当前观测重新推理。黑碗三轮实测的策略步号为 0、0、74。

[09E 运行命令、限制与实测](docs/phase09e.md) · 三轮图像、调用记录和回归视频（`artifacts/phase09e/audit-QOlOErk7/index.html`）

09C、09D 和整句实验默认使用 **SmolWAM**。RPent 继续调用 `execute_vla`。若要复现早期 SmolVLA 对照，请显式传入 `--backend smolvla`。

[SmolWAM 本机接入和复现](docs/smolwam.md) · 同场景换模型、换指令的实测视频对照（`artifacts/wam/index.html`）

[09D 同一现场的一次恢复](docs/phase09d.md) · SmolWAM 恢复对照、自由选序和四段视频（`artifacts/phase09d/wam-TyfgITRn/index.html`）

[09C 单场景连续调用与复现](docs/phase09c.md) · 真实双调用视频、逐步证据和四组对照（`artifacts/phase09c/batch-KNA8tt2t/index.html`）

[09A 看图准入](docs/phase09a.md) · [09B 指令传递、实测结果与复现](docs/phase09b.md) · 黄油与奶油奶酪盒的双视频对照（`artifacts/phase09b/paired-SfgjiMlb/index.html`）

## 阶段 08 · 黑碗放盘的独立视觉检查

在阶段 07 的命令后加 `--vision-check`，RPent 输出原答复后，GPT-6.2 Sol 只看中文任务、初帧和末帧，单独写入 `vision.json`。默认关闭，LIBERO 继续判定仿真成功。

[离线与联调命令](docs/phase08.md) · 三组图片对照（`artifacts/phase08/compare-97t_id8p/index.html`） · 真实回合视频（`artifacts/phase08/rpent-401_nynx/B/00/episode.mp4`）

## 阶段 07 · 中文指令驱动黑碗放盘

RPent 用 GPT-6.2 Sol 判断请求是否匹配当前任务。匹配时调用一次 `execute_vla(instruction)`，由阶段 06 的 B 组执行。LIBERO 返回成功标志后，规划模型用中文汇报结果。

[运行命令、失败与重复执行验收](docs/phase07.md) · 成功视频（`artifacts/phase07/rpent-hodsey5_/B/00/episode.mp4`） · 一步耗尽记录（`artifacts/phase07/rpent-nblhjlgg/planner.json`）

## 阶段 06 · SmolVLA 操作 LIBERO 机械臂

在已有 Mac 实验环境中运行 `scripts/phase06/mac.sh --group B`，用真实双相机、任务文本和 8 维状态驱动 Franka 把黑碗放到盘子上。与单轴共用 System 1 推理线程和轨迹调度器，机械臂通过 LIBERO 原生相对 OSC 执行。默认单轴启动方式不变。A、B、C 三组都以 20 Hz 推进仿真，并共用现实下发间隔至少 50 ms 的规则。

[复现命令与实测结果](docs/phase06.md) · 同步成功视频（`artifacts/phase06/20hz/awake/B/00/episode.mp4`） · 异步成功视频（`artifacts/phase06/20hz/awake/C/00/episode.mp4`） · 统一节拍报告（`artifacts/phase06/20hz/awake/comparison.json`）

## 2.2 · 用同一套运行时切换策略

| 层次 | 要回答的问题 | 在本例中的职责 |
| --- | --- | --- |
| System 2 | 接下来要完成什么任务？ | RPent 根据指令和上一站实测结果决定下一步。MotionClient 调用 System 1 的单站运动 Action |
| System 1 | 为了完成当前任务，应该生成什么动作，何时更新？ | [推理线程](src/robot_policy_demo/robot_policy_demo/inference_worker.py) 用 `PolicyRunner` 运行 ACT。[ROS 主线程](src/robot_policy_demo/robot_policy_demo/policy_runtime.py) 用 `TrajectoryScheduler` 根据执行反馈发起推理和对齐候选轨迹，用 GoalMonitor 判断到位 |
| System 0 | 如何让机器人准确执行这些动作？ | 按控制时间插值、闭环控制并反馈实际运动状态。支持 ros2_control 及 Python 对照版 |

### 启动与复现

在工作区根目录执行。首次运行前，用同一套 Pixi CPython 3.14 建立项目内的 `.policy-venv`，复用 ROS 的二进制接口。独立的旧版 VLA 项目环境未改动。

```sh
pixi install --locked
scripts/setup_policy_env.sh
pixi run --locked verify-system1
scripts/setup_rpent_env.sh
pixi run --locked demo-control --instruction '先去 3 米，再回到 1 米，最后走到 10 米'
```

`verify-system1` 运行 Python、C++ 测试，加载已安装的 ACT，检查双向运动及静止漂移，在 JTC 上验证 0 → 0.12 → 0.03 m 和最终保持，再对两种执行端各测 6 档延迟。报告位于 artifacts/system1-feedback（`artifacts/system1-feedback/`）。可以用以下命令单独重跑模型测试。

```sh
pixi run --locked verify-goals --goals 0.12 0.03 --policy-path src/robot_policy_demo/models/axis-act
pixi run --locked bash -c 'source install/setup.bash && scripts/policy_python.sh scripts/verify_smolvla.py --device cpu'
pixi run --locked bash -c 'source install/setup.bash && scripts/policy_python.sh scripts/verify_smolvla.py --device mps'
```

- [模型入口](src/robot_policy_demo/robot_policy_demo/policy_adapter.py) 从本地权重和处理器构建原生 `PolicyRunner`。在 Python 3.14 下用 `draccus.decode` 解析配置，[启动脚本](scripts/policy_python.sh) 让 PyTorch 和 ROS 共用一个 OpenMP 库。
- 单轴模型的 `observation.state` 是当前实测位置，`observation.environment_state` 是目标位置，均为长度 1 的数组，单位米。模型输出 `[1, 50, 1]`，`PolicyRunner.predict` 返回的 `ActionChunk.canonical_actions` 为 `[50, 1]` 的相对位移，正负方向和单位必须与本体一致。用 `--policy-path` 指向含配置、权重和处理器的本地目录，设备用 `--device cpu` 或 `--device mps`。默认使用随包安装的 ACT。找不到模型或维度不匹配时直接报错，不切回规则。
- [SmolVLA 测试](scripts/verify_smolvla.py) 用 v2 的固定双相机观测、状态、指令和噪声，比对原版本动作。默认使用本机缓存的 `lerobot/smolvla_libero`（1611e7bf）和 SmolVLM2（4cde9d20），可用 `--model`、`--vlm` 指定本地目录。推理期间私有 ROS 话题回环应继续响应。该脚本只做离线数值验证。单轴入口拒绝七维动作，阶段 06 的 LIBERO 入口直接执行七维相对 OSC 指令。

### ACT 是怎么学会移动的

[训练脚本](scripts/train_axis_act.py) 在 0–10 m 内随机采样起点和目标，以接近目标时减速的合成轨迹作为示范。CPU 训练 1,800 步，随机种子 318，模型有 24,353 个参数。运行时只输入实际位置和目标位置，调用 LeRobot 处理器和网络。示范生成公式只在离线训练与评估中使用。原来的固定步长策略仅供早期 direct 和 Guard 回归入口使用。

默认模型已随源码提供。要复训一份独立权重并试跑，可执行以下命令。

```sh
scripts/policy_python.sh scripts/train_axis_act.py --output artifacts/system1-act/retrained --report artifacts/system1-act/retrained.json
pixi run --locked verify-goals --goals 3 1 10 --policy-path artifacts/system1-act/retrained
```

离线评估（`artifacts/system1-act/learning.json`） 每 5 步重算，直接累加预测位移，用步长除以 50 ms 估算速度。525 组均达到离线站稳条件，最大末端误差 3.01 mm。这项检查不包含动力学。完整验收使用下方 ROS 2 的实际执行状态。训练覆盖范围以外的目标和其他本体尚未验证。

### LeRobot 与 ROS 2 各自负责什么

| 运行位置 | 职责 |
| --- | --- |
| [System 1 推理线程](src/robot_policy_demo/robot_policy_demo/inference_worker.py) | 把 `ObservationSnapshot` 交给 LeRobot 的 `PolicyRunner.predict`，运行预处理、ACT 和后处理，返回 50 步相对位移 |
| [System 1 ROS 主线程](src/robot_policy_demo/robot_policy_demo/policy_runtime.py) | 接收目标和反馈，由 [TrajectoryScheduler](src/robot_policy_demo/robot_policy_demo/trajectory_scheduler.py) 判断何时采样，并把预测转换为最多 10 个定时目标 |
| System 0 执行端 | 在控制拍边界切换轨迹，独立控制本体，反馈正在执行的轨迹、剩余时间和已到期的累计目标数 |

### 同一批动作如何更新

1. 每个目标激活后，用第一帧有效反馈采样。之后根据 System 0 的 `remaining_time_s` 触发推理。耗时估计先用首次推理的往返耗时，有后续样本后改用最近最多 100 次非首次推理的最大往返耗时。提前量是估计耗时加一个动作周期，上限为 500 ms。仅在没有在途推理或待激活候选时再次采样。
2. 以采样时的实测位置为起点，先把相对位移累加成绝对位置。用当前与采样时的 `total_executed_count` 之差跳过重合步，再取最多 10 个目标，默认间隔 50 ms。
3. System 1 暂存一份候选预测，直到 System 0 反馈新轨迹已激活。如果传输时旧轨迹又跨过一个目标，就用最新累计数从同一份预测重新截取。反馈确认激活后释放候选。旧轨迹若先执行完，System 0 保持末点，参考速度归零。

推理往返用单调时钟计时，涵盖工作线程等待、计算和 ROS 取回结果。原始观测时间戳用于检查 3 秒规划有效期。ROS 2 Action 用 UUID 匹配目标和结果。System 1 在内部按代次隔离推理，切换目标时清理旧候选与计时。

## 运行

在 Apple Silicon Mac 的本工作区运行。首次运行须先执行上面的 `scripts/setup_policy_env.sh`。下面用同一条数字路线对照各控制器。绘图命令通过 uv 加载 Matplotlib。

```sh
pixi install --locked
pixi run --locked verify-goals --controller forward_position --goals 3 1 10 --inference-delay-ms 100
pixi run --locked verify-goals --controller jtc_position --goals 3 1 10 --inference-delay-ms 100
pixi run --locked verify-goals --controller jtc_effort --goals 3 1 10 --inference-delay-ms 100
pixi run --locked verify-controllers
pixi run --locked plot-controllers
```

## 2.1.3 和 2.1.4 · 运行中切换控制模式与更换仿真本体

[双关节实验与分步教程](docs/control-modes.md)　·　验收汇总（`artifacts/modes/acceptance.json`）　·　MuJoCo 实测曲线（`artifacts/modes/mujoco.png`）

```text
单轴任务    System 2 → System 1 → Forward 或 JTC ─┐
                                                 ├→ ros2_control → 自研动力学 / MuJoCo
双轴实验    直线滑轨保持速度，转轴切换位置、速度、力矩 ─┘
```

两个入口分开运行。单轴任务的控制器在启动时选定。双轴实验在同一个 Controller Manager 里实时交接，验证接口冲突、同轴互斥、双轴整组申请和旧命令清理。默认本体为 `simple`，加 `--plant mujoco` 可切换到原生 MuJoCo 仿真。

```sh
pixi run --locked verify-modes --plant mujoco
pixi run --locked verify-hardware
pixi run --locked plot-modes
pixi run --locked verify-goals --plant mujoco --controller jtc_velocity --goals 3 1 10 --inference-delay-ms 100
```

## 2.1.2 · 启动时选择控制器

```text
System 2    RPent → MotionClient
                 ↓ 当前目标                 ↑ 实测进度或失败
System 1    Policy Adapter + Action Scheduler
                 ↓ 绝对位置和相对时刻        ↑ 实际状态和轨迹进度
System 0    每次选一条路径
            ├─ Forward Position → 到点更新位置 ─┐
            ├─ JTC Position     → 三次插值位置 ─┴→ 模拟位置驱动器算力 ─┐
            └─ JTC Effort       → 三次插值 + PID 直接算力 ────────────┤
Robot                                                             ↓
                                                   同一套 1 kg 单轴动力学
```

启动时通过 [控制器配置](scripts/ros2_control_backend.py) 加载一个 `axis_controller`，只占用所选命令接口。默认 `jtc_effort`。上图与下方对照曲线保留 2.1.2 的三种配置，后续新增的速度模式见下表。

| 选项 | 官方控制器与 V2 适配 | 命令接口 | 谁计算力 |
| --- | --- | --- | --- |
| `forward_position` | 适配器按时间取点，[Forward](https://github.com/ros-controls/ros2_controllers/blob/4.43.1/forward_command_controller/src/forward_controllers_base.cpp) 转发位置。前四拍保持起点，第五拍写第一个目标 | `axis/position`，m | [模拟位置驱动器](src/single_axis_control/include/single_axis_control/plant.hpp) |
| `jtc_position` | [JTC](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html) 每 10 ms 输出三次插值位置 | `axis/position`，m | 同一模拟位置驱动器 |
| `jtc_velocity` | JTC 将下一采样点的速度前馈与当前位置误差修正相加，位置增益为 1 | `axis/velocity`，m/s | 模拟速度驱动器，`F = 4 × (v_cmd − v)` |
| `jtc_effort` | JTC 用参考位置和参考速度闭环计算力，Ki 和速度前馈系数均为零 | `axis/effort`，N | JTC 内部 PID |

[适配器](src/single_axis_control/src/controller.cpp) 复用同一套启动、换批、时效、反馈和停止逻辑。两类插件分别继承官方 Forward 和 JTC 4.43.1，关闭额外的原生命令入口。四条路径都由 [硬件插件](src/single_axis_control/src/hardware.cpp) 按上拍实际施加的力更新状态，`ExecutionFeedback.force` 从 `axis/effort` 状态接口读取，单位始终是 N。

### 为什么两个 JTC 的参考位置一样，运动却不同？

以静止起步、每 50 ms 前进 0.01 m 为例。Kp 和 Kd 都为 4。两种位置模式只把一个位置交给驱动器，驱动器采用 `F = 4 × (x_cmd − x) − 4 × v`。Effort 路径由 JTC 使用 `F = 4 × (x_ref − x) + 4 × (v_ref − v)`。下表取第一个 10 ms 控制区间。

| 控制器 | 第一拍依据 | 施加的力 |
| --- | --- | ---: |
| Forward Position | 第一个目标还未到期，位置指令保持 0 m | 0 N |
| JTC Position | 写入区间末的插值位置 0.002 m，位置驱动器的目标速度为 0 | 0.008 N |
| JTC Effort | 用区间起点的参考位置 0 m、参考速度 0.2 m/s 计算力 | 0.8 N |

位置驱动器和 Effort 路径用到了不同的参考速度。这次实验能说明这套驱动器和增益下的差异，不能推断所有机器人的力控都更快。

### 实验与回归

`verify-controllers` 先测试单轴动力学，再用 100 和 400 ms 两种模拟推理延迟分别跑三种控制器。脚本从 Controller Manager 查询实际激活的插件和独占命令接口，检查轨迹形状、施力、积分、水位、换批和末点保持。最后逐一运行 Python 和四种 ros2_control 实现，记录 800 拍和一段变速反向轨迹。`plot-controllers` 使用这份报告绘图。

实测数据（`artifacts/controllers/tracking.json`）来自同一批 10 个目标，末点为 0.10 m。每拍仿真 10 ms，末点时间为 0.50 s。下表的稳定用时从末点时刻计起，容差见下方独立控制性能一节。

| 控制器 | 0.50 s 时实际位置 | 最大过冲 | 末点后稳定用时 |
| --- | ---: | ---: | ---: |
| Forward Position | 9.94 mm | 0 mm | 2.03 s |
| JTC Position | 11.03 mm | 0 mm | 2.01 s |
| JTC Effort | 64.57 mm | 12.55 mm | 1.20 s |

三种控制器的参考位置、力、实际位置和速度（`artifacts/controllers/tracking.png`）

### 2.1 历史三站任务实测

三组仿真在本机独立 ROS 域中同时运行。任务为 3 → 1 → 10 m，模拟推理延迟 100 ms。耗时从首站确认到最终保持确认，不含启动。点击控制器名可查看该次运行日志。

| 控制器 | 第一站 (m) | 第二站 (m) | 第三站 (m) | 耗时 |
| --- | ---: | ---: | ---: | ---: |
| Forward Position（`artifacts/controllers/route-forward_position.log`） | 2.99598 | 1.00433 | 9.99583 | 354.55 s |
| JTC Position（`artifacts/controllers/route-jtc_position.log`） | 2.99655 | 1.00341 | 9.99663 | 324.96 s |
| JTC Effort（`artifacts/controllers/route-jtc_effort.log`） | 3.00105 | 0.99898 | 10.00096 | 79.26 s |

三组都确认了末站保持。另测 800 ms 推理延迟下的 0 → 0.03 → 0 m 切换、旧轨迹拒绝、断心跳后保持并锁定，均通过。本机验收汇总（`artifacts/controllers/acceptance.json`）。

### 对照与回归入口

[数字路线回归](scripts/verify_goals.py)通过 MotionClient 逐站调用同一 Action，每站确认到位并保持后才发下一站。默认使用 ros2_control 和 JTC Effort，无需安装 RPent。

```sh
pixi run --locked verify-goals --goals 3 1 10 --inference-delay-ms 100
pixi run --locked verify-jtc
pixi run --locked verify-goals --system0 python --goals 3 1 10 --inference-delay-ms 100
pixi run --locked demo --inference-delay-ms 200
pixi run --locked verify-integrated
pixi run --locked plot-trajectory
```

## 2.1.1 · 用 ros2_control 执行同一条轨迹

```text
System 2    RPent → MotionClient
                  ↓ 当前目标                  ↑ 实测进度或失败
System 1    Policy Adapter → Action Scheduler
                  ↓ 未来时刻和绝对位置         ↑ 实际状态和消费进度
System 0    轨迹适配 → 官方 JTC 三次插值 + PID
                  ↓ axis/effort (N)           ↑ axis/position、axis/velocity
Robot       C++ 单轴本体，质量 1 kg
```

**途经点速度由谁给出？** 当前策略只预测相对位移。Scheduler 选择未来目标，经过 [TimedTrajectory](src/robot_policy_interfaces/msg/TimedTrajectory.msg) 传给执行端。轨迹正式生效时，[System 0 适配器](src/single_axis_control/src/controller.cpp) 读取此刻的实际位置，补上 0 ms 锚点，端点用单边差分，内部点用中心差分。假设前两个目标是 50 ms 时到 0.01 m、100 ms 时到 0.02 m，生效时实测位置为 0.002 m，则第一个途经点的参考速度为 `(0.02 − 0.002) / 0.1 = 0.18 m/s`。若策略将来明确要求通过某个点的速度，再把这个约束加入上层消息。

[TimedTrajectoryController](src/single_axis_control/src/controller.cpp) 继承官方 JTC 4.43.1，负责接收轨迹、切换、保持、反馈和停止。它把位置、速度和时间组成 `JointTrajectory`，由 [JTC 的样条插值](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html) 和 [effort PID](https://github.com/ros-controls/ros2_controllers/blob/4.43.1/joint_trajectory_controller/src/joint_trajectory_controller.cpp) 生成控制力。只开放 V2 的轨迹入口，避免其他命令覆盖当前轨迹。插件用到了 JTC 的受保护成员，升级版本时需重新编译并验证。

[Controller Manager](src/single_axis_control/config/controllers.yaml) 以 100 Hz 驱动 read → update → write。Kp = 4、Ki = 0、Kd = 4，速度前馈为零。[本体插件](src/single_axis_control/src/hardware.cpp) 每次写入按 [10 ms 固定步长](src/single_axis_control/include/single_axis_control/plant.hpp) 先更新速度再更新位置。换批时保留实际位置和速度。最后一段保留单边斜率，到达末点时改为零速保持。下一拍 read 后发布上一拍实际状态和控制力。仿真步长固定，主机调度仍可能抖动。

### 2.1 历史验收

| 验证 | 结果 |
| --- | --- |
| 三站任务（`artifacts/jtc/sequence.log`），模拟 100 ms 推理 | 3.00104 → 0.99898 → 10.00084 m，三个到达速度的绝对值均低于 0.002 m/s，最后确认位置保持 |
| 100 ms 预取（`artifacts/jtc/fast.json`）和 400 ms 预取（`artifacts/jtc/slow.json`） | 两组各 14 项检查通过。水位 6 → 5 只触发一次，快返回跳过两步，慢返回先保持再跳过五步 |
| 同轨迹逐拍对照（`artifacts/jtc/tracking.json`） | 每版 800 拍，目标间隔 50 ms。运动段位置 RMSE 均为 27.48 mm，最大过冲均为 12.55 mm，末点后 1.20 s 进入稳定范围。另用 22 拍变速反向轨迹核对三次曲线、参考速度和力 |
| 延迟换任务（`artifacts/jtc/delayed-switch.log`）、失联（`artifacts/jtc/heartbeat.log`）及无进展（`artifacts/jtc/no-progress.log`） | 800 ms 延迟下完成 0 → 0.03 → 0 m。单独测试换代前的轨迹被拒绝，断心跳约 2 s 后保持并锁定。临时设置 Kp = Kd = 0 时约 10 s 中止，第二站未下发 |

`verify-jtc` 会构建插件，测试单轴受力、两种延迟和两版逐拍跟踪。三站任务用上面的 `demo-jtc` 命令另跑。报告保存在本机 `artifacts/jtc/`。本机关闭时，硬件完成 shutdown 后，`pal_statistics` 的发布线程会记录 ROS 上下文已失效的错误。可通过任务保持确认、硬件关闭顺序及进程退出码区分运行失败和退出日志。

## Python 对照版的模块

| 模块 | 职责 |
| --- | --- |
| [System 1 · Policy Runtime](src/robot_policy_demo/robot_policy_demo/policy_runtime.py) | 转发本代次的测量值，处理任务切换、推理结果和停止确认 |
| [Policy Adapter](src/robot_policy_demo/robot_policy_demo/policy_adapter.py) | `PolicyRunner.predict(snapshot)` 生成相对位移序列。ACT 默认预测 50 步，接近目标时预测位移减小 |
| [轨迹适配](src/robot_policy_demo/robot_policy_demo/trajectory_scheduler.py) | 根据执行反馈触发推理，累加相对位移并跳过重合步，最多发送 10 个未来目标 |
| [执行节点](src/robot_policy_demo/robot_policy_demo/integrated_robot.py) | 在独立控制线程的拍边界接收轨迹，补上实测起点，按轨迹时间统计到期目标，报告控制状态 |
| [System 0](src/robot_policy_demo/robot_policy_demo/system0.py) | 接收轨迹或保持目标，每 10 ms 读实际状态、插值、计算控制力并写入本体 |
| [RobotInterface 与 SimRobot](src/robot_policy_demo/robot_policy_demo/robot_interface.py) | `read()` 返回位置（m）和速度（m/s），`write(force)` 写入力（N）。默认 SimRobot 的一次写入推进一次 10 ms 仿真 |
| [Trajectory Interpolator](src/robot_policy_demo/robot_policy_demo/trajectory_interpolator.py) | 根据目标位置和时刻求节点斜率，再用分段三次 Hermite 求参考位置及其解析导数 |
| [PD Controller](src/robot_policy_demo/robot_policy_demo/pd_controller.py) | 计算 `F = Kp × (x_ref − x) + Kd × (v_ref − v)`。默认 Kp = Kd = 4 |
| [Simulated Plant](src/robot_policy_demo/robot_policy_demo/single_axis_dynamics.py) | 由力求加速度，按 10 ms 更新速度，再用新速度更新位置。质量默认 1 kg |

主线支持 `--kp`、`--kd`、`--mass`、`--chunk-size`、`--execution-horizon` 和 `--control-frequency`。预测长度须匹配模型配置，随包 ACT 固定为 50 步，示范频率为 20 Hz。原始动作周期须为 10 ms 的整数倍。定频采样仅留在早期 Guard 演示中。

## 一次预测怎样变成运动

1. **首批。** 当前在 0 m，目标是 3 m。ACT 预测 50 个相对位移，远离目标时每步约 9.5 mm。首批只下发一条 10 点轨迹，目标约为 (50 ms, 0.0095 m)、(100 ms, 0.019 m) … (500 ms, 0.095 m)。收齐十点时消费数仍为零。
2. **执行。** 执行端在切换时补 (0 ms, 实际位置)，保留物理速度。每 10 ms 读取实测状态，采样 Hermite 轨迹，计算 PD 力，写入本体并更新进度。每过 50 ms 消费一个原始目标。消费表示目标时刻已过，物体可能还在追赶。
3. **预取。** 假设当前估计推理耗时 200 ms，提前量就是 250 ms。旧轨迹 A 消费完第 5 个目标后，用当拍反馈发起 B 的推理。A 继续运行。
4. **快返回。** 假设收到 B 时 A 已消费 9 步。跳过 B 的前 4 步，选择 B5 到 B14，替换 A 尚未到期的最后一步。先从源观测位置累加位移，再截取，不会丢失已跳过的空间偏移。
5. **慢返回。** 若这次推理耗时突增至 800 ms，A 用完 10 步后先保持，B 到达时跳过 5 步，从 B6 开始。下一次提前量按新耗时计算，最高 500 ms。
6. **传输跨过一个目标。** 若发送时已消费 9 步，生效时已达 10 步，执行端拒收累计数不符的轨迹。System 1 根据最新进度复用同一份预测，改选 B6 到 B15。原始时间戳不变，满 3 秒的预测作废并重新采样。

上述对齐依赖单轴相对位移和已到期的目标数。它没有做跨批融合，切换时的参考速度可以跳变。

## 接口和替换边界

| 方向 | ROS 2 接口 | 内容 |
| --- | --- | --- |
| System 2 ↔ System 1 | [`/policy/move_to`](src/robot_policy_interfaces/action/MoveTo.action) · Action | 下发绝对位置（米），接收控制拍及实测位置和速度，以 UUID 匹配反馈、取消和终态。结果包含保持确认、可用的实测位置和原因 |
| System 2 → System 1 | `/policy/stop` · Trigger | 无目标句柄或执行状态未知时，兜底请求中止 |
| System 1 → 执行端 | [`/policy/trajectory`](src/robot_policy_interfaces/msg/TimedTrajectory.msg) · Topic | 未来的相对时刻（秒）与绝对位置（米），源采样拍、原 ROS 时间戳、期望累计数、批次与起始下标 |
| 执行端 → System 1 | [`/robot/execution_feedback`](src/robot_policy_interfaces/msg/ExecutionFeedback.msg) · Topic | 100 Hz 实测状态、进度和控制报告，作为推理触发与到达判断的依据 |
| System 1 ↔ 执行端 | [`/scheduler/set_motion`](src/robot_policy_interfaces/srv/SetMotion.srv)、`/scheduler/stop` · Service | 在控制拍边界清空轨迹，开始运动、正常保持或中止 |
| 相邻层保活和异常 | `/policy/heartbeat`、`/robot/fault` · Topic | System 1 向下发心跳，任务模式下执行端向上报错 |

为兼容原脚本，执行端沿用 `/scheduler/*` 服务名。双节点模式通过 `/scheduler/start` 和 `/scheduler/reset` 启动或重置。主链的 `/robot/observation`、`/robot/planning_observation` 和 `/policy/action_chunk` 由 Runtime 发布，仅用于查看原始位置、规划采样和完整预测。执行端只订阅轨迹与心跳。

- **只替换策略。** 使用上面的模型入口，或向 `PolicyRuntime(adapter=...)` 注入具有 `reset()` 和 `predict(ObservationSnapshot) → ActionChunk` 的对象。工作线程按代次串行执行 `reset` 和推理。旧任务的模拟等待可中断，已开始的真实计算允许结束，过期结果不会下发。
- **整体替换 System 1。** 保持上表的任务、轨迹、反馈及停止协议。当前自研部分管理 ROS 通信、单站到位判断和定时轨迹窗口。主线直接取整块预测，不调用逐步出队的 `select_action()`。

- **替换控制或本体。** `IntegratedRobot(system0_factory=..., robot=...)` 支持分别注入控制模块和单轴力控制本体。两者共用执行进程，使用 `read()` 和 `write(force)`。位置指令型设备需要匹配的控制器或驱动适配。

## System 2 · 顺序任务

RPent 根据自然语言指令和上一站的实测结果决定下一步。每次 `move_to(position_m)` 通过 MotionClient 发起单站运动。模型调用 `finish` 结束编排。

```text
--instruction → RPent → MotionClient → /policy/move_to → Policy Runtime
                                                               ↓
                                                        JTC → 单轴仿真
```

在已有工作区中可按以下步骤试用。完整的 [安装、离线验收与结果说明](docs/rpent.md) 包括模型配置和失败示例。

```sh
scripts/setup_rpent_env.sh
pixi run --locked verify-rpent
pixi run --locked demo-control --instruction '先去 3 米，再回到 1 米，最后走到 10 米'
```

1. **开始本站。** Policy Runtime 清空旧推理和调度状态，通过 `/scheduler/set_motion` 启用运动。执行端保留实际位置和速度并返回生效拍 `first_tick`。若在第 301 拍生效，基于第 300 拍及之前观测的轨迹作废。
2. **判断到达。** System 1 用 [GoalMonitor](src/robot_policy_demo/robot_policy_demo/goal_monitor.py) 检查与本站匹配的控制反馈。实际位置距目标 ≤ 0.01 m 且速度绝对值 ≤ 0.01 m/s，必须连续满足 0.50 s。100 Hz 下需要连续 51 条反馈。缺拍或越界会重新计时，重复反馈不计入。
3. **确认保持。** 每站站稳后，Runtime 调用 `SetMotion(false)`。执行端保持切换时的位置，参考速度为零。Runtime 收到与保持生效拍匹配的反馈后才返回 Action 成功，RPent 据此决定是否继续。

### 异常如何逐层处理

- 取消走 Action 的取消接口，System 1 调用 `/scheduler/stop`。收到执行端报警或推理失败时，System 1 同样请求停止。执行端在控制拍边界清空轨迹并锁定当前位置，确认表示控制模式已切换。
- 无目标句柄或状态未知时，可用 `/policy/stop` 请求兜底停止。若无法确认保持，本轮结束并报告执行状态未知。运行中执行端连续 2 秒未收到 Policy 心跳时，在本地进入位置保持。

### MoveTo 本机验证

真实模型（`artifacts/move-action/real-acceptance.json`）通过 RPent 调用单轴 ACT 与 JTC Effort。三站实测为 2.99836、1.00437、9.99453 m，另一次两站实测为 1.99939、0.00141 m。两条路线的 Action UUID 与模型工具调用逐项匹配。离线验收（`artifacts/move-action/offline-acceptance.json`）还覆盖第二站超时、漏站和越界。详见[协议和复现命令](docs/rpent.md)。

### 2.2 历史基线

方案 B 验收汇总（`artifacts/system1-feedback/acceptance.json`） · 上一版基线（`artifacts/system1-native/acceptance.json`）。两版使用相同的单轴 ACT 权重。运行 `pixi run --locked verify-system1` 可重跑单元测试、模型对照、短程往返和 12 组延迟实验。三站任务、切换、中止和旧记录回放是单独验证的。

**读一次换批。** JTC 增加 200 ms 延迟的记录（`artifacts/system1-feedback/ros2_control-200.json`） 中，A 走完第 5 步，还剩 250 ms，System 1 开始推理 B。推理和取回结果共花了 208.3 ms，期间 System 0 继续运行，记录到 20 拍反馈。换批时 A 已过第 9 步，所以跳过 B 的前 4 步，下发 B5–B14。旧轨迹没有提前耗尽。

| 验证 | 结果 |
| --- | --- |
| Python（`artifacts/system1-feedback/unit.log`） · C++（`artifacts/system1-feedback/ctest.log`） | 115 项 Python 测试和 3 项 C++ 测试通过，跳过 1 项模板版权检查 |
| ACT 推理对照（`artifacts/system1-feedback/axis-policy.log`） | CPU 前进、后退、原地保持各 50 步，Runner 与手动调用的最大动作差为 0 m |
| JTC Effort 三站任务（`artifacts/system1-feedback/jtc-route.log`） | 增加 100 ms 延迟，依次在 2.99885、1.00331、9.99728 m 确认到达，末站保持 |
| 推理中切换（`artifacts/system1-feedback/slow-switch.log`） · 无进展中止（`artifacts/system1-feedback/no-progress.log`） | 800 ms 延迟下完成 0 → 0.03 → 0 m。另一次将 Kp 和 Kd 设为 0，确认超时中止并保持，未启动下一站 |
| 动态水位（`artifacts/system1-feedback/verify.log`） | Python 和 JTC Effort 各跑 0、100、200、400、800、1200 ms 六档，12 组共 192 项检查通过 |
| 回放旧记录（`artifacts/system1-feedback/replay.json`） | 从上一版第一条规划观测开始，复用反馈、推理耗时和返回时的进度，12 组共 25 个窗口的触发拍、起点和目标时间一致，最大目标位置差小于 10⁻¹⁵ m |

两种执行端在 0–400 ms 组的首次换批均未等待。JTC 在 800 ms（`artifacts/system1-feedback/ros2_control-800.json`） 和 1200 ms（`artifacts/system1-feedback/ros2_control-1200.json`） 组分别保持末点约 340 ms 和 740 ms。500 ms 窗口无法覆盖更长的推理。三站任务确认保持后正常退出，关闭期间仍有 `pal_statistics` 线程报错。

回归覆盖[到达和超时](src/robot_policy_demo/test/test_goal_monitor.py)、[Action 客户端](src/robot_policy_demo/test/test_motion_client.py)、[到位与保持确认](src/robot_policy_demo/test/test_task_results.py)、[真实 Action 反馈与取消](scripts/verify_move_action.py)、[切换任务与旧推理](src/robot_policy_demo/test/test_task_switch.py)、[换批对齐](src/robot_policy_demo/test/test_trajectory_scheduler.py)及[轨迹拒收与紧急保持](src/robot_policy_demo/test/test_trajectory_execution.py)。

## 执行报告

执行节点每 10 ms 生成一份报告，ROS 线程负责发布，控制线程不等回执。若反馈积压，早期报告可能被覆盖。Scheduler 使用最新报告里的累计进度，GoalMonitor 会在缺拍后重新计算稳定时间。

| 报告字段 | 含义 |
| --- | --- |
| `request_id`、`observation_id`、`chunk_id` | 采样拍号、原始观测时间戳、动作块编号。首批返回前批次 ID 为 0 |
| `motion_start_tick` | 本次运动生效的第一拍。位置保持命令生效后为 0，等待新轨迹时仍保留原值 |
| `control_tick`、`trajectory_time_s` | 连续控制拍序号和批次局部时间。后者到末点封顶，控制拍在保持期间继续增长 |
| `executed_count`、`action_count`、`total_executed_count` | 当前窗已消费、计划消费、上次清空计划后累计消费的原始目标数 |
| `source_index`、`remaining_count`、`remaining_time_s` | 原预测下标（未消费时取本窗起始下标）、剩余目标数与轨迹时间 |
| `waiting_for_chunk` | 启动后当前没有可继续跟踪的区间，正在等待新块 |
| `reference_position`、`reference_velocity`、`position`、`velocity` | 本拍结束时的参考和实际状态 |
| `position_error`、`velocity_error`、`force` | 拍末参考减实际；力为刚完成的 10 ms 内实际施加的力，由拍初状态算出 |

## 四项验收

| 验收 | 数据与检查 |
| --- | --- |
| 1 · 动力学 | `pixi run --locked verify-dynamics`。验证正力加速、零力滑行、反向力减速及换向。逐步日志（`artifacts/single-axis-dynamics.log`） |
| 2 · 静态跟踪 | `pixi run --locked demo-system0`。默认 PD 将静止物体从 0 m 驱动到 1 m。验证最后 1 s 内位置误差 < 0.01 m 且速度绝对值 < 0.01 m/s。曲线（`artifacts/system0-response.png`） |
| 3 · 单批次轨迹 | `pixi run --locked plot-trajectory`。同一批 10 个非等距位置目标、相邻 50 ms。逐点方案在目标时刻切换并保持，参考速度为零；Hermite 方案在两点间连续给位置和速度。测试核对节点、左右导数、力和实际运动。指标（`artifacts/trajectory-tracking.json`） · 逐拍数据（`artifacts/trajectory-tracking.csv`） |
| 4 · 异步与水位 | `pixi run --locked verify-integrated`。构建后运行包测试，再在本机 ROS 图中跑 400 ms 和 100 ms 模拟推理。验证动态触发、去重、换批对齐、连续控制和跨批次动力学积分。慢返回（`artifacts/integrated-runtime.json`） · 快返回（`artifacts/integrated-runtime-fast.json`） |

同一批目标的逐点控制和 Hermite 跟踪曲线（`artifacts/trajectory-tracking.png`）

10 个目标时刻的实际位置 RMSE 从 54.14 mm 降至 29.15 mm，最大绝对误差从 92.69 mm 降至 42.57 mm。锚点不参与这两个指标。最后一个目标在 0.50 s 为 0.100 m，此时插值参考已经到点，实际物体在 0.0574 m，随后有超调并趋近末目标。该比较同时改变了位置参考和速度参考，测得的是整套跟踪方式的差异。日志时间是固定步长仿真时间，ROS 运行报告另记单调时钟，用于观察本机调度抖动。

### 历史实验 · 2.2 前的固定水位对照

本机对照报告（`artifacts/system1-comparison.json`） 汇总三站任务、快慢推理和独立控制实验。两组都在第一批第 25 拍（水位 6 → 5）采样一次。反馈拍号连续，按相邻反馈核对的速度和位置积分通过。以下为单次短时测量，间隔取执行端的单调时钟，包含本机调度抖动。

| 模拟延迟 | 平均控制间隔，迁移前 → 后 | P95 间隔，迁移前 → 后 | 迁移后第二次推理期间 | 换批结果 |
| --- | --- | --- | --- | --- |
| 100 ms | 10.018 → 10.012 ms | 11.853 → 11.488 ms | 106.52 ms 内完成 11 拍 | 旧批剩 3 步，B3 至 B12 |
| 400 ms | 9.997 → 10.001 ms | 11.564 → 11.230 ms | 404.12 ms 内完成 41 拍 | 旧批耗尽，保持 17 拍后接 B6 至 B15 |

迁移前 100 ms（`artifacts/system1-before/integrated-runtime-fast.json`） · 迁移前 400 ms（`artifacts/system1-before/integrated-runtime.json`） · 迁移后 100 ms（`artifacts/integrated-runtime-fast.json`） · 迁移后 400 ms（`artifacts/integrated-runtime.json`）

独立 System 0 三项实验的 CSV（`artifacts/system0-performance.csv`） 和 JSON（`artifacts/system0-performance.json`） 与迁移前逐字节一致。慢返回的末点保持从 16 拍变为 17 拍。两次测量不能证明实时性上限。

以前的[三节点按发送数调度实验](docs/three-node-scheduler.md)和[Guard 四节点实验](docs/guarded-demo.md)保留了原有回归入口。独立的 [SmolVLA 实验](v2/README.md) 位于另一个目录。

## System 0 独立控制性能

运行 `pixi run --locked measure-system0` 可重现三组实验。质量 1 kg，Kp、Kd 均为 4，每 10 ms 仿真一拍。每拍先记录参考和实际状态，再记录接下来 10 ms 施加的 PD 力与测试外力。四组曲线（`artifacts/system0-performance.png`） · 逐拍数据（`artifacts/system0-performance.csv`） · 指标和统计窗口（`artifacts/system0-performance.json`）

| 实验 | 观测结果 |
| --- | --- |
| 0→1 m 静态目标 | 3.68 s 进入稳定范围，8 s 内最大过冲为零 |
| 连续十步，每 50 ms 前进 0.01 m | 0.50 s 时参考到达 0.1000 m，物体在 0.0646 m。运动段位置 RMSE 为 27.48 mm，随后最大过冲 12.55 mm |
| 稳定后推一下物体 | 保持 1 m 目标，第 6.00 至 6.20 s 额外施加 +2 N。最大偏离 73.29 mm，撤力 2.45 s 后恢复稳定，全程仅依靠本地闭环 |

稳定要求位置距最终目标 ≤10 mm 且速度绝对值 ≤0.01 m/s，进入后持续至该阶段结束，至少 0.50 s。轨迹的稳定时间从末目标时刻算起，扰动恢复时间从撤去外力算起。图中放大了轨迹和扰动发生的时段，CSV 保留完整时序。
