# 11C.6 · 一个场景，一个控制管理器

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

> 本页保留 11C.6 当时的配置和结果。当前 KDL + JTC 默认衔接相邻参考轨迹，另可选择 CRISP。见 [11D 实测与回退](phase11d.md)。

同一个黑碗初态，切换手臂控制方式时，System 1 仍然每步只提交一个 7 维动作。场景首次收到获准执行的请求才启动 ros2_control。后续工具调用复用同一管理器，每次独立申请和释放控制权。

两段同步视频与关键步（`artifacts/phase11c/pair-JpICcFtl/index.html`） · 配对数据（`artifacts/phase11c/pair-JpICcFtl/comparison.json`） · 同场景切换记录（`artifacts/phase11c/managed-replay-6bhsdryo/switching.json`）

## 看一条动作

```text
System 2   RPent / execute_wam
                     ↓
System 1   SmolWAM → 调度器取出一步，末端增量 6 维 + 夹爪 1 维
                     ↓
System 0   ArmExecution → ManagedSession → 计算世界系末端目标
                     ↓
           ros2_control 的 Controller Manager 独占选择一路
           ├─ osc       末端位姿 → libero_cartesian → robosuite OSC
           └─ kdl-jtc   KDL 逆解 → libero_jtc       → 关节位置伺服
                     ↓
           原 Franka、原夹爪、同一个 LIBERO / MuJoCo 场景
```

- [serve](../scripts/phase09c/scene.py) 持有场景。观察和预览不启动执行。独立 [episode](../scripts/phase06/run.py) 在没有外层管理器时自行管理本回合的实例。旧 SmolVLA 基线保留原入口。
- [ManagedArm.start / ManagedSession.stop](../scripts/phase11c/backend.py) 在仿真暂停边界申请和释放控制权。只在管理器确认后交接。上次的会话不能再次步进。关节模式从当前实测关节位置接手，切回 OSC 时不会沿用之前的旋转目标。
- [ControlBridge](../scripts/phase11c/jtc.py) 通过本机管道连接一个 C++ 子进程。进程内运行 Jazzy [ControllerManager](../scripts/phase11c/bridge/main.cpp)，注册姿态转发控制器和原生位置型 JTC。切换使用 STRICT，核对生命周期、实际占用数和硬件模式。这里没有开通外部 ROS 命令或在线运动中热切换。
- OSC 路径占用 12 个自定义命令分量，前三个为世界系 XYZ，单位米，后九个为按行展开的旋转矩阵。JTC 占用七个关节位置命令口，单位弧度。两组接口名称不同，框架按名称查重无法发现它们驱动同一条手臂。[LiberoPorts](../scripts/phase11c/bridge/hardware.cpp) 在 prepare 和 perform 两处校验完整互斥组，切换时清空旧命令。
- 一个策略动作推进一次外层环境，仿真时间 50 ms。每个 2 ms 子步执行 read → update → write，Python 使用返回的参考量计算关节力矩。位姿目标每个策略步只设置一次。物理时间只由原仿真推进，切换本身不产生动作。KDL 负责逆解，OSC 负责力矩，夹爪继续由 robosuite 控制。

## 实测

Apple Silicon，SmolWAM `c269c6e3a9c113b2b04187daf977c09486e2eadc`，MPS FP32，`libero_spatial` 任务 0、初态 00、seed 42。场景稳定 10 步另计。两条同步路径各用独立回合，核对了稳定后物理状态和首个模型输入。墙钟不含加载、预热和管理器启动。每组只测单一初态。

| 同步闭环 | OSC | KDL + JTC |
| --- | ---: | ---: |
| LIBERO 成功 | 是 | 是 |
| 推理次数 | 5 | 12 |
| 接受目标 / 实际策略步 | 74 / 74 | 185 / 185 |
| 控制周期 | 1,850 | 4,625 |
| 占用命令口 → 释放 | 12 → 0 | 7 → 0 |
| 回合墙钟 | 5.99 s | 14.75 s |
| 触碗 / 首次确认抬起 | 39 / 51 | 98 / 145 |
| 终止时已离爪并在盘上 | 否 | 是 |
| 终止时达到附加低速稳定判据 | 否 | 否 |

两条路径的前 16 条动作相同，第一步产生的位移就有区别。环境成功即停，没有追加动作等待稳定。关节路径出现 25 个力矩限幅周期，OSC 为 0。不能由本次耗时推断控制器的普遍快慢。

### 为什么可以确认是统一管理

1. 真实控制器冲突测试（`artifacts/phase11c/managed-bridge-z2ge2fjm/bridge-summary.json`） 向同一个管理器同时请求两个控制器，硬件拒绝，实际占用 0。随后切换关节、末端、关节、末端和关闭，依次占用 7、12、7、12、0。日志（`artifacts/phase11c/unified-YueQ316n/bridge-final.log`） 中双激活产生的 ERROR 是这条负向测试的预期输出。
2. 同一仿真实例（`artifacts/phase11c/managed-replay-6bhsdryo/switching.json`） 中 PID 14742 依次接管 OSC、JTC、OSC，三段各执行一个测试动作，共 75 个物理子步。每次释放都回到 0 个接口。切换前后状态摘要与时间不变，忙时第二个会话和已停止的旧会话都被拒绝。
3. 回放 11C.5 两段历史动作（`artifacts/phase11c/managed-replay-6bhsdryo/comparison.json`） 时，每条路径与自己的旧记录逐步比较。74 步和 185 步的末端位置、旋转、夹爪和黑碗位置最大差异均为 0，终止步和任务判定一致。独立小运动（`artifacts/phase11c/diagnose-whk5doa7/summary.json`） 的 75 步产生 1,875 次 JTC 更新和 1,875 次物理推进，OSC 力矩调用 0 次。
4. 复跑 RPent Toolkit 的 OSC（`artifacts/phase11c/unified-YueQ316n/tool-osc.log`） 与 关节（`artifacts/phase11c/unified-YueQ316n/tool-kdl-jtc.log`） 两个入口，分别 74、185 步成功。使用脚本指定工具，模型推理与仿真真实运行。没有调用在线规划模型。
5. 09C 正常两次调用（`artifacts/phase11/regression-ln8qzm02/dialog.json`） 为 142 + 114 步。09D 中断与一次恢复（`artifacts/phase11/regression-vj1a2xqg/dialog.json`） 为 142 + 5 + 103 步，三次都使用 PID 12235，各次结束释放命令口。两轮观察和预览均为零动作，两件入篮且环境判定成功，但黄油的附加稳定计数为 0/5，严格复核保留待确认。
6. 59 项调度及模型测试（`artifacts/phase11c/unified-YueQ316n/unit.log`）、22 项工具及恢复测试（`artifacts/phase11c/unified-YueQ316n/tools.log`）、3 项单轴控制测试（`artifacts/phase11c/unified-YueQ316n/ctest.log`） 均通过。

### 异步补测

OSC（`artifacts/phase11c/unified-YueQ316n/async-osc/index.html`） 第 73 步成功。KDL + JTC（`artifacts/phase11c/unified-YueQ316n/async-kdl-jtc/index.html`） 第 118 步接触碗，未确认抓起，280 步用尽预算，LIBERO 未成功。保留失败视频（`artifacts/phase11c/unified-YueQ316n/async-kdl-jtc/A-00-0-00/A/00/episode.mp4`）。

逐步对照（`artifacts/phase11c/unified-YueQ316n/async-diagnosis.json`） 显示，关节路径同步与异步前 16 步指令和运动状态相同。第 17 步同步使用第 16 步后的新观测，异步使用第 9 步后的观测，跳过已执行的 7 步，采用新块索引 7。其后有 16 次预取因前缀分歧被拒绝并重新观测，见请求日志（`artifacts/phase11c/unified-YueQ316n/async-kdl-jtc/requests.jsonl`）。全部 280 条动作重新回放，7,000 拍、轨迹与失败结果均匹配。可以定位首次差异，尚不能把未抓起归因于某一个参数。本轮保留调度、权重和控制参数。

## 复现

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase11c/pair.sh
```

上面的脚本构建 KDL 与控制桥，自动新建同步对照目录。单跑时使用下列任一条，省略后端参数默认 OSC。异步实验把 `S:0` 改为 `A:0`。

```bash
scripts/phase06/mac.sh --phase11 --warm --cases S:0 --arm-backend osc --record-steps
scripts/phase06/mac.sh --phase11 --warm --cases S:0 --arm-backend kdl-jtc
```

管理器与回放检查使用本机历史动作和 `kin-arm.urdf`。首次生成 URDF 可用 `scripts.phase11c.check_kinematics`，依赖见[原实验](phase11bc.md)。

```bash
(
  export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
  export LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config" MUJOCO_GL=cgl HF_HUB_OFFLINE=1
  py="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
  "$py" -B -m scripts.phase11c.bridge.verify
  "$py" -B -m scripts.phase11c.replay_managed
  "$py" -B -m scripts.phase11c.diagnose
)
.rpent-venv/bin/python -B -m scripts.phase11.tool_smoke --arm-backend osc
.rpent-venv/bin/python -B -m scripts.phase11.tool_smoke --arm-backend kdl-jtc
.rpent-venv/bin/python -B -m scripts.phase11.regression --normal
.rpent-venv/bin/python -B -m scripts.phase11.regression
```
