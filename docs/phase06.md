# 阶段 06 · 用现有 System 1 驱动 Franka

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

同步成功（`artifacts/phase06/20hz/awake/B/00/episode.mp4`） · 异步成功（`artifacts/phase06/20hz/awake/C/00/episode.mp4`） · 原生同步（`artifacts/phase06/20hz/awake/A/00/episode.mp4`） · 配对报告（`artifacts/phase06/20hz/awake/comparison.json`）

本轮只跑标准 `libero_spatial` 的任务 0。直接读取 `env.task_description` 交给策略，原文如下。

> pick up the black bowl between the plate and the ramekin and place it on the plate

```text
LIBERO 主相机 + 腕部相机 + 8 维实测状态 + 原始指令
                         ↓
System 1     SmolVLA 推理线程 → 50 个七维动作
                         ↓
             TrajectoryScheduler 选取 10 步
                         ↓
LIBERO       每次一条相对 OSC 指令 → env.step → 实测状态与成功标志
```

这条实验入口绕过 RPent，模型和物理仿真在同一台机器上。单轴演示继续使用 ACT、ROS 2、ros2_control 和 JTC，原启动方式不变。没有新增 ROS 节点、训练、RTC 或真机接口。

## 三组如何统一到 20 Hz

- **仿真时间**由 `LiberoEnv(control_freq=20)` 控制。每下发一条动作，`env.step` 推进 50 ms。
- **现实时间**由[同一个下发入口](../scripts/phase06/run.py)控制。三组都能在拿到观测后立即准备动作，统一调用 [wait_until](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 等到上一条指令发出满 50 ms。已到时间就直接继续。若推理慢，下一拍以实际下发时间为起点，避免追赶进度时连发。
- **调度差异**仍然保留。A 使用 LeRobot 自带队列。B、C 使用项目调度器，在下发时才从可执行窗口取动作，只有 C 在窗口耗尽前发起下一次推理。

```text
新观测 → 准备动作或启动推理 → 等到允许下发的时刻 → 有可用动作时执行一步
                              ↑
                     上一次实际下发时间 + 50 ms
```

这条规则限制最高下发频率，无法保证每秒都能完成 20 步。视频固定为 20 fps，真实下发间隔由每回合的 `dispatch_s` 计算。

## 先复现一个回合

在工作区根目录执行。Mac 命令复用这台电脑已有的模型、资源与两个 Python 环境。所有输出保存在被 Git 忽略的 `artifacts/phase06/`。在其他机器上要先准备下文列出的环境和缓存。重复运行同一输出目录、组和初态会覆盖该回合，可用 `--output` 区分实验。

```bash
# 在仓库根目录运行
pixi run --locked verify-goals --goals 0.12 0.03
scripts/phase06/mac.sh --group A
scripts/phase06/mac.sh --group B
scripts/phase06/mac.sh --group C
PY="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
"$PY" scripts/phase06/compare.py artifacts/phase06/20hz/smoke --ids 0
```

| 组 | 推理入口 | 下一次推理时机 |
| --- | --- | --- |
| A 原生同步 | [run.py](../scripts/phase06/run.py) 调用 LeRobot `select_action` | 原生队列耗尽 |
| B 项目同步 | [LiberoRuntime](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 调用 `predict_action_chunk` | 当前执行窗口耗尽 |
| C 项目异步 | 与 B 共用模型和调度器 | 剩余时间进入动态水位，提前预取 |

每个回合的目录含首帧 主相机（`artifacts/phase06/20hz/awake/A/00/main.png`） 和 腕部相机（`artifacts/phase06/20hz/awake/A/00/wrist.png`）、末帧 `last.png`、双视角 `episode.mp4`、实际输入与首个归一化动作块 `first.npz`、所有实际执行的反归一化动作 `executed.npy`、元数据和时序 report.json（`artifacts/phase06/20hz/awake/C/00/report.json`）。视频按仿真 20 fps 播放，含首帧。墙钟等待可查报告，视频不重复插帧。

## A 和 B 如何对齐

- 取 LeRobot 0.7.1 的 `LiberoEnv` 和 `canonical_observation`。两路 360×360 RGB 图像按封装转 180°，校验方向后从 HWC uint8 转成 CHW 浮点数并除以 255 一次。处理器把主视角 `image` 映射为 `camera1`，腕部 `image2` 映射为 `camera2`。八维状态由末端三维位置、三维轴角和两指位置组成。
- 使用项目现有的 [LeRobotPolicy 与 checkpoint 加载器](../src/robot_policy_demo/robot_policy_demo/lerobot_policy.py)。处理器只做一次预处理和一次反归一化。用同一 CPU 生成器按种子依次生成采样噪声。为向两条路径显式传入相同噪声，B/C 调用 `predict_action_chunk`，单轴的 `PolicyRunner.predict` 调用保持原样。A 组保留原生队列，B/C 只有执行窗口，不走 `select_action` 队列。
- checkpoint 声明 `chunk_size=50` 和 `n_action_steps=10`。初态 0 的首块归一化输出形状为 `[1,50,7]`，范围为 −2.111706 到 2.531129。每步交给相对 `OSC_POSE` 的是 3 维平移、3 维旋转和 1 维夹爪命令。夹爪负值张开、正值闭合。保持原生控制器的量纲和限幅，不按关节位置解释，不累加成单轴轨迹。
- 每条动作只调用一次 `env.step`。以封装的 `info["is_success"]` 为成功依据。正常状态包括 `success`、`terminated` 和预算耗尽 `exhausted`，中断和异常分别记为 `cancelled` 和 `error`。取消、重置或回合结束时立即清空窗口、撤销请求，等待已开始的模型调用退出，下一代首次预测前清空模型和两个处理器的状态。

## C 如何接管正在执行的动作

[ROS 入口](../src/robot_policy_demo/robot_policy_demo/policy_runtime.py) 和 LIBERO 入口共用 [PolicyRuntimeCore 与 InferenceWorker](../src/robot_policy_demo/robot_policy_demo/inference_worker.py) 的请求提交、收取与撤销，也共用 [TrajectoryScheduler](../src/robot_policy_demo/robot_policy_demo/trajectory_scheduler.py)。模拟器只在成功执行一步后更新计数。窗口中剩余动作数乘以 50 ms 得到剩余仿真时长。

C 组以首次推理耗时启动估计，随后用最近最多 100 次热请求中的最大耗时加 50 ms，封顶 500 ms。剩余时长不高于该值且没有请求在途时取新观测。结果在下一个可用控制时刻接管。用接管步减去请求步作为新块的零基下标，丢弃旧窗口未使用的尾部。空窗时暂停物理时间，绝不重复上一条相对指令。

本次异步实测日志（`artifacts/phase06/20hz/awake/C.log`） 中初态 1 的一条切换记录如下。

```text
System1 InferenceWorker → TrajectoryScheduler
request_step=5  request_queue=5  return_step=8  activation_step=9
first_index=4   old_remaining=1  length=10      reason=replace_unsent
```

第 5 步发起预取，模型在第 8 步返回，到第 9 步才真正切换。新块跳过 4 步，取下标 4 到 13 的 10 步，旧窗口最后 1 步丢弃。按步数对齐无法保证接触状态、抓取或跨批次轨迹连续。

## 10 个初态配对实验

使用 Bash 或 zsh。三组串行跑，均保存成功和失败视频。Mac 请保持开盖，命令用 `caffeinate -i` 防止空闲休眠。旧实验保留在 `artifacts/phase06/paired/`，本次仅在 `artifacts/phase06/20hz/` 下写入。

```bash
# 在仓库根目录运行
out=artifacts/phase06/20hz/awake
mkdir -p "$out"
for group in A B C; do
  caffeinate -i scripts/phase06/mac.sh --group "$group" --ids {0..9} --output "$out" > "$out/$group.log" 2>&1 || break
done
PY="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
"$PY" scripts/phase06/compare.py "$out"
```

每个初态的种子为 42 加上编号，步数上限 280。验收要求每一步都有下发时间戳，仿真与墙钟频率均配置为 20 Hz，且单回合内任何两个相邻动作的实际间隔都不低于 50 ms。验收脚本分别核对原始初态向量、环境稳定后的完整仿真状态、两张首帧和八维状态的 SHA-256，再比较语言令牌、掩码、模型输入、首块和 A/B 的实际执行前缀。各组这 10 个初态均互不重复。三组对应的首块与输入最大绝对差为 0，A/B 在全部 10 对回合的完整动作序列也完全相同。报告里的 `matched` 表示起点、输入及执行校验通过，任务成功次数单独统计。

### 统一节拍下的结果

本次配对报告（`artifacts/phase06/20hz/awake/comparison.json`）包含逐回合耗时、下发时刻和初态校验结果。

| 组 | 成功 | 动作步数 | 仿真时间 | 墙钟时间 | 最短下发间隔 | 间隔中位数 / P95 | 等待模型次数 / 时长 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A 原生同步 | 10/10 | 780 | 39.00 s | 60.44 s | 50.17 ms | 60.09 / 232.34 ms | 72 / 13.27 s |
| B 项目同步 | 10/10 | 780 | 39.00 s | 60.22 s | 50.11 ms | 60.09 / 232.89 ms | 72 / 12.69 s |
| C 项目异步 | 10/10 | 817 | 40.85 s | 49.63 s | 50.12 ms | 60.08 / 60.19 ms | 1 / 0.36 ms |

- A 和 B 同样调用 82 次模型，总耗时只差 0.22 s（约 0.36%），这次没有观察到明显的调度开销。C 调用 114 次模型，墙钟比 B 缩短 17.6%。三组稳态模型推理中位数分别为 206、204、202 ms。C 的主要收益是减少换批停顿，代价是更多模型调用。
- 30 个回合的 2,347 个相邻间隔都满足 50 ms 下限，按总动作数除以墙钟总时间，实际吞吐量分别为 12.91、12.95 和 16.46 步/秒。只验证了这一个任务、这 10 个初态。此前 C 在初态 5 曾失败，本轮用了 110 步成功，仍不能保证每次都能抓取成功。
- 30 段视频检查结果（`artifacts/phase06/20hz/awake/video-check.json`）核实每段均为 720×360、20 fps，帧数等于执行步数加 1。

### 如何读计时数据

- `dispatch_s` 记录每条指令交给 `env.step` 时的单调时钟读数，相对当前回合开始。只在同一回合内相邻相减。最短间隔检查下发上限，中位数反映常见节拍，推理过慢会拉长间隔。
- `pacing_sleep_s` 是为满足 50 ms 间隔主动等待的总时间。它可以与后台推理重叠，不能与模型耗时直接相加。首块单独记录在 `initial_wait_s`。A 的 `waits_s` 记录原生队列补充时超出下一拍的 `select_action` 等待，B/C 记录到达下发时刻后窗口为空、仍需等推理的时间。
- `wall_s` 从首次请求到最后一次执行及写入视频帧，含推理、步进和等待，不含加载模型、环境 reset、视频收尾和作废请求的清理。仿真时间从环境预热 10 步后开始。推理延迟取模型内部 `_get_action_chunk` 到输出同步回 CPU，稳态值去掉每组进程的首次调用，包含回合末作废的真实模型计算。
- 旧实验（`artifacts/phase06/paired/comparison.json`）只对 B、C 做现实限速。统一后的第一轮记录（`artifacts/phase06/20hz/paired/comparison.json`）通过了下发间隔检查，但运行中途 Mac 合盖并多次休眠，单次推理波动很大，保留供排查。上表使用随后完整重跑的 30 个回合。不同轮次分开统计。

## 单独测 SmolVLA 推理吞吐量

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase06/mac.sh --inference-only --warmup 5 --samples 100
```

[测速脚本](../scripts/phase06/bench_inference.py)首次从初态 0 采集一帧并关闭环境，后续复用缓存。固定两张 360×360 图像、8 维状态和指令，逐次换用预先生成的噪声。每次调用 `predict_action_chunk` 重新生成一个 `[1,50,7]` 动作块。计时排除模型加载、取观测、动作队列、限速、仿真执行和写视频。

本机 M4 Pro 原始数据（`artifacts/phase06/inference-only/benchmark.json`）使用 MPS、FP32、batch 1 和 10 步采样。每组先预热 5 次，再计时 100 次。首次纯模型调用 575 ms。逐次同步的纯模型平均 196.62 ms/块，P95 为 199.65 ms。加上图像转换、分词、归一化、设备传输和动作反归一化，平均 198.99 ms/块，P95 为 201.02 ms。仅在整组首尾同步 MPS 的纯模型吞吐为 5.06 块/秒，输出与逐次同步完全相同。每秒约 5 次模型预测和每秒执行多少条动作是不同指标。

## 慢推理、在途重置和回归

```bash
# 在仓库根目录运行
scripts/phase06/probes.sh
"${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}" -m unittest discover -s scripts/phase06
pixi run --locked build-jtc
pixi run --locked bash -c 'source install/setup.bash && cd src/robot_policy_demo && ../../scripts/policy_python.sh -m pytest -q -rs test'
pixi run --locked bash -c 'ctest --test-dir build/single_axis_control --output-on-failure'
pixi run --locked verify-goals --goals 0.12 0.03
```

- 真实探针日志（`artifacts/phase06/20hz/probes.log`） 中每次推理额外等 700 ms。21 条动作只推进 1.05 s 仿真时间，墙钟 3.15 s，额外空等 522、429 ms。前 10 步和干净的 B 组一致，无相邻重复指令。
- 第二个实验在第一代第 4 步启动预取，第 5 步请求重置。旧请求还在计算，撤销后返回的结果被清掉。第二代从新初态第 0 步开始，输入、首块和第一条实际动作与独立 B 组一致。这两项使用短步数预算，`exhausted` 表示到达测试上限，不计入成功率。
- 项目测试（`artifacts/phase06/20hz/pytest.log`） 133 项通过，原有版权模板检查跳过，离线报告检查 6 项通过。单轴分支未改动，参见此前的 C++ 测试（`artifacts/phase06/ctest.log`） 与单轴位置保持回归（`artifacts/phase06/axis-after.log`）。

## 环境与权重

[Mac 启动脚本](../scripts/phase06/mac.sh) 复用本地缓存，不改 Pixi 锁、ROS 环境和已有实验虚拟环境。

| 项目 | 本次使用 |
| --- | --- |
| 模型 | `lerobot/smolvla_libero@1611e7bf8e0769ca05e39c7604fdee32a96dd82d`，FP32 |
| VLM 资源 | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct@4cde9d208e19519c36917aa170fffc7e381aa0ad` |
| 模型文件 | `model.safetensors` SHA-256 为 `9a9f6413e42c0f332fccbce9a0dc796af2790f82cf002f791cdbf7e01e1afca8` |
| 运行环境 | Python 3.12.12、PyTorch 2.14.1、MPS、LeRobot 0.7.1、hf-libero 0.1.5、robosuite 1.4.0、MuJoCo 3.3.2、CGL |
| 本地依赖 | 外部仿真工作区的 `.venv` 和 `env/assets`，可用 `VLA_EXPERIMENT_ROOT` 指定工作区，用 `VLA_PYTHON` 指定 Python |
| 模型路径 | 默认 `~/.cache/robot-vla-m1/smolvla-libero-<revision>`、`~/.cache/robot-vla-m1/smolvlm2-<revision>`，可设 `VLA_MODEL_DIR` 和 `VLA_VLM_DIR`。换模型时同步填写 `--revision` |

对比历史快照清单（`artifacts/phase06/snapshot-receipt.json`），参考提交 `a24f1f380461b665158d52acd140152c79e8b36d` 的模型文件和四个处理器及统计文件与本机逐字节一致，`config.json` 哈希不同。结果按本机真实 revision 记录。

Mac 属于本地适配路径。脚本从现有 `.policy-venv/lib/python3.14/site-packages` 链接 LeRobot 的 Python 源码和版本信息，其他二进制依赖来自上表的 3.12 环境。首次需 `uv` 获取独立的 `hf-libero` 包，配置及链接限定在 `artifacts/phase06/`。复用旧项目的模型和纹理资产，使用标准任务表，避免选中 LIBERO-Plus 的扰动场景。仅在当前进程为 robosuite 使用 CGL 离屏上下文。生成视频需 ffmpeg 或 imageio-ffmpeg。该适配使用了 LeRobot 0.7.1 的内部采样与初态接口，升级时需重新核验。

如已有配置好 LeRobot 0.7.1、标准 LIBERO 资源、CUDA 和 EGL 的 Linux 环境，可使用同一实验脚本。以下默认采用上表的缓存路径，Linux 未运行本轮三组验收。

```bash
MUJOCO_GL=egl python scripts/phase06/run.py --device cuda --group A --ids 0 --output artifacts/phase06/20hz/linux
```

上游参考见 [LeRobot 0.7.1 LIBERO](https://huggingface.co/docs/lerobot/v0.7.1/libero)、[SmolVLA 配置](https://huggingface.co/lerobot/smolvla_libero/blob/main/config.json) 和 [LIBERO 环境封装](https://github.com/Lifelong-Robot-Learning/LIBERO/blob/master/libero/libero/envs/env_wrapper.py)。
