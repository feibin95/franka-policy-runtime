# 11E.1 · Franka 沿基座 X 移动 5 mm

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

黑碗初态 00 下，三条路线都驱动了原 LIBERO 里的机械臂。只做自由空间的固定目标测试，未进行策略推理。最有用的读数是下一条策略动作到来时的实际位置。B 在 50 ms 时比 A 慢，在 200 ms 时已超过 A。

![Franka 末端位移及起步放大图](media/step-response.png)

|路线|实际目标 X mm|50 ms 位移 mm|200 ms 位移 mm|跟踪末段 ΔX mm|横向 mm|最大角漂移 °|返回残差 mm|保持漂移 mm|最大超调 mm|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|A1 原生 OSC（`artifacts/phase11e/step-AQRAoidN/A1/result.json`）|5.000000|0.529|2.689|5.031|0.032|0.166|0.057|0.045|0.031|
|A2 原生 OSC（`artifacts/phase11e/step-AQRAoidN/A2/result.json`）|5.000000|0.529|2.689|5.031|0.032|0.166|0.057|0.045|0.031|
|B KDL + JTC（`artifacts/phase11e/step-AQRAoidN/B/result.json`）|5.000000|0.239|3.165|4.969|0.110|0.029|0.078|<0.001|0|
|C CRISP OSC（`artifacts/phase11e/step-AQRAoidN/C/result.json`）|5.000000|0.532|3.434|4.913|0.118|0.047|0.126|<0.001|0|

以提交第一条指令为 0 s，保持 0.5 s，平移目标 1 s，返回 1 s。每段只设置一次目标。每段末尾取最后 50 个物理步的均值。位移相对保持末段均值，横向取 Y、Z 位移的二范数。超调取跟踪期间 X 位移超出 5 mm 的最大正值。图按共同起点绘制，A 相对绝对目标的最大超出量为 0.030 mm。保持漂移和返回残差分别用各自末段平均位置到共同起点的三维距离。角漂移取全程相对初始姿态的最大旋转角。目标采纳按首次看到控制桥确认的仿真拍计，分辨率 2 ms，不代表进程通信墙钟延迟为零。

## 起点和边界

- [旧 B](../scripts/phase11c/diagnose.py) 与 [旧 C](../scripts/phase11d/diagnose.py) 会每 50 ms 重新下发，段长也不同。此次复用场景、控制器和实测采样方式。
- `libero_spatial`，任务 0，初态 00，seed 42，控制点 `gripper0_grip_site`。每组在独立进程调用 [prepare_scene](../scripts/phase06/run.py)，复位并稳定 10 步。第一版 A 重复测试中，手指仍会移动约 1.14 mm，见 校准记录（`artifacts/phase11e/step-DARqZwmc/A1/result.json`）。所以各组都在计时前额外用原生 OSC 固定一个位姿等待 140 步。正式测试手指控制值恒定，单指最大漂移小于 0.0024 mm。初始化与正式测试分开计数。
- 仿真起点可确定性恢复，预设完整状态散列相同，关节位置、速度、手指、末端、碗和盘的实测字段绝对差不超过 1e-9（SI 单位，姿态矩阵按元素）。四次结果逐项相同。重复轨迹门限 0.05 mm，取行程的 1%，A1/A2 的最大三维差为 0。实际目标容差 0.001 mm 和 1e-5 rad，给浮点转换留余量，位置容差只占行程 0.02%。最大位置转换误差小于 0.000001 mm。测试前已检查 30 mm 范围的外部碰撞几何，测试中未触发手臂接触、越界或力矩饱和。
- [探针](../scripts/phase11e/probe.py) 在各段起始处反算归一化动作，按原 [ArmExecution.execute_step](../src/robot_policy_demo/robot_policy_demo/arm_execution.py) → [ManagedSession.set_goal / run_controller](../scripts/phase11c/backend.py) 下发。其余 47 个保持帧由诊断脚本调用同一环境的 `env.step`，仅在这些帧屏蔽外层 `set_goal`，避免零增量刷新目标。每帧保留原 25 拍控制。没有调用模型、直接改写关节或另开物理时钟。记录控制前的 MuJoCo 位姿和实际写入 `data.ctrl` 的七路力矩，再记录最后一拍后的位姿。

## 各路线的证据

每组只激活一个控制器。0、0.5、1.5 s 三个时刻的目标均在同一控制拍被采纳。每组共 1,250 拍、1,250 次七路力矩写入，停止后释放资源。各组 `result.json` 的 `commands` 保存三条归一化动作、采纳时刻和实际目标，旁边的 `trace.npz` 保存 1,251 个测量时刻和 1,250 组写入。

- A1 日志（`artifacts/phase11e/step-AQRAoidN/A1.log`） 和 A2 日志（`artifacts/phase11e/step-AQRAoidN/A2.log`）。当前项目的 `osc` 经 11C.6 的 `libero_cartesian` 转交位姿，原生 robosuite OSC 输出力矩。逐拍核对其 `goal_pos`、`goal_ori` 与限幅后的实际写入。A、B 使用工作区的 `jtc_bridge`，本次分别创建新进程。
- B 日志（`artifacts/phase11e/step-AQRAoidN/B.log`）。[Kinematics.ik](../scripts/phase11c/kinematics.py) → [Jtc::submit](../scripts/phase11c/bridge/main.cpp) → robosuite `JointPositionController`。使用 `hermite-zero` 和原关节伺服。平移段第 25 拍 JTC 参考与逆解逐关节相同，50 ms 后实际关节最大误差仍为 0.01517 rad。此时末端只移动 0.239 mm。仅凭这条记录无法把动态差异全归因于某一增益。
- C 日志（`artifacts/phase11e/step-AQRAoidN/C.log`）。[CrispBridge.effort](../scripts/phase11d/crisp.py) → [独立控制进程](../scripts/phase11d/bridge/main.cpp) → 七路 effort。日志第 76 行运行时确认 active、7 路控制权及 `use_operational_space=true`。第 79 行记录平移请求的 OSC 输出，释放时确认 1,250 次 OSC 更新。使用 [原参数](../scripts/phase11d/bridge/controller.yaml)。

## 在本机复现

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase11e/mac.sh
```

[启动脚本](../scripts/phase11e/mac.sh) 创建新目录，依次用各自的进程运行以下命令。B、C 和 A2 需使用 A1 所在的新目录核对初态。复现时请勿指向已有记录目录。

```bash
export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config" HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false
py="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
d=$(mktemp -d artifacts/phase11e/step-XXXXXXXX)
for k in A1 A2 B C; do
  caffeinate -i "$py" -B -u -m scripts.phase11e.probe "$d" "$k" > "$d/$k.log" 2>&1 || break
done
"$py" -B -m scripts.phase11e.plot "$d"
```

本次复核数据（`artifacts/phase11e/step-AQRAoidN/verified.json`） · 基线提交（`artifacts/phase11e/step-AQRAoidN/head.txt`） · 工作区脚本与本地构建的散列（`artifacts/phase11e/step-AQRAoidN/versions.sha256`）。运行在有未提交修改的 main 工作区，仅检出提交不能复原本次代码。未修改任何正式后端、增益或默认配置。

# 11E.2–4 · 从同动作回放到闭环选型

**11F 固定 A**。保留当前默认入口和已有的 11B 动作对照，有利于单独定位异步预取或动作衔接造成的变化。**B 和 C 中优先开发 C**。在同动作回放的闭爪时刻，C 更接近 A。在 01 实际闭环中 C 用了 75 步，B 需要 260 步。三种初态的成败完全相同，样本不足以给出成功率排名。A 也已经经过 ros2_control 管理，区分三条路线的关键是最后谁算力矩。

本机结果与视频索引（`artifacts/phase11e/paired-lLjzLZKF/index.html`） · 逐步原始数据入口（`artifacts/phase11e/paired-lLjzLZKF/verified.json`） · 配对设计（`artifacts/phase11e/paired-lLjzLZKF/design.txt`） · 本次版本与构建（`artifacts/phase11e/paired-lLjzLZKF/versions.sha256`）

```text
09E execute_wam → SmolWAM 同步取块 → 调度器逐步出队 → ArmExecution.execute_step
                                                        ↓
                                             ManagedSession.step
                                                        ↓
                                同一个末端增量约定，三选一，夹爪独立
                            A 原生 OSC    B KDL + JTC + 关节伺服    C CRISP OSC
                                                        ↓
                          LIBERO Franka 每条动作推进 25 个物理步，返回实际状态
```

入口见 [live.launch / worker](../scripts/phase11e/live.py)、[原回合循环](../scripts/phase06/run.py)、[执行端](../scripts/phase11c/backend.py)。脚本用已有 09E 英文请求和工具分发，规划选择及收图回执为脚本对照。模型、摄像头、调度、控制、接触与 LIBERO 判断均实跑。没有请求远程 RPent 规划模型，没有启动额外恢复。

## 11E.2　最早在哪一步分开

11B 原始回合（`artifacts/phase11b/original-M62SZei6/trial/S-00-0-00/S/00/report.json`） 的初态 00，经 reset、seed、reset、set_init_state、10 次开爪稳定进入第一个策略槽。最后两次稳定动作均为 [0,0,0,0,0,0,-1]，结束于仿真 0.45 和 0.50 s。使用 0.50 s 为策略相对零点。没有策略步 −1 和 0 可比较。没有额外等待 11E.1 固定目标测试所用的 140 帧。

[回放脚本](../scripts/phase11e/replay.py) 在三个后端实际共用的 [osc_target](../scripts/phase11c/kinematics.py) 处，冻结第 1、20、32–36 步的位姿、上一朝向和动作。7 条输入均未越过裁剪边界，位置缩放、旋转合成、目标和夹爪控制值一致。夹爪在副本上按原物理拍积分，不写执行器。每路再按实际状态独立回放同样的 74 条输入两次，不做推理、不限制回放墙钟速度，保留 20 Hz 的仿真语义。各自两次轨迹完全一致。两次 A 与原始 11B 的末端、方向、夹爪、碗以及终止判定逐项相同。

第一条输入约为 `[0.219074, 0.154225, 0.033363, -0.002635, 0.004418, 0.000373, -1]`。起点约为 `[-211.243, -11.091, 1174.248]` mm，目标 `[-200.289, -3.380, 1175.916]` mm，世界坐标。三路都在 t=0 就采纳，首个物理步的第 1 关节实际写入分别为 6.289、0.662、0.981 N·m。这个差异出现在接触之前。

|策略步|步末秒|B 目标差 mm|B 末端差 mm|C 目标差 mm|C 末端差 mm|
|---:|---:|---:|---:|---:|---:|
|1|0.05|0|0.829|0|0.306|
|2|0.10|0.829|1.499|0.306|1.018|
|3|0.15|1.499|2.398|1.018|2.661|
|33|1.65|38.061|38.139|8.175|9.137|
|34|1.70|38.139|38.000|9.137|10.096|
|35 首次闭爪|1.75|38.000|38.247|10.096|10.537|
|36|1.80|38.247|38.253|10.537|10.620|
|37|1.85|38.253|38.165|10.620|10.229|

以上是与 A 的三维距离。目标取本步采纳值，末端读下一步物理控制开始前刷新的位置。原始 summary.json（`artifacts/phase11e/paired-lLjzLZKF/replay-final/summary.json`） 的 first_difference 直接读环境返回时的位姿缓存，分别是 0.812 和 0.295 mm。两种采样口径都能在首步检出差异。最后一步没有更新后的下一拍，边界图只画到第 73 步。逐步 CSV（`artifacts/phase11e/paired-lLjzLZKF/replay.csv`） 保留每步输入、采纳时间、起点、目标、末端、两指关节、第一拍七路力矩。

同动作偏差（`artifacts/phase11e/paired-lLjzLZKF/replay-final/deviation.png`）

同一条增量加到各自的实测末端，第 1 步实际位置差直接进入第 2 步目标。B 的 IK 解做正解后，74 步最大几何位置误差为 0.000917 mm，各段末 JTC 参考与 IK 目标匹配。不能由此推定实际关节已经跟上，也不能由 38 mm 判断某项增益错误。当前证据把首个分歧定位在控制响应，尚未单独分离 JTC 末速、伺服、CRISP 滤波或补偿的贡献。

|同动作回放|首次手臂接触|最大抬升|第 74 步|
|---|---|---:|---|
|A（`artifacts/phase11e/paired-lLjzLZKF/replay-final/A1/replay.json`）|第 38 步，1.874 s|116.6 mm|LIBERO 成功|
|B（`artifacts/phase11e/paired-lLjzLZKF/replay-final/B1/replay.json`）|未接触|小于 0.001 mm|记录用完，未成功|
|C（`artifacts/phase11e/paired-lLjzLZKF/replay-final/C1/replay.json`）|第 39 步，1.930 s|133.5 mm|记录用完，未成功|

接触按每个物理拍核对。三路首个闭爪命令都在第 35 步，随后没有再发开爪命令。回放不补发第 75 步，结果独立于闭环。

## 11E.3　让模型重新看图

`libero_spatial` 任务 0，00 / 01 / 05，种子 42 / 43 / 47。每回合重建场景，按 ABC、BCA、CAB 顺序运行。每个初态三路的完整初态散列、稳定后状态、首帧双相机、9 维状态与第一块动作均匹配。英文指令为 “pick up the black bowl between the plate and the small ramekin and place it on the plate”。SmolWAM 代码 `dde1e5bf`，权重 revision `c269c6e3`，MPS FP32，16 × 7，同步 16 步，无预取、无动作融合，策略与墙钟限频 20 Hz，整轮 280 步。原报告的 group B 表示同步调度，实际后端读 execution.manager.mode。

|初态和路线|首次及最终判定|步数 / 推理次数|仿真 / 实耗 s|后续等待次数 / 秒|模型加载 / 首次等待 s|首次闭爪 / 抬起步|
|---|---|---:|---:|---:|---:|---:|
|A 00（`artifacts/phase11e/paired-lLjzLZKF/live/A-00/episode.mp4`）|成功|74 / 5|3.70 / 9.40|4 / 1.62|4.39 / 3.89|35 / 51|
|B 00（`artifacts/phase11e/paired-lLjzLZKF/live/B-00/episode.mp4`）|成功|75 / 5|3.75 / 8.71|4 / 1.57|2.65 / 3.19|40 / 56|
|C 00（`artifacts/phase11e/paired-lLjzLZKF/live/C-00/episode.mp4`）|成功|76 / 5|3.80 / 8.86|4 / 1.55|2.22 / 3.28|35 / 52|
|A 01（`artifacts/phase11e/paired-lLjzLZKF/live/A-01/episode.mp4`）|成功|76 / 5|3.80 / 8.90|4 / 1.55|2.39 / 3.37|35 / 49|
|B 01（`artifacts/phase11e/paired-lLjzLZKF/live/B-01/episode.mp4`）|成功|260 / 17|13.00 / 23.39|16 / 6.34|2.88 / 3.31|41 / 237|
|C 01（`artifacts/phase11e/paired-lLjzLZKF/live/C-01/episode.mp4`）|成功|75 / 5|3.75 / 8.83|4 / 1.61|2.90 / 3.24|37 / 52|
|A 05（`artifacts/phase11e/paired-lLjzLZKF/live/A-05/episode.mp4`）|预算耗尽|280 / 18|14.00 / 24.51|17 / 6.65|2.97 / 3.16|35 / —|
|B 05（`artifacts/phase11e/paired-lLjzLZKF/live/B-05/episode.mp4`）|预算耗尽|280 / 18|14.00 / 24.65|17 / 6.75|2.59 / 3.09|40 / —|
|C 05（`artifacts/phase11e/paired-lLjzLZKF/live/C-05/episode.mp4`）|预算耗尽|280 / 18|14.00 / 24.17|17 / 6.58|2.07 / 2.96|36 / —|

- 00 中 A 与 11B 的 74 条动作相同。B、C 在第 17 步才改变指令，因为第一块已经用完，第二次推理看到了各自的现场。回放 B 没碰到碗，闭环 B 第 43 步碰到碗，第 56 步确认抓起。
- 01 中 B 第 41 步闭爪，第 70 步重新开爪；直到第 228 步才第一次双指碰碗，第 237 步达到双指接触且抬升至少 30 mm。控制限幅记录出现在第 193、209、210 步，晚于首次抓取未成，不能直接用来解释第一次失手。这些均在一次工具调用内。
- 05 中三路第一次碰碗分别在第 36、39、36 步，最大抬升分别为 10.9、6.8、10.5 mm。首个可观察到的共同问题在抓取和抬起阶段。尚不能归因到某个控制器或模型。
- **6 个成功回合均在夹爪仍接触碗时触发环境成功。** 沿用 LIBERO 终止规则，未额外步进。没有一次独立确认完全松爪并稳定放置。每步反馈在 steps.jsonl，事件见 motion.json。夹爪减碗、碗减盘及爪宽的明细见结果索引第 05 节。[补读位置](../scripts/phase11e/poses.py) 用每回合保存的动作独立复放，1,476 步的原有接触、速度、指距、碗盘相对位置、运动标志与终止结果全部匹配。位置补读不另计成绩。闭环的碰碗步号取策略步末，与 11E.2 的 2 ms 子步采样精度不同。

三路均按 500 Hz 更新，A 原生 OSC，B 无前瞻，JTC 每段 50 ms、末速为零，关节伺服 Kp 150、Kd 24.495。C 运行日志（`artifacts/phase11e/paired-lLjzLZKF/live/C-00/run.log`） 确认 CRISP active、七路 effort、操作空间模式、重力和科氏补偿，使用[原配置](../scripts/phase11d/bridge/controller.yaml)。各回合同一时刻只有一个手臂控制器。九个回合共 96 个推理块、1,476 条策略动作、36,900 个物理步，稳定步骤单列。

计时从第一次请求动作到回合结束。实耗含首次等待、后续等待、节拍和执行，加载单列。每个回合前 10 步均通过原有自由运动判定，测量 execute_step 调用到反馈，包括控制桥、物理步进和相机，不含策略推理、等节拍或额外的运动探针。保留首步时冷启动影响较大，去掉首步再列一组。每路只有三个回合。

|路线|含首步 30 次 P50 / P95 ms|去首步 27 次 P50 / P95 ms|
|---|---:|---:|
|A|20.92 / 42.37|20.87 / 22.26|
|B|20.93 / 53.82|20.74 / 22.81|
|C|18.46 / 43.81|18.36 / 19.71|

## 11E.4　隔离、回退与复现

[隔离测试](../scripts/phase11e/isolation.py) 在每路各做两次同场景启动和一次新场景启动，每次只消费一个真实的 11B 动作。旧代次、已停止的执行器、重复占用及占用中切换都被拒绝，拒绝和停止时状态散列、环境步数、控制拍及采纳计数不变。实测记录（`artifacts/phase11e/paired-lLjzLZKF/isolation/result.json`）。九个正式回合停止后队列与在途数均为 0。

结束 B-05 后，在新进程新回合切回 A-00。两次观察和一次真实 SmolWAM 预览（`artifacts/phase11e/paired-lLjzLZKF/fallback/A-00/view-2.json`） 均零下发、零物理步，队列保持空。正式执行后 74 步成功（`artifacts/phase11e/paired-lLjzLZKF/fallback/A-00/summary.json`），动作与首次 A-00 逐项一致，不计入九个回合。11F 用 A，B/C 后续优先 C，下一项验证是多初态接触与松爪时的实际力矩、滤波和接触稳定性，尤其是 05 未能抓起的原因。保留默认设置。

```bash
# 在仓库根目录运行
# 11E.2–4 全套，始终生成新目录。11E.1 单独用上文的 mac.sh
caffeinate -i scripts/phase11e/paired.sh

# 单独切回 A 并核对只读与预览
out=$(mktemp -d artifacts/phase11e/rollback-XXXXXXXX)
caffeinate -i .rpent-venv/bin/python -B -u -m scripts.phase11e.live "$out" A 0 --preview

# 不启动模型，重算本次报告和视频帧数
py="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
"$py" -B -m scripts.phase11e.report artifacts/phase11e/paired-lLjzLZKF
```

脚本沿用本机已构建的两座控制桥、KDL 动态库、09E 的 command-1.json 和 11B 的动作记录。额外用 ffprobe 读视频帧数，markdown-it-py 生成本地索引。每次运行创建新目录。实验在发布前的本地工作区运行。新增代码在 scripts/phase11e 下，另对 [replay_managed.py](../scripts/phase11c/replay_managed.py) 补录制版本兼容和 CRISP 选择。原始调度和后端代码未改动。最小回归 68 项（`artifacts/phase11e/paired-lLjzLZKF/tests.log`） 与 22 项（`artifacts/phase11e/paired-lLjzLZKF/rpent.log`） 全部通过。
