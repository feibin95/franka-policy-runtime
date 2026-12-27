# 阶段 11 · 把后续动作接上

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

## 当前版本

**SmolWAM 异步 A 在队列耗尽后保留正在计算的预测。** 主线程暂停仿真，等结果就绪，按实际完成的动作数对齐。预取时机仍跟随推理耗时，但对本机 16 步的相对动作块加了 7 步上限。交互入口 09E 保持同步默认值。两条执行路径都启用单帧视觉编码和 FP32 主干优化。

当前实测与视频（`artifacts/phase11/speed-E5N16l1S/verify/index.html`） · 半精度对照（`artifacts/phase11/speed-E5N16l1S/half-awake/index.html`） · 动作核对（`artifacts/phase11/speed-E5N16l1S/audit.json`）

上一轮调度优化的时间线与视频（`artifacts/phase11/tune-2W7rSsjG/final/index.html`） · 逐请求记录（`artifacts/phase11/tune-2W7rSsjG/final/requests.jsonl`） · 原版同期复跑（`artifacts/phase11/tune-2W7rSsjG/baseline/index.html`） · 独立策略实测（`artifacts/phase11/tune-2W7rSsjG/model_final.json`） · 检查日志（`artifacts/phase11/tune-2W7rSsjG/tests.log`）

~~~bash
# 在仓库根目录运行
scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0
~~~

### 在 M4 Pro 上缩短动作推理时间

当前 MPS 执行默认保留 FP32 主干并启用 [ActionForward](../scripts/wam/action_forward.py)。适配的是本地锁定的 SmolWAM 1.0.0、单样本推理、固定权重和单推理线程。模型版本为 `c269c6e3`，作者代码为 `dde1e5bf`，PyTorch 为 2.14.1。升级模型、时间步、文本长度或后端时要重新核对动作。预览和显式索取未来特征时继续走完整前向。预取水位、动作对齐、20 Hz 节拍和每块 16×7 的输出都保持原值。

~~~text
双相机、状态、指令 → 单帧编码 → 共享主干 → 动作行计算 → 16×7 → 原调度器
                                           ↳ 仅在预览时保留完整图像特征并解码
~~~

- 模型内部每轮都有两个固定的时间值。每层只缓存对应的两行调制系数，按当前模型布局展开。相机、机器人状态、动作和指令都不进入这份缓存。
- 文本占 32 行，补零到 512 行。在无偏置的 K、V 投影时跳过后面的 480 行，进入注意力计算之前把零补回去，保持原来的归一化。[上游 pad_context](https://github.com/iitimii/SmolWAM/blob/main/smolwam/model.py)
- 动作和未来画面共享一次前向。[作者模型卡](https://huggingface.co/timiiowolabi/SmolWAM) 最后一层自注意力完成后，跨注意力和前馈网络可以按行独立计算。执行时只算覆盖动作的 64 行，保留此前所有视觉交互。直接裁到 28 行在这台机器上出现了约 4.77×10⁻⁷ 的动作差异，已放弃。该精简计算的其余图像行不能用于预览，调用结束时恢复完整模型方法。

**单块实测**使用 3 个黑碗初态的真实双相机观测，按模式交错计时，每项先预热再取 18 次。FP32、FP16 分进程运行，覆盖输入到 CPU 可用动作，不含仿真、模型加载和 RPent。延迟为毫秒，差异对比保存的原始 FP32 动作。

| 主干及执行方式 | P50 | P95 | 最大动作绝对差 |
|---|---:|---:|---:|
| 上一版 FP32，已缓存文本并使用单帧编码 | 448.8 | 450.1 | 0 |
| 当前默认 FP32 | 405.1 | 408.7 | 0 |
| 上一版计算方式，实验 FP16 | 400.0 | 403.9 | 0.001884 |
| 当前计算方式，实验 FP16 | 361.4 | 364.5 | 0.001884 |

FP32 实测（`artifacts/phase11/speed-E5N16l1S/fp32.json`） · FP16 实测（`artifacts/phase11/speed-E5N16l1S/fp16.json`） · 探索实验（`artifacts/phase11/speed-E5N16l1S/second.log`） · 逐回合核对（`artifacts/phase11/speed-E5N16l1S/audit.json`）

**闭环实测**固定任务、初始物理状态、相机、指令、权重、预算与 20 Hz 节拍。每列每行一次，五行覆盖三个初态。耗时从回合派发循环开始到环境结束，括号内为实际步数。三列的 15 回合均由 LIBERO 判为成功，未额外确认松爪后稳定。首次 FP16 批次跨 Mac 休眠，保留原记录（`artifacts/phase11/speed-E5N16l1S/half/index.html`），下表使用恢复供电后的独立复跑。

| 路径、初态 | 上一版 FP32（`artifacts/phase11/speed-E5N16l1S/baseline/index.html`） | 默认 FP32（`artifacts/phase11/speed-E5N16l1S/verify/index.html`） | 实验 FP16（`artifacts/phase11/speed-E5N16l1S/half-awake/index.html`） |
|---|---:|---:|---:|
| 同步 00 | 6.28 s（74） | 6.32 s（74） | 5.80 s（74） |
| 异步 00 | 5.35 s（73） | 5.09 s（73） | 4.41 s（74） |
| 同步 01 | 6.41 s（76） | 6.47 s（76） | 5.90 s（76） |
| 异步 01 | 5.60 s（80） | 5.52 s（80） | 4.73 s（80） |
| 异步 05 | 6.30 s（76） | 6.08 s（76） | 5.59 s（76） |

FP32 两版 379 条实际动作逐项相同。三个异步回合从相机渲染到可交付的稳态 P50 从 469.0 降到 430.8 ms，各取 23 次。首动作后等待从 22 次共 2.80 s 降至 5 次共 2.04 s，墙钟合计从 17.25 降至 16.69 s。两个同步回合等待减少，合计墙钟反而增加 0.10 s。模型加速不能直接当作回合加速。FP16 输出数值和部分执行步数发生变化，实验开关仅供仿真，样本不足以比较成功率。

异步请求（`artifacts/phase11/speed-E5N16l1S/verify/requests.jsonl`）中剩余 5 次等待都发生在前缀分歧触发重算之后。例如初态 00，第 54 步发起，第 61 步核对已执行的 7 个增量，累计平移指令差范数 1.33 超过现有阈值 1.0，重新取当前观测等了 412 ms。没有放宽检查。下一项值得测的是分歧发生前的动作方向和抓取阶段。

**复现**用仓库当前的仿真解释器和原有本地缓存。三次仿真各生成独立目录。模型计时依赖上轮保留的 `bench-jUk4HeDV` 样本。

~~~bash
# 在仓库根目录运行
sim="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
out=$(mktemp -d artifacts/phase11/speed-XXXXXXXX)
export HF_HUB_OFFLINE=1 PYTHONPATH="$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
"$sim" -B -m scripts.phase11.bench_wam "$out/fp32.json" --trunk --repeat 18
"$sim" -B -m scripts.phase11.bench_wam "$out/fp16.json" --trunk --repeat 18 --fp16
scripts/phase06/mac.sh --phase11 --full-trunk --warm --cases S:0 A:0 S:1 A:1 A:5
scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0 S:1 A:1 A:5
scripts/phase06/mac.sh --phase11 --fp16 --warm --cases S:0 A:0 S:1 A:1 A:5
~~~

正常切换（`artifacts/phase11/regression-fppznxev/dialog.json`）和中断恢复（`artifacts/phase11/regression-nq15z_22/dialog.json`）均用真实 SmolWAM 和 LIBERO，脚本指定调用，未请求在线规划模型。观察与预览零动作。正常回合在第 142、256 步结束两次调用。中断回合在第 142、147、250 步结束三次调用。两次环境成功，黄油稳定计数 0/5，严格核实仍为 false。另有 49 项推理与调度测试（`artifacts/phase11/speed-E5N16l1S/tests.log`）、22 项工具测试（`artifacts/phase11/speed-E5N16l1S/tool-tests.log`）和 1 项仿真探针（`artifacts/phase11/speed-E5N16l1S/motion-test.log`）通过。

### 上一轮调度优化中，第 17 步之前发生了什么

初态 0，异步 A。第 9 步执行完毕时，A 还剩 7 步。此时拍照观测，预测的第一个动作对应全局第 10 步。

~~~text
全局动作步     1 … 9  │ 10 … 16             │ 17 … 25
旧块 A         已完成 │ 继续用掉 A10～A16    │
新块 B                │ 根据第 9 步观测计算   │ 执行 B8～B16
                                      队列空，等约 5 ms
~~~

第 16 步后仿真在等待时不前进。结果就绪后，跳过 16 − 9 = 7 个已覆盖动作，使用从索引 7 开始的 9 条动作。第 17 步用 B8。没有重复下发 A16，也没有因为队列空再请求一遍。若结果提前回来，仍在派发时按最新步号裁剪，并替换未执行的旧尾部。

**为什么选 7 步。** 假设当前推理期间把剩余 R 步全部用完，16 步预测还剩 16 − R 步。当前循环先派发新块首动作，到下一拍才判断是否预取。希望这时仍有至少 R 步，就需要 16 − R − 1 ≥ R，所以整数 R 最大为 7。这个上限针对当前循环，独立于时延估计。模型更快时可在剩余更少的步数才触发。一次只有一个候选请求在途。

实现见 [WamDriver](../scripts/wam/driver.py)、[水位估计](../src/robot_policy_demo/robot_policy_demo/trajectory_scheduler.py) 与 [observe、take_action、publish_action](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py)。单轴与历史模型沿用各自的原水位上限。仿真暂停等待只适用于这个可停钟的环境。

**哪些预测仍会作废。** 保留代次、指令、一轮只接收一次、全过期和已消费前缀分歧检查。初态 0 在第 54 步提交的一次预测，到第 61 步发现已覆盖的 XYZ 累计命令差范数超过原阈值 1.0，重新从第 61 步观测推理。这次等待约 442 ms。阈值度量的是归一化指令差，不等于实际位置误差。终止时另有一条未完成的请求被隔离。

### 关掉未来预测能省多少时间

作者接口（`artifacts/wam/upstream/smolwam/policy.py`） 的 return_future 控制返回值。网络前向（`artifacts/wam/upstream/smolwam/model.py`） 的动作和未来视角共享主干，两个未来视角的 token 参与自注意力。实测在 return_future=False 时，前向仍产生 actions 和 fut_latents。删除这些 token 会改变模型计算，未做这一改动。原执行循环就没有调用 decode_future 生成 RGB 预测图。现在普通执行只取动作，不再为首块复制未来特征到 CPU。[预览](../scripts/phase09e/preview.py) 和 [诊断](../scripts/wam/probe.py) 仍能取出预测。

用初态 0、1、5 的三份真实观测，交错轮换各配置，分别预热后计时 12 次。M4 Pro、MPS、同一份 FP32 主干和原 VAE 精度。以下只测单块输入到 CPU 可用动作，不含仿真和 RPent。

| 逐项加入改动 | 单块 P50 | P95 | 图像编码 P50 |
|---|---:|---:|---:|
| 作者接口返回动作与未来特征 | 525.0 ms | 528.6 ms | 145.5 ms |
| 仅返回动作 | 525.8 ms | 527.2 ms | 145.6 ms |
| 再复用当前指令的文本特征 | 517.4 ms | 518.5 ms | 145.4 ms |
| 再跳过无效的时间补零计算 | 443.0 ms | 444.7 ms | 71.1 ms |

每条 16 × 7 动作块都与原记录精确相同。首次读取新目标重新编码，回合重置时清理文本缓存。相机特征每次重新算。单块 P50 减少约 15.6%，本次主要收益来自 [单帧编码](../scripts/wam/single_frame.py)。

原编码器支持视频，每张单帧图在时间维前面补两帧零。对冻结编码器中符合条件的 22 个因果卷积，只在单帧、无历史时取原 3D 卷积核最后一个时间切片。保留空间补边、偏置和精度。多帧、有历史和解码仍走原路径。改动仅在当前模型实例执行时生效，结束恢复。另测的 2D 卷积方案（`artifacts/phase11/tune-2W7rSsjG/probe_vae.json`） 更快，但动作数值发生变化，未采用。没有修改作者仓库或权重。

### 调度和模型分开测

只比较黑碗初态 0。前五行沿用原模型执行方式，最后一行再加入文本复用与单帧优化。不同配置没有做大样本统计。

| 配置 | 墙钟秒 | 现象 |
|---|---:|---|
| 原异步（`artifacts/phase11/tune-2W7rSsjG/baseline/index.html`） | 8.59、7.89 | 每轮 14 次请求，因队列耗尽作废 4 次 |
| 只改成等待（`artifacts/phase11/tune-2W7rSsjG/wait/index.html`） | 5.98、6.29 | 每轮 10 次请求，仍有提前换块 |
| 等待，上限 8（`artifacts/phase11/tune-2W7rSsjG/cap8/index.html`） | 6.73、6.42 | 8、7 步交替触发，两次前缀分歧 |
| 等待，上限 7（`artifacts/phase11/tune-2W7rSsjG/cap7/index.html`） | 5.94 | 一次分歧，预取基本保持在剩 7 步 |
| 等待，上限 6（`artifacts/phase11/tune-2W7rSsjG/cap6/index.html`） | 6.13 | 累计等待 1.61 秒 |
| 等待，上限 7，优化编码（`artifacts/phase11/tune-2W7rSsjG/final/index.html`） | 5.19 | 9 次请求，累计等待 0.48 秒 |

### 最终配对

时钟、任务、固定初态、种子、控制器、指令和权重沿用上一版。首动作后的累计等待已计入墙钟。S/A 分别为同步与异步。两者都应用了新的编码优化。

| 初态 | 额外延迟 | S 步数 | A 步数 | S / A 墙钟秒 | S / A 等待秒 |
|---|---:|---:|---:|---:|---:|
| 0 | 0 | 74 | 73 | 6.48 / 5.19 | 1.72 / 0.48 |
| 1 | 0 | 76 | 80 | 6.63 / 5.64 | 1.72 / 0.53 |
| 5 | 0 | 280，未完成 | 76 | 24.18 / 6.29 | 7.41 / 1.39 |
| 0 | 100 ms | 74 | 73 | 7.09 / 6.14 | 2.21 / 1.32 |
| 0 | 200 ms | 74 | 73 | 7.60 / 6.95 | 2.62 / 2.01 |

除表内标明未完成的一次外，其余均触发 LIBERO 成功。初态 5 的 S 仍未抓起，失败回合不作等量任务的速度比较。所有 953 条实际派发动作均逐值对应本次预测的有效切片。5 个 S 回合共 578 条命令，与上一版 S 逐值相同。5 个 A 回合共 23 次用上队列耗尽后才就绪的有效预测，7 次因前缀分歧重新观测。初态 0 的 A 仍有 7 次短长不一的阻塞，20 Hz 是派发上限。成功时尚未独立确认松爪并放稳。样本不能用来推断整体成功率。

~~~bash
# 在仓库根目录运行
scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0 S:1 A:1 S:5 A:5 S:0:100 A:0:100 S:0:200 A:0:200
# 只改变预取上限，保留当前编码与队列等待逻辑
scripts/phase06/mac.sh --phase11 --warm --cases A:0 --prefetch-cap 8
# 只测模型。默认读取阶段 11 已保存的三个初始观测，输出文件须为新路径
sim="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
out=$(mktemp -d "$PWD/artifacts/phase11/profile-XXXXXXXX")
HF_HUB_OFFLINE=1 PYTHONPATH="$PWD/artifacts/phase06/sim-deps" "$sim" -B -m scripts.phase11.bench_wam "$out/model.json"
~~~

初态 0 在主对照后又做了 两次复跑（`artifacts/phase11/tune-2W7rSsjG/repeat/index.html`）。三次新 S 为 6.48、6.57、6.51 秒，三次新 A 为 5.19、5.24、5.28 秒。中位数从 6.51 降到 5.24 秒，约少 19.6%。S 每次 74 步，A 每次 73 步，故这里比较的是同一目标的实际完成用时。

### 功能回归

- 09E 与正常双目标（`artifacts/phase11/regression-8shq2i9w/dialog.json`） 和 中断恢复（`artifacts/phase11/regression-h1x0fyse/dialog.json`） 采用脚本给定的工具选择和模拟 SDK 回执，实际运行 Toolkit、SmolWAM 和仿真。观察与预览均零动作。两次执行在全局步 142、256 结束。注入中断时为 142、147、250。环境均成功，黄油稳定计数为 0/5，严格确认仍为 false。
- 三种指令的模型探针（`artifacts/wam/probe-dft5bc34/probe.json`） 只做预测，步号保持 0。单独请求预览时仍可看到 现场（`artifacts/wam/probe-dft5bc34/primary_image-now.png`） 和 未来预测（`artifacts/wam/probe-dft5bc34/primary_image-forecast.png`）。
- 71 项自动化检查（`artifacts/phase11/tune-2W7rSsjG/tests.log`） 覆盖异步等待、晚到与重复结果、旧代和指令切换、时间卷积回退、文本缓存、观察预览和仿真探针。回归命令沿用下方记录，调度测试加上 scripts/phase11/test_single_frame.py。

## 初版历史记录 · 队列耗尽时作废重算

以下为改动前的实测、设计和证据，保留用于解释原问题。旧命令现在会运行新版，不能用来重新生成旧策略结果。需要当前行为和命令时，请看本文开头。


配对实测、时间条和视频（`artifacts/phase11/bench-jUk4HeDV/index.html`） · 8 回合同步计时（`artifacts/phase11/bench-jUk4HeDV/timing/index.html`） · 独立复跑（`artifacts/phase11/bench-cn2zvmnb/index.html`） · 测试输出（`artifacts/phase11/bench-jUk4HeDV/tests.log`）

## 先跑最小对照

在这台 Mac 已有的 [SmolWAM 环境](smolwam.md) 中执行。每次默认创建独立目录，终端首行 OUTPUT 给出路径。看里面的 index.html。需要复用别的已核实文字时，用 --source 指向带 instruction 的已存工具参数 JSON。

~~~bash
# 在仓库根目录运行
scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0
~~~

初版实验曾按下面的顺序分进程执行。首条记录进程冷启动。其余两条各用一次独立真实推理预热，预热不下发动作。以 S 或 A、初态、附加返回延迟毫秒数标识一个实验。重复的案例目录会被拒绝覆盖。

~~~bash
# 在仓库根目录运行
mkdir -p artifacts/phase11
out=$(mktemp -d "$PWD/artifacts/phase11/bench-XXXXXXXX")
scripts/phase06/mac.sh --phase11 --output "$out/timing" --cases S:0 --repeat 8
scripts/phase06/mac.sh --phase11 --output "$out" --warm --cases S:0 A:0
scripts/phase06/mac.sh --phase11 --output "$out" --warm --cases S:1 A:1 S:5 A:5 S:0:100 A:0:100 S:0:200 A:0:200
open "$out/index.html"
~~~

### 代码主线

~~~text
09E 交互入口  SceneTools.execute_wam → dispatch → ContinuousScene.execute
                                               ↓
                  phase09c.scene.serve → run.episode ← phase11.run.trial
                                               ↓
                        Driver.next_action → LiberoRuntime.observe
                                               ↓
                  InferenceWorker → WamDriver.predict_action_chunk
                                               ↓
                   SmolWAM.predict_action → CPU 可用的 16 × 7 动作
                                               ↓
        LiberoRuntime.publish_action → TrajectoryScheduler.next_window
                                               ↓
                    take_action → env.step → OSC → MuJoCo
~~~

通过 [09E 工具](../scripts/phase09e/planner.py)、[跨进程指令](../scripts/phase09c/run.py) 和 [仿真进程](../scripts/phase09c/scene.py) 可以追到同一入口。配对实验由 [trial](../scripts/phase11/run.py) 直接进入 [episode](../scripts/phase06/run.py)，固定 09E 实际工具参数（`artifacts/phase09e/live-qio4__ye/command-1.json`），不重复调用在线规划器。

> pick up the black bowl between the plate and the small ramekin and place it on the plate

[WamDriver](../scripts/wam/driver.py) 复用原相机方向适配和 9 维本体输入，模型按作者布局处理腕相机、主相机。两路初始 RGB 都是 256 × 256。每轮 check_inputs 核对原版输入。此次语言走本地 BERT。单块输出 16 个相对 OSC 命令，每个为 XYZ 增量、旋转增量和夹爪，正号闭合、负号打开。动作索引 0 对应观测后下一步。没有额外插值或旧动作补尾。

- 权重 timiiowolabi/SmolWAM，revision c269c6e3a9c113b2b04187daf977c09486e2eadc，作者代码 dde1e5bfe35c439499343c6d70e9cd32c96d0b36。[来源与校验](../scripts/wam/prepare.py)。MPS，torch.float32。
- libero_spatial，task_id=0。初态 0、1、5 分别固定种子 42、43、47，初始化稳定 10 步，策略预算 280 步。S/A 各对的初始物理状态、稳定后的状态、相机和本体输入摘要完全相同。旧 C/05 的物理摘要和种子也匹配，但旧图像是 360 × 360，旧策略的表现不参与比较。
- 每条策略动作推进 0.05 秒仿真时间，墙钟相邻派发至少间隔 0.05 秒。没有动作时仿真暂停，等待不计入物理步号。视频为每步一帧，附初始帧，按 20 fps 播放。看等待请用报告中的墙钟时间条。

## 初版 11A · 时间预算

初态 0 的同步计时重复 8 回合，全部在第 74 步触发 LIBERO 成功。进程首次相机开始渲染至动作可交付为 4.373 秒，其中作者接口计时 4.248 秒。权重加载和 RPent 对话另计。每回合去掉首次请求后，剩余 32 个请求的 P50 为 574 ms、P95 为 601 ms。各环节中位数为预处理 3 ms、VAE 编码 159 ms、模型前向含取回结果 389 ms。各项中位数不直接相加。执行没有解码预测图。作者接口已经在推理内部完成 MPS 同步并返回 CPU 数组，未逐控制步额外同步设备。

20 Hz 下用 574 ms 向上取整估计需要 12 个周期。对连续两次延迟相同、单个请求在途的理想时钟，旧队列需至少 12 步，新块裁掉 12 步后最多剩 4 步。没有一个固定水位能同时满足这两个条件。16 步窗口只做对齐的理想稳态上界约为 400 ms。还要留 2 步重叠时约为 350 ms。它们只用于定位瓶颈，实际裁剪一律看步号。

## 初版 11B · 第 17 步为什么断了

[运行时](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 复用 [原调度器](../src/robot_policy_demo/robot_policy_demo/trajectory_scheduler.py)。S 只在队列空时请求。A 以首个延迟估计起步，随后用最近最多 100 个有效稳态延迟的最大值加一拍，封顶 0.8 秒。队列耗尽重算时重新估计。这里不用固定前 10 步或剩 5 步触发。调度器只在仿真主线程接收结果、读取实际进度、替换剩余队列，工作线程只产生候选。

以下来自 A 初态 0 的真实记录（`artifacts/phase11/bench-jUk4HeDV/A-00-0-00/A/00/report.json`）。观测、返回、切换按已完成步数计。动作索引从 0 开始，实际执行步从 1 开始。

| 请求 | 观测步 | 发起时剩余 | 线程返回步 | 切换步 | 首索引 | 新队列长度 | 结果 |
|---|---:|---:|---:|---:|---:|---:|---|
| 1 | 0 | 0 | 0 | 0 | 0 | 16 | 从第 1 步开始 |
| 2 | 1 | 15 | 10 | 11 | 10 | 6 | 第 12 步执行新块索引 10，替换 5 步旧动作 |
| 3 | 12 | 5 | 17 | — | — | 0 | 旧队列耗尽，预测作废 |
| 4 | 17 | 0 | 17 | 17 | 0 | 16 | 从第 18 步继续 |

第 2 个请求的推理期间旧块完成第 2～10 步，第 11 步也在切换前完成。只跳过 11 − 1 = 10 步。第 3 个请求发出时仅剩 5 步，很快用完。第 4 个请求在单工作线程里等旧计算退出约 266 ms，再推理约 529 ms。扣掉下一拍前的可用时间，实际阻塞 764 ms。第 17、34、51、68 步后都出现同类停顿。严格耗尽重取的处理会增加开销。

取消、重置、换目标和恢复时，清空队列并隔离旧代次、旧请求与重复返回。同一异步回合中直接改变指令会停止并要求重置策略。前缀已全部过期时丢弃。异步路径还比较相同已消费时段的两组归一化 XYZ 指令，裁到各轴 ±1 后累计差的范数大于 1 时重新取当前观测。这个阈值是实验选择，属于命令分歧指标，不能当作实测位姿误差。真实配对中没有触发，单测覆盖拒收。

## 初版 11C · 配对结果

墙钟从首个请求循环开始，到最后一次环境步和判定结束。首动作耗时、后续等待、环境步进为不同统计项。原始报告另存包含排空线程与写文件在内的结束时刻。推理与仿真可重叠。延迟只加在推理线程真实计算完成以后，包括第一个请求。

| 初态 | 附加延迟 | S 结果 / 步 | A 结果 / 步 | S / A 墙钟秒 | S / A 首动作后等待秒 |
|---|---:|---|---|---:|---:|
| 0 | 0 | 成功 74 | 成功 74 | 6.89 / 7.74 | 2.07 / 3.04 |
| 1 | 0 | 成功 76 | 成功 78 | 6.99 / 8.31 | 2.08 / 3.03 |
| 5 | 0 | 耗尽 280 | 成功 77 | 24.75 / 7.79 | 8.92 / 3.03 |
| 0 | 100 ms | 成功 74 | 成功 77 | 7.21 / 9.25 | 2.52 / 4.38 |
| 0 | 200 ms | 成功 74 | 成功 76 | 7.74 / 10.54 | 2.95 / 5.65 |

- 初态 0 的 S 和 A 都推进 3.70 秒仿真时间，首动作分别为 0.833 和 0.711 秒，环境步进累计 1.431 和 1.769 秒。A 发了 14 个请求，9 个被采用，4 个因耗尽作废，最后 1 个随成功终止。S 只需 5 个请求。独立复跑 S 用时 6.91 秒、A 用时 7.49 秒，两者均成功，A 为 73 步。异步回合可能因为到达时机不同而改变执行步数。
- 三个不注入的 A 回合排除首请求和终止作废请求，36 次取图到交付的 P50 为 555 ms、P95 为 806 ms，包含排队和耗尽作废的计算。10 个配对回合逐一核对全部 960 条实际 7 维命令，均等于对应原始预测的指定切片。8 回合早期计时未逐块保存向量，单独列出。
- 初态 5 的 S 在第 36 步接触碗，最高只抬升 1.09 cm，没有双指夹住的证据。闭爪后首次开爪在第 73 步，当时碗相对盘子的 XYZ 为 −13.16、0.08、−0.41 cm。A 在第 51 步达到双指夹住并抬高 3 cm 的抓起条件。保留 S 失败视频（`artifacts/phase11/bench-jUk4HeDV/S-05-0-00/S/05/episode.mp4`） 和 A 成功视频（`artifacts/phase11/bench-jUk4HeDV/A-05-0-00/A/05/episode.mp4`）。一次差异不能证明异步提升成功率。
- 成功只取 info['is_success']。9 个成功回合结束前均未发出闭爪后的开爪命令。结束时碗和盘子满足环境关系，但还未独立确认夹爪松开、离开并稳定放置。保持原终止规则，不补动作。

### 为何没做融合 B

只读 [MotionProbe](../scripts/phase11/motion.py) 记录接触、间距、实际末端速度、夹爪和碗相对盘子的位置。自由运动初筛要求无接触、移动机构与环境相距至少 3 cm、末端速度至少 1 cm/s。用同初态同延迟 S 组块内相邻 XYZ 差值范数 P95 作为本轮突变参考，另查反向、夹爪变化和旧新同槽最多两步的方向。

主对照 20 个仍有未提交重叠的切换点，没有同时满足自由运动与明显突变的点。初态 0 的 A 在第 11、28 步后两处自由重叠的指令差只有 0.011 和 0.041，低于参考 0.233。A 最大差 0.425 出现在第 17 步后，旧队列已经是空的。S/A 最大接缝速度差为 0.078 / 0.077 m/s。没有合适的动作对可试混合，因此本轮未开启 B，也未调整旋转或夹爪。下一次优化优先缩短实际推理延迟，或单独验证剩余时间不足时跳过无望预取能省下多少等待。

原始回合索引（`artifacts/phase11/bench-jUk4HeDV/episodes.jsonl`） · 逐请求计时（`artifacts/phase11/bench-jUk4HeDV/requests.jsonl`） · 逐接缝对照（`artifacts/phase11/bench-jUk4HeDV/seams.jsonl`） · 汇总 JSON（`artifacts/phase11/bench-jUk4HeDV/summary.json`）

请求记录中的 capture_s 是本次双相机较早的渲染起点，cpu_ready_s 是作者接口返回反归一化动作的时刻，worker_ready_s 包含测试注入。after_forward_s 是作者内部总计时结束到接口返回的近似差额，含动作还原等，未独立计量每个算子。原始时间均为本机单调时钟，只在同一运行内相减。

## 初版 09E、09C 和 09D 回归

~~~bash
# 在仓库根目录运行
.rpent-venv/bin/python -B -m scripts.phase11.regression --normal
.rpent-venv/bin/python -B -m scripts.phase11.regression
~~~

[工具回归脚本](../scripts/phase11/regression.py) 直接驱动真实 RPent Toolkit、09E 的同场景入口、同步 SmolWAM、LIBERO 和 09D 的一次恢复。测试脚本指定授权范围与指令、模拟 SDK 图片回执，没有在线调用规划模型。两个场景都先验证观察和 16 步预览零策略动作，队列与物理状态未变，只读误发执行被拒。随后按固定顺序先奶酪盒，再黄油。此处验证默认同步路径没有回退，未把双物体实验切成异步。

| 场景 | 各次结束的全局步号 | 执行结果 | 证据 |
|---|---|---|---|
| 正常换目标 | 142 → 256 | 两次调用，恢复额度未使用 | 记录（`artifacts/phase11/regression-9htcdh30/dialog.json`） · 视频（`artifacts/phase11/regression-9htcdh30/episode.mp4`） |
| 第二次中断 | 142 → 147 → 250 | 黄油尝试在第 5 步中断，只追加一次黄油指令 | 记录（`artifacts/phase11/regression-8x3trhi1/dialog.json`） · 视频（`artifacts/phase11/regression-8x3trhi1/episode.mp4`） |

交接时同回合物理状态、步号与预算连续，各次结束队列和在途数均为 0。两次环境都报告成功，两件都在篮内。黄油稳定计数 0/5，严格核实字段 verified_all 均为 false。

### 本地检查

~~~bash
# 在仓库根目录运行
sim="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
PYTHONPATH=src/robot_policy_demo:scripts/phase06 "$sim" -B -m pytest -q src/robot_policy_demo/test/test_{libero_runtime,trajectory_scheduler,inference_worker}.py scripts/phase06/test_compare.py scripts/phase11/test_{alignment,single_frame,action_forward}.py
.rpent-venv/bin/python -B -m unittest scripts.phase09e.test_tools scripts.phase09d.test_recovery scripts.phase09b.test_metrics
MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config" HF_HUB_OFFLINE=1 PYTHONPATH="$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo" "$sim" -B -m unittest scripts.phase11.test_motion
~~~

实测 42 项调度与比较、22 项工具与恢复逻辑、1 项真实仿真探针测试通过。重新分析已有记录可用下面命令，不再加载模型。

~~~bash
"$sim" -B -m scripts.phase11.analyze artifacts/phase11/bench-jUk4HeDV
~~~

### 改动位置

- [Mac 启动脚本](../scripts/phase06/mac.sh) 增加 --phase11 分支。[episode](../scripts/phase06/run.py) 增加可选步后观测回调。
- [SmolWAM 适配器](../scripts/wam/driver.py) 保留同步默认值，记录 CPU 动作和作者分段计时。[运行时](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 处理耗尽重取、旧结果隔离、偏离拒收及返回延迟注入。沿用原工作线程、水位和裁剪算法。
- [阶段 11 脚本](../scripts/phase11/) 包含实验入口、只读运动探针、逐项核验、静态报告、回归脚本和测试。原始回合与索引保留在本机 artifacts/phase11/。未改 RPent 路由、模型权重、OSC、任务成功规则或控制节拍。
