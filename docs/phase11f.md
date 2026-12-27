# 11F · SmolWAM 抓碗时的动作交接

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

**建议继续用异步对齐，保持 7 步预取上限，本次无需融合。** 运行默认值未改。同步和异步的执行后端均为 [11E 选定的原生 OSC](phase11e.md)，由 ros2_control 管理。下文的 S、A 分别是同步、异步调度代号。

查看各次视频、原始记录和逐请求审计（`artifacts/phase11f/run-8rczXJwJ/index.html`） · 汇总数据（`artifacts/phase11f/run-8rczXJwJ/verified.json`） · 开跑前确定的初态与配置（`artifacts/phase11f/run-8rczXJwJ/plan.txt`）

## 在本机复现

```bash
# 在仓库根目录运行
# 推荐。每次自动创建新目录，终端 OUTPUT 行给出位置
caffeinate -i scripts/phase06/mac.sh --phase11 --arm-backend osc --warm --cases A:0
# 回退到相同模型、节拍和执行后端的同步路径，关闭预取
caffeinate -i scripts/phase06/mac.sh --phase11 --arm-backend osc --warm --cases S:0
# 三个初态配对，以及 00 上的结果延迟。只在最后两回合注入
caffeinate -i scripts/phase06/mac.sh --phase11 --arm-backend osc --warm --cases S:0 A:0 S:1 A:1 S:5 A:5 A:0:100 A:0:200
# 单独改一个实验参数，退出后不生效
caffeinate -i scripts/phase06/mac.sh --phase11 --arm-backend osc --warm --prefetch-cap 8 --cases A:0
```

复用本机离线环境、09E 的 指令记录（`artifacts/phase09e/live-qio4__ye/command-1.json`） 与相同执行入口，每回合实时推理。没有再次请求 RPent 规划。实验启动命令不会改变 09E 默认设置。脚本的 `--warm` 先在单独环境测一次冷推理，然后重新准备计分回合。延迟只加在计分请求的工作线程返回处，包含首块。0 ms 使用正常路径。回退用 S，不需要回滚工作树。

## 11F.1 · 边动边算的证据

实验在发布前的本地工作区运行，详见起始状态（`artifacts/phase11f/run-8rczXJwJ/before.txt`）和文件指纹（`artifacts/phase11f/run-8rczXJwJ/versions.sha256`）。本机 SmolWAM 代码 `dde1e5bfe35c439499343c6d70e9cd32c96d0b36`，权重 `timiiowolabi/SmolWAM@c269c6e3a9c113b2b04187daf977c09486e2eadc`，MPS FP32。每回合记录模型、配置、初态和稳定后状态的 SHA-256。任务为 `libero_spatial/0`，初态 00、01、05 的种子分别为 42、43、47。复位稳定 10 步单列，策略预算 280 步。每个初态逐项核对两路图像、9 维状态、文本特征和第一块输出。

```text
phase11.run.trial → phase06.run.episode → Driver.next_action
  ├─ LiberoRuntime.observe → InferenceWorker → WamDriver.predict_action_chunk
  │    主相机 + 腕部 + 状态 + 指令 → ActionForward → 16 × 7
  └─ LiberoRuntime.take_action → publish_action → TrajectoryScheduler.next_window
       一条动作 → ArmExecution.execute_step → ManagedSession.step
       → LIBERO env.step → OSC + MuJoCo → 实测观测及 info['is_success']
```

- [采图与计时](../scripts/phase11/run.py)和[原回合循环](../scripts/phase06/run.py)复用现有线程和场景。策略每个仿真步 50 ms，墙钟按上一次实际发送时刻限速，慢了不追帧。每条动作只提交一个目标，对应一次环境外层步进和 25 次控制更新。等待期间物理时间不前进。
- [WamDriver](../scripts/wam/driver.py) 使用 [ActionForward](../scripts/wam/action_forward.py)，输出完成反归一化的 OSC 控制量。执行时不解码未来图。前 3 项是平移增量控制量，接下来 3 项为轴角增量控制量，最后 1 项为夹爪，−1 张开、+1 闭合。它们不是关节角。原生 [osc_target](../scripts/phase11c/kinematics.py) 先通过控制器缩放，XYZ 从 ±1 裁剪映射至 ±50 mm，以当前实测末端位姿为参考。零旋转沿用先前目标方向。[执行后端](../scripts/phase11c/backend.py)保持不变。
- [调度器](../src/robot_policy_demo/robot_policy_demo/trajectory_scheduler.py)先按步号裁剪，再取最多 16 项。水位取近期耗时估计加一拍，上限 7 拍，至多一个请求在途。该模型没有使用老项目的 10 步窗口和固定剩 5 步触发。

**原版 00，A-00-0-00，epoch 1。** 回合（`artifacts/phase11f/run-8rczXJwJ/original/A-00-0-00/A/00/report.json`） · 请求（`artifacts/phase11f/run-8rczXJwJ/original/A-00-0-00/A/00/handoffs.json`）。策略步及块内索引从 0 开始。请求用 seq 从 1 编号，另有按观测生成的 request_id。跨批次用目录和回合号共同定位。

| 请求 | 观测后首槽 s | 请求时旧队列 | 合并时 c | 采用索引 | 实际执行槽 | 等待 |
|---|---:|---|---:|---|---|---:|
| #3 | 18 | 18–24 | 25 | 7–15 | 25–33 | 15.88 ms |
| #4 | 27 | 27–33 | 34 | 7–15 | 34–42 | 14.09 ms |

以 #4 开始采图为零点。12.50 ms 模型开始，98.20 ms 主机前向返回，426.36 ms 已完成 CPU 回读，426.52 ms 后处理结果交付，426.61 ms 入队，426.67 ms 提交首个新动作。前向返回后仍有 MPS 工作和数据回读，不能把返回时刻当成动作可用。交付时间取工作线程返回前，主线程实际接收另记 pickup_s。没有给每个物理步增加设备同步。

计算期间 #3 的索引 9–15 完整执行了 27–33。第 34 槽到期时还需等 14.09 ms，仿真停在 2.20 s（含初始化）。#4 跳过的前 7 项与实际执行的 7 项均为开爪。第 34 槽取 #4[7]，第 35 槽取 #4[8] 首次闭爪。34–37 槽执行后的爪宽依次为 79.49、78.65、74.35、67.56 mm。没有漏掉闭爪。原版与最终版 00 的 73 条命令逐项相同。

原版 00 的请求 4，入队时刻为墙钟零点（`artifacts/phase11f/run-8rczXJwJ/timeline.png`）

## 11F.2 · 只替换未提交动作

[LiberoRuntime](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 的执行线程独占出队和发布。工作线程只返回结果。合并时复核代次、在途请求身份和最新游标。已提交的动作不可撤回，取已完成、已提交和最新执行进度中的最大值为 c。真实仿真串行步进，通常提交与完成在合并时已经一致。单测另外覆盖在途指令。新块保留 `[c-s : c-s+16]`，不追加旧尾。未来块前有缺口时重新观察或明确停止。过期块不能覆盖有效动作。队列耗尽等待同一个请求，不重复位移。非有限值在进入后端前终止。

夹爪检查比较跳过区间内的开闭变化顺序，结合观测前一拍以及实测开口。若新计划依赖连续两拍闭合，Panda 仍处在本次测得的近全开区域（实验阈值 ≥75 mm），暂停采用并从当前观测重算。此阈值只用于识别明显矛盾，无法证明抓牢。原有累计平移前缀偏差阈值 1.0 保持不变。

**修正过一次误拦截。** 开发版 01（`artifacts/phase11f/run-8rczXJwJ/paired/A-01-0-00/A/01/handoffs.json`） 请求 #5 从 36 开始，实际为连续 7 拍闭爪，新预测先开 1 拍再闭 6 拍。只比较这 7 项会拒绝。第 35 槽是开爪，两条计划都完成一次开到闭的变化，实测已收至 31.78 mm。复测（`artifacts/phase11f/run-8rczXJwJ/final/A-01-0-00/A/01/handoffs.json`） 在第 43 槽接受索引 7，保留原有防漏闭爪判据。开发版保留，不重复计分。

## 11F.3 · 等待主要发生在哪里

最终批次加载 3.16 s，独立冷推理 3.98 s，每批只计一次。下表列出 0 ms 异步组所有在任务结束前返回的预取，单位 ms，从两路相机最早开始渲染到线程交付。星号标记前缀分歧，启动、无余量重算和终止时失效的请求另见逐请求记录。

| 初态 | 预取耗时（按顺序） | 发起余量 R / 跨过 d / 共同未来步 | 分歧后重算等待 |
|---|---|---|---:|
| 00 | 435.2、430.0、428.9、431.8、439.8、438.9* | 7 / 7 / 0 | 0.408 s |
| 01 | 427.3、433.4、436.7、429.4、430.4、448.1、427.7* | 7 / 7 / 0 | 0.409 s |
| 05 | 439.6、436.3*、434.1、446.9*、448.1* | 7 / 7 / 0 | 1.254 s |

18 次预取 P50/P95 为 434.69/448.08 ms，13 次采用的预取为 433.40/443.13 ms。P95 仅供参考。18 次的工作队列、准备、预处理、VAE 与模型计时中位数分别为 0.03、0.37、2.77、73.51、342.68 ms，未来图解码 0。GPU 时序以现有计时边界为准，不把各分位数相加。三个正常异步回合共等待 2.516 s，5 次分歧后重算占 2.070 s。00 的第 61 槽拒绝前缀偏差 1.330 的 #7，原地重算 #8，单次多等 408 ms。重算使用同一个现场，未重启任务。

**为什么不继续提前。** 16 项中跳 7 项还剩 9 项，实测合并时旧队列已经耗尽。按相同耗时把请求局部前移一拍的离线估计（`artifacts/phase11f/run-8rczXJwJ/aligned/A-00-0-00/A/00/watermark.json`）显示 6 次交付可能赶上，但更早观察会改变预测。改夹爪判据前用相同代码做的单变量对照如下。

| 00 上限 | 首动作 s | 稳态等待次数 / 秒 | 分歧重算 | 步数 | 墙钟 s | 结果 |
|---|---:|---:|---:|---:|---:|---|
| 7（`artifacts/phase11f/run-8rczXJwJ/aligned/A-00-0-00/A/00/report.json`） | 1.093 | 7 / 0.541 | 1 | 73 | 5.520 | 成功 |
| 8（`artifacts/phase11f/run-8rczXJwJ/cap8/A-00-0-00/A/00/report.json`） | 0.481 | 5 / 0.876 | 2 | 76 | 5.335 | 成功 |

上限 8 时实测请求余量在 8、7 之间变动。裁掉 8 项后剩 8 项，首条下发后只剩 7 项。等待次数少了，等待总量上升，首动作耗时也有波动，保留上限 7。队列暂停和调度节拍抖动都会影响 d，禁止把墙钟耗时除以 50 ms 当作丢弃步数。

## 11F.4 · 为什么不融合

同一片段的平移指令与实测末端速度变化（`artifacts/phase11f/run-8rczXJwJ/seam.png`）

原版 00 的逐交界诊断（`artifacts/phase11f/run-8rczXJwJ/original/A-00-0-00/A/00/seams.json`）中，32→33、33→34、34→35 的指令向量差依次为 1.71、11.22、11.03 mm，实测速度向量差分别为 4.63、34.48、33.29 mm/s。交界已接近闭爪，旧块无未提交余量。最后五个异步回合共 30 个交界，共同未来步均为 0。没有合格的融合点，未添加插值、动作混合或 RTC，无法判断融合对抓取的收益。

## 11F.5 · 配对结果

[六个配对回合的初态指纹与逐次等待数据](evidence/scheduling.json)

均为实际实时观测重新推理。每回合没有自动恢复，首次即最终。启动为调度开始到首条动作。墙钟含首动作等待、节拍和步进，排除权重加载、独立冷查询、任务结束后排空与写盘。等待次数为首动作后阻塞取结果的次数，同槽连续等两次计两次。暂停点按不同槽位去重。Δv 取所有交界的最大速度向量变化。

| 初态 / 配置 | 首次及最终 | 步数 | 启动 s | 等待次 / 秒 | 暂停点 | 整块过期 / 融合步 | Δv mm/s | 仿真 / 墙钟 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 00 原版 A | 成功 | 73 | 0.936 | 7 / 0.498 | 6 | 0 / 0 | 40.7 | 3.65 / 5.286 |
| 00 S | 成功 | 74 | 0.629 | 4 / 1.587 | 4 | 0 / 0 | 77.6 | 3.70 / 6.042 |
| 00 A | 成功 | 73 | 1.129 | 7 / 0.553 | 6 | 0 / 0 | 40.7 | 3.65 / 5.545 |
| 01 S | 成功 | 76 | 0.989 | 4 / 1.591 | 4 | 0 / 0 | 89.2 | 3.80 / 6.527 |
| 01 A | 成功 | 80 | 0.544 | 8 / 0.550 | 7 | 0 / 0 | 55.1 | 4.00 / 5.284 |
| 05 S | 预算耗尽 | 280 | 0.519 | 17 / 6.931 | 17 | 0 / 0 | 203.5 | 14.00 / 22.047 |
| 05 A | 成功 | 76 | 0.921 | 8 / 1.413 | 5 | 0 / 0 | 49.3 | 3.80 / 6.314 |
| 00 A +100 ms | 成功 | 73 | 0.607 | 7 / 1.323 | 6 | 0 / 0 | 40.7 | 3.65 / 5.770 |
| 00 A +200 ms | 成功 | 73 | 0.698 | 7 / 2.076 | 6 | 0 / 0 | 40.7 | 3.65 / 6.572 |

完整逐回合链接（`artifacts/phase11f/run-8rczXJwJ/index.html`）含开发对照，正式表中 S 使用 original/00、paired/01、05，A 使用 final。原版 A 与最终 A 在 00 的动作一致，无法据此宣称改动比原异步更快。05 同步未确认抓起，不能拿耗尽预算的时长算加速比。所有成功只按 LIBERO 原始判据，末帧仍有夹爪接触，未独立确认松爪后稳定。

延迟试验复用 00 的正常 A。三个延迟档逐条 73 步完全相同。延迟单调定时，无提前释放，额外调度抖动最大约 5.04 ms。五个正式异步回合有 23 次队列耗尽后采用迟到的有效后缀，5 个终止时未采用的请求无新增执行。合计检查 375 条正式异步命令。含同步、原版和开发记录，共 15 回合 1,327 条命令，来源、索引、每步一次提交和 25 次更新均通过。所有完整视频均为初始帧加每步一帧。

## 离线核查与回归

```bash
# 在仓库根目录运行
d=artifacts/phase11f/run-8rczXJwJ
py="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
(
  export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo:$PWD/scripts/phase06"
  export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config" HF_HUB_OFFLINE=1
  "$py" -B -m scripts.phase11f.plot "$d/original/A-00-0-00/A/00/report.json" "$d"
  "$py" -B -m scripts.phase11f.report "$d"
  "$py" -B -m pytest -q src/robot_policy_demo/test/test_{arm_execution,libero_runtime,trajectory_scheduler,inference_worker}.py scripts/phase06/test_compare.py scripts/phase11/{test_alignment,test_single_frame,test_action_forward,test_motion}.py scripts/phase11c/{test_tangent,test_osc_hermite,test_jtc_no_preview}.py scripts/phase11f/
)
.rpent-venv/bin/python -B -m unittest scripts.phase09e.test_tools scripts.phase09d.test_recovery scripts.phase09b.test_metrics
caffeinate -i .rpent-venv/bin/python -B -u -m scripts.phase11.regression
out=$(mktemp -d "$PWD/artifacts/phase11f/readonly-XXXXXXXX")
caffeinate -i .rpent-venv/bin/python -B -u -m scripts.phase11e.live "$out" A 0 --preview
```

- 91 项 pytest（`artifacts/phase11f/run-8rczXJwJ/tests.log`）与22 项 unittest（`artifacts/phase11f/run-8rczXJwJ/rpent-tests.log`）通过。合成边界测试用真实工作线程和记录后端检查取消、重置、换子任务、同任务重试、重复返回、缺口、非法值和不可撤回槽位。旧结果新增执行 0。三个第三方弃用警告见日志。
- 真实观察（`artifacts/phase11f/run-8rczXJwJ/readonly/A-00/view-1.json`）和真实预览（`artifacts/phase11f/run-8rczXJwJ/readonly/A-00/view-2.json`）的仿真时间、状态哈希、队列和调用计数不变。随后同步抓碗 74 步触发环境成功。
- 双物体回归（`artifacts/phase11/regression-rybib974/dialog.json`）用脚本决策与模拟回执驱动真实 SmolWAM 同步仿真。全局步 142 奶酪盒到位，147 黄油首次尝试耗尽局部预算，250 同回合恢复后两件入篮。三个代次的队列已清空。环境成功，黄油稳定 0/5 步，严格核验仍不确定。未测试远端规划模型自主恢复。
- 修改涉及 System 1 的 `libero_runtime.py`、`trajectory_scheduler.py`，实验的 `scripts/phase11/run.py`、`analyze.py`，新增 `scripts/phase11f/` 下测试、交界分析、预取复算、画图和汇总。运行时只保留一条队列。没有修改 System 0、RPent、权重或成功条件。

## 留给阶段 12

1. 给推理无返回、排空超时、心跳丢失分别设置有界处理。当前在途工作若不返回，等待仍可能无限持续。
2. 补独立的停止确认和状态未知处理。中断后禁止重发未确认的增量。当前只验证仿真内停止及代次隔离。
3. 恢复前重读现场，处理目标已完成但稳定证据不足的情况。分析五次前缀分歧是否需要重算，在有对照前保留阈值。
