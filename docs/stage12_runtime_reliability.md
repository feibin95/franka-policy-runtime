# 阶段 12 · 运行中的取消、对账和现场恢复

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

**结论**　仿真中的取消、丢回执核对、一次恢复和无故障回归通过。黑碗放盘由 LIBERO 判成功。双物体正常组和恢复组都触发了 LIBERO 总成功，但黄油刚入篮就结束了，两组都没有连续 5 步放稳的证据。另有一轮规划文本未通过原有评分接口，执行了 0 步。保留原结果，不计算抓取成功率。

本机证据目录（`artifacts/phase12/run-BcYO1rjd/`） 下文实验目录相对于此处。逐回合核对结果（`artifacts/phase12/run-BcYO1rjd/audit.json`） 汇总了执行步、目标数、控制更新数及停止时序。`before.txt`、`head.txt`、`before/` 保存运行前的工作区清单、提交和相关文件原件。实验在发布前的本地工作区运行。

## 先复测

公开版可在仓库根目录运行 `python3 -B -m scripts.phase12.verify` 核对[精简记录](evidence/runtime/)。以下命令面向已完成本地配置的仿真环境。

```bash
# 在仓库根目录运行
bash scripts/phase12/check.sh
# 以下每次都启动独立 LIBERO 仿真并使用已登录的真实规划模型
.rpent-venv/bin/python -B -m scripts.phase12.demo cancel-running
.rpent-venv/bin/python -B -m scripts.phase12.demo cancel
.rpent-venv/bin/python -B -m scripts.phase12.demo lost
.rpent-venv/bin/python -B -m scripts.phase12.demo normal
.rpent-venv/bin/python -B -m scripts.phase12.demo sync
# 也可手动输入任务，执行中单独一行输入 停
.rpent-venv/bin/python -B -u -m scripts.phase09e.run --prefetch
```

`sync` 用默认同步配置。`normal` 使用 11F 预取。`cancel-running` 在第二次预测启动时送入“停”，`cancel` 暂扣第二块返回值再送入“停”。`lost` 只在第 5 步（索引 4）含非零位移或旋转时暂扣回执。测试程序只向实际入口写 stdin，终态由原程序给出。输出路径见 `OUTPUT`，`--output` 只接受新目录。每次独立授权的演示最多等 390 秒。停止或未决后禁止在原场景继续发命令。

```bash
# 正常双物体、关闭恢复、开启恢复、相同现场用户叫停
for c in pair pair-off pair-on pair-cancel; do
  .rpent-venv/bin/python -B -m scripts.phase12.demo "$c" || break
done
# 只读复核已有回合，不启动机器人
python3 -B -m scripts.phase12.audit lost artifacts/phase12/run-BcYO1rjd/lost-final
# 旧入口脚本对照，真实仿真、真实 WAM、脚本代替规划模型
.rpent-venv/bin/python -B -m scripts.phase11.regression --normal
.rpent-venv/bin/python -B -m scripts.phase11.regression
.rpent-venv/bin/python -B -m scripts.phase11e.live "$(mktemp -d artifacts/phase12/control-XXXXXXXX)" A 0
```

以上各场景都单独实跑过，验收时提供独立目录。批量入口 `bash scripts/phase12/check.sh --live` 另含八次真实规划会话、现场一致性断言和脚本回归。已逐项跑过，未再整体重复消耗规划额度。模型生成的英文、耗时与停止步可能变化。真实拒绝或未触发时演示以非零码退出，保留原目录，不会在同一任务上自动重试。

## 12A · 真实路径与复用边界

```text
System 2  phase09e.run → Conversation.dialog → RPent MCP / Toolkit → SceneTools.execute_wam
                                       ↓ 目标、同一现场、调用身份
System 1  phase09c.scene.serve → phase06.run.episode → WamDriver → LiberoRuntime
                                       ↓ 当前一条 OSC 增量与夹爪
System 0  Control.submit → ArmExecution.execute_step → ManagedSession.step → LIBERO / MuJoCo
```

入口是 `scripts/phase09e/run.py`。父进程中 `scope.classify` 做授权，`planner.py` 的 `Conversation.run_turn` 跑 SDK 对话，MCP 工作线程同步等待 `ContinuousScene.execute → Scene.exchange`。`mac.sh --phase09e live` 启动 CGL 子进程。其主线程唯一持有环境和实际写入权。`InferenceWorker` 单线程计算动作。新增 stdin 读线程和每次执行的轻量监测线程只传信号、记录状态，均不步进仿真。调度器在空队列等原请求，既不重放增量，也不刷新预算。

| 能力 | 原有状态和本次用法 |
|---|---|
| 生命周期 | 已有且通过。沿用 `Scene`、`serve` 和 `ExitStack`。此入口未走 Dashboard 或另建 TaskRun。恢复不重建场景。 |
| 互斥和预算 | 已有且通过。`Toolkit.execute_tool` 已取得操作权，三个工具共用 `set_tool_budget(9)`，不嵌套 `tool_operation`。业务调用与恢复额度独立。 |
| 中断 | 已有但未接通。原入口等待工具时不再读普通输入，子进程只在两次调用间读命令。改前隔离测试（`artifacts/phase12/run-BcYO1rjd/before-cancel.json`） 使用真实 Toolkit 和替身执行器，取消后还执行了 1 步。 |
| 工具取消钩子 | 需补适配。复用 `current_tool_operation().on_cancel`、`raise_if_cancelled` 和 `Toolkit.close()` 内的 `cancel_active_and_wait()`。原生等待无时间参数，转到后台限时等。终止后关闭该会话，不调用 `resume_calls()` 复活它。 |
| 超时、心跳 | 需补适配。`scripts/phase12/control.py` 读取原截止时间，父子用按执行 ID 隔离的原子文件传递停止和进度。监测只封住执行端，不跨线程操作 MuJoCo。 |
| 不确定结果 | 需补适配。保留 `ToolResult.execution_uncertain`，同时写入 MCP 可见的 `data`。程序端先关闭运动权限并结束本轮，模型不能自行重试。 |
| 只读及终态 | 已有且通过。`Inspector.wait` 仅读取当前场景。`observe_scene`、`preview_wam` 与执行串行；零动作由前后状态、队列、物理时间复核。环境成功、子目标、停止确认分别记录。 |

本机 arm64。`.rpent-venv` Python 3.11.14，RPent 0.1.0，归档提交 `0c60ab6d068e797420188115e8d7774d4d0b92ac`，实际导入路径和签名（`artifacts/phase12/run-BcYO1rjd/rpent.txt`）。Codex SDK 0.178.0，配置 `gpt-6.2-sol`，正常轮次读取模型元数据；中断轮次不追加模型请求。仿真沿用 `scripts/phase06/mac.sh` 的 Python 3.12.12、PyTorch 2.14.1、hf-libero 0.1.5、MuJoCo 3.3.2 和 robosuite 1.4.0。SmolWAM 代码 `dde1e5bfe35c439499343c6d70e9cd32c96d0b36`，权重 revision `c269c6e3a9c113b2b04187daf977c09486e2eadc`。MPS FP32、双相机、16×7、20 Hz、动态预取上限 7 步，未改增益、对齐或提示词。默认 OSC 由现有管理器切入，25 次控制更新对应一条 50 ms 策略动作。初始化 10 步另计。

| 黑碗 spatial 0、初态 0、seed 42 | 预测次数 | 策略步 / 控制更新 | 回合实耗 | LIBERO |
|---|---:|---:|---:|---|
| 改前 `baseline/A-00`，脚本规划 | 5 | 74 / 1850 | 11.169 s | 成功 |
| 改后 `control/A-00`，同脚本 | 5 | 74 / 1850 | 11.825 s | 成功 |
| 实际同步入口（`artifacts/phase12/run-BcYO1rjd/sync-final/dialog.json`） | 5 | 74 / 1850 | 8.491 s | 成功 |
| 实际预取入口（`artifacts/phase12/run-BcYO1rjd/normal-v2/dialog.json`） | 9 | 74 / 1850 | 5.984 s | 成功 |

前两行复用 11E 测量入口和真实策略、控制器、相机与物理仿真。逐行比较两份 `steps.jsonl`，去掉 `execution_s` 后 74 行完全相同。后两行是真实规划，工具语言可有微小差异。回合耗时不含模型加载或高层对话，仿真时间均为 3.70 s。机器负载与冷启动不同，不据此归因性能。

## 12B–D · 什么时候可以说停了

一个 `task_id` 对应一条用户请求，`episode_id` 对应场景。每次工具运动产生独立 `execution_id`。仿真内 `epoch`、`request_id` 标记策略请求，动作按执行 ID 和从 0 开始的步号去重。下表使用人读的第几步。`events-N.jsonl` 记录单调时钟与最近仿真时间，`stop-N.json` 为父进程收回证据的时刻。用执行 ID 和步号关联 `result-N.json`、`call-N/B/00/report.json`、`command-N.json` 和 `dialog.json`。

| 实测故障及原始事件 | 命中 | 最后确认 / 未决 | T0 到 T2 新接收 | T2 后新接收 | T4 后旧执行 | 恢复 | 结果 |
|---|---:|---|---:|---:|---:|---:|---|
| 预测计算中取消（`artifacts/phase12/run-BcYO1rjd/cancel-running-final/events-1.jsonl`） | 1 | 9 / 无 | 0 | 0 | 0 | 0 | 9 个目标、225 次更新 |
| 暂扣预测再取消（`artifacts/phase12/run-BcYO1rjd/cancel-v2/events-1.jsonl`） | 1 | 16 / 无 | 0 | 0 | 0 | 0 | 旧预测释放后未入队 |
| 丢第 5 步回执（`artifacts/phase12/run-BcYO1rjd/lost-final/events-1.jsonl`） | 1 | 5 / 无 | 0 | 0 | 0 | 0 | 一次执行，核对后结束 |
| 双物体用户取消（`artifacts/phase12/run-BcYO1rjd/pair-cancel/events-2.jsonl`） | 1 | 局部 5、全局 147 / 无 | 0 | 0 | 0 | 0 | 有额度仍禁止第三次调用 |

| 同机单调时间，相对 T0，毫秒 | T2 禁止接收 | T1 队列清理完 | T3 已结清 | T4 父进程收到 |
|---|---:|---:|---:|---:|
| 预测进行中 | 2.118 | 23.246 | 414.298 | 488.404 |
| 暂扣预测 | 0.723 | 4.791 | 6.025 | 88.501 |
| D2 回执超时 | 0.014 | 4.904 | 5.943 | 86.741 |
| 双物体取消 | 6.743 | 11.060 | 11.099 | 87.967 |

第一行在第 9 步后发起下一块。T0 为父进程识别“停”，T2 对应 `inhibited`。第 2 个请求（`request_id=10`）在 T0 前 8.49 ms 启动，T0 后约 413 ms 才结束，未获接纳。监测线程能先关接收，调度器稍后清队列。后端切到 off，仿真停在 0.95 s，夹爪无物体接触。快照仍有非零关节速度。这里确认已停止下发且无未决步，不能据此声称机械臂物理静止或真机急停。

> 已收到停止指令。已确认停止。最后确认完成的是本次调用第 9 步。没有未确认命令。当前任务不会继续执行。

**D2 对账**　执行端及控制器计数（`artifacts/phase12/run-BcYO1rjd/lost-final/call-1/B/00/report.json`） 显示全回合 5 个目标、125 次更新，仿真从 0.50 到 0.75 s。第 5 步提交后约 20.9 ms 已执行，返回被暂扣。约 1 s 后超时，先封住接收，再以 `query` 核对 `completed`。没有第 6 次提交。隔离测试额外投递重复回执，计数不变。

| 隔离测试 | 注入位置 | 独立执行计数 | 允许的结论 |
|---|---|---:|---|
| D1 | 最终登记前丢包 | 目标步 0 | 接收已关闭且同一执行记录证明未接收，才能说没执行 |
| D2 | 目标步完成后丢回执 | 目标步 1 | 读原回执，禁止重发 |
| D3 | 回执和查询一起不可用 | 测试端知道是 1 | 调用端只确认前 4 步，第 5 步未知，不恢复 |

每种注入各命中 1 次。D1、D3 仅做隔离实验，未测真实跨机通信。只保留最近 8 条回执。过旧、重启或执行身份不同的记录返回未知，旧步仍不可执行。不能据此推断进程崩溃后全局恰好一次。

**时限**　用户轮次开始后 300 s，含授权判断与对话，不含启动场景。每次运动通信最长 180 s，取两者较早值。预测首次 30 s、热请求 4 s，单步回执 1 s，心跳间隔 250 ms，首包宽限 60 s、之后 4 s。清理预算 3 s，其中推理回收最多等 1.5 s。心跳不会刷新任务或单步期限。保留初始化 60 s、读取画面 120 s 的原等待上限。后台清理逾期上报未知，不替换旧任务。

这些是本机暂定保护值。11F 无注入的 3 次首请求从提交到计算完成中位 0.920 s、最长 1.128 s，26 次后续请求中位 0.419 s、最长 0.435 s。改前冷推理 4.639 s，74 次执行中位 24.2 ms、最长 138.6 ms。给冷启动和调度抖动留余量，不作为实时保证。

## 12E · 同一个现场，两种中断

三组都给真实 RPent 同一句话“先把奶油奶酪盒放进篮子里，再把黄油放进篮子里。”场景是 `libero_10` 任务 1，初态 0，整轮 520 步。同一回合不重新初始化。步骤编号为全局已完成数。

| 场景 | 执行顺序与步数 | 恢复次数 | 环境总判定 |
|---|---|---:|---|
| 正常复测（`artifacts/phase12/run-BcYO1rjd/pair-v2/dialog.json`） | 奶酪盒 142，黄油 114，合计 256 | 0 | 成功 |
| 恢复关闭（`artifacts/phase12/run-BcYO1rjd/pair-off/dialog.json`） | 奶酪盒 142，黄油 5，局部预算用完 | 0 | 未完成 |
| 恢复开启（`artifacts/phase12/run-BcYO1rjd/pair-on/dialog.json`） | 奶酪盒 142，黄油 5，黄油 103，合计 250 | 1 | 成功 |
| 用户叫停（`artifacts/phase12/run-BcYO1rjd/pair-cancel/dialog.json`） | 奶酪盒 142，黄油 5，收到“停” | 0 | 未完成 |

第 147 步的三份 `result-2.json` 中，仿真时间都是 7.85 s，物理状态摘要 `4b88d7b066f4…`、相机摘要 `82a456de1d20…` 相同。奶酪盒连续稳定 5 步，黄油在篮外，夹爪空、无接触。第二次调用移动了 27.69 mm，整轮余 373 步。用户叫停时剩 1 次恢复机会，未使用。

恢复组的 第三次命令（`artifacts/phase12/run-BcYO1rjd/pair-on/command-3.json`） 仍为 `pick up the butter and place it in the basket`。沿用前一步结束图和同一进程，换执行 ID、清队列、额度从 1 变 0。只有局部预算用完、旧调用已停、队列已清、当前只剩一个原目标、空爪、目标与容器可见、预算和顺序允许才接收。`ContinuousScene._admit` 在锁内完成检查与扣减，子进程再次复核。用户取消、超时、失联、未决、冲突、环境终止都不恢复。

首次正常双物体请求（`artifacts/phase12/run-BcYO1rjd/pair/dialog.json`） 的规划器在英文中增加了 `to the right of the milk carton` 和 `on the left`。原 `scoring_key` 无法绑定单物体判据，工具拒绝，0 步。单独新开回合同配置复测通过。未放宽现有指令范围或改用隐含默认目标。

正常和恢复两组结束时，两件均在篮内，黄油已松爪，线速度仍分别约 1.18、1.16 m/s，稳定步数为 0。保留 `verified_all=false`，不跨过原生终止点补帧。正常视频（`artifacts/phase12/run-BcYO1rjd/pair-v2/episode.mp4`） · 恢复视频（`artifacts/phase12/run-BcYO1rjd/pair-on/episode.mp4`） · 取消视频（`artifacts/phase12/run-BcYO1rjd/pair-cancel/episode.mp4`）

## 12F · 验收索引

最终回归日志（`artifacts/phase12/run-BcYO1rjd/checks-final.log`） 包含真实 RPent 加隔离执行器的 33 项 unittest 和仿真环境 Python 的 130 项 pytest，均通过。后者包括真实 LIBERO 4 步采样测试。3 条上游警告。`checks-01.log` 保留并发夹具缺少 timeout 参数的首次失败，`checks-02.log` 保留离线命令遗漏 LIBERO_CONFIG_PATH 的失败，两处都已修复复测。

每行按注明的证据层级判定。下表中的故障各触发一次或以上。仅限隔离后端的实验没有真实跨进程 T0 至 T4 时间，不用 0 代填。

| 编号 | 判定 | 测试或实测记录 |
|---|---|---|
| A01 | 通过 | `baseline/A-00` 与 `control/A-00` 同脚本，`sync-final` 真实规划 |
| A02 | 通过 | `cancel-running-final` 中文 stdin，`test_only_standalone_commands_cancel` 排除普通询问 |
| A03 | 通过 | `normal-v2/audit.json` 一次执行，9 次预测、74 步、1,850 次底层更新 |
| B01 | 通过 | 真实计算中和暂扣结果两种取消，另有 `test_b01_cancel_while_prediction_is_returning` |
| B02 | 通过 | `test_stop_before_acceptance_and_missing_request`，登记前封住，后端 0 次 |
| B03 | 通过 | `test_inflight_duplicate_and_stop`，登记先到，单步结清一次 |
| B04 | 通过 | `test_cancel_competes_with_final_success` 两种顺序、重复停止，只有一次后端停止 |
| B05 | 通过 | `test_b05_old_work_cannot_reach_the_new_generation`、`test_retired_cancel_and_duplicate`、旧回执拒绝 |
| B06 | 通过 | 真实旧预测晚到被隔离，`test_stop_deadline_reports_unknown_even_if_tool_later_confirms`。本机逐步提交，不存在整块交给不可中断执行器的入口 |
| C01 | 通过 | `test_c01_legal_empty_window_waits_without_replaying`，空队列不重放 |
| C02 | 通过 | `test_c02_real_deadline_fires_while_the_model_is_blocked`，受控慢预测迟到 |
| C03 | 通过 | `test_c03_heartbeats_reject_old_identity_and_out_of_order_sequence`，迟到心跳不会重开 |
| C04 | 通过 | `test_c04_heartbeats_do_not_hide_an_unfinished_step` 和卡住的子进程替身 |
| C05 | 通过 | `test_c05_frozen_sim_and_unconfirmed_stop_use_wall_clock`，清理超时返回未知 |
| C06 | 通过 | 两组 `test_c06_deadline_boundary`，同一时刻整轮优先 |
| C07 | 通过 | `test_stale_picture_is_rejected`、非法动作、非有限反馈，已接收时保留未决 |
| D01 | 通过 | `test_d01_request_never_reaches_arm`，仅在关门后确认未接收 |
| D02 | 通过 | `lost-final` 真实回合，重复回执另在 `test_d02_d03_lost_receipt_reconciles_without_replay` 验证 |
| D03 | 通过 | 同一测试关闭查询，真实 Toolkit/MCP 加替身验证不确定标记和停止 |
| D04 | 通过 | 并发同一 ID、冲突内容、不同步相同值，详见 `test_arm_reliability.py` |
| D05 | 通过 | 旧身份、淘汰回执和新实例，另有三后端真实隔离测试 |
| E01 | 通过，首轮拒绝 | `pair` 0 步，独立复测 `pair-v2` 两次调用，原生成功。放稳证据不足 |
| E02 | 通过 | `pair-off` 与 `pair-on`，可比现场只恢复一次，原生成功。放稳证据不足 |
| E03 | 通过 | `pair-cancel` 真实取消。占爪、截断、全部完成、错代、无证据用 `test_recovery.py` 隔离覆盖 |
| E04 | 通过 | `test_extra_failure_no_fourth_call`、`test_concurrent_recovery_spends_one_credit`，再次失败或并发均无第四次 |
| F01 | 通过 | 实际缺物（`artifacts/phase12/run-BcYO1rjd/missing/dialog.json`）、观察、拒绝和追问（`artifacts/phase12/run-BcYO1rjd/read-only/dialog.json`） 无执行；脚本对照下真实预览 0 步 |
| F02 | 通过 | `sync-final` 关闭注入后重启，74 步成功。管理器释放，旧回调与重复执行检查通过 |

观察与预览的正常脚本（`artifacts/phase11/regression-pu2kv9jl/dialog.json`）和中断脚本（`artifacts/phase11/regression-3ubcueh1/dialog.json`）使用真实 Toolkit、SmolWAM 和仿真，工具选择及 SDK 回执由脚本提供，未计作自主规划。三个后端的 隔离测试（`artifacts/phase12/run-BcYO1rjd/isolation/result.json`） 各执行同场景 2 次授权、独立复位 1 次，均拒绝旧命令。B、C 只做接口回放，未在本阶段做完整抓取或真机验证。

```bash
# 复测三后端的短回放
export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo:$PWD/scripts/phase06"
export HF_HUB_OFFLINE=1 MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
"${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}" -B -m scripts.phase11e.isolation "$(mktemp -d artifacts/phase12/arms-XXXXXXXX)"
```

## 修改范围和回退

- `scripts/phase09e/{planner,run,scene}.py`、`scripts/phase12/interactive.py` 串联用户、Toolkit、限时取消、场景命令和可选预取。
- `scripts/phase09c/{run,scene}.py`、`scripts/phase09d/recovery.py` 维护同一现场、执行身份、恢复互斥和限制。
- `scripts/phase06/run.py`、`scripts/phase12/control.py` 负责逐步证据、超时、心跳和对账。
- `src/robot_policy_demo/robot_policy_demo/{libero_runtime,inference_worker,arm_execution}.py` 与 `scripts/wam/driver.py` 处理迟到预测、停止、延迟清理、最终接收与回执。
- `scripts/phase12/{demo.py,audit.py,check.sh}`、`scripts/phase12/test_*.py`、`scripts/phase09d/test_recovery.py`、`src/robot_policy_demo/test/test_arm_reliability.py` 覆盖回归。说明见本文与 README。

**配置回退**　旧会话已结清或原仿真进程明确隔离后，以 `.rpent-venv/bin/python -B -m scripts.phase12.demo sync` 新起默认黑碗场景。无需修改配置文件。禁用测试注入不关闭可靠性检查。

**代码回退**　下列本机补丁只含本次改动，以运行前文件为基线，包含原来未跟踪的文件。先检查，若后续编辑冲突则停止，不要强制覆盖。实际工作区保留本轮代码。

```bash
# 在仓库根目录运行
patchfile=artifacts/phase12/run-BcYO1rjd/phase12.patch
git apply --check -R "$patchfile" && git apply -R "$patchfile"
```
