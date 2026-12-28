# 从桌面状态决定还要做什么

> 帮我整理桌面，把碗放到盘子上，酒瓶放回酒架，已经放好的东西不用动。

[原片](continuous.mp4) · [两次工具调用](planner/plan.json) · [重复请求](repeat/plan.json) · [逐步物理状态](states.json) · [模型版本与执行记录](episode.json)

| 0 步 · 查看现场 | 163 步 · 放好碗，空爪已退开 | 321 步 · 两件同时就位 |
| --- | --- | --- |
| ![碗在盘子后方，酒瓶直立](planner/initial.png) | ![碗已经放稳，剩下酒瓶](planner/after-1.png) | ![碗在盘中，瓶子横放在酒架上](planner/after-2.png) |

这三张图来自规划工具的相机回执。主回合 `main-02` 使用初态 00 和随机种子 42。初始化稳定 10 步后开始录像。初始画面加每个仿真步一帧，共 322 帧、20 fps。模型等待期间不推进物理时间。

## 主回合发生了什么

| 全局步号 | 谁在做决定 | 实际行为 |
| --- | --- | --- |
| 0 | 规划器看首帧 | 选择 `put the bowl on the plate` |
| 1–89 | [策略调用 1](call-1/B/00/report.json) | 6 个动作块，执行 89 步，碗放稳后清空余下动作 |
| 90–163 | [空爪退让](open-hand.json) | 夹爪保持打开，先抬高再退到固定观察位。74 步均经 OSC 推进仿真，未接触碗或酒瓶 |
| 163 | 规划器收到结果和新画面 | 选择 `put the wine bottle on the rack` |
| 164–321 | [策略调用 2](call-2/B/00/report.json) | 10 个动作块，执行 158 步。两件同时放稳 |
| 321 | 新会话收到同一句话 | 仅观察和答复。[请求前](repeat/start.json)和[请求后](repeat/end.json)物理状态摘要相同 |

规划模型通过 RPent 调用同一个 `execute_wam` 工具。它有两条允许的单件指令，第一次决策只看请求和相机图。后续可见真实工具结果和新图。执行端会另外拦截重复目标、已完成的目标和失败后的追加请求。归档去除了会话标识与原始 SDK 流，保留了工具名、参数、完成状态和图片摘要。

SmolWAM 运行在同步 B 路径，FP32，每块预测 16 个七维动作。两次抓放之间的空爪移动由程序控制，只读取机械臂位姿，没有物体抓取点。省去这段移动的对照 `live-01` 中，碗放好了，酒瓶耗尽 280 步仍未归架。交接姿态值得关注，这两个回合无法单独确定失败原因。

## 如何判定放好

[独立的两个原生对照](singles.json)分别运行 LIBERO-Goal 的碗放盘和酒瓶归架。初态编号同为 00，实际初态摘要不同，按原环境分别在第 77 和第 142 步成功。

组合实验只初始化碗放盘场景，读取两个原始任务文件的 `On` 条件。仅在本次环境实例上替换结束条件，保留物理、相机、OSC 和原任务文件。每件都须满足对应的 `On`、无夹爪接触、线速度不超过 0.03 m/s、角速度不超过 0.5 rad/s，连续满足 5 个采样步。最后一步碗已连续满足 237 步，酒瓶 5 步。这个组合结果单列，不计作官方基准成绩。

## 同一句话的对照

[逐次记录](cases.json)区分请求前的准备动作和请求后的执行。单件已放好的桌面由 SmolWAM 先完成相应抓放，再开启新的规划会话。表中只统计用户请求后的运动调用。所有行使用同一条中文指令，最后一行是无退让对照。

| 记录 | 请求前已完成 | 请求后步号 | 规划选择 | 结果 |
| --- | --- | --- | --- | --- |
| main-02 | 无 | 0 → 321 | 碗、酒瓶 | 两件都放好 |
| skip-bowl-01 | 碗 | 163 → 321 | 酒瓶 | 成功 |
| skip-wine_bottle-01 | 酒瓶 | 239 → 519 | 碗 | 280 步耗尽，酒瓶仍在架上 |
| extra-02，初态 01 | 酒瓶 | 235 → 329 | 碗 | 成功 |
| main-02，另开会话 | 两件 | 321 → 321 | 无 | 两件仍在原处 |
| live-01，无退让 | 无 | 0 → 369 | 碗、酒瓶 | 只有碗放好 |

这是少量现场对照，不能据此推算成功率。

## 直接让策略听整句会怎样

主回合由 RPent 中的 GPT-6.2 Sol 看图，先后两次调用同一份 SmolWAM 权重。为检验整句能否直接驱动模型，另开两个回合，去掉规划器、单件停止和空爪退让。每次只给 SmolWAM 一条指令，仍然每 16 步基于新观测推理。动作预算等于两次单件预算之和，共 560 步。

| 输入 | 实测 | 两件同时放好 |
| --- | --- | --- |
| 完整英文，保留“已就位的不用动” | 35 个动作块，夹爪始终收到打开指令，没接触碗或酒瓶 | 否 |
| 两条单件指令用 and 连接 | 第 46 步接触碗，碗未满足放盘条件，夹爪没接触酒瓶 | 否 |

[两次直测记录](direct.json)包含有效文本、首帧摘要、模型指纹和物理判据。两次的初态、双相机、机械臂状态及权重与主回合一致。每条指令在整个回合内保持不变，有效 token 分别为 28 和 16，均未超过 32 个的上限。

这里只验证了一个初态和两种英文表达。另有一次拆解后省略空爪退让的实验也失败了，无法把主回合的成功单独归因于语言拆解。

## 复现

在仓库根目录用 Python 3.12 核对已发布的主回合。可选加 `--ffprobe` 实际解码核对帧数和帧率。

```bash
python3 -B -m scripts.goal_pair.verify docs/evidence/goal-pair --showcase
```

真实运行需要已配置的 [LIBERO 和相机依赖](../../phase06.md)、[SmolWAM 权重与文本编码器](../../smolwam.md)、[RPent 与 Codex 登录](../../phase09e.md) 和 FFmpeg。沿用已有 Mac 仿真环境。运行会调用真实规划模型。每次使用新目录，规划顺序和物理结果可能变化。

```bash
out="artifacts/goal-pair/run-$(date +%s)"
scripts/phase06/mac.sh --goal-pair --observe-pose --repeat --output "$out"
python3 -B -m scripts.goal_pair.verify "$out" --ffprobe
```

`--repeat` 仅在两件放好后，用同一仿真状态再开一个新会话。实跑校验会打印 `pair_success`，即使动作失败也可以核实记录完整性。`--showcase` 用于带有视频指纹和可读空爪指令的发布归档，额外要求两次放置成功、第二轮零动作。

```bash
# 两项原生任务独立运行，使用各自的初态
scripts/phase06/mac.sh --goal-pair --baseline "$out-singles"
# 准备不同现场，然后用同一句话提问
scripts/phase06/mac.sh --goal-pair --observe-pose --preset bowl --output "$out-bowl"
scripts/phase06/mac.sh --goal-pair --observe-pose --preset wine_bottle --output "$out-wine"
scripts/phase06/mac.sh --goal-pair --observe-pose --preset wine_bottle --index 1 --output "$out-wine-01"
# 省略空爪退让的对照
scripts/phase06/mac.sh --goal-pair --output "$out-no-retreat"
```

[规划工具](../../../scripts/goal_pair/planner.py) · [回合入口](../../../scripts/goal_pair/run.py) · [状态判定与交接](../../../scripts/goal_pair/scene.py) · [离线核验](../../../scripts/goal_pair/verify.py)

直接对照可用以下命令。两次都保留环境的联合判据，省去 RPent、换指令和自动退让。

```bash
out="artifacts/goal-pair/direct-$(date +%s)"
scripts/phase06/mac.sh --goal-pair --direct 'Tidy the table. Put the bowl on the plate and the wine bottle back on the rack. Leave anything already in place alone.' --output "$out"
scripts/phase06/mac.sh --goal-pair --direct 'put the bowl on the plate and put the wine bottle on the rack' --output "$out-short"
python3 -B -m scripts.goal_pair.verify "$out" --ffprobe
python3 -B -m scripts.goal_pair.verify "$out-short" --ffprobe
```
